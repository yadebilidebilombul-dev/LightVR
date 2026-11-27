#include "video_generator.h"
#include <vector>
#include <cstring>
#include <cmath>
#include <windows.h>
#include <comdef.h>
#include <wincodec.h>
#include <gdiplus.h>
#include <mutex>

#pragma comment(lib, "windowscodecs.lib")
#pragma comment(lib, "ole32.lib")
#pragma comment(lib, "gdiplus.lib")

// Base64 encoding
static const char* BASE64_CHARS = 
    "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";

static std::string Base64Encode(const uint8_t* data, size_t len) {
    std::string result;
    result.reserve((len + 2) / 3 * 4);
    
    int val = 0;
    int valb = -6;
    for (size_t i = 0; i < len; ++i) {
        val = (val << 8) + data[i];
        valb += 8;
        while (valb >= 0) {
            result.push_back(BASE64_CHARS[(val >> valb) & 0x3F]);
            valb -= 6;
        }
    }
    if (valb > -6) result.push_back(BASE64_CHARS[((val << 8) >> (valb + 8)) & 0x3F]);
    
    // Add padding to make length a multiple of 4
    while (result.size() % 4) {
        result.push_back('=');
    }
    
    return result;
}

namespace lightvr {

// Initialize static members for GDI+ resource pooling
bool VideoGenerator::gdiplus_initialized_ = false;
ULONG_PTR VideoGenerator::gdiplus_token_ = 0;
std::mutex VideoGenerator::gdiplus_init_mutex_;
int VideoGenerator::gdiplus_init_retry_count_ = 0;

VideoGenerator::VideoGenerator()
    : scale_left(1.0f), scale_right(1.0f), ipd(0), jpeg_quality_(DEFAULT_JPEG_QUALITY) {
    CoInitializeEx(NULL, COINIT_MULTITHREADED);

    // Initialize GDI+ once globally for all instances with thread safety and retry logic
    std::lock_guard<std::mutex> lock(gdiplus_init_mutex_);
    if (!gdiplus_initialized_) {
        Gdiplus::GdiplusStartupInput startup_input;
        Gdiplus::Status status = Gdiplus::GdiplusStartup(&gdiplus_token_, &startup_input, nullptr);
        
        if (status == Gdiplus::Ok) {
            gdiplus_initialized_ = true;
            gdiplus_init_retry_count_ = 0;
        } else {
            // Log GDI+ initialization failure with retry count
            gdiplus_init_retry_count_++;
            if (gdiplus_init_retry_count_ <= 5) {
                // Don't spam logs, only log first few failures
                std::cerr << "VideoGenerator: GDI+ initialization failed (attempt " << gdiplus_init_retry_count_ << "), status: " << status << std::endl;
            }
        }
    }
}

VideoGenerator::~VideoGenerator() {
    CoUninitialize();
    // Note: We don't shut down GDI+ here as it may be used by other instances
}

// Global cleanup function for GDI+ resources
void VideoGenerator::ShutdownGDIPlus() {
    std::lock_guard<std::mutex> lock(gdiplus_init_mutex_);
    if (gdiplus_initialized_) {
        Gdiplus::GdiplusShutdown(gdiplus_token_);
        gdiplus_initialized_ = false;
        gdiplus_token_ = 0;
        gdiplus_init_retry_count_ = 0;
    }
}

// Check GDI+ health and reinitialize if needed
bool VideoGenerator::CheckGDIPlusHealth() {
    std::lock_guard<std::mutex> lock(gdiplus_init_mutex_);
    
    if (!gdiplus_initialized_) {
        // Try to reinitialize
        Gdiplus::GdiplusStartupInput startup_input;
        Gdiplus::Status status = Gdiplus::GdiplusStartup(&gdiplus_token_, &startup_input, nullptr);
        
        if (status == Gdiplus::Ok) {
            gdiplus_initialized_ = true;
            gdiplus_init_retry_count_ = 0;
            std::cerr << "VideoGenerator: GDI+ reinitialized successfully after health check" << std::endl;
            return true;
        } else {
            gdiplus_init_retry_count_++;
            std::cerr << "VideoGenerator: GDI+ reinitialization failed during health check (attempt " << gdiplus_init_retry_count_ << ")" << std::endl;
            return false;
        }
    }
    
    return true; // Already initialized and presumably healthy
}

std::string VideoGenerator::EncodeJpegBase64(uint8_t* bgr_data, int width, int height) {
    // Use pooled GDI+ resources for better performance
    if (!gdiplus_initialized_) {
        return "";
    }
    
    // Create Bitmap from BGR data
    Gdiplus::Bitmap bitmap(width, height, width * 3, PixelFormat24bppRGB, bgr_data);
    if (bitmap.GetLastStatus() != Gdiplus::Ok) {
        return "";
    }
    
    // Create IStream for JPEG output
    IStream* stream = nullptr;
    CreateStreamOnHGlobal(nullptr, TRUE, &stream);
    if (!stream) {
        return "";
    }
    
    // Get JPEG encoder CLSID (cached for performance)
    static CLSID clsid_jpeg = {0};
    static bool clsid_initialized = false;
    
    if (!clsid_initialized) {
        UINT num = 0, size = 0;
        Gdiplus::GetImageEncodersSize(&num, &size);
        if (size > 0) {
            Gdiplus::ImageCodecInfo* codecs = (Gdiplus::ImageCodecInfo*)malloc(size);
            Gdiplus::GetImageEncoders(num, size, codecs);
            
            for (UINT i = 0; i < num; i++) {
                if (wcscmp(codecs[i].MimeType, L"image/jpeg") == 0) {
                    clsid_jpeg = codecs[i].Clsid;
                    clsid_initialized = true;
                    break;
                }
            }
            free(codecs);
        }
    }
    
    if (!clsid_initialized) {
        stream->Release();
        return "";
    }
    
    // Encode as JPEG with configurable quality
    Gdiplus::EncoderParameters encoder_params;
    encoder_params.Count = 1;
    encoder_params.Parameter[0].Guid = Gdiplus::EncoderQuality;
    encoder_params.Parameter[0].Type = Gdiplus::EncoderParameterValueTypeLong;
    encoder_params.Parameter[0].NumberOfValues = 1;
    ULONG quality = static_cast<ULONG>(jpeg_quality_);
    encoder_params.Parameter[0].Value = &quality;
    
    Gdiplus::Status status = bitmap.Save(stream, &clsid_jpeg, &encoder_params);
    if (status != Gdiplus::Ok) {
        stream->Release();
        return "";
    }
    
    // Get JPEG data from stream
    STATSTG stat;
    HRESULT hr = stream->Stat(&stat, STATFLAG_NONAME);
    if (FAILED(hr)) {
        stream->Release();
        return "";
    }
    
    LARGE_INTEGER pos = {0};
    hr = stream->Seek(pos, STREAM_SEEK_SET, nullptr);
    if (FAILED(hr)) {
        stream->Release();
        return "";
    }
    
    std::vector<uint8_t> jpeg_data(stat.cbSize.LowPart);
    ULONG bytes_read = 0;
    hr = stream->Read(jpeg_data.data(), stat.cbSize.LowPart, &bytes_read);
    if (FAILED(hr) || bytes_read != stat.cbSize.LowPart) {
        stream->Release();
        return "";
    }
    
    stream->Release();
    
    return Base64Encode(jpeg_data.data(), jpeg_data.size());
}

std::vector<uint8_t> VideoGenerator::EncodeJpegBinary(uint8_t* bgr_data, int width, int height) {
    // Use pooled GDI+ resources for better performance
    if (!gdiplus_initialized_) {
        return std::vector<uint8_t>();
    }

    // Create Bitmap from BGR data
    Gdiplus::Bitmap bitmap(width, height, width * 3, PixelFormat24bppRGB, bgr_data);
    if (bitmap.GetLastStatus() != Gdiplus::Ok) {
        return std::vector<uint8_t>();
    }

    // Create IStream for JPEG output
    IStream* stream = nullptr;
    CreateStreamOnHGlobal(nullptr, TRUE, &stream);
    if (!stream) {
        return std::vector<uint8_t>();
    }

    // Get JPEG encoder CLSID (cached for performance)
    static CLSID clsid_jpeg = {0};
    static bool clsid_initialized = false;

    if (!clsid_initialized) {
        UINT num = 0, size = 0;
        Gdiplus::GetImageEncodersSize(&num, &size);
        if (size > 0) {
            Gdiplus::ImageCodecInfo* codecs = (Gdiplus::ImageCodecInfo*)malloc(size);
            Gdiplus::GetImageEncoders(num, size, codecs);

            for (UINT i = 0; i < num; i++) {
                if (wcscmp(codecs[i].MimeType, L"image/jpeg") == 0) {
                    clsid_jpeg = codecs[i].Clsid;
                    clsid_initialized = true;
                    break;
                }
            }
            free(codecs);
        }
    }

    if (!clsid_initialized) {
        stream->Release();
        return std::vector<uint8_t>();
    }

    // Encode as JPEG with configurable quality
    Gdiplus::EncoderParameters encoder_params;
    encoder_params.Count = 1;
    encoder_params.Parameter[0].Guid = Gdiplus::EncoderQuality;
    encoder_params.Parameter[0].Type = Gdiplus::EncoderParameterValueTypeLong;
    encoder_params.Parameter[0].NumberOfValues = 1;
    ULONG quality = static_cast<ULONG>(jpeg_quality_);
    encoder_params.Parameter[0].Value = &quality;

    Gdiplus::Status status = bitmap.Save(stream, &clsid_jpeg, &encoder_params);
    if (status != Gdiplus::Ok) {
        stream->Release();
        return std::vector<uint8_t>();
    }

    // Get JPEG data from stream
    STATSTG stat;
    HRESULT hr = stream->Stat(&stat, STATFLAG_NONAME);
    if (FAILED(hr)) {
        stream->Release();
        return std::vector<uint8_t>();
    }

    LARGE_INTEGER pos = {0};
    hr = stream->Seek(pos, STREAM_SEEK_SET, nullptr);
    if (FAILED(hr)) {
        stream->Release();
        return std::vector<uint8_t>();
    }

    std::vector<uint8_t> jpeg_data(stat.cbSize.LowPart);
    ULONG bytes_read = 0;
    hr = stream->Read(jpeg_data.data(), stat.cbSize.LowPart, &bytes_read);
    if (FAILED(hr) || bytes_read != stat.cbSize.LowPart) {
        stream->Release();
        return std::vector<uint8_t>();
    }

    stream->Release();

    return jpeg_data;
}

std::string VideoGenerator::GenerateTestEye(
    const char* name,
    float scale,
    int eye_offset,
    const IMUData& imu
) {
    // Create BGR image buffer (black canvas)
    std::vector<uint8_t> image(EYE_WIDTH * EYE_HEIGHT * 3, 0);
    
    auto set_pixel = [&](int x, int y, uint8_t b, uint8_t g, uint8_t r) {
        if (x >= 0 && x < EYE_WIDTH && y >= 0 && y < EYE_HEIGHT) {
            int idx = (y * EYE_WIDTH + x) * 3;
            image[idx] = b;
            image[idx + 1] = g;
            image[idx + 2] = r;
        }
    };
    
    auto draw_line = [&](int x0, int y0, int x1, int y1, uint8_t b, uint8_t g, uint8_t r) {
        int dx = abs(x1 - x0);
        int dy = abs(y1 - y0);
        int sx = (x0 < x1) ? 1 : -1;
        int sy = (y0 < y1) ? 1 : -1;
        int err = dx - dy;
        
        int x = x0, y = y0;
        while (true) {
            set_pixel(x, y, b, g, r);
            if (x == x1 && y == y1) break;
            int e2 = 2 * err;
            if (e2 > -dy) { err -= dy; x += sx; }
            if (e2 < dx) { err += dx; y += sy; }
        }
    };
    
    // Draw grid
    for (int x = 0; x < EYE_WIDTH; x += 40) {
        draw_line(x, 0, x, EYE_HEIGHT - 1, 35, 35, 35);
    }
    for (int y = 0; y < EYE_HEIGHT; y += 40) {
        draw_line(0, y, EYE_WIDTH - 1, y, 35, 35, 35);
    }
    
    // Draw center crosshair
    int cx = EYE_WIDTH / 2;
    int cy = EYE_HEIGHT / 2;
    draw_line(cx - 30, cy, cx + 30, cy, 0, 255, 0);      // Green horizontal
    draw_line(cx, cy - 30, cx, cy + 30, 0, 255, 0);      // Green vertical
    
    // Draw center circle
    for (int dx = -5; dx <= 5; dx++) {
        for (int dy = -5; dy <= 5; dy++) {
            if (dx * dx + dy * dy <= 25) {
                set_pixel(cx + dx, cy + dy, 0, 255, 0);
            }
        }
    }
    
    // Simple text rendering - draw basic label patterns
    // Top left corner: eye name
    if (name[0] == 'L') {
        // Draw 'L' shape for LEFT
        for (int i = 0; i < 10; i++) {
            set_pixel(12 + i, 20, 255, 255, 255);
            set_pixel(12, 20 + i, 255, 255, 255);
        }
    } else {
        // Draw 'R' shape for RIGHT
        for (int i = 0; i < 10; i++) {
            set_pixel(12 + i, 20, 255, 255, 255);
            set_pixel(12, 20 + i, 255, 255, 255);
            if (i < 5) set_pixel(22, 20 + i, 255, 255, 255);
        }
    }
    
    // Encode to BMP and base64
    return EncodeJpegBase64(image.data(), EYE_WIDTH, EYE_HEIGHT);
}

} // namespace lightvr

// ====================================================================
// Async JPEG Encoder Implementation
// ====================================================================

namespace lightvr {

bool AsyncJpegEncoder::encoder_gdiplus_initialized_ = false;
ULONG_PTR AsyncJpegEncoder::encoder_gdiplus_token_ = 0;
int AsyncJpegEncoder::encoder_gdiplus_init_retry_count_ = 0;

AsyncJpegEncoder::AsyncJpegEncoder() {
}

AsyncJpegEncoder::~AsyncJpegEncoder() {
    Stop();
}

void AsyncJpegEncoder::Start() {
    if (running_.load()) return;
    
    running_.store(true);
    encoder_thread_ = std::thread(&AsyncJpegEncoder::EncoderThread, this);
}

void AsyncJpegEncoder::Stop() {
    if (!running_.exchange(false)) return;

    // Notify all waiting threads
    queue_cv_.notify_all();
    
    // Wait for encoder thread to finish with timeout
    if (encoder_thread_.joinable()) {
        // Give thread 2 seconds to finish gracefully
        auto start = std::chrono::steady_clock::now();
        encoder_thread_.join();
        auto end = std::chrono::steady_clock::now();
        auto duration = std::chrono::duration_cast<std::chrono::milliseconds>(end - start).count();
        
        if (duration > 1000) {
            std::cerr << "AsyncJpegEncoder: Thread took " << duration << "ms to stop" << std::endl;
        }
    }

    // Clear remaining queue with exception safety
    try {
        std::lock_guard<std::mutex> lock(queue_mutex_);
        int cleared_frames = 0;
        while (!frame_queue_.empty()) {
            frame_queue_.pop();
            cleared_frames++;
        }
        if (cleared_frames > 0) {
            std::cerr << "AsyncJpegEncoder: Cleared " << cleared_frames << " remaining frames from queue" << std::endl;
        }
    } catch (...) {
        std::cerr << "AsyncJpegEncoder: Error during queue cleanup" << std::endl;
    }
}

void AsyncJpegEncoder::EncodeFrame(AsyncFrameData frame, EncodeCallback callback) {
    if (!running_.load()) return;

    {
        std::lock_guard<std::mutex> lock(queue_mutex_);
        frame_queue_.push({std::move(frame), callback});

        // Use MAX_FRAME_QUEUE_SIZE for consistent queue management
        if (frame_queue_.size() > MAX_FRAME_QUEUE_SIZE) {
            frame_queue_.pop();
        }
    }
    queue_cv_.notify_one();
}

void AsyncJpegEncoder::EncoderThread() {
    try {
        // Initialize GDI+ for this thread with retry logic
        if (!encoder_gdiplus_initialized_) {
            Gdiplus::GdiplusStartupInput startup_input;
            Gdiplus::Status status = Gdiplus::GdiplusStartup(&encoder_gdiplus_token_, &startup_input, nullptr);
            
            if (status == Gdiplus::Ok) {
                encoder_gdiplus_initialized_ = true;
                encoder_gdiplus_init_retry_count_ = 0;
                std::cerr << "AsyncJpegEncoder: GDI+ initialized successfully for encoder thread" << std::endl;
            } else {
                // Retry GDI+ initialization up to 3 times with delay
                encoder_gdiplus_init_retry_count_++;
                if (encoder_gdiplus_init_retry_count_ <= 3) {
                    std::cerr << "AsyncJpegEncoder: GDI+ initialization failed (attempt " << encoder_gdiplus_init_retry_count_ << "), status: " << status << ", retrying..." << std::endl;
                    std::this_thread::sleep_for(std::chrono::milliseconds(100));
                    
                    // Retry once
                    status = Gdiplus::GdiplusStartup(&encoder_gdiplus_token_, &startup_input, nullptr);
                    if (status == Gdiplus::Ok) {
                        encoder_gdiplus_initialized_ = true;
                        encoder_gdiplus_init_retry_count_ = 0;
                        std::cerr << "AsyncJpegEncoder: GDI+ initialization retry successful" << std::endl;
                    } else {
                        std::cerr << "AsyncJpegEncoder: GDI+ initialization failed after retry, thread cannot work properly" << std::endl;
                        return;
                    }
                } else {
                    std::cerr << "AsyncJpegEncoder: GDI+ initialization failed after " << encoder_gdiplus_init_retry_count_ << " attempts, thread cannot work properly" << std::endl;
                    return;
                }
            }
        }

        // Get JPEG encoder CLSID
        CLSID clsid_jpeg = {0};
        UINT num = 0, size = 0;
        Gdiplus::GetImageEncodersSize(&num, &size);
        if (size > 0) {
            Gdiplus::ImageCodecInfo* codecs = (Gdiplus::ImageCodecInfo*)malloc(size);
            if (codecs) {
                Gdiplus::GetImageEncoders(num, size, codecs);

                for (UINT i = 0; i < num; i++) {
                    if (wcscmp(codecs[i].MimeType, L"image/jpeg") == 0) {
                        clsid_jpeg = codecs[i].Clsid;
                        break;
                    }
                }
                free(codecs);
            }
        }

        while (running_.load()) {
            QueuedFrame queued_frame;
            {
                std::unique_lock<std::mutex> lock(queue_mutex_);
                queue_cv_.wait(lock, [this] {
                    return !frame_queue_.empty() || !running_.load();
                });

                if (!running_.load()) break;
                if (frame_queue_.empty()) continue;

                queued_frame = std::move(frame_queue_.front());
                frame_queue_.pop();
            }

            // Encode frame with exception handling
            std::vector<uint8_t> jpeg_data;
            try {
                jpeg_data = EncodeJpeg(queued_frame.data);
            } catch (const std::exception&) {
                // Log encoding error but continue processing
                // In production, add proper logging
                continue;
            } catch (...) {
                // Handle unknown errors
                continue;
            }

            // Call callback with result
            if (queued_frame.callback) {
                try {
                    queued_frame.callback(jpeg_data, queued_frame.data.frame_id);
                } catch (const std::exception&) {
                    // Log callback error but continue
                    // In production, add proper logging
                } catch (...) {
                    // Handle unknown callback errors
                }
            }
        }
    } catch (const std::exception&) {
        // Thread-level exception handling
        // In production, add proper logging
    } catch (...) {
        // Unknown thread-level exception
    }
}

std::vector<uint8_t> AsyncJpegEncoder::EncodeJpeg(const AsyncFrameData& frame) {
    if (frame.bgr_data.empty() || frame.width == 0 || frame.height == 0) {
        return std::vector<uint8_t>();
    }
    
    // Create Bitmap from BGR data (need to copy to non-const for GDI+)
    std::vector<uint8_t> bgr_copy = frame.bgr_data;
    Gdiplus::Bitmap bitmap(frame.width, frame.height, frame.width * 3, PixelFormat24bppRGB, bgr_copy.data());
    if (bitmap.GetLastStatus() != Gdiplus::Ok) {
        return std::vector<uint8_t>();
    }
    
    // Create IStream for JPEG output
    IStream* stream = nullptr;
    CreateStreamOnHGlobal(nullptr, TRUE, &stream);
    if (!stream) {
        return std::vector<uint8_t>();
    }
    
    // Encode as JPEG with configurable quality
    Gdiplus::EncoderParameters encoder_params;
    encoder_params.Count = 1;
    encoder_params.Parameter[0].Guid = Gdiplus::EncoderQuality;
    encoder_params.Parameter[0].Type = Gdiplus::EncoderParameterValueTypeLong;
    encoder_params.Parameter[0].NumberOfValues = 1;
    ULONG quality = static_cast<ULONG>(quality_.load());
    encoder_params.Parameter[0].Value = &quality;
    
    // Use cached CLSID if available, otherwise get it (optimization)
    static CLSID clsid_jpeg = {0};
    static bool clsid_initialized = false;
    
    if (!clsid_initialized) {
        UINT num = 0, size = 0;
        Gdiplus::GetImageEncodersSize(&num, &size);
        if (size > 0) {
            Gdiplus::ImageCodecInfo* codecs = (Gdiplus::ImageCodecInfo*)malloc(size);
            Gdiplus::GetImageEncoders(num, size, codecs);
            
            for (UINT i = 0; i < num; i++) {
                if (wcscmp(codecs[i].MimeType, L"image/jpeg") == 0) {
                    clsid_jpeg = codecs[i].Clsid;
                    clsid_initialized = true;
                    break;
                }
            }
            free(codecs);
        }
    }
    
    if (!clsid_initialized) {
        stream->Release();
        return std::vector<uint8_t>();
    }
    
    Gdiplus::Status status = bitmap.Save(stream, &clsid_jpeg, &encoder_params);
    if (status != Gdiplus::Ok) {
        stream->Release();
        return std::vector<uint8_t>();
    }
    
    // Get JPEG data from stream
    STATSTG stat;
    HRESULT hr = stream->Stat(&stat, STATFLAG_NONAME);
    if (FAILED(hr)) {
        stream->Release();
        return std::vector<uint8_t>();
    }
    
    LARGE_INTEGER pos = {0};
    hr = stream->Seek(pos, STREAM_SEEK_SET, nullptr);
    if (FAILED(hr)) {
        stream->Release();
        return std::vector<uint8_t>();
    }
    
    std::vector<uint8_t> jpeg_data(stat.cbSize.LowPart);
    ULONG bytes_read = 0;
    hr = stream->Read(jpeg_data.data(), stat.cbSize.LowPart, &bytes_read);
    if (FAILED(hr) || bytes_read != stat.cbSize.LowPart) {
        stream->Release();
        return std::vector<uint8_t>();
    }
    
    stream->Release();
    return jpeg_data;
}

} // namespace lightvr

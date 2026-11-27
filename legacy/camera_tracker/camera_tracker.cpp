//============ Copyright (c) Valve Corporation, All rights reserved. ============
#define WIN32_LEAN_AND_MEAN
#include "camera_tracker.h"
#include "driverlog.h"

#include <winsock2.h>
#include <ws2tcpip.h>
#include <windows.h>
#include <mfapi.h>
#include <mfidl.h>
#include <mfreadwrite.h>
#include <wincodec.h>
#include <shlwapi.h>
#pragma comment(lib, "mf.lib")
#pragma comment(lib, "mfplat.lib")
#pragma comment(lib, "mfreadwrite.lib")
#pragma comment(lib, "windowscodecs.lib")
#pragma comment(lib, "ws2_32.lib")
#pragma comment(lib, "shlwapi.lib")

#include <cmath>
#include <cstring>
#include <fstream>
#include <sstream>
#include <vector>
#include <algorithm>

namespace lightvr {

CameraTracker::CameraTracker()
{
}

CameraTracker::~CameraTracker()
{
    Shutdown();
}

bool CameraTracker::Initialize(const CameraTrackerConfig& config)
{
    config_ = config;
    focal_const_ = CalculateFocalConstant();
    
    DriverLog("CameraTracker: Initializing with camera_id=%d, resolution=%dx%d",
             config_.camera_id, config_.capture_width, config_.capture_height);
    DriverLog("CameraTracker: Focal constant=%.2f", focal_const_);

    // Initialize Media Foundation
    HRESULT hr = MFStartup(MF_VERSION);
    if (FAILED(hr)) {
        DriverLog("CameraTracker: MFStartup failed with HRESULT 0x%08X", hr);
        return false;
    }

    running_.store(true);
    capture_thread_ = std::thread(&CameraTracker::CaptureThread, this);
    debug_server_thread_ = std::thread(&CameraTracker::DebugServerThread, this);
    
    DriverLog("CameraTracker: Capture thread started");
    return true;
}

void CameraTracker::Shutdown()
{
    if (running_.exchange(false)) {
        if (capture_thread_.joinable()) {
            capture_thread_.join();
        }
        if (debug_server_thread_.joinable()) {
            debug_server_thread_.join();
        }
    }
    
    MFShutdown();
    DriverLog("CameraTracker: Shutdown complete");
}

TrackingResult CameraTracker::GetLatestPosition()
{
    std::lock_guard<std::mutex> lock(result_mutex_);
    return latest_result_;
}

bool CameraTracker::LoadConfigFromFile(const std::string& config_path)
{
    std::ifstream file(config_path);
    if (!file.is_open()) {
        DriverLog("CameraTracker: Failed to open config file: %s", config_path.c_str());
        return false;
    }

    std::string line;
    while (std::getline(file, line)) {
        // Skip comments and empty lines
        if (line.empty() || line[0] == '#') continue;
        
        // Parse key=value
        size_t pos = line.find('=');
        if (pos != std::string::npos) {
            std::string key = line.substr(0, pos);
            std::string value = line.substr(pos + 1);
            
            // Trim whitespace
            key.erase(0, key.find_first_not_of(" \t"));
            key.erase(key.find_last_not_of(" \t") + 1);
            value.erase(0, value.find_first_not_of(" \t"));
            value.erase(value.find_last_not_of(" \t") + 1);
            
            if (key == "camera_id") config_.camera_id = std::stoi(value);
            else if (key == "capture_width") config_.capture_width = std::stoi(value);
            else if (key == "capture_height") config_.capture_height = std::stoi(value);
            else if (key == "blur_radius") config_.blur_radius = std::stoi(value);
            else if (key == "thresh_coeff") config_.thresh_coeff = std::stod(value);
            else if (key == "known_diameter_mm") config_.known_diameter_mm = std::stod(value);
            else if (key == "reference_distance_mm") config_.reference_distance_mm = std::stod(value);
            else if (key == "reference_radius_px") config_.reference_radius_px = std::stod(value);
            else if (key == "movement_scale") config_.movement_scale = std::stod(value);
        }
    }
    
    focal_const_ = CalculateFocalConstant();
    DriverLog("CameraTracker: Config loaded, focal_const=%.2f", focal_const_);
    return true;
}

void CameraTracker::CaptureThread()
{
    IMFMediaSource* media_source = nullptr;
    IMFSourceReader* source_reader = nullptr;
    
    // Enumerate devices to find the requested camera
    IMFAttributes* device_attrs = nullptr;
    IMFActivate** devices = nullptr;
    UINT32 device_count = 0;
    
    HRESULT hr = MFCreateAttributes(&device_attrs, 1);
    if (SUCCEEDED(hr)) {
        hr = device_attrs->SetGUID(MF_DEVSOURCE_ATTRIBUTE_SOURCE_TYPE, 
                                    MF_DEVSOURCE_ATTRIBUTE_SOURCE_TYPE_VIDCAP_GUID);
    }
    
    if (SUCCEEDED(hr)) {
        hr = MFEnumDeviceSources(device_attrs, &devices, &device_count);
    }
    
    IMFActivate* selected_device = nullptr;
    if (SUCCEEDED(hr) && device_count > 0) {
        // Select camera by index (simplified)
        int idx = (config_.camera_id >= 0 && config_.camera_id < (int)device_count) ? 
                  config_.camera_id : 0;
        selected_device = devices[idx];
        selected_device->AddRef();
        
        // Log camera name
        WCHAR* device_name = nullptr;
        if (SUCCEEDED(selected_device->GetAllocatedString(MF_DEVSOURCE_ATTRIBUTE_FRIENDLY_NAME, &device_name, nullptr))) {
            // Convert to narrow string for logging
            int size_needed = WideCharToMultiByte(CP_UTF8, 0, device_name, -1, nullptr, 0, nullptr, nullptr);
            if (size_needed > 0) {
                std::string name_str(size_needed, 0);
                WideCharToMultiByte(CP_UTF8, 0, device_name, -1, &name_str[0], size_needed, nullptr, nullptr);
                DriverLog("CameraTracker: Selected camera: %s", name_str.c_str());
            }
            CoTaskMemFree(device_name);
        }
    }
    
    // Clean up device enumeration
    if (devices) {
        for (UINT32 i = 0; i < device_count; i++) {
            if (devices[i]) devices[i]->Release();
        }
        CoTaskMemFree(devices);
    }
    if (device_attrs) device_attrs->Release();
    
    if (!selected_device) {
        DriverLog("CameraTracker: No camera device found");
        goto cleanup;
    }
    
    // Create media source
    hr = selected_device->ActivateObject(IID_PPV_ARGS(&media_source));
    selected_device->Release();
    
    if (FAILED(hr)) {
        DriverLog("CameraTracker: Failed to activate camera, HRESULT 0x%08X", hr);
        goto cleanup;
    }
    
    // Create source reader with video processing enabled for format conversion
    hr = MFCreateSourceReaderFromMediaSource(media_source, nullptr, &source_reader);
    if (FAILED(hr)) {
        DriverLog("CameraTracker: Failed to create source reader, HRESULT 0x%08X", hr);
        goto cleanup;
    }
    
    // Enable video processing for automatic format conversion (e.g., MJPEG to RGB24)
    hr = source_reader->SetStreamSelection(MF_SOURCE_READER_ALL_STREAMS, FALSE);
    if (SUCCEEDED(hr)) {
        hr = source_reader->SetStreamSelection(MF_SOURCE_READER_FIRST_VIDEO_STREAM, TRUE);
    }
    
    // Query supported media types and find a compatible one
    bool found_format = false;
    for (DWORD i = 0; ; i++) {
        IMFMediaType* media_type = nullptr;
        hr = source_reader->GetNativeMediaType(MF_SOURCE_READER_FIRST_VIDEO_STREAM, i, &media_type);
        if (FAILED(hr)) {
            // No more media types
            break;
        }
        
        GUID subtype = {0};
        media_type->GetGUID(MF_MT_SUBTYPE, &subtype);
        
        // Get resolution
        UINT32 width = 0, height = 0;
        MFGetAttributeSize(media_type, MF_MT_FRAME_SIZE, &width, &height);
        
        // Log available format
        DriverLog("CameraTracker: Available format %d: %dx%d, subtype=%08X", i, width, height, subtype.Data1);
        
        // Try to find RGB24 or a format we can work with
        if (subtype == MFVideoFormat_RGB24 || subtype == MFVideoFormat_MJPG || 
            subtype == MFVideoFormat_YUY2 || subtype == MFVideoFormat_NV12) {
            // Try to set this format as input
            HRESULT set_hr = source_reader->SetCurrentMediaType(MF_SOURCE_READER_FIRST_VIDEO_STREAM, 
                                                                  nullptr, media_type);
            if (SUCCEEDED(set_hr)) {
                DriverLog("CameraTracker: Using format %d: %dx%d as input", i, width, height);
                found_format = true;
                media_type->Release();
                break;
            }
        }
        
        media_type->Release();
    }
    
    if (!found_format) {
        DriverLog("CameraTracker: No compatible format found, trying default");
        // Try to set any format as fallback
        IMFMediaType* media_type = nullptr;
        hr = source_reader->GetNativeMediaType(MF_SOURCE_READER_FIRST_VIDEO_STREAM, 0, &media_type);
        if (SUCCEEDED(hr)) {
            hr = source_reader->SetCurrentMediaType(MF_SOURCE_READER_FIRST_VIDEO_STREAM, 
                                                    nullptr, media_type);
            media_type->Release();
        }
    }
    
    // Configure Media Foundation to output RGB24 for format conversion
    IMFMediaType* output_type = nullptr;
    hr = MFCreateMediaType(&output_type);
    if (SUCCEEDED(hr)) {
        hr = output_type->SetGUID(MF_MT_MAJOR_TYPE, MFMediaType_Video);
    }
    if (SUCCEEDED(hr)) {
        hr = output_type->SetGUID(MF_MT_SUBTYPE, MFVideoFormat_RGB24);
    }
    if (SUCCEEDED(hr)) {
        hr = output_type->SetUINT32(MF_MT_INTERLACE_MODE, MFVideoInterlace_Progressive);
    }
    if (SUCCEEDED(hr)) {
        hr = output_type->SetUINT32(MF_MT_FIXED_SIZE_SAMPLES, TRUE);
    }
    
    // Set the output type to enable automatic format conversion
    if (SUCCEEDED(hr)) {
        hr = source_reader->SetCurrentMediaType(MF_SOURCE_READER_FIRST_VIDEO_STREAM, 
                                                  nullptr, output_type);
    }
    if (output_type) output_type->Release();
    
    if (FAILED(hr)) {
        DriverLog("CameraTracker: Failed to set RGB24 output format, HRESULT 0x%08X", hr);
        // Continue anyway, we'll handle native formats
    } else {
        DriverLog("CameraTracker: Configured for RGB24 output with automatic format conversion");
    }
    
    // Initialize WIC factory for JPEG decoding
    IWICImagingFactory* wic_factory = nullptr;
    hr = CoCreateInstance(CLSID_WICImagingFactory, nullptr, CLSCTX_INPROC_SERVER, 
                         IID_PPV_ARGS(&wic_factory));
    if (FAILED(hr)) {
        DriverLog("CameraTracker: Failed to create WIC factory, HRESULT 0x%08X", hr);
        goto cleanup;
    }
    
    DriverLog("CameraTracker: Camera loaded successfully, starting capture loop");
    
    // Initialize logging timer
    last_log_time_ = std::chrono::steady_clock::now();
    
    // Frame counter for debugging
    int frame_count = 0;
    
    // Main capture loop
    while (running_.load()) {
        IMFSample* sample = nullptr;
        DWORD flags = 0;
        LONGLONG timestamp = 0;
        
        hr = source_reader->ReadSample(MF_SOURCE_READER_FIRST_VIDEO_STREAM, 
                                       0, nullptr, &flags, &timestamp, &sample);
        
        if (FAILED(hr) || (flags & MF_SOURCE_READERF_ENDOFSTREAM)) {
            if (sample) sample->Release();
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
            continue;
        }
        
        if (flags & MF_SOURCE_READERF_STREAMTICK) {
            if (sample) sample->Release();
            continue;
        }
        
        // Log frame reception every 100 frames with frame rate
        frame_count++;
        if (frame_count % 100 == 0) {
            auto now = std::chrono::steady_clock::now();
            auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(now - last_log_time_).count();
            if (elapsed > 0) {
                double fps = (frame_count / (elapsed / 1000.0));
                DriverLog("CameraTracker: Received %d frames, %.1f FPS", frame_count, fps);
            }
        }
        
        if (sample) {
            IMFMediaBuffer* buffer = nullptr;
            hr = sample->ConvertToContiguousBuffer(&buffer);
            
            if (SUCCEEDED(hr) && buffer) {
                BYTE* data = nullptr;
                DWORD length = 0;
                hr = buffer->Lock(&data, nullptr, &length);
                
                if (SUCCEEDED(hr) && data && length > 0) {
                    try {
                        // Get current media type to check format and dimensions
                        IMFMediaType* current_type = nullptr;
                        GUID subtype = {0};
                        UINT32 actual_width = config_.capture_width;
                        UINT32 actual_height = config_.capture_height;
                        
                        if (SUCCEEDED(source_reader->GetCurrentMediaType(MF_SOURCE_READER_FIRST_VIDEO_STREAM, &current_type))) {
                            current_type->GetGUID(MF_MT_SUBTYPE, &subtype);
                            MFGetAttributeSize(current_type, MF_MT_FRAME_SIZE, &actual_width, &actual_height);
                            current_type->Release();
                            
                            // Log format once
                            static bool format_logged = false;
                            if (!format_logged) {
                                DriverLog("CameraTracker: Video format GUID=%08X-%04X-%04X-%02X%02X-%02X%02X%02X%02X%02X%02X, dimensions=%dx%d",
                                         subtype.Data1, subtype.Data2, subtype.Data3,
                                         subtype.Data4[0], subtype.Data4[1], subtype.Data4[2], subtype.Data4[3],
                                         subtype.Data4[4], subtype.Data4[5], subtype.Data4[6], subtype.Data4[7],
                                         actual_width, actual_height);
                                format_logged = true;
                            }
                        }
                        
                        // Decode or convert to RGB24
                        std::vector<unsigned char> rgb24_data;
                        if (subtype == MFVideoFormat_MJPG) {
                            // Decode MJPEG to RGB24 using WIC
                            DriverLog("CameraTracker: Decoding MJPEG to RGB24");
                            
                            // Create WIC stream from JPEG data
                            IWICStream* wic_stream = nullptr;
                            hr = wic_factory->CreateStream(&wic_stream);
                            if (SUCCEEDED(hr)) {
                                hr = wic_stream->InitializeFromMemory(const_cast<BYTE*>(data), length);
                            }
                            
                            // Create decoder
                            IWICBitmapDecoder* decoder = nullptr;
                            if (SUCCEEDED(hr)) {
                                hr = wic_factory->CreateDecoderFromStream(wic_stream, nullptr, 
                                                                        WICDecodeMetadataCacheOnLoad, &decoder);
                            }
                            
                            // Get first frame
                            IWICBitmapFrameDecode* frame = nullptr;
                            if (SUCCEEDED(hr)) {
                                hr = decoder->GetFrame(0, &frame);
                            }
                            
                            // Convert to RGB24
                            IWICFormatConverter* converter = nullptr;
                            if (SUCCEEDED(hr)) {
                                hr = wic_factory->CreateFormatConverter(&converter);
                            }
                            if (SUCCEEDED(hr)) {
                                hr = converter->Initialize(frame, GUID_WICPixelFormat24bppBGR, 
                                                          WICBitmapDitherTypeNone, nullptr, 0.0, 
                                                          WICBitmapPaletteTypeCustom);
                            }
                            
                            // Get decoded image data
                            if (SUCCEEDED(hr)) {
                                UINT decoded_width = 0, decoded_height = 0;
                                converter->GetSize(&decoded_width, &decoded_height);
                                actual_width = decoded_width;
                                actual_height = decoded_height;
                                
                                // Allocate buffer for RGB24 data
                                int stride = decoded_width * 3;
                                int data_size = stride * decoded_height;
                                rgb24_data.resize(data_size);
                                
                                // Copy pixel data
                                hr = converter->CopyPixels(nullptr, stride, data_size, rgb24_data.data());
                            }
                            
                            // Cleanup WIC objects
                            if (converter) converter->Release();
                            if (frame) frame->Release();
                            if (decoder) decoder->Release();
                            if (wic_stream) wic_stream->Release();
                            
                            if (FAILED(hr)) {
                                DriverLog("CameraTracker: MJPEG decoding failed, HRESULT 0x%08X", hr);
                                buffer->Unlock();
                                buffer->Release();
                                sample->Release();
                                std::this_thread::sleep_for(std::chrono::milliseconds(1));
                                continue;
                            }
                            
                            // Use decoded data for processing
                            data = rgb24_data.data();
                            length = rgb24_data.size();
                            DriverLog("CameraTracker: MJPEG decoded to %dx%d RGB24", actual_width, actual_height);
                        } else if (subtype == MFVideoFormat_NV12) {
                            // Convert NV12 to RGB24
                            DriverLog("CameraTracker: Converting NV12 to RGB24, %dx%d", actual_width, actual_height);
                            
                            if (!ConvertNV12ToRGB24(data, actual_width, actual_height, rgb24_data)) {
                                DriverLog("CameraTracker: NV12 conversion failed");
                                buffer->Unlock();
                                buffer->Release();
                                sample->Release();
                                std::this_thread::sleep_for(std::chrono::milliseconds(1));
                                continue;
                            }
                            
                            data = rgb24_data.data();
                            length = rgb24_data.size();
                            DriverLog("CameraTracker: NV12 converted to RGB24, size=%zu bytes", length);
                        } else if (subtype != MFVideoFormat_RGB24) {
                            // Skip unsupported formats
                            static bool format_warning_logged = false;
                            if (!format_warning_logged) {
                                DriverLog("CameraTracker: Skipping unsupported format, GUID=%08X-%04X-%04X",
                                         subtype.Data1, subtype.Data2, subtype.Data3);
                                format_warning_logged = true;
                            }
                            buffer->Unlock();
                            buffer->Release();
                            sample->Release();
                            std::this_thread::sleep_for(std::chrono::milliseconds(1));
                            continue;
                        }
                        
                        // Process frame (RGB24 format)
                        int frame_width = actual_width;
                        int frame_height = actual_height;
                        int frame_size = frame_width * frame_height;
                        
                        if (length < (DWORD)(frame_size * 3)) {
                            // Buffer too small, skip this frame
                            DriverLog("CameraTracker: Buffer too small: length=%zu, expected=%d", length, frame_size * 3);
                            buffer->Unlock();
                            buffer->Release();
                            sample->Release();
                            std::this_thread::sleep_for(std::chrono::milliseconds(1));
                            continue;
                        }
                        
                        // Log frame processing once
                        static bool frame_processing_logged = false;
                        if (!frame_processing_logged) {
                            DriverLog("CameraTracker: Processing frames at %dx%d", frame_width, frame_height);
                            frame_processing_logged = true;
                        }
                        
                        std::vector<unsigned char> gray(frame_size);
                        
                        // RGB to grayscale conversion
                        for (int i = 0; i < frame_size; i++) {
                            int rgb_idx = i * 3;
                            if (rgb_idx + 2 < (int)length) {
                                gray[i] = (unsigned char)((data[rgb_idx] * 0.299 + 
                                                           data[rgb_idx + 1] * 0.587 + 
                                                           data[rgb_idx + 2] * 0.114));
                            }
                        }
                        
                        // Apply blur
                        std::vector<unsigned char> blurred(frame_size);
                        ApplyGaussianBlur(gray.data(), blurred.data(), 
                                         frame_width, frame_height, 
                                         config_.blur_radius);
                        
                        // Find bright object
                        int center_x = 0, center_y = 0, radius = 0;
                        static int detection_count = 0;
                        if (FindBrightObject(blurred.data(), frame_width, 
                                             frame_height, center_x, center_y, radius)) {
                            detection_count++;
                            if (detection_count % 10 == 0) {
                                DriverLog("CameraTracker: Object detected %d times, center=(%d,%d), radius=%d", 
                                         detection_count, center_x, center_y, radius);
                            }
                            
                            // Calculate depth (Z)
                            double measured_diameter_px = radius * 2;
                            double z_mm = (config_.known_diameter_mm * focal_const_) / measured_diameter_px;
                            double z_meters = z_mm / 1000.0;
                            
                            // Convert pixel coordinates to meters (normalized)
                            // Assuming camera FOV of ~90 degrees, normalize to -1 to 1 range
                            double x_norm = (center_x - frame_width / 2.0) / 
                                           (frame_width / 2.0);
                            double y_norm = (center_y - frame_height / 2.0) / 
                                           (frame_height / 2.0);
                            
                            // Scale by depth for approximate world coordinates
                            double x_meters = x_norm * z_meters * 0.8; // Approximate FOV factor
                            double y_meters = -y_norm * z_meters * 0.8; // Invert Y for SteamVR
                            
                            // Calculate relative movement (delta from previous position)
                            double delta_x = x_meters;
                            double delta_y = y_meters;
                            double delta_z = z_meters;
                            
                            {
                                std::lock_guard<std::mutex> lock(position_mutex_);
                                if (has_prev_position_) {
                                    delta_x = x_meters - prev_x_;
                                    delta_y = y_meters - prev_y_;
                                    delta_z = z_meters - prev_z_;
                                }
                                
                                // Apply movement scale coefficient
                                delta_x *= config_.movement_scale;
                                delta_y *= config_.movement_scale;
                                delta_z *= config_.movement_scale;
                                
                                // Calculate new relative position
                                double new_x = has_prev_position_ ? (prev_x_ + delta_x) : x_meters;
                                double new_y = has_prev_position_ ? (prev_y_ + delta_y) : y_meters;
                                double new_z = has_prev_position_ ? (prev_z_ + delta_z) : z_meters;
                                
                                // Update result
                                {
                                    std::lock_guard<std::mutex> lock(result_mutex_);
                                    latest_result_.x = static_cast<float>(new_x);
                                    latest_result_.y = static_cast<float>(new_y);
                                    latest_result_.z = static_cast<float>(new_z);
                                    latest_result_.valid = true;
                                    latest_result_.center_x = center_x;
                                    latest_result_.center_y = center_y;
                                    latest_result_.radius = radius;
                                    
                                    // Update previous position for next frame
                                    prev_x_ = static_cast<float>(new_x);
                                    prev_y_ = static_cast<float>(new_y);
                                    prev_z_ = static_cast<float>(new_z);
                                    has_prev_position_ = true;
                                }
                            }
                            
                            // Log XYZ coordinates every 10 seconds
                            auto now = std::chrono::steady_clock::now();
                            auto elapsed = std::chrono::duration_cast<std::chrono::seconds>(now - last_log_time_).count();
                            if (elapsed >= 10) {
                                DriverLog("CameraTracker: Object position - X=%.3f, Y=%.3f, Z=%.3f (meters)", 
                                         x_meters, y_meters, z_meters);
                                last_log_time_ = now;
                            }
                        } else {
                            // No object detected
                            std::lock_guard<std::mutex> lock(result_mutex_);
                            latest_result_.valid = false;
                        }
                        
                        // Save frame with detection overlay for debug web interface
                        {
                            std::lock_guard<std::mutex> lock(frame_mutex_);
                            latest_frame_.resize(length);
                            memcpy(latest_frame_.data(), data, length);
                            
                            // Update actual frame dimensions
                            frame_width_ = frame_width;
                            frame_height_ = frame_height;
                            
                            // Draw detection overlay (green circle)
                            if (latest_result_.valid) {
                                int cx = latest_result_.center_x;
                                int cy = latest_result_.center_y;
                                int r = latest_result_.radius;
                                
                                // Draw circle (simple Bresenham-like)
                                for (int angle = 0; angle < 360; angle += 5) {
                                    double rad = angle * 3.14159 / 180.0;
                                    int x = cx + (int)(r * cos(rad));
                                    int y = cy + (int)(r * sin(rad));
                                    
                                    if (x >= 0 && x < frame_width && y >= 0 && y < frame_height) {
                                        int idx = (y * frame_width + x) * 3;
                                        if (idx + 2 < (int)length) {
                                            latest_frame_[idx] = 0;     // R
                                            latest_frame_[idx + 1] = 255; // G
                                            latest_frame_[idx + 2] = 0;   // B
                                        }
                                    }
                                }
                                
                                // Draw center point
                                for (int dy = -2; dy <= 2; dy++) {
                                    for (int dx = -2; dx <= 2; dx++) {
                                        int x = cx + dx;
                                        int y = cy + dy;
                                        if (x >= 0 && x < frame_width && y >= 0 && y < frame_height) {
                                            int idx = (y * frame_width + x) * 3;
                                            if (idx + 2 < (int)length) {
                                                latest_frame_[idx] = 255;   // R
                                                latest_frame_[idx + 1] = 0; // G
                                                latest_frame_[idx + 2] = 0; // B
                                            }
                                        }
                                    }
                                }
                            }
                        }
                    } catch (...) {
                        // Catch any exceptions to prevent crashes
                        std::lock_guard<std::mutex> lock(result_mutex_);
                        latest_result_.valid = false;
                    }
                    
                    buffer->Unlock();
                }
                buffer->Release();
            }
            sample->Release();
        }
        
        // Minimal sleep to prevent CPU spinning - frames are rate-limited by camera anyway
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }

cleanup:
    if (wic_factory) wic_factory->Release();
    if (source_reader) source_reader->Release();
    if (media_source) media_source->Release();
    DriverLog("CameraTracker: Capture thread ended");
}

bool CameraTracker::FindBrightObject(const unsigned char* frame_data, int width, int height,
                                     int& center_x, int& center_y, int& radius)
{
    // Step 1: Find maximum brightness
    unsigned char max_val = 0;
    int frame_size = width * height;
    
    for (int i = 0; i < frame_size; i++) {
        if (frame_data[i] > max_val) {
            max_val = frame_data[i];
        }
    }
    
    // Step 2: Calculate threshold (same as Python: max(max_val * THRESH_COEFF, 40))
    unsigned char thresh_val = static_cast<unsigned char>(
        (std::max)(max_val * config_.thresh_coeff, 40.0));
    
    if (max_val < 100) {
        return false; // Too dark (same threshold as Python)
    }
    
    // Step 3: Thresholding - create binary mask (like Python's cv2.threshold)
    std::vector<unsigned char> binary(frame_size);
    int bright_count = 0;
    for (int i = 0; i < frame_size; i++) {
        binary[i] = (frame_data[i] >= thresh_val) ? 255 : 0;
        if (binary[i]) bright_count++;
    }
    
    if (bright_count < 10) {
        return false; // Too few bright pixels
    }
    
    // Step 4: Find connected components (simplified contour detection)
    // Use flood fill from brightest point to find the largest bright region
    // First find brightest point
    int max_idx = 0;
    for (int i = 0; i < frame_size; i++) {
        if (frame_data[i] == max_val) {
            max_idx = i;
            break;
        }
    }
    
    center_x = max_idx % width;
    center_y = max_idx / width;
    
    // Simple flood fill to find connected bright region
    std::vector<bool> visited(frame_size, false);
    std::vector<int> region_pixels;
    region_pixels.reserve(10000);
    
    std::vector<int> stack;
    stack.push_back(max_idx);
    visited[max_idx] = true;
    
    int min_x = center_x, max_x = center_x;
    int min_y = center_y, max_y = center_y;
    
    while (!stack.empty()) {
        int idx = stack.back();
        stack.pop_back();
        region_pixels.push_back(idx);
        
        int x = idx % width;
        int y = idx / width;
        
        if (x < min_x) min_x = x;
        if (x > max_x) max_x = x;
        if (y < min_y) min_y = y;
        if (y > max_y) max_y = y;
        
        // Check 4-connected neighbors
        int neighbors[4] = {-1, 1, -width, width};
        for (int n = 0; n < 4; n++) {
            int neighbor_idx = idx + neighbors[n];
            int nx = neighbor_idx % width;
            int ny = neighbor_idx / width;
            
            if (neighbor_idx >= 0 && neighbor_idx < frame_size && 
                !visited[neighbor_idx] && binary[neighbor_idx]) {
                // Check if actually adjacent (not wrapping around edges)
                if ((n < 2 && ny == y) || (n >= 2 && nx == x)) {
                    visited[neighbor_idx] = true;
                    stack.push_back(neighbor_idx);
                }
            }
        }
    }
    
    if (region_pixels.size() < 10) {
        return false; // Too small region
    }
    
    // Step 5: Calculate centroid and bounding box (like Python's contour analysis)
    int sum_x = 0, sum_y = 0;
    for (int idx : region_pixels) {
        sum_x += idx % width;
        sum_y += idx / width;
    }
    
    center_x = sum_x / (int)region_pixels.size();
    center_y = sum_y / (int)region_pixels.size();
    
    // Step 6: Calculate radius from bounding box (like Python's minEnclosingCircle approximation)
    int box_width = max_x - min_x;
    int box_height = max_y - min_y;
    radius = (box_width + box_height) / 4; // Approximate radius from bounding box
    
    // Filter noise (same as Python: radius > 5)
    if (radius < 5) {
        return false;
    }
    
    return true;
}

void CameraTracker::ApplyGaussianBlur(const unsigned char* input, unsigned char* output,
                                      int width, int height, int radius)
{
    // Simplified box blur (faster than Gaussian)
    if (radius < 1) {
        std::memcpy(output, input, width * height);
        return;
    }
    
    int kernel_size = radius * 2 + 1;
    std::vector<float> kernel(kernel_size);
    float sum = 0.0f;
    
    // Create simple box kernel
    for (int i = 0; i < kernel_size; i++) {
        kernel[i] = 1.0f / kernel_size;
    }
    
    // Horizontal pass
    std::vector<unsigned char> temp(width * height);
    for (int y = 0; y < height; y++) {
        for (int x = 0; x < width; x++) {
            float sum_val = 0.0f;
            for (int k = -radius; k <= radius; k++) {
                int src_x = x + k;
                if (src_x >= 0 && src_x < width) {
                    sum_val += input[y * width + src_x] * kernel[k + radius];
                }
            }
            temp[y * width + x] = static_cast<unsigned char>(sum_val);
        }
    }
    
    // Vertical pass
    for (int y = 0; y < height; y++) {
        for (int x = 0; x < width; x++) {
            float sum_val = 0.0f;
            for (int k = -radius; k <= radius; k++) {
                int src_y = y + k;
                if (src_y >= 0 && src_y < height) {
                    sum_val += temp[src_y * width + x] * kernel[k + radius];
                }
            }
            output[y * width + x] = static_cast<unsigned char>(sum_val);
        }
    }
}

double CameraTracker::CalculateFocalConstant() const
{
    // F = (D_mm * R_px) / W_mm
    return (config_.reference_distance_mm * config_.reference_radius_px) / 
           config_.known_diameter_mm;
}

bool CameraTracker::ConvertNV12ToRGB24(const unsigned char* nv12_data, int width, int height,
                                       std::vector<unsigned char>& rgb24_data)
{
    // NV12 format: Y plane followed by interleaved UV plane
    // Y plane: width * height bytes
    // UV plane: width * height / 2 bytes (U and V interleaved, 2x2 subsampled)
    
    int y_size = width * height;
    int uv_size = y_size / 2;
    
    // Allocate RGB24 buffer
    rgb24_data.resize(width * height * 3);
    
    const unsigned char* y_plane = nv12_data;
    const unsigned char* uv_plane = nv12_data + y_size;
    
    for (int y = 0; y < height; y++) {
        for (int x = 0; x < width; x++) {
            // Get Y value
            int y_idx = y * width + x;
            unsigned char Y = y_plane[y_idx];
            
            // Get U and V values (2x2 subsampled)
            int uv_x = x / 2;
            int uv_y = y / 2;
            int uv_idx = uv_y * (width / 2) + uv_x;
            unsigned char U = uv_plane[uv_idx * 2];
            unsigned char V = uv_plane[uv_idx * 2 + 1];
            
            // YUV to RGB conversion (BT.601)
            int C = Y - 16;
            int D = U - 128;
            int E = V - 128;
            
            int R = (298 * C + 409 * E + 128) >> 8;
            int G = (298 * C - 100 * D - 208 * E + 128) >> 8;
            int B = (298 * C + 516 * D + 128) >> 8;
            
            // Clamp to 0-255
            R = (R < 0) ? 0 : (R > 255) ? 255 : R;
            G = (G < 0) ? 0 : (G > 255) ? 255 : G;
            B = (B < 0) ? 0 : (B > 255) ? 255 : B;
            
            // Store as BGR (Windows bitmap format)
            int rgb_idx = y_idx * 3;
            rgb24_data[rgb_idx] = static_cast<unsigned char>(B);
            rgb24_data[rgb_idx + 1] = static_cast<unsigned char>(G);
            rgb24_data[rgb_idx + 2] = static_cast<unsigned char>(R);
        }
    }
    
    return true;
}

void CameraTracker::EncodeJPEG(const std::vector<unsigned char>& rgb_data, int width, int height,
                               std::vector<unsigned char>& jpeg_data)
{
    IWICImagingFactory* factory = nullptr;
    HRESULT hr = CoCreateInstance(CLSID_WICImagingFactory, nullptr, CLSCTX_INPROC_SERVER,
                                 IID_PPV_ARGS(&factory));
    if (FAILED(hr)) {
        DriverLog("CameraTracker: Failed to create WIC factory for JPEG encoding, HRESULT 0x%08X", hr);
        return;
    }

    // Create a bitmap from the RGB data
    IWICBitmap* bitmap = nullptr;
    hr = factory->CreateBitmap(width, height, GUID_WICPixelFormat24bppBGR,
                                WICBitmapCacheOnDemand, &bitmap);
    if (SUCCEEDED(hr)) {
        WICRect rect = {0, 0, width, height};
        hr = bitmap->CopyPixels(&rect, width * 3, rgb_data.size(),
                               const_cast<BYTE*>(rgb_data.data()));
    }
    if (FAILED(hr)) {
        DriverLog("CameraTracker: Failed to copy pixels to bitmap, HRESULT 0x%08X", hr);
        if (bitmap) bitmap->Release();
        if (factory) factory->Release();
        return;
    }

    // Create a stream for JPEG output
    IStream* stream = nullptr;
    hr = CreateStreamOnHGlobal(nullptr, TRUE, &stream);
    if (FAILED(hr)) {
        DriverLog("CameraTracker: Failed to create stream, HRESULT 0x%08X", hr);
        if (bitmap) bitmap->Release();
        if (factory) factory->Release();
        return;
    }

    // Create JPEG encoder
    IWICBitmapEncoder* encoder = nullptr;
    hr = factory->CreateEncoder(GUID_ContainerFormatJpeg, nullptr, &encoder);
    if (SUCCEEDED(hr)) {
        hr = encoder->Initialize(stream, WICBitmapEncoderNoCache);
    }
    if (FAILED(hr)) {
        DriverLog("CameraTracker: Failed to initialize JPEG encoder, HRESULT 0x%08X", hr);
        if (encoder) encoder->Release();
        if (stream) stream->Release();
        if (bitmap) bitmap->Release();
        if (factory) factory->Release();
        return;
    }

    // Create new frame
    IWICBitmapFrameEncode* frame = nullptr;
    hr = encoder->CreateNewFrame(&frame, nullptr);
    if (SUCCEEDED(hr)) {
        hr = frame->Initialize(nullptr);
    }
    if (SUCCEEDED(hr)) {
        hr = frame->SetSize(width, height);
    }
    if (SUCCEEDED(hr)) {
        WICPixelFormatGUID pixel_format = GUID_WICPixelFormat24bppBGR;
        hr = frame->SetPixelFormat(&pixel_format);
    }
    if (SUCCEEDED(hr)) {
        hr = frame->WriteSource(bitmap, nullptr);
    }
    if (SUCCEEDED(hr)) {
        hr = frame->Commit();
    }
    if (SUCCEEDED(hr)) {
        hr = encoder->Commit();
    }
    if (FAILED(hr)) {
        DriverLog("CameraTracker: Failed to encode JPEG, HRESULT 0x%08X", hr);
        if (frame) frame->Release();
        if (encoder) encoder->Release();
        if (stream) stream->Release();
        if (bitmap) bitmap->Release();
        if (factory) factory->Release();
        return;
    }

    // Get JPEG data from stream
    STATSTG stat = {0};
    hr = stream->Stat(&stat, STATFLAG_NONAME);
    if (SUCCEEDED(hr)) {
        LARGE_INTEGER pos = {0};
        stream->Seek(pos, STREAM_SEEK_SET, nullptr);
        
        jpeg_data.resize(stat.cbSize.QuadPart);
        ULONG bytes_read = 0;
        hr = stream->Read(jpeg_data.data(), jpeg_data.size(), &bytes_read);
        if (FAILED(hr)) {
            DriverLog("CameraTracker: Failed to read JPEG data from stream, HRESULT 0x%08X", hr);
            jpeg_data.clear();
        }
    } else {
        DriverLog("CameraTracker: Failed to get stream stat, HRESULT 0x%08X", hr);
    }

    if (frame) frame->Release();
    if (encoder) encoder->Release();
    if (stream) stream->Release();
    if (bitmap) bitmap->Release();
    if (factory) factory->Release();
}

void CameraTracker::DebugServerThread()
{
    WSADATA wsa_data;
    if (WSAStartup(MAKEWORD(2, 2), &wsa_data) != 0) {
        DriverLog("CameraTracker: WSAStartup failed");
        return;
    }

    SOCKET listen_socket = socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
    if (listen_socket == INVALID_SOCKET) {
        DriverLog("CameraTracker: Failed to create socket");
        WSACleanup();
        return;
    }

    int opt = 1;
    setsockopt(listen_socket, SOL_SOCKET, SO_REUSEADDR, (char*)&opt, sizeof(opt));

    sockaddr_in server_addr = {0};
    server_addr.sin_family = AF_INET;
    server_addr.sin_addr.s_addr = INADDR_ANY;
    server_addr.sin_port = htons(8080);

    if (bind(listen_socket, (sockaddr*)&server_addr, sizeof(server_addr)) == SOCKET_ERROR) {
        DriverLog("CameraTracker: Failed to bind socket");
        closesocket(listen_socket);
        WSACleanup();
        return;
    }

    if (listen(listen_socket, 1) == SOCKET_ERROR) {
        DriverLog("CameraTracker: Failed to listen");
        closesocket(listen_socket);
        WSACleanup();
        return;
    }

    DriverLog("CameraTracker: Debug server listening on port 8080");

    while (running_.load()) {
        fd_set read_set;
        FD_ZERO(&read_set);
        FD_SET(listen_socket, &read_set);
        
        timeval timeout = {0, 100000}; // 100ms timeout
        int select_result = select(0, &read_set, nullptr, nullptr, &timeout);
        
        if (select_result <= 0) continue;
        
        SOCKET client_socket = accept(listen_socket, nullptr, nullptr);
        if (client_socket == INVALID_SOCKET) continue;

        char buffer[4096] = {0};
        int bytes_received = recv(client_socket, buffer, sizeof(buffer) - 1, 0);
        if (bytes_received > 0) {
            buffer[bytes_received] = '\0';
            
            // Parse HTTP request
            if (strncmp(buffer, "GET /", 5) == 0) {
                if (strstr(buffer, "GET /frame.jpg")) {
                    // Serve latest frame as JPEG
                    std::vector<unsigned char> jpeg_data;
                    {
                        std::lock_guard<std::mutex> lock(frame_mutex_);
                        if (!latest_frame_.empty()) {
                            EncodeJPEG(latest_frame_, frame_width_, 
                                       frame_height_, jpeg_data);
                        }
                    }
                    
                    if (!jpeg_data.empty()) {
                        std::string header = "HTTP/1.1 200 OK\r\n"
                                              "Content-Type: image/jpeg\r\n"
                                              "Content-Length: " + std::to_string(jpeg_data.size()) + "\r\n"
                                              "Cache-Control: no-cache\r\n"
                                              "\r\n";
                        send(client_socket, header.c_str(), header.size(), 0);
                        send(client_socket, (char*)jpeg_data.data(), jpeg_data.size(), 0);
                    } else {
                        const char* not_found = "HTTP/1.1 404 Not Found\r\n\r\n";
                        send(client_socket, not_found, strlen(not_found), 0);
                    }
                } else if (strstr(buffer, "GET /config") || strstr(buffer, "GET / ")) {
                    // Serve HTML page with controls
                    std::string html = 
                        "HTTP/1.1 200 OK\r\n"
                        "Content-Type: text/html\r\n"
                        "Cache-Control: no-cache\r\n"
                        "\r\n"
                        "<!DOCTYPE html>"
                        "<html><head>"
                        "<title>Camera Tracker Debug</title>"
                        "<style>"
                        "body { font-family: Arial; background: #1a1a1a; color: #fff; }"
                        ".container { max-width: 1200px; margin: 0 auto; padding: 20px; }"
                        "img { max-width: 100%; border: 2px solid #444; }"
                        ".controls { background: #2a2a2a; padding: 15px; margin: 20px 0; border-radius: 5px; }"
                        "label { display: inline-block; width: 150px; }"
                        "input { width: 80px; padding: 5px; margin: 5px; }"
                        "button { padding: 10px 20px; margin: 5px; cursor: pointer; }"
                        ".status { padding: 10px; margin: 10px 0; border-radius: 5px; }"
                        ".status.valid { background: #2d5a2d; }"
                        ".status.invalid { background: #5a2d2d; }"
                        "</style>"
                        "</head><body>"
                        "<div class='container'>"
                        "<h1>Camera Tracker Debug</h1>"
                        "<img id='frame' src='/frame.jpg' alt='Camera Feed'>"
                        "<div id='status' class='status'>Loading...</div>"
                        "<div class='controls'>"
                        "<h3>Algorithm Parameters</h3>"
                        "<label>Blur Radius:</label>"
                        "<input type='number' id='blur_radius' value='" + std::to_string(config_.blur_radius) + "'>"
                        "<button onclick='updateConfig()'>Update</button><br>"
                        "<label>Threshold:</label>"
                        "<input type='number' step='0.01' id='threshold' value='" + std::to_string(config_.thresh_coeff) + "'>"
                        "<button onclick='updateConfig()'>Update</button><br>"
                        "<label>Movement Scale:</label>"
                        "<input type='number' step='0.1' id='movement_scale' value='" + std::to_string(config_.movement_scale) + "'>"
                        "<button onclick='updateConfig()'>Update</button><br>"
                        "<small>0.5 = half speed, 1.0 = normal, 2.0 = double speed</small><br>"
                        "<button onclick='resetPosition()'>Reset Position</button><br>"
                        "</div>"
                        "<script>"
                        "function updateFrame() {"
                        "  const img = document.getElementById('frame');"
                        "  img.src = '/frame.jpg?' + new Date().getTime();"
                        "}"
                        "function updateStatus() {"
                        "  fetch('/status').then(r=>r.json()).then(d=>{"
                        "    const el = document.getElementById('status');"
                        "    if(d.valid) {"
                        "      el.className='status valid';"
                        "      el.textContent='Object detected: X='+d.x.toFixed(2)+' Y='+d.y.toFixed(2)+' Z='+d.z.toFixed(2)+'m';"
                        "    } else {"
                        "      el.className='status invalid';"
                        "      el.textContent='No object detected';"
                        "    }"
                        "  });"
                        "}"
                        "function updateConfig() {"
                        "  const blur = document.getElementById('blur_radius').value;"
                        "  const thresh = document.getElementById('threshold').value;"
                        "  const scale = document.getElementById('movement_scale').value;"
                        "  fetch('/update?blur='+blur+'&threshold='+thresh+'&scale='+scale);"
                        "}"
                        "function resetPosition() {"
                        "  fetch('/reset');"
                        "}"
                        "setInterval(updateFrame, 50);"
                        "setInterval(updateStatus, 50);"
                        "updateFrame();"
                        "updateStatus();"
                        "</script>"
                        "</div></body></html>";
                    send(client_socket, html.c_str(), html.size(), 0);
                } else if (strstr(buffer, "GET /status")) {
                    // Serve JSON status
                    TrackingResult result;
                    {
                        std::lock_guard<std::mutex> lock(result_mutex_);
                        result = latest_result_;
                    }
                    
                    std::string json = "HTTP/1.1 200 OK\r\n"
                                      "Content-Type: application/json\r\n"
                                      "Cache-Control: no-cache\r\n"
                                      "\r\n";
                    json += "{\"valid\":" + std::string(result.valid ? "true" : "false") + ",";
                    json += "\"x\":" + std::to_string(result.x) + ",";
                    json += "\"y\":" + std::to_string(result.y) + ",";
                    json += "\"z\":" + std::to_string(result.z) + ",";
                    json += "\"center_x\":" + std::to_string(result.center_x) + ",";
                    json += "\"center_y\":" + std::to_string(result.center_y) + ",";
                    json += "\"radius\":" + std::to_string(result.radius) + "}";
                    send(client_socket, json.c_str(), json.size(), 0);
                } else if (strstr(buffer, "GET /update")) {
                    // Update config parameters
                    int blur = config_.blur_radius;
                    double thresh = config_.thresh_coeff;
                    double scale = config_.movement_scale;
                    
                    // Parse query parameters
                    char* blur_ptr = strstr(buffer, "blur=");
                    if (blur_ptr) {
                        blur = atoi(blur_ptr + 5);
                    }
                    char* thresh_ptr = strstr(buffer, "threshold=");
                    if (thresh_ptr) {
                        thresh = atof(thresh_ptr + 10);
                    }
                    char* scale_ptr = strstr(buffer, "scale=");
                    if (scale_ptr) {
                        scale = atof(scale_ptr + 6);
                    }
                    
                    config_.blur_radius = blur;
                    config_.thresh_coeff = thresh;
                    config_.movement_scale = scale;
                    
                    // Reset position tracking when scale changes to avoid jumps
                    {
                        std::lock_guard<std::mutex> lock(position_mutex_);
                        has_prev_position_ = false;
                        prev_x_ = 0.0f;
                        prev_y_ = 0.0f;
                        prev_z_ = 0.0f;
                    }
                    
                    DriverLog("CameraTracker: Config updated - blur=%d, threshold=%.2f, scale=%.2f", blur, thresh, scale);
                    
                    const char* ok = "HTTP/1.1 200 OK\r\n\r\nOK";
                    send(client_socket, ok, strlen(ok), 0);
                } else if (strstr(buffer, "GET /reset")) {
                    // Reset position tracking
                    {
                        std::lock_guard<std::mutex> lock(position_mutex_);
                        has_prev_position_ = false;
                        prev_x_ = 0.0f;
                        prev_y_ = 0.0f;
                        prev_z_ = 0.0f;
                    }
                    {
                        std::lock_guard<std::mutex> lock(result_mutex_);
                        latest_result_.valid = false;
                    }
                    DriverLog("CameraTracker: Position tracking reset");
                    
                    const char* ok = "HTTP/1.1 200 OK\r\n\r\nOK";
                    send(client_socket, ok, strlen(ok), 0);
                }
            }
        }
        
        closesocket(client_socket);
    }

    closesocket(listen_socket);
    WSACleanup();
    DriverLog("CameraTracker: Debug server stopped");
}

} // namespace lightvr

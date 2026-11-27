#include "nvenc_encoder.h"
#include "driverlog.h"
#include <algorithm>
#include <cstring>
#include <chrono>
#include <thread>

#ifdef USE_NVENC_ENCODING
// Try to include NVENC SDK headers - these may not be available if SDK is not installed
#pragma warning(push)
#pragma warning(disable : 4005) // Disable macro redefinition warnings
#include "NvEncoder.h"
#include "NvEncoderCuda.h"
#include <cuda.h>
#include <cuda_runtime.h>
#pragma warning(pop)
#endif

namespace lightvr {

NVENCEncoder::NVENCEncoder() {
}

NVENCEncoder::~NVENCEncoder() {
    Stop();
}

bool NVENCEncoder::IsNVENCAvailable() {
#ifdef USE_NVENC_ENCODING
    // Try to load NVENC library
    HMODULE nvencDll = LoadLibraryA("nvEncodeAPI64.dll");
    if (nvencDll) {
        FreeLibrary(nvencDll);
        return true;
    }
#else
    // NVENC support not compiled in
    return false;
#endif
    return false;
}

bool NVENCEncoder::InitializeNVENC() {
#ifdef USE_NVENC_ENCODING
    try {
        // Initialize CUDA
        CUresult cuResult = cuInit(0);
        if (cuResult != CUDA_SUCCESS) {
            last_error_ = "CUDA initialization failed";
            return false;
        }
        
        // Get CUDA device
        cuResult = cuDeviceGet(&cu_device_, 0);
        if (cuResult != CUDA_SUCCESS) {
            last_error_ = "Failed to get CUDA device";
            return false;
        }
        
        // Create CUDA context
        cuResult = cuCtxCreate(&cu_context_, 0, cu_device_);
        if (cuResult != CUDA_SUCCESS) {
            last_error_ = "Failed to create CUDA context";
            return false;
        }
        
        // Set buffer format (BGR -> NVENC expects ARGB/ABGR, we'll convert)
        buffer_format_ = NV_ENC_BUFFER_FORMAT_ARGB;
        
        // Create encoder with extraOutputDelay=0 for ultra-low latency
        constexpr uint32_t kExtraOutputDelay = 0;
        encoder_ = std::make_unique<NvEncoderCuda>(cu_context_, width_, height_, buffer_format_, kExtraOutputDelay);
        
        // Configure encoder parameters
        NV_ENC_INITIALIZE_PARAMS initializeParams = { NV_ENC_INITIALIZE_PARAMS_VER };
        NV_ENC_CONFIG encodeConfig = { NV_ENC_CONFIG_VER };
        initializeParams.encodeConfig = &encodeConfig;
        
        encoder_->CreateDefaultEncoderParams(&initializeParams, 
            NV_ENC_CODEC_H264_GUID, 
            NV_ENC_PRESET_P1_GUID, // P1 is fastest preset for ultra-low latency
            NV_ENC_TUNING_INFO_ULTRA_LOW_LATENCY);
        
        // Set frame rate to 90 FPS
        initializeParams.frameRateNum = 90;
        initializeParams.frameRateDen = 1;
        
        // Configure rate control for ultra-low latency (optimized for GTX 1650 Volta encoder)
        encodeConfig.rcParams.rateControlMode = NV_ENC_PARAMS_RC_CBR;
        encodeConfig.rcParams.averageBitRate = 12000000; // 12 Mbps - optimized for 90fps at 1080x2400
        encodeConfig.rcParams.maxBitRate = 15000000; // 15 Mbps max
        encodeConfig.rcParams.vbvBufferSize = 1500000; // 1.5M - smaller buffer for lower latency
        encodeConfig.rcParams.vbvInitialDelay = 1500000;
        
        // Configure H.264 specific parameters for GTX 1650 optimization
        auto& h264Config = encodeConfig.encodeCodecConfig.h264Config;
        h264Config.idrPeriod = 90; // IDR every 90 frames (1 second at 90fps) - less frequent I-frames
        h264Config.repeatSPSPPS = 0; // Don't repeat headers automatically
        h264Config.enableIntraRefresh = 0;
        h264Config.maxNumRefFrames = 1; // Single reference frame for lowest latency
        h264Config.sliceMode = 0;
        h264Config.disableSPSPPS = 0; // Enable SPS/PPS
        h264Config.outputAUD = 0; // Disable Access Unit Delimiters for faster encoding
        
        // Disable B-frames for ultra-low latency (critical for 90fps)
        encodeConfig.frameIntervalP = 1; // No B-frames (I-P-P-P)
        
        // Create encoder
        encoder_->CreateEncoder(&initializeParams);
        
        // Get sequence parameters (SPS/PPS) once at initialization
        try {
            std::vector<uint8_t> seqParams;
            encoder_->GetSequenceParams(seqParams);
            if (!seqParams.empty()) {
                sequence_params_ = seqParams;
                DriverLog("NVENCEncoder: Got sequence parameters, size: %zu bytes", seqParams.size());
            }
        } catch (...) {
            DriverLog("NVENCEncoder: Failed to get sequence parameters");
        }
        
        DriverLog("NVENCEncoder: Initialized successfully for %dx%d", width_, height_);
        return true;
        
    } catch (const std::exception& e) {
        last_error_ = std::string("NVENC initialization exception: ") + e.what();
        DriverLog("NVENCEncoder: %s", last_error_.c_str());
        return false;
    } catch (...) {
        last_error_ = "Unknown NVENC initialization error";
        DriverLog("NVENCEncoder: %s", last_error_.c_str());
        return false;
    }
#else
    last_error_ = "NVENC support not compiled in";
    return false;
#endif
}

void NVENCEncoder::ShutdownNVENC() {
#ifdef USE_NVENC_ENCODING
    try {
        if (encoder_) {
            encoder_->EndEncode();
            encoder_.reset();
        }
        
        if (cu_context_) {
            cuCtxDestroy(cu_context_);
            cu_context_ = nullptr;
        }
        
        DriverLog("NVENCEncoder: Shutdown complete");
    } catch (const std::exception& e) {
        DriverLog("NVENCEncoder: Shutdown error: %s", e.what());
    } catch (...) {
        DriverLog("NVENCEncoder: Unknown shutdown error");
    }
#endif
}

bool NVENCEncoder::Start(int width, int height) {
    if (running_.load()) {
        Stop();
    }
    
    width_ = width;
    height_ = height;
    
#ifdef USE_NVENC_ENCODING
    if (!InitializeNVENC()) {
        DriverLog("NVENCEncoder: Failed to initialize NVENC: %s", last_error_.c_str());
        return false;
    }
#else
    last_error_ = "NVENC support not compiled in";
    DriverLog("NVENCEncoder: %s", last_error_.c_str());
    return false;
#endif
    
    running_.store(true);
    nvenc_ready_.store(true);
    frame_counter_.store(0);
    
    encoder_thread_ = std::thread(&NVENCEncoder::EncoderThread, this);
    
    DriverLog("NVENCEncoder: Started encoder for %dx%d", width, height);
    return true;
}

void NVENCEncoder::Stop() {
    if (!running_.exchange(false)) {
        return;
    }
    
    // Notify encoder thread
    queue_cv_.notify_all();
    
    // Wait for encoder thread to finish
    if (encoder_thread_.joinable()) {
        encoder_thread_.join();
    }
    
    // Shutdown NVENC
    ShutdownNVENC();
    
    // Clear queue
    {
        std::lock_guard<std::mutex> lock(queue_mutex_);
        while (!frame_queue_.empty()) {
            frame_queue_.pop();
        }
    }
    
    DriverLog("NVENCEncoder: Stopped encoder");
}

void NVENCEncoder::EncodeFrame(NVENCFrameData frame, EncodeCallback callback) {
    if (!running_.load() || !nvenc_ready_.load()) {
        return;
    }
    
    {
        std::lock_guard<std::mutex> lock(queue_mutex_);
        frame_queue_.push({std::move(frame), callback});
        
        // Drop old frames if queue is full
        if (frame_queue_.size() > MAX_FRAME_QUEUE_SIZE) {
            frame_queue_.pop();
        }
    }
    
    queue_cv_.notify_one();
}

std::vector<uint8_t> NVENCEncoder::EncodeFrameInternal(const NVENCFrameData& frame) {
#ifdef USE_NVENC_ENCODING
    if (!encoder_ || !nvenc_ready_.load()) {
        return std::vector<uint8_t>();
    }
    
    try {
        const NvEncInputFrame* encoderInputFrame = encoder_->GetNextInputFrame();
        if (!encoderInputFrame) {
            DriverLog("NVENCEncoder: GetNextInputFrame returned null");
            return std::vector<uint8_t>();
        }
        
        // Convert BGR to ARGB for NVENC - optimized version
        std::vector<uint8_t> argb_data;
        argb_data.resize(frame.width * frame.height * 4);
        
        const size_t pixel_count = frame.width * frame.height;
        const uint8_t* src = frame.bgr_data.data();
        uint8_t* dst = argb_data.data();
        
        // Optimized conversion with minimal branching
        for (size_t i = 0; i < pixel_count; i++) {
            dst[i * 4 + 0] = src[i * 3 + 2]; // R
            dst[i * 4 + 1] = src[i * 3 + 1]; // G
            dst[i * 4 + 2] = src[i * 3 + 0]; // B
            dst[i * 4 + 3] = 255; // A
        }
        
        // Copy to device memory
        NvEncoderCuda::CopyToDeviceFrame(cu_context_,
            argb_data.data(),
            0,
            (CUdeviceptr)encoderInputFrame->inputPtr,
            (int)encoderInputFrame->pitch,
            frame.width,
            frame.height,
            CU_MEMORYTYPE_HOST,
            encoderInputFrame->bufferFormat,
            encoderInputFrame->chromaOffsets,
            encoderInputFrame->numChromaPlanes);
        
        static int encode_log_counter = 0;
        if (++encode_log_counter % 300 == 0) {
            DriverLog("NVENCEncoder: Encoding frame %llu, size %zu bytes", frame.frame_id, frame.bgr_data.size());
        }
        
        // Encode frame
        std::vector<NvEncOutputFrame> vPacket;
        NV_ENC_PIC_PARAMS picParams = {};
        
        // Force I-frame for first frame and every 90th frame (matches IDR period)
        uint64_t current_frame = frame_counter_.fetch_add(1);
        if (current_frame == 0 || (current_frame % 90) == 0) {
            picParams.pictureType = NV_ENC_PIC_TYPE_IDR;
        } else {
            picParams.pictureType = NV_ENC_PIC_TYPE_P; // Use P-frames for better compression
        }
        picParams.frameIdx = (uint32_t)current_frame; // Set frame index
        
        // Log frame encoding
        static int frame_log_counter = 0;
        if (++frame_log_counter % 300 == 0) {
            DriverLog("NVENCEncoder: Encoding frame %llu, type %d", current_frame, picParams.pictureType);
        }
        
        encoder_->EncodeFrame(vPacket, &picParams);
        
        // Combine packets into single bitstream
        std::vector<uint8_t> bitstream;
        
        // Prepend SPS/PPS for first frame and IDR frames
        static bool first_frame = true;
        if (first_frame && !sequence_params_.empty()) {
            bitstream.insert(bitstream.end(), sequence_params_.begin(), sequence_params_.end());
            first_frame = false;
        }
        
        for (const auto& packet : vPacket) {
            // Check if this is an IDR frame and prepend SPS/PPS
            if (packet.pictureType == NV_ENC_PIC_TYPE_IDR && !sequence_params_.empty()) {
                bitstream.insert(bitstream.end(), sequence_params_.begin(), sequence_params_.end());
            }
            bitstream.insert(bitstream.end(), packet.frame.begin(), packet.frame.end());
        }
        
        // Log if we got empty output
        static int empty_output_counter = 0;
        if (bitstream.empty()) {
            if (++empty_output_counter % 30 == 0) {
                DriverLog("NVENCEncoder: Got empty output (count: %d)", empty_output_counter);
            }
        } else {
            empty_output_counter = 0;
            static int output_log_counter = 0;
            if (++output_log_counter % 60 == 0) {
                DriverLog("NVENCEncoder: Got output %zu bytes", bitstream.size());
            }
        }
        
        return bitstream;
        
    } catch (const std::exception& e) {
        DriverLog("NVENCEncoder: Encoding error: %s", e.what());
        return std::vector<uint8_t>();
    } catch (...) {
        DriverLog("NVENCEncoder: Unknown encoding error");
        return std::vector<uint8_t>();
    }
#else
    return std::vector<uint8_t>();
#endif
}

void NVENCEncoder::EncoderThread() {
    DriverLog("NVENCEncoder: Encoder thread started");
    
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
        
        if (!nvenc_ready_.load()) {
            continue;
        }
        
        // Encode frame
        std::vector<uint8_t> encoded_data = EncodeFrameInternal(queued_frame.data);
        
        // Call callback with encoded data
        if (queued_frame.callback && !encoded_data.empty()) {
            try {
                queued_frame.callback(encoded_data, queued_frame.data.frame_id);
            } catch (const std::exception& e) {
                DriverLog("NVENCEncoder: Callback exception: %s", e.what());
            } catch (...) {
                DriverLog("NVENCEncoder: Unknown callback exception");
            }
        }
    }
    
    DriverLog("NVENCEncoder: Encoder thread ended");
}

} // namespace lightvr

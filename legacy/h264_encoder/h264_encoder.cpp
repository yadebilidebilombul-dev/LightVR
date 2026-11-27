#include "h264_encoder.h"
#include "driverlog.h"
#include <algorithm>
#include <cstring>
#include <chrono>
#include <thread>

#ifdef _WIN32
#define WIN32_LEAN_AND_MEAN
#include <windows.h>
#include <io.h>
#else
#include <unistd.h>
#include <sys/wait.h>
#include <sys/types.h>
#include <fcntl.h>
#include <signal.h>
#endif

namespace lightvr {

H264Encoder::H264Encoder() {
}

H264Encoder::~H264Encoder() {
    Stop();
}

bool H264Encoder::FindFFmpegPath() {
    // Try bundled ffmpeg first
    std::string bundled_paths[] = {
        "ffmpeg/ffmpeg.exe",
        "../ffmpeg/ffmpeg.exe",
        "./ffmpeg.exe"
    };
    
    for (const auto& path : bundled_paths) {
        DWORD attrs = GetFileAttributesA(path.c_str());
        if (attrs != INVALID_FILE_ATTRIBUTES && !(attrs & FILE_ATTRIBUTE_DIRECTORY)) {
            // Get full path
            char full_path[MAX_PATH];
            DWORD result = GetFullPathNameA(path.c_str(), MAX_PATH, full_path, nullptr);
            if (result > 0 && result < MAX_PATH) {
                ffmpeg_path_ = full_path;
                DriverLog("H264Encoder: Found bundled ffmpeg at %s", ffmpeg_path_.c_str());
                return true;
            }
        }
    }
    
    // Fallback to PATH
    ffmpeg_path_ = "ffmpeg.exe";
    DriverLog("H264Encoder: Using ffmpeg from PATH");
    return true;
}

bool H264Encoder::StartFFmpegProcess() {
    if (!FindFFmpegPath()) {
        last_error_ = "FFmpeg not found";
        return false;
    }
    
    // Build ffmpeg command for low-latency H.264 encoding
    // -f rawvideo: raw video input
    // -pix_fmt bgr24: BGR pixel format (matches our input)
    // -s: dimensions
    // -i -: input from stdin
    // -c:v libx264: H.264 encoding
    // -preset ultrafast: fastest encoding (lower compression, higher speed)
    // -tune zerolatency: disable encoder buffering and B-frames
    // -b:v/-maxrate/-bufsize: keep quality and bitrate high without a large VBV delay
    // -f h264: H.264 output format
    // -: output to stdout
    std::string cmd = ffmpeg_path_ + 
        " -f rawvideo -pix_fmt bgr24 -s " + 
        std::to_string(width_) + "x" + std::to_string(height_) +
        " -framerate 60 -i - -c:v libx264 -preset ultrafast -tune zerolatency"
        " -pix_fmt yuv420p -profile:v main -level 4.1"
        " -g 30 -keyint_min 30 -sc_threshold 0 -x264-params repeat-headers=1:aud=1"
        " -b:v 25M -maxrate 40M -bufsize 1M -bf 0 -f h264 -";
    
#ifdef _WIN32
    SECURITY_ATTRIBUTES sa_attr;
    sa_attr.nLength = sizeof(SECURITY_ATTRIBUTES);
    sa_attr.bInheritHandle = TRUE;
    sa_attr.lpSecurityDescriptor = nullptr;
    
    HANDLE stdin_read, stdin_write;
    HANDLE stdout_read, stdout_write;
    
    if (!CreatePipe(&stdin_read, &stdin_write, &sa_attr, 0) ||
        !CreatePipe(&stdout_read, &stdout_write, &sa_attr, 0)) {
        last_error_ = "Failed to create pipes";
        return false;
    }
    
    // Ensure write handles are not inherited
    SetHandleInformation(stdin_write, HANDLE_FLAG_INHERIT, 0);
    SetHandleInformation(stdout_read, HANDLE_FLAG_INHERIT, 0);
    
    STARTUPINFOA si;
    PROCESS_INFORMATION pi;
    ZeroMemory(&si, sizeof(si));
    si.cb = sizeof(si);
    si.hStdInput = stdin_read;
    si.hStdOutput = stdout_write;
    si.hStdError = GetStdHandle(STD_ERROR_HANDLE);
    si.dwFlags |= STARTF_USESTDHANDLES;
    
    ZeroMemory(&pi, sizeof(pi));
    
    // Create the command line (mutable for CreateProcess)
    std::vector<char> cmd_line(cmd.begin(), cmd.end());
    cmd_line.push_back('\0');
    
    if (!CreateProcessA(nullptr, cmd_line.data(), nullptr, nullptr, TRUE,
                        CREATE_NO_WINDOW, nullptr, nullptr, &si, &pi)) {
        last_error_ = "Failed to create ffmpeg process";
        CloseHandle(stdin_read);
        CloseHandle(stdin_write);
        CloseHandle(stdout_read);
        CloseHandle(stdout_write);
        return false;
    }
    
    // Close unused ends
    CloseHandle(stdin_read);
    CloseHandle(stdout_write);
    
    ffmpeg_process_ = pi.hProcess;
    stdin_write_ = stdin_write;
    stdout_read_ = stdout_read;
    
    CloseHandle(pi.hThread);
    
#else
    int stdin_pipe[2];
    int stdout_pipe[2];
    
    if (pipe(stdin_pipe) != 0 || pipe(stdout_pipe) != 0) {
        last_error_ = "Failed to create pipes";
        return false;
    }
    
    pid_t pid = fork();
    if (pid == 0) {
        // Child process
        close(stdin_pipe[1]);
        close(stdout_pipe[0]);
        
        dup2(stdin_pipe[0], STDIN_FILENO);
        dup2(stdout_pipe[1], STDOUT_FILENO);
        
        close(stdin_pipe[0]);
        close(stdout_pipe[1]);
        
        execlp(ffmpeg_path_.c_str(), ffmpeg_path_.c_str(),
               "-f", "rawvideo",
               "-pix_fmt", "bgr24",
               "-s", (std::to_string(width_) + "x" + std::to_string(height_)).c_str(),
               "-framerate", "60",
               "-i", "-",
               "-c:v", "libx264",
               "-preset", "ultrafast",
               "-tune", "zerolatency",
               "-pix_fmt", "yuv420p",
               "-profile:v", "main",
               "-level", "4.1",
               "-g", "30",
               "-keyint_min", "30",
               "-sc_threshold", "0",
               "-x264-params", "repeat-headers=1:aud=1",
               "-b:v", "105M",
               "-maxrate", "160M",
               "-bufsize", "1M",
               "-bf", "0",
               "-f", "h264",
               "-",
               nullptr);
        
        _exit(1);
    } else if (pid > 0) {
        // Parent process
        close(stdin_pipe[0]);
        close(stdout_pipe[1]);
        
        ffmpeg_process_ = pid;
        stdin_write_ = stdin_pipe[1];
        stdout_read_ = stdout_pipe[0];
    } else {
        last_error_ = "Failed to fork process";
        close(stdin_pipe[0]);
        close(stdin_pipe[1]);
        close(stdout_pipe[0]);
        close(stdout_pipe[1]);
        return false;
    }
#endif
    
    DriverLog("H264Encoder: FFmpeg process started with command: %s", cmd.c_str());
    return true;
}

void H264Encoder::StopFFmpegProcess() {
#ifdef _WIN32
    if (stdin_write_ && stdin_write_ != INVALID_HANDLE_VALUE) {
        CloseHandle(stdin_write_);
        stdin_write_ = nullptr;
    }
    if (stdout_read_ && stdout_read_ != INVALID_HANDLE_VALUE) {
        CloseHandle(stdout_read_);
        stdout_read_ = nullptr;
    }
    if (ffmpeg_process_ && ffmpeg_process_ != INVALID_HANDLE_VALUE) {
        TerminateProcess(ffmpeg_process_, 0);
        CloseHandle(ffmpeg_process_);
        ffmpeg_process_ = nullptr;
    }
#else
    if (stdin_write_ >= 0) {
        close(stdin_write_);
        stdin_write_ = -1;
    }
    if (stdout_read_ >= 0) {
        close(stdout_read_);
        stdout_read_ = -1;
    }
    if (ffmpeg_process_ >= 0) {
        kill(ffmpeg_process_, SIGTERM);
        waitpid(ffmpeg_process_, nullptr, 0);
        ffmpeg_process_ = -1;
    }
#endif
    
    ffmpeg_ready_.store(false);
}

std::vector<uint8_t> H264Encoder::ReadH264Data() {
    std::vector<uint8_t> data;
    
#ifdef _WIN32
    if (!stdout_read_ || stdout_read_ == INVALID_HANDLE_VALUE) {
        return data;
    }
    
    DWORD bytes_available = 0;
    if (!PeekNamedPipe(stdout_read_, nullptr, 0, nullptr, &bytes_available, nullptr)) {
        return data;
    }
    
    if (bytes_available == 0) {
        return data;
    }
    
    data.resize(bytes_available);
    DWORD bytes_read = 0;
    if (!ReadFile(stdout_read_, data.data(), bytes_available, &bytes_read, nullptr)) {
        data.clear();
        return data;
    }
    
    data.resize(bytes_read);
#else
    if (stdout_read_ < 0) {
        return data;
    }
    
    int bytes_available;
    if (ioctl(stdout_read_, FIONREAD, &bytes_available) != 0 || bytes_available == 0) {
        return data;
    }
    
    data.resize(bytes_available);
    ssize_t bytes_read = read(stdout_read_, data.data(), bytes_available);
    if (bytes_read <= 0) {
        data.clear();
        return data;
    }
    
    data.resize(bytes_read);
#endif
    
    return data;
}

bool H264Encoder::Start(int width, int height) {
    if (running_.load()) {
        Stop();
    }
    
    width_ = width;
    height_ = height;
    
    if (!StartFFmpegProcess()) {
        DriverLog("H264Encoder: Failed to start FFmpeg process: %s", last_error_.c_str());
        return false;
    }
    
    // Give ffmpeg a moment to initialize
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
    
    running_.store(true);
    ffmpeg_ready_.store(true);
    
    output_reader_thread_ = std::thread(&H264Encoder::OutputReaderThread, this);
    encoder_thread_ = std::thread(&H264Encoder::EncoderThread, this);
    
    DriverLog("H264Encoder: Started encoder for %dx%d", width, height);
    return true;
}

void H264Encoder::Stop() {
    if (!running_.exchange(false)) {
        return;
    }
    
    // Notify encoder thread
    queue_cv_.notify_all();
    output_cv_.notify_all();

    // Close the process pipes first so a blocked WriteFile/ReadFile is released.
    StopFFmpegProcess();
    
    // Wait for encoder thread to finish
    if (encoder_thread_.joinable()) {
        encoder_thread_.join();
    }
    if (output_reader_thread_.joinable()) {
        output_reader_thread_.join();
    }
    
    // Clear queue
    {
        std::lock_guard<std::mutex> lock(queue_mutex_);
        while (!frame_queue_.empty()) {
            frame_queue_.pop();
        }
    }
    {
        std::lock_guard<std::mutex> lock(output_mutex_);
        while (!output_queue_.empty()) {
            output_queue_.pop();
        }
    }
    
    DriverLog("H264Encoder: Stopped encoder");
}

void H264Encoder::EncodeFrame(H264FrameData frame, EncodeCallback callback) {
    if (!running_.load() || !ffmpeg_ready_.load()) {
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

void H264Encoder::EncoderThread() {
    DriverLog("H264Encoder: Encoder thread started");
    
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
        
        if (!ffmpeg_ready_.load()) {
            continue;
        }
        
        // Write BGR data to ffmpeg stdin
        const auto& bgr_data = queued_frame.data.bgr_data;
        if (bgr_data.empty()) {
            continue;
        }
        
#ifdef _WIN32
        if (stdin_write_ && stdin_write_ != INVALID_HANDLE_VALUE) {
            DWORD bytes_written = 0;
            WriteFile(stdin_write_, bgr_data.data(), bgr_data.size(), &bytes_written, nullptr);
        }
#else
        if (stdin_write_ >= 0) {
            write(stdin_write_, bgr_data.data(), bgr_data.size());
        }
#endif
        
        // OutputReaderThread drains FFmpeg continuously, so this wait cannot
        // deadlock against a full stdout pipe while the input frame is written.
        std::vector<uint8_t> h264_data;
        {
            std::unique_lock<std::mutex> lock(output_mutex_);
            output_cv_.wait_for(lock, std::chrono::milliseconds(100), [this] {
                return !output_queue_.empty() || !running_.load();
            });
            if (!output_queue_.empty()) {
                h264_data = std::move(output_queue_.front());
                output_queue_.pop();
            }
        }
        
        // Call callback with encoded data
        if (queued_frame.callback && !h264_data.empty()) {
            try {
                queued_frame.callback(h264_data, queued_frame.data.frame_id);
            } catch (const std::exception& e) {
                DriverLog("H264Encoder: Callback exception: %s", e.what());
            } catch (...) {
                DriverLog("H264Encoder: Unknown callback exception");
            }
        }
    }
    
    DriverLog("H264Encoder: Encoder thread ended");
}

void H264Encoder::OutputReaderThread() {
    DriverLog("H264Encoder: FFmpeg output reader thread started");

    while (running_.load()) {
        std::vector<uint8_t> data = ReadH264Data();
        if (data.empty()) {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
            continue;
        }

        {
            std::lock_guard<std::mutex> lock(output_mutex_);
            // Keep memory bounded if the network callback is slower than FFmpeg.
            if (output_queue_.size() >= 32) {
                output_queue_.pop();
            }
            output_queue_.push(std::move(data));
        }
        output_cv_.notify_one();
    }

    DriverLog("H264Encoder: FFmpeg output reader thread ended");
}

} // namespace lightvr
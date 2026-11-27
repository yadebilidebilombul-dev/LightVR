#include "LightVRBridge.h"
#include "LightVRBridgeAPI.h"

#include <chrono>
#include <cmath>
#include <cstring>
#include <iostream>
#include <memory>
#include <sstream>
#include <thread>

#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#define _WINSOCK_DEPRECATED_NO_WARNINGS
#include <winsock2.h>
#pragma comment(lib, "ws2_32.lib")
#else
#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>
#endif

namespace lightvr {

// Static member definitions
std::atomic<uint8_t> LightVRBridge::g_selected_codec_{0};

static void SplitJsonPairs(const std::string &payload, std::vector<std::string> &parts) {
    std::string current;
    for (char ch : payload) {
        if (ch == ',' || ch == '{' || ch == '}' || ch == '[' || ch == ']') {
            if (!current.empty()) {
                parts.push_back(current);
                current.clear();
            }
        } else {
            current += ch;
        }
    }
    if (!current.empty())
        parts.push_back(current);
}

static std::string JsonEscape(const std::string &value) {
    std::string escaped;
    escaped.reserve(value.size());
    for (char ch : value) {
        switch (ch) {
            case '\\': escaped += "\\\\"; break;
            case '"': escaped += "\\\""; break;
            case '\n': escaped += "\\n"; break;
            case '\r': escaped += "\\r"; break;
            case '\t': escaped += "\\t"; break;
            default: escaped += ch; break;
        }
    }
    return escaped;
}

static void NormalizeQuaternion(float *rot) {
    const float x = rot[0];
    const float y = rot[1];
    const float z = rot[2];
    const float w = rot[3];
    const float length = std::sqrt(x * x + y * y + z * z + w * w);
    if (length <= 0.0f) {
        rot[0] = 0.0f;
        rot[1] = 0.0f;
        rot[2] = 0.0f;
        rot[3] = 1.0f;
        return;
    }

    rot[0] = x / length;
    rot[1] = y / length;
    rot[2] = z / length;
    rot[3] = w / length;
}

// Packet framing and binary sender (compatible with the Python backend protocol)
static std::atomic<uint32_t> g_next_frame_id{0};

static void SendDataFragments(SOCKET sock, const std::vector<uint8_t> &data, uint8_t eye_type, uint32_t fid, const std::string &target_ip, uint8_t codec_type = 0) {
    const size_t FRAGMENT_SIZE = 1200; // keep UDP payloads small to avoid IP fragmentation and reassembly overhead (MTU ~1500)
    if (data.empty()) return;

    uint16_t total = static_cast<uint16_t>((data.size() + FRAGMENT_SIZE - 1) / FRAGMENT_SIZE);

    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_port = htons(4047);
    addr.sin_addr.s_addr = inet_addr(target_ip.c_str());

    static int send_log_counter = 0;
    int send_errors = 0;

    for (uint16_t i = 0; i < total; ++i) {
        size_t start = static_cast<size_t>(i) * FRAGMENT_SIZE;
        size_t end = (start + FRAGMENT_SIZE) < data.size() ? (start + FRAGMENT_SIZE) : data.size();
        size_t chunk_len = end - start;

        // Build header: "VRLI" (4), type (1), codec (1), fid (4 BE), eye (1), total (2 BE), idx (2 BE)
        std::vector<uint8_t> header;
        header.reserve(15);
        header.push_back('V'); header.push_back('R'); header.push_back('L'); header.push_back('I');
        header.push_back(1); // image fragment type
        header.push_back(codec_type); // codec type: 0 = JPEG, 1 = H.264

        header.push_back(static_cast<uint8_t>((fid >> 24) & 0xFF));
        header.push_back(static_cast<uint8_t>((fid >> 16) & 0xFF));
        header.push_back(static_cast<uint8_t>((fid >> 8) & 0xFF));
        header.push_back(static_cast<uint8_t>(fid & 0xFF));

        header.push_back(eye_type);

        header.push_back(static_cast<uint8_t>((total >> 8) & 0xFF));
        header.push_back(static_cast<uint8_t>(total & 0xFF));

        header.push_back(static_cast<uint8_t>((i >> 8) & 0xFF));
        header.push_back(static_cast<uint8_t>(i & 0xFF));

        // Concatenate header + chunk into a reusable buffer to avoid repeated allocations
        static std::vector<uint8_t> sendbuf;
        sendbuf.clear();
        sendbuf.reserve(header.size() + chunk_len);
        sendbuf.insert(sendbuf.end(), header.begin(), header.end());
        sendbuf.insert(sendbuf.end(), data.begin() + start, data.begin() + end);

        int sent = sendto(sock, reinterpret_cast<const char*>(sendbuf.data()), static_cast<int>(sendbuf.size()), 0,
               reinterpret_cast<sockaddr*>(&addr), sizeof(addr));

        if (sent < 0) {
            send_errors++;
        }
    }

    // Log send errors occasionally
    if (++send_log_counter % 100 == 0 && send_errors > 0) {
        std::cerr << "LightVRBridge: UDP send errors in last frame: " << send_errors << "/" << total << std::endl;
    }
}

static void SendBinaryFramePacket(SOCKET sock, const std::vector<uint8_t> &stereo, float ls, float rs, int ipd_val, const std::string &target_ip, uint8_t codec_type = 0) {
    if (target_ip.empty()) return;
#ifdef _WIN32
    if (sock == INVALID_SOCKET) {
#else
    if (sock == -1) {
#endif
        static int socket_fail_count = 0;
        if (++socket_fail_count % 50 == 0) {
            std::cerr << "LightVRBridge: Invalid socket " << socket_fail_count << " times" << std::endl;
        }
        return;
    }

    // Build settings packet: "VRLI" + type(2) + ls(float BE) + rs(float BE) + ipd(int32 BE)
    std::vector<uint8_t> settings;
    settings.reserve(4 + 1 + 4 + 4 + 4);
    settings.push_back('V'); settings.push_back('R'); settings.push_back('L'); settings.push_back('I');
    settings.push_back(2); // settings type

    uint32_t ls_bits = 0;
    std::memcpy(&ls_bits, &ls, sizeof(float));
    ls_bits = htonl(ls_bits);
    settings.push_back(static_cast<uint8_t>((ls_bits >> 24) & 0xFF));
    settings.push_back(static_cast<uint8_t>((ls_bits >> 16) & 0xFF));
    settings.push_back(static_cast<uint8_t>((ls_bits >> 8) & 0xFF));
    settings.push_back(static_cast<uint8_t>(ls_bits & 0xFF));

    uint32_t rs_bits = 0;
    std::memcpy(&rs_bits, &rs, sizeof(float));
    rs_bits = htonl(rs_bits);
    settings.push_back(static_cast<uint8_t>((rs_bits >> 24) & 0xFF));
    settings.push_back(static_cast<uint8_t>((rs_bits >> 16) & 0xFF));
    settings.push_back(static_cast<uint8_t>((rs_bits >> 8) & 0xFF));
    settings.push_back(static_cast<uint8_t>(rs_bits & 0xFF));

    uint32_t ipd_be = htonl(static_cast<uint32_t>(ipd_val));
    settings.push_back(static_cast<uint8_t>((ipd_be >> 24) & 0xFF));
    settings.push_back(static_cast<uint8_t>((ipd_be >> 16) & 0xFF));
    settings.push_back(static_cast<uint8_t>((ipd_be >> 8) & 0xFF));
    settings.push_back(static_cast<uint8_t>(ipd_be & 0xFF));

    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_port = htons(4047);
    addr.sin_addr.s_addr = inet_addr(target_ip.c_str());

    int sent = sendto(sock, reinterpret_cast<const char*>(settings.data()), static_cast<int>(settings.size()), 0,
           reinterpret_cast<sockaddr*>(&addr), sizeof(addr));
    
    static int send_log_counter = 0;
    if (sent < 0 && ++send_log_counter % 50 == 0) {
        std::cerr << "LightVRBridge: Failed to send settings packet, counter=" << send_log_counter << std::endl;
    }

    uint32_t fid = g_next_frame_id.fetch_add(1) % 1000000;
    if (!stereo.empty()) {
        static int frame_send_counter = 0;
        if (++frame_send_counter % 100 == 0) {
            std::cerr << "LightVRBridge: Sending frame " << fid << ", size: " << stereo.size() << " bytes, codec: " << (int)codec_type << std::endl;
        }
        SendDataFragments(sock, stereo, 0, fid, target_ip, codec_type); // Eye type 0 for stereo
    }
}

LightVRBridge::LightVRBridge() {
    latest_settings_.ls = 1.0f;
    latest_settings_.rs = 1.0f;
    latest_settings_.ipd = 0;
    latest_frames_.stereo.clear();
    
#ifdef _WIN32
    video_send_socket_ = INVALID_SOCKET;
#else
    video_send_socket_ = -1;
#endif
}

LightVRBridge::~LightVRBridge() {
    Stop();
}

void LightVRBridge::Start() {
    if (running_.load()) return;
    running_.store(true);

    // Initialize video send socket for reuse
    {
        std::lock_guard<std::mutex> lock(video_send_socket_mutex_);
#ifdef _WIN32
        if (video_send_socket_ == INVALID_SOCKET) {
            video_send_socket_ = socket(AF_INET, SOCK_DGRAM, 0);
            if (video_send_socket_ == INVALID_SOCKET) {
                std::cerr << "LightVRBridge: Failed to create video send socket" << std::endl;
            } else {
                std::cerr << "LightVRBridge: Video send socket created successfully" << std::endl;
            }
        }
#else
        if (video_send_socket_ == -1) {
            video_send_socket_ = socket(AF_INET, SOCK_DGRAM, 0);
            if (video_send_socket_ == -1) {
                std::cerr << "LightVRBridge: Failed to create video send socket" << std::endl;
            } else {
                std::cerr << "LightVRBridge: Video send socket created successfully" << std::endl;
            }
        }
#endif
    }

    sensor_thread_ = std::thread(&LightVRBridge::RunUdpSensorListener, this);
    video_thread_ = std::thread(&LightVRBridge::RunUdpVideoListener, this);
}

void LightVRBridge::Stop() {
    is_shutting_down_.store(true);
    running_.store(false);

    // Give threads a moment to notice the shutdown flag
    std::this_thread::sleep_for(std::chrono::milliseconds(50));

    if (sensor_thread_.joinable()) sensor_thread_.join();
    if (video_thread_.joinable()) video_thread_.join();

    // Close video send socket
    {
        std::lock_guard<std::mutex> lock(video_send_socket_mutex_);
#ifdef _WIN32
        if (video_send_socket_ != INVALID_SOCKET) {
            closesocket(video_send_socket_);
            video_send_socket_ = INVALID_SOCKET;
            std::cerr << "LightVRBridge: Video send socket closed" << std::endl;
        }
#else
        if (video_send_socket_ != -1) {
            close(video_send_socket_);
            video_send_socket_ = -1;
            std::cerr << "LightVRBridge: Video send socket closed" << std::endl;
        }
#endif
    }

    is_shutting_down_.store(false);
}

bool LightVRBridge::IsRunning() const {
    return running_.load();
}

Snapshot LightVRBridge::GetSnapshot() const {
    Snapshot snapshot;
    snapshot.ts = std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();

    {
        std::lock_guard<std::mutex> lock(imu_mutex_);
        snapshot.imu = latest_sensor_;
    }

    {
        std::lock_guard<std::mutex> lock(frame_mutex_);
        snapshot.frames = latest_frames_;
        snapshot.settings = latest_settings_;
    }

    {
        std::lock_guard<std::mutex> lock(phone_mutex_);
        snapshot.phone_ip = phone_ip_;
    }

    return snapshot;
}

void LightVRBridge::SetPhoneAddress(const std::string &ip) {
    std::lock_guard<std::mutex> lock(phone_mutex_);
    phone_ip_ = ip;
}

void LightVRBridge::SetStereoFrame(std::vector<uint8_t> stereo) {
    try {
        {
            std::lock_guard<std::mutex> lock(frame_mutex_);
            // Move incoming buffer into latest_frames_ to avoid an extra copy
            latest_frames_.stereo = std::move(stereo);
        } // Мьютекс освобождается здесь

        SendLatestFrameToPhone(); // Теперь вызов безопасен
    } catch (const std::exception& e) {
        std::cerr << "SetStereoFrame exception: " << e.what() << std::endl;
    } catch (...) {
        std::cerr << "SetStereoFrame unknown exception" << std::endl;
    }
}

void LightVRBridge::SetStereoFrameWithCodec(std::vector<uint8_t> stereo, uint8_t codec_type) {
    try {
        {
            std::lock_guard<std::mutex> lock(frame_mutex_);
            // Move incoming buffer into latest_frames_ to avoid an extra copy
            latest_frames_.stereo = std::move(stereo);
        } // Мьютекс освобождается здесь

        // Send with specified codec type
        std::string phone;
        {
            std::lock_guard<std::mutex> lock(phone_mutex_);
            phone = phone_ip_;
        }
        if (!phone.empty()) {
            std::vector<uint8_t> stereo_copy;
            {
                std::lock_guard<std::mutex> lock(frame_mutex_);
                stereo_copy = latest_frames_.stereo;
            }
            if (!stereo_copy.empty()) {
                SendFrameToPhone(stereo_copy, codec_type);
            }
        }
    } catch (const std::exception& e) {
        std::cerr << "SetStereoFrameWithCodec exception: " << e.what() << std::endl;
    } catch (...) {
        std::cerr << "SetStereoFrameWithCodec unknown exception" << std::endl;
    }
}

bool LightVRBridge::SendFrameToPhone(const std::vector<uint8_t> &stereo, uint8_t codec_type) {
    try {
        std::string phone;
        {
            std::lock_guard<std::mutex> lock(phone_mutex_);
            phone = phone_ip_;
        }
        if (phone.empty()) return false;
        if (stereo.empty()) return false;

        FrameSettings settings;
        {
            std::lock_guard<std::mutex> lock(frame_mutex_);
            settings = latest_settings_;
        }

        // Get the reusable socket
        SOCKET sock;
        {
            std::lock_guard<std::mutex> lock(video_send_socket_mutex_);
            sock = video_send_socket_;
        }

        // Use the binary fragmentation protocol for single stereo frame with codec type
        SendBinaryFramePacket(sock, stereo, settings.ls, settings.rs, settings.ipd, phone, codec_type);
        return true;
    } catch (const std::exception& e) {
        std::cerr << "SendFrameToPhone exception: " << e.what() << std::endl;
        return false;
    } catch (...) {
        std::cerr << "SendFrameToPhone unknown exception" << std::endl;
        return false;
    }
}


void LightVRBridge::SendLatestFrameToPhone() {
    try {
        std::string phone;
        {
            std::lock_guard<std::mutex> lock(phone_mutex_);
            phone = phone_ip_;
        }
        if (phone.empty()) {
            return;
        }

        std::vector<uint8_t> stereo;
        {
            std::lock_guard<std::mutex> lock(frame_mutex_);
            stereo = latest_frames_.stereo;
        }

        if (!stereo.empty()) {
            SendFrameToPhone(stereo, LightVRBridge::g_selected_codec_.load());
        }
    } catch (const std::exception& e) {
        std::cerr << "SendLatestFrameToPhone exception: " << e.what() << std::endl;
    } catch (...) {
        std::cerr << "SendLatestFrameToPhone unknown exception" << std::endl;
    }
}

void LightVRBridge::RunUdpSensorListener() {
    SOCKET sock = socket(AF_INET, SOCK_DGRAM, 0);
    if (sock == INVALID_SOCKET) {
        std::cerr << "Failed to create sensor socket" << std::endl;
        return;
    }

    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_port = htons(5055);
    addr.sin_addr.s_addr = INADDR_ANY;

    if (bind(sock, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) != 0) {
        std::cerr << "Failed to bind sensor socket" << std::endl;
#ifdef _WIN32
        closesocket(sock);
#else
        close(sock);
#endif
        return;
    }

    // Set socket to non-blocking mode with timeout
#ifdef _WIN32
    DWORD timeout = 100; // 100ms timeout
    setsockopt(sock, SOL_SOCKET, SO_RCVTIMEO, reinterpret_cast<const char*>(&timeout), sizeof(timeout));
#else
    struct timeval timeout;
    timeout.tv_sec = 0;
    timeout.tv_usec = 100000; // 100ms timeout
    setsockopt(sock, SOL_SOCKET, SO_RCVTIMEO, &timeout, sizeof(timeout));
#endif

    while (running_.load() && !is_shutting_down_.load()) {
        char buffer[4096] = {};
        sockaddr_in from{};
        int from_len = sizeof(from);

        int n = recvfrom(sock, buffer, sizeof(buffer) - 1, 0, reinterpret_cast<sockaddr*>(&from), &from_len);
        if (n <= 0) {
            if (is_shutting_down_.load()) break;
            continue; // Timeout or error, continue loop
        }

        try {
            {
                std::lock_guard<std::mutex> lock(phone_mutex_);
                phone_ip_ = std::string(inet_ntoa(from.sin_addr));
            }
            std::string payload(buffer, n);
            HandleSensors(payload);
        } catch (const std::exception& e) {
            std::cerr << "RunUdpSensorListener exception: " << e.what() << std::endl;
        } catch (...) {
            std::cerr << "RunUdpSensorListener unknown exception" << std::endl;
        }
    }

#ifdef _WIN32
    closesocket(sock);
#else
    close(sock);
#endif
}

void LightVRBridge::RunUdpVideoListener() {
    SOCKET sock = socket(AF_INET, SOCK_DGRAM, 0);
    if (sock == INVALID_SOCKET) {
        std::cerr << "Failed to create video socket" << std::endl;
        return;
    }

    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_port = htons(4047);
    addr.sin_addr.s_addr = INADDR_ANY;

    if (bind(sock, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) != 0) {
        std::cerr << "Failed to bind video socket" << std::endl;
#ifdef _WIN32
        closesocket(sock);
#else
        close(sock);
#endif
        return;
    }

    // Set socket to non-blocking mode with timeout
#ifdef _WIN32
    DWORD timeout = 100; // 100ms timeout
    setsockopt(sock, SOL_SOCKET, SO_RCVTIMEO, reinterpret_cast<const char*>(&timeout), sizeof(timeout));
#else
    struct timeval timeout;
    timeout.tv_sec = 0;
    timeout.tv_usec = 100000; // 100ms timeout
    setsockopt(sock, SOL_SOCKET, SO_RCVTIMEO, &timeout, sizeof(timeout));
#endif

    while (running_.load() && !is_shutting_down_.load()) {
        char buffer[65535] = {};
        sockaddr_in from{};
        int from_len = sizeof(from);

        int n = recvfrom(sock, buffer, sizeof(buffer) - 1, 0, reinterpret_cast<sockaddr*>(&from), &from_len);
        if (n <= 0) {
            if (is_shutting_down_.load()) break;
            continue; // Timeout or error, continue loop
        }

        try {
            {
                std::lock_guard<std::mutex> lock(phone_mutex_);
                phone_ip_ = std::string(inet_ntoa(from.sin_addr));
            }
            std::string payload(buffer, n);
            HandleVideoSettings(payload);
        } catch (const std::exception& e) {
            std::cerr << "RunUdpVideoListener exception: " << e.what() << std::endl;
        } catch (...) {
            std::cerr << "RunUdpVideoListener unknown exception" << std::endl;
        }
    }

#ifdef _WIN32
    closesocket(sock);
#else
    close(sock);
#endif
}

void LightVRBridge::HandleSensors(const std::string &payload) {
    try {
        std::size_t pos = payload.find('{');
        std::string clean = payload.substr(pos, payload.size() - pos);
        if (clean.empty()) return;

        SensorSample sample;
        {
            // IMU and visual pose arrive as separate UDP JSON packets. Preserve
            // the last pose when this packet contains IMU data only.
            std::lock_guard<std::mutex> lock(imu_mutex_);
            sample = latest_sensor_;
        }

        auto parseArray = [&](const std::string &key, float *out, size_t size) {
            std::size_t k = clean.find('"' + key + '"');
            if (k == std::string::npos) return;
            std::size_t a = clean.find('[', k);
            std::size_t b = clean.find(']', a);
            std::string arr = clean.substr(a + 1, b - a - 1);
            std::stringstream ss(arr);
            std::string item;
            size_t i = 0;
            while (std::getline(ss, item, ',') && i < size) {
                if (!item.empty()) out[i++] = std::stof(item);
            }
        };

        parseArray("acc", sample.acc, 3);
        parseArray("gyro", sample.gyro, 3);
        parseArray("mag", sample.mag, 3);
        parseArray("rot", sample.rot, 4);
        parseArray("pose", sample.pose, 3);
        NormalizeQuaternion(sample.rot);

        std::size_t tPos = clean.find("\"t\"");
        if (tPos != std::string::npos) {
            std::size_t colon = clean.find(':', tPos);
            std::size_t end = clean.find(',', colon);
            if (end == std::string::npos) end = clean.find('}', colon);
            std::string val = clean.substr(colon + 1, end - colon - 1);
            sample.t = std::stod(val);
        }

        std::size_t poseTPos = clean.find("\"pose_t\"");
        if (poseTPos != std::string::npos) {
            std::size_t colon = clean.find(':', poseTPos);
            std::size_t end = clean.find(',', colon);
            if (end == std::string::npos) end = clean.find('}', colon);
            sample.pose_t = std::stod(clean.substr(colon + 1, end - colon - 1));
            sample.pose_valid = true;
        }

        std::lock_guard<std::mutex> lock(imu_mutex_);
        latest_sensor_ = sample;
    } catch (...) {
    }
}

void LightVRBridge::HandleVideoSettings(const std::string &payload) {
    try {
        std::size_t pos = payload.find('{');
        std::string clean = payload.substr(pos, payload.size() - pos);
        if (clean.empty()) return;

        StereoFrame frames;
        FrameSettings settings;
        {
            std::lock_guard<std::mutex> lock(frame_mutex_);
            frames = latest_frames_;
            settings = latest_settings_;
        }

        // Handle codec capabilities
        auto parseCodecs = [&](const std::string &key, std::vector<std::string> &out) {
            std::size_t k = clean.find('"' + key + '"');
            if (k == std::string::npos) return;
            std::size_t a = clean.find('[', k);
            std::size_t b = clean.find(']', a);
            std::string arr = clean.substr(a + 1, b - a - 1);
            
            // Parse array of strings
            std::vector<std::string> result;
            std::string current;
            bool in_string = false;
            for (char ch : arr) {
                if (ch == '"') {
                    in_string = !in_string;
                } else if (in_string) {
                    current += ch;
                } else if (ch == ',' && !current.empty()) {
                    result.push_back(current);
                    current.clear();
                }
            }
            if (!current.empty()) {
                result.push_back(current);
            }
            out = result;
        };

        std::vector<std::string> codecs;
        parseCodecs("codecs", codecs);
        
        if (!codecs.empty()) {
            // Codec negotiation: prefer H.264 if available
            bool has_h264 = std::find(codecs.begin(), codecs.end(), "h264") != codecs.end();
            bool has_jpeg = std::find(codecs.begin(), codecs.end(), "jpeg") != codecs.end();
            
            if (has_h264) {
                SetSelectedCodec(1); // H.264
                std::cerr << "LightVRBridge: Selected H.264 codec (client supports: ";
                for (const auto& c : codecs) std::cerr << c << " ";
                std::cerr << ")" << std::endl;
            } else if (has_jpeg) {
                SetSelectedCodec(0); // JPEG
                std::cerr << "LightVRBridge: Selected JPEG codec (client supports: ";
                for (const auto& c : codecs) std::cerr << c << " ";
                std::cerr << ")" << std::endl;
            } else {
                // Default to JPEG if no known codecs
                SetSelectedCodec(0);
                std::cerr << "LightVRBridge: No known codecs, defaulting to JPEG" << std::endl;
            }
        }

        auto parseStrValue = [&](const std::string &key, std::string &out) {
            std::size_t k = clean.find('"' + key + '"');
            if (k == std::string::npos) return;
            std::size_t colon = clean.find(':', k);
            std::size_t end = clean.find(',', colon);
            if (end == std::string::npos) end = clean.find('}', colon);
            std::string val = clean.substr(colon + 1, end - colon - 1);
            if (!val.empty()) {
                out = val;
                if (out.size() >= 2 && out.front() == '"' && out.back() == '"') {
                    out = out.substr(1, out.size() - 2);
                }
            }
        };

        // Note: Frames are now binary data, not base64 strings
        // They are set directly via SetStereoFrame from the driver
        // This parser only handles settings (ls, rs, ipd)

        auto parseFloatValue = [&](const std::string &key, float &out) {
            std::size_t k = clean.find('"' + key + '"');
            if (k == std::string::npos) return;
            std::size_t colon = clean.find(':', k);
            std::size_t end = clean.find(',', colon);
            if (end == std::string::npos) end = clean.find('}', colon);
            std::string val = clean.substr(colon + 1, end - colon - 1);
            if (!val.empty()) out = std::stof(val);
        };

        auto parseIntValue = [&](const std::string &key, int &out) {
            std::size_t k = clean.find('"' + key + '"');
            if (k == std::string::npos) return;
            std::size_t colon = clean.find(':', k);
            std::size_t end = clean.find(',', colon);
            if (end == std::string::npos) end = clean.find('}', colon);
            std::string val = clean.substr(colon + 1, end - colon - 1);
            if (!val.empty()) out = std::stoi(val);
        };

        parseFloatValue("ls", settings.ls);
        parseFloatValue("rs", settings.rs);
        parseIntValue("ipd", settings.ipd);

        {
            std::lock_guard<std::mutex> lock(frame_mutex_);
            latest_frames_ = frames;
            latest_settings_ = settings;
        }

        // Do NOT send here: SetBinaryFrame (called from driver) will trigger sending once the new frame buffer is provided.
        // This avoids duplicate sends (one for previous buffer and one for the newly provided buffer).

    } catch (...) {
    }
}

void LightVRBridge::ProcessClientResponse(const std::string &payload) {
    // Direct processing of frame data from driver (optimized path)
    // This bypasses the TCP server and directly handles the response
    HandleVideoSettings(payload);
}

} // namespace lightvr

// -----------------------------------------------------------------------------
// In-process bridge accessor (internal)
// -----------------------------------------------------------------------------

static std::unique_ptr<lightvr::LightVRBridge> g_bridge_instance;
static std::mutex g_bridge_instance_mutex;

// Expose C API in global namespace so other translation units can call the bridge directly
extern "C" {

void LightVRBridge_StartBridge() {
    std::lock_guard<std::mutex> lock(g_bridge_instance_mutex);
    if (!g_bridge_instance) {
        g_bridge_instance = std::make_unique<lightvr::LightVRBridge>();
        g_bridge_instance->Start();
        std::cerr << "LightVRBridge: Bridge instance created and started" << std::endl;
    } else {
        std::cerr << "LightVRBridge: Bridge instance already exists, skipping creation" << std::endl;
    }
}

void LightVRBridge_StopBridge() {
    std::lock_guard<std::mutex> lock(g_bridge_instance_mutex);
    if (g_bridge_instance) {
        g_bridge_instance->Stop();
        g_bridge_instance.reset();
        std::cerr << "LightVRBridge: Bridge instance stopped and destroyed" << std::endl;
    } else {
        std::cerr << "LightVRBridge: No bridge instance to stop" << std::endl;
    }
}

int LightVRBridge_GetSnapshotJson(char *outBuf, int maxLen) {
    std::lock_guard<std::mutex> lock(g_bridge_instance_mutex);
    if (!g_bridge_instance || !outBuf || maxLen <= 0) return -1;
    lightvr::Snapshot s = g_bridge_instance->GetSnapshot();

    // Optimized JSON with minimal overhead for direct communication
    std::ostringstream oss;
    oss << "{\"ts\":" << s.ts << ",\"imu\":{";
    oss << "\"t\":" << s.imu.t << ",";
    oss << "\"acc\":[" << s.imu.acc[0] << "," << s.imu.acc[1] << "," << s.imu.acc[2] << "],";
    oss << "\"gyro\":[" << s.imu.gyro[0] << "," << s.imu.gyro[1] << "," << s.imu.gyro[2] << "],";
    oss << "\"mag\":[" << s.imu.mag[0] << "," << s.imu.mag[1] << "," << s.imu.mag[2] << "],";
    oss << "\"rot\":[" << s.imu.rot[0] << "," << s.imu.rot[1] << "," << s.imu.rot[2] << "," << s.imu.rot[3] << "],";
    oss << "\"pose\":[" << s.imu.pose[0] << "," << s.imu.pose[1] << "," << s.imu.pose[2] << "],";
    oss << "\"pose_t\":" << s.imu.pose_t << ",\"pose_valid\":" << (s.imu.pose_valid ? "true" : "false");
    oss << "},\"frames\":{\"stereo_size\":" << s.frames.stereo.size() << "},\"settings\":{";
    oss << "\"ls\":" << s.settings.ls << ",\"rs\":" << s.settings.rs << ",\"ipd\":" << s.settings.ipd << "}";
    if (!s.phone_ip.empty()) {
        oss << ",\"phone_ip\":\"" << lightvr::JsonEscape(s.phone_ip) << "\"";
    }
    oss << "}";

    std::string out = oss.str();
    int copyLen = static_cast<int>(((size_t)maxLen - 1) < out.size() ? ((size_t)maxLen - 1) : out.size());
    std::memcpy(outBuf, out.data(), copyLen);
    outBuf[copyLen] = '\0';
    return copyLen;
}

int LightVRBridge_ProcessClientResponse(const char *reqJson) {
    std::lock_guard<std::mutex> lock(g_bridge_instance_mutex);
    if (!g_bridge_instance || !reqJson) return -1;
    try {
        // Direct processing without TCP overhead (optimized path)
        g_bridge_instance->ProcessClientResponse(std::string(reqJson));
    } catch (...) {
        return -1;
    }
    return 0;
}

void LightVRBridge_SetBinaryFrame(const uint8_t* frame_data, size_t frame_size) {
    std::lock_guard<std::mutex> lock(g_bridge_instance_mutex);
    if (!g_bridge_instance) return;
    try {
        if (frame_data && frame_size > 0) {
            std::vector<uint8_t> stereo(frame_data, frame_data + frame_size);
            g_bridge_instance->SetStereoFrame(std::move(stereo));
        }
    } catch (const std::exception& e) {
        // Log error - in production add proper logging
        std::cerr << "SetBinaryFrame exception: " << e.what() << std::endl;
    } catch (...) {
        // Handle unknown errors gracefully
        std::cerr << "SetBinaryFrame unknown exception" << std::endl;
    }
}

void LightVRBridge_SetBinaryFrameWithCodec(const uint8_t* frame_data, size_t frame_size, uint8_t codec_type) {
    std::lock_guard<std::mutex> lock(g_bridge_instance_mutex);
    if (!g_bridge_instance) return;
    try {
        if (frame_data && frame_size > 0) {
            std::vector<uint8_t> stereo(frame_data, frame_data + frame_size);
            g_bridge_instance->SetStereoFrameWithCodec(std::move(stereo), codec_type);
        }
    } catch (const std::exception& e) {
        // Log error - in production add proper logging
        std::cerr << "SetBinaryFrameWithCodec exception: " << e.what() << std::endl;
    } catch (...) {
        // Handle unknown errors gracefully
        std::cerr << "SetBinaryFrameWithCodec unknown exception" << std::endl;
    }
}

void LightVRBridge_SetSelectedCodec(uint8_t codec_type) {
    std::lock_guard<std::mutex> lock(g_bridge_instance_mutex);
    if (!g_bridge_instance) return;
    try {
        g_bridge_instance->SetSelectedCodec(codec_type);
        std::cerr << "LightVRBridge: Selected codec set to " << (int)codec_type << " (0=JPEG, 1=H.264)" << std::endl;
    } catch (const std::exception& e) {
        std::cerr << "SetSelectedCodec exception: " << e.what() << std::endl;
    } catch (...) {
        std::cerr << "SetSelectedCodec unknown exception" << std::endl;
    }
}

static CodecChangeCallbackFunc g_codec_change_callback = nullptr;

void LightVRBridge_SetCodecChangeCallback(CodecChangeCallbackFunc callback) {
    std::lock_guard<std::mutex> lock(g_bridge_instance_mutex);
    g_codec_change_callback = callback;
    if (g_bridge_instance) {
        g_bridge_instance->SetCodecChangeCallback([callback](uint8_t codec_type) {
            if (callback) {
                callback(codec_type);
            }
        });
    }
}

} // extern "C"

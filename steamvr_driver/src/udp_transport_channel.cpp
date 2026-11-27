#include "udp_transport_channel.h"

#include <chrono>
#include <cmath>
#include <cstring>
#include <iostream>
#include <sstream>
#include <thread>

#ifdef _WIN32
#pragma comment(lib, "ws2_32.lib")
#endif

namespace lightvr {

// Static member definitions
std::atomic<uint32_t> UdpTransportChannel::g_next_frame_id_{0};

static void SplitJsonPairs(const std::string& payload, std::vector<std::string>& parts) {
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

static std::string JsonEscape(const std::string& value) {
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

void UdpTransportChannel::NormalizeQuaternion(float* rot) {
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

UdpTransportChannel::UdpTransportChannel() {
    latest_settings_.ls = 1.0f;
    latest_settings_.rs = 1.0f;
    latest_settings_.ipd = 0;

#ifdef _WIN32
    video_send_socket_ = INVALID_SOCKET;
    sensor_socket_ = INVALID_SOCKET;
    video_socket_ = INVALID_SOCKET;
#else
    video_send_socket_ = -1;
    sensor_socket_ = -1;
    video_socket_ = -1;
#endif
}

UdpTransportChannel::~UdpTransportChannel() {
    Disconnect();
}

bool UdpTransportChannel::Connect(const std::string& target) {
    if (running_.load()) return true;

    // Parse target (format: "IP:PORT" or just "IP")
    std::string ip = target;
    int port = 4047; // Default video port

    size_t colon_pos = target.find(':');
    if (colon_pos != std::string::npos) {
        ip = target.substr(0, colon_pos);
        port = std::stoi(target.substr(colon_pos + 1));
    }

    {
        std::lock_guard<std::mutex> lock(phone_mutex_);
        phone_ip_ = ip;
    }

    // Initialize WSA on Windows
#ifdef _WIN32
    WSADATA wsa_data;
    if (WSAStartup(MAKEWORD(2, 2), &wsa_data) != 0) {
        std::cerr << "UdpTransportChannel: WSAStartup failed" << std::endl;
        return false;
    }
#endif

    // Initialize video send socket
    {
        std::lock_guard<std::mutex> lock(video_send_socket_mutex_);
#ifdef _WIN32
        if (video_send_socket_ == INVALID_SOCKET) {
            video_send_socket_ = socket(AF_INET, SOCK_DGRAM, 0);
            if (video_send_socket_ == INVALID_SOCKET) {
                std::cerr << "UdpTransportChannel: Failed to create video send socket" << std::endl;
                return false;
            }
        }
#else
        if (video_send_socket_ == -1) {
            video_send_socket_ = socket(AF_INET, SOCK_DGRAM, 0);
            if (video_send_socket_ == -1) {
                std::cerr << "UdpTransportChannel: Failed to create video send socket" << std::endl;
                return false;
            }
        }
#endif
    }

    running_.store(true);
    sensor_thread_ = std::thread(&UdpTransportChannel::RunSensorListener, this);
    video_thread_ = std::thread(&UdpTransportChannel::RunVideoListener, this);

    std::cerr << "UdpTransportChannel: Connected to " << ip << std::endl;
    return true;
}

void UdpTransportChannel::Disconnect() {
    if (!running_.load()) return;

    is_shutting_down_.store(true);
    running_.store(false);

    // Give threads a moment to notice the shutdown flag
    std::this_thread::sleep_for(std::chrono::milliseconds(50));

    if (sensor_thread_.joinable()) sensor_thread_.join();
    if (video_thread_.joinable()) video_thread_.join();

    // Close sockets
#ifdef _WIN32
    if (sensor_socket_ != INVALID_SOCKET) {
        closesocket(sensor_socket_);
        sensor_socket_ = INVALID_SOCKET;
    }
    if (video_socket_ != INVALID_SOCKET) {
        closesocket(video_socket_);
        video_socket_ = INVALID_SOCKET;
    }
    {
        std::lock_guard<std::mutex> lock(video_send_socket_mutex_);
        if (video_send_socket_ != INVALID_SOCKET) {
            closesocket(video_send_socket_);
            video_send_socket_ = INVALID_SOCKET;
        }
    }
    WSACleanup();
#else
    if (sensor_socket_ != -1) {
        close(sensor_socket_);
        sensor_socket_ = -1;
    }
    if (video_socket_ != -1) {
        close(video_socket_);
        video_socket_ = -1;
    }
    {
        std::lock_guard<std::mutex> lock(video_send_socket_mutex_);
        if (video_send_socket_ != -1) {
            close(video_send_socket_);
            video_send_socket_ = -1;
        }
    }
#endif

    is_shutting_down_.store(false);
    std::cerr << "UdpTransportChannel: Disconnected" << std::endl;
}

bool UdpTransportChannel::IsConnected() const {
    return running_.load();
}

void UdpTransportChannel::SetDataCallback(std::function<void(const std::string&)> callback) {
    data_callback_ = callback;
}

void UdpTransportChannel::SetCodecCallback(std::function<void(uint8_t)> callback) {
    codec_callback_ = callback;
}

bool UdpTransportChannel::SendFrame(const std::vector<uint8_t>& data, uint8_t codec) {
    std::string phone;
    {
        std::lock_guard<std::mutex> lock(phone_mutex_);
        phone = phone_ip_;
    }

    if (phone.empty()) return false;
    if (data.empty()) return false;

    FrameSettings settings;
    {
        std::lock_guard<std::mutex> lock(frame_mutex_);
        settings = latest_settings_;
    }

    // Get the reusable socket
#ifdef _WIN32
    SOCKET sock;
#else
    int sock;
#endif
    {
        std::lock_guard<std::mutex> lock(video_send_socket_mutex_);
        sock = video_send_socket_;
    }

#ifdef _WIN32
    if (sock == INVALID_SOCKET) {
#else
    if (sock == -1) {
#endif
        return false;
    }

    SendBinaryFramePacket(sock, data, settings.ls, settings.rs, settings.ipd, codec);
    return true;
}

bool UdpTransportChannel::SendSettings(const FrameSettings& settings) {
    // Settings are sent along with frames, so this is just a local update
    {
        std::lock_guard<std::mutex> lock(frame_mutex_);
        latest_settings_ = settings;
    }
    return true;
}

void UdpTransportChannel::SendDataFragments(SOCKET sock, const std::vector<uint8_t>& data, uint8_t eye_type, uint32_t fid, uint8_t codec_type) {
    const size_t FRAGMENT_SIZE = 1200; // Keep UDP payloads small to avoid IP fragmentation
    if (data.empty()) return;

    uint16_t total = static_cast<uint16_t>((data.size() + FRAGMENT_SIZE - 1) / FRAGMENT_SIZE);

    std::string phone;
    {
        std::lock_guard<std::mutex> lock(phone_mutex_);
        phone = phone_ip_;
    }

    if (phone.empty()) return;

    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_port = htons(4047);
    addr.sin_addr.s_addr = inet_addr(phone.c_str());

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

        // Concatenate header + chunk into a reusable buffer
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
        std::cerr << "UdpTransportChannel: UDP send errors in last frame: " << send_errors << "/" << total << std::endl;
    }
}

void UdpTransportChannel::SendBinaryFramePacket(SOCKET sock, const std::vector<uint8_t>& stereo, float ls, float rs, int ipd_val, uint8_t codec_type) {
    // Generate frame ID
    uint32_t fid = GetNextFrameId();
    std::string phone;
    {
        std::lock_guard<std::mutex> lock(phone_mutex_);
        phone = phone_ip_;
    }

    if (phone.empty()) return;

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
    addr.sin_addr.s_addr = inet_addr(phone.c_str());

    int sent = sendto(sock, reinterpret_cast<const char*>(settings.data()), static_cast<int>(settings.size()), 0,
           reinterpret_cast<sockaddr*>(&addr), sizeof(addr));

    static int send_log_counter = 0;
    if (sent < 0 && ++send_log_counter % 50 == 0) {
        std::cerr << "UdpTransportChannel: Failed to send settings packet, counter=" << send_log_counter << std::endl;
    }

    if (!stereo.empty()) {
        static int frame_send_counter = 0;
        if (++frame_send_counter % 100 == 0) {
            std::cerr << "UdpTransportChannel: Sending frame " << fid << ", size: " << stereo.size() << " bytes, codec: " << (int)codec_type << std::endl;
        }
        SendDataFragments(sock, stereo, 0, fid, codec_type); // Eye type 0 for stereo
    }
}

void UdpTransportChannel::RunSensorListener() {
    sensor_socket_ = socket(AF_INET, SOCK_DGRAM, 0);
#ifdef _WIN32
    if (sensor_socket_ == INVALID_SOCKET) {
#else
    if (sensor_socket_ == -1) {
#endif
        std::cerr << "UdpTransportChannel: Failed to create sensor socket" << std::endl;
        return;
    }

    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_port = htons(5055);
    addr.sin_addr.s_addr = INADDR_ANY;

    if (bind(sensor_socket_, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) != 0) {
        std::cerr << "UdpTransportChannel: Failed to bind sensor socket" << std::endl;
#ifdef _WIN32
        closesocket(sensor_socket_);
#else
        close(sensor_socket_);
#endif
        return;
    }

    // Set socket to non-blocking mode with timeout
#ifdef _WIN32
    DWORD timeout = 100; // 100ms timeout
    setsockopt(sensor_socket_, SOL_SOCKET, SO_RCVTIMEO, reinterpret_cast<const char*>(&timeout), sizeof(timeout));
#else
    struct timeval timeout;
    timeout.tv_sec = 0;
    timeout.tv_usec = 100000; // 100ms timeout
    setsockopt(sensor_socket_, SOL_SOCKET, SO_RCVTIMEO, &timeout, sizeof(timeout));
#endif

    while (running_.load() && !is_shutting_down_.load()) {
        char buffer[4096] = {};
        sockaddr_in from{};
        int from_len = sizeof(from);

        int n = recvfrom(sensor_socket_, buffer, sizeof(buffer) - 1, 0, reinterpret_cast<sockaddr*>(&from), &from_len);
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
            std::cerr << "UdpTransportChannel::RunSensorListener exception: " << e.what() << std::endl;
        } catch (...) {
            std::cerr << "UdpTransportChannel::RunSensorListener unknown exception" << std::endl;
        }
    }

#ifdef _WIN32
    closesocket(sensor_socket_);
#else
    close(sensor_socket_);
#endif
    sensor_socket_ = INVALID_SOCKET;
}

void UdpTransportChannel::RunVideoListener() {
    video_socket_ = socket(AF_INET, SOCK_DGRAM, 0);
#ifdef _WIN32
    if (video_socket_ == INVALID_SOCKET) {
#else
    if (video_socket_ == -1) {
#endif
        std::cerr << "UdpTransportChannel: Failed to create video socket" << std::endl;
        return;
    }

    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_port = htons(4047);
    addr.sin_addr.s_addr = INADDR_ANY;

    if (bind(video_socket_, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) != 0) {
        std::cerr << "UdpTransportChannel: Failed to bind video socket" << std::endl;
#ifdef _WIN32
        closesocket(video_socket_);
#else
        close(video_socket_);
#endif
        return;
    }

    // Set socket to non-blocking mode with timeout
#ifdef _WIN32
    DWORD timeout = 100; // 100ms timeout
    setsockopt(video_socket_, SOL_SOCKET, SO_RCVTIMEO, reinterpret_cast<const char*>(&timeout), sizeof(timeout));
#else
    struct timeval timeout;
    timeout.tv_sec = 0;
    timeout.tv_usec = 100000; // 100ms timeout
    setsockopt(video_socket_, SOL_SOCKET, SO_RCVTIMEO, &timeout, sizeof(timeout));
#endif

    while (running_.load() && !is_shutting_down_.load()) {
        char buffer[65535] = {};
        sockaddr_in from{};
        int from_len = sizeof(from);

        int n = recvfrom(video_socket_, buffer, sizeof(buffer) - 1, 0, reinterpret_cast<sockaddr*>(&from), &from_len);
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
            std::cerr << "UdpTransportChannel::RunVideoListener exception: " << e.what() << std::endl;
        } catch (...) {
            std::cerr << "UdpTransportChannel::RunVideoListener unknown exception" << std::endl;
        }
    }

#ifdef _WIN32
    closesocket(video_socket_);
#else
    close(video_socket_);
#endif
    video_socket_ = INVALID_SOCKET;
}

void UdpTransportChannel::HandleSensors(const std::string& payload) {
    try {
        std::size_t pos = payload.find('{');
        std::string clean = payload.substr(pos, payload.size() - pos);
        if (clean.empty()) return;

        SensorSample sample;
        {
            std::lock_guard<std::mutex> lock(sensor_mutex_);
            sample = latest_sensor_;
        }

        auto parseArray = [&](const std::string& key, float* out, size_t size) {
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

        {
            std::lock_guard<std::mutex> lock(sensor_mutex_);
            latest_sensor_ = sample;
        }

        // Notify callback if set
        if (data_callback_) {
            data_callback_(clean);
        }
    } catch (...) {
    }
}

void UdpTransportChannel::HandleVideoSettings(const std::string& payload) {
    try {
        std::size_t pos = payload.find('{');
        std::string clean = payload.substr(pos, payload.size() - pos);
        if (clean.empty()) return;

        FrameSettings settings;
        {
            std::lock_guard<std::mutex> lock(frame_mutex_);
            settings = latest_settings_;
        }

        // Handle codec capabilities
        auto parseCodecs = [&](const std::string& key, std::vector<std::string>& out) {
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
            
            uint8_t new_codec = 0; // Default JPEG
            if (has_h264) {
                new_codec = 1; // H.264
                std::cerr << "UdpTransportChannel: Selected H.264 codec (client supports: ";
                for (const auto& c : codecs) std::cerr << c << " ";
                std::cerr << ")" << std::endl;
            } else if (has_jpeg) {
                new_codec = 0; // JPEG
                std::cerr << "UdpTransportChannel: Selected JPEG codec (client supports: ";
                for (const auto& c : codecs) std::cerr << c << " ";
                std::cerr << ")" << std::endl;
            } else {
                // Default to JPEG if no known codecs
                new_codec = 0;
                std::cerr << "UdpTransportChannel: No known codecs, defaulting to JPEG" << std::endl;
            }
            
            selected_codec_.store(new_codec);
            
            // Notify callback if set
            if (codec_callback_) {
                codec_callback_(new_codec);
            }
        }

        auto parseFloatValue = [&](const std::string& key, float& out) {
            std::size_t k = clean.find('"' + key + '"');
            if (k == std::string::npos) return;
            std::size_t colon = clean.find(':', k);
            std::size_t end = clean.find(',', colon);
            if (end == std::string::npos) end = clean.find('}', colon);
            std::string val = clean.substr(colon + 1, end - colon - 1);
            if (!val.empty()) out = std::stof(val);
        };

        auto parseIntValue = [&](const std::string& key, int& out) {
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
            latest_settings_ = settings;
        }

        // Notify callback if set
        if (data_callback_) {
            data_callback_(clean);
        }
    } catch (...) {
    }
}

} // namespace lightvr
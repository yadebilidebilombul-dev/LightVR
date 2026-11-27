#include "usb_transport_channel.h"

#include <chrono>
#include <cstring>
#include <iostream>
#include <sstream>

#ifdef _WIN32
#pragma comment(lib, "ws2_32.lib")
#endif

namespace lightvr {

static const int USB_FRAME_PORT = 4048;   // PC listens, phone connects (frames)
static const int USB_SENSOR_PORT = 4049;  // PC listens, phone connects (sensors)
static const int TCP_BACKLOG = 1;
static const int RECV_TIMEOUT_MS = 10;  // Reduced timeout for faster sensor processing
static const int ACCEPT_TIMEOUT_MS = 100;

std::atomic<uint32_t> UsbTransportChannel::g_next_frame_id_{0};

UsbTransportChannel::UsbTransportChannel() {
    latest_settings_.ls = 1.0f;
    latest_settings_.rs = 1.0f;
    latest_settings_.ipd = 0;
}

UsbTransportChannel::~UsbTransportChannel() {
    Disconnect();
}

// ---------------------------------------------------------------------------
// TCP helpers
// ---------------------------------------------------------------------------

bool UsbTransportChannel::SendTcpMessage(SOCKET sock, const uint8_t* data, size_t len) {
    if (sock == INVALID_SOCKET) return false;
    if (len > 0xFFFFFFFF) return false;

    // 4-byte big-endian length prefix
    uint8_t header[4];
    header[0] = static_cast<uint8_t>((len >> 24) & 0xFF);
    header[1] = static_cast<uint8_t>((len >> 16) & 0xFF);
    header[2] = static_cast<uint8_t>((len >> 8) & 0xFF);
    header[3] = static_cast<uint8_t>(len & 0xFF);

    // Send header
    int sent = send(sock, reinterpret_cast<const char*>(header), 4, 0);
    if (sent != 4) return false;

    // Send payload
    size_t total_sent = 0;
    while (total_sent < len) {
        sent = send(sock, reinterpret_cast<const char*>(data + total_sent),
                    static_cast<int>(len - total_sent), 0);
        if (sent <= 0) return false;
        total_sent += sent;
    }
    return true;
}

bool UsbTransportChannel::RecvTcpMessage(SOCKET sock, std::vector<uint8_t>& out_payload) {
    if (sock == INVALID_SOCKET) return false;

#ifdef _WIN32
    // Set receive timeout to prevent blocking forever
    DWORD timeout = RECV_TIMEOUT_MS;
    setsockopt(sock, SOL_SOCKET, SO_RCVTIMEO, reinterpret_cast<const char*>(&timeout), sizeof(timeout));
#else
    struct timeval tv;
    tv.tv_sec = RECV_TIMEOUT_MS / 1000;
    tv.tv_usec = (RECV_TIMEOUT_MS % 1000) * 1000;
    setsockopt(sock, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
#endif

    // Read 4-byte length header
    uint8_t header[4] = {};
    int total_read = 0;
    while (total_read < 4) {
        int n = recv(sock, reinterpret_cast<char*>(header + total_read), 4 - total_read, 0);
        if (n <= 0) {
#ifdef _WIN32
            if (WSAGetLastError() == WSAETIMEDOUT) {
                // Timeout is not a fatal error for sensor channel
                return false;
            }
#endif
            return false;
        }
        total_read += n;
    }

    uint32_t payload_len = (static_cast<uint32_t>(header[0]) << 24) |
                           (static_cast<uint32_t>(header[1]) << 16) |
                           (static_cast<uint32_t>(header[2]) << 8)  |
                           static_cast<uint32_t>(header[3]);

    if (payload_len == 0 || payload_len > 16 * 1024 * 1024) return false; // max 16MB

    out_payload.resize(payload_len);
    total_read = 0;
    while (static_cast<uint32_t>(total_read) < payload_len) {
        int n = recv(sock, reinterpret_cast<char*>(out_payload.data() + total_read),
                     static_cast<int>(payload_len - total_read), 0);
        if (n <= 0) {
#ifdef _WIN32
            if (WSAGetLastError() == WSAETIMEDOUT) {
                // Timeout during payload read - treat as connection issue
                return false;
            }
#endif
            return false;
        }
        total_read += n;
    }
    return true;
}

// ---------------------------------------------------------------------------
// Connect / Disconnect
// ---------------------------------------------------------------------------

bool UsbTransportChannel::Connect(const std::string& target) {
    if (running_.load()) return true;

#ifdef _WIN32
    WSADATA wsa_data;
    if (WSAStartup(MAKEWORD(2, 2), &wsa_data) != 0) {
        std::cerr << "UsbTransportChannel: WSAStartup failed" << std::endl;
        return false;
    }
#endif

    running_.store(true);
    is_shutting_down_.store(false);

    frame_server_thread_ = std::thread(&UsbTransportChannel::RunFrameServer, this);
    sensor_server_thread_ = std::thread(&UsbTransportChannel::RunSensorServer, this);

    std::cerr << "UsbTransportChannel: Started TCP servers on ports "
              << USB_FRAME_PORT << " (frame) and " << USB_SENSOR_PORT << " (sensor)" << std::endl;
    return true;
}

void UsbTransportChannel::Disconnect() {
    if (!running_.load()) return;

    is_shutting_down_.store(true);
    running_.store(false);

    std::this_thread::sleep_for(std::chrono::milliseconds(50));

    // Close client sockets
    {
        std::lock_guard<std::mutex> lock(frame_client_mutex_);
        if (frame_client_socket_ != INVALID_SOCKET) {
            closesocket(frame_client_socket_);
            frame_client_socket_ = INVALID_SOCKET;
        }
    }
    {
        std::lock_guard<std::mutex> lock(sensor_client_mutex_);
        if (sensor_client_socket_ != INVALID_SOCKET) {
            closesocket(sensor_client_socket_);
            sensor_client_socket_ = INVALID_SOCKET;
        }
    }

    // Close server sockets
    if (frame_server_socket_ != INVALID_SOCKET) {
        closesocket(frame_server_socket_);
        frame_server_socket_ = INVALID_SOCKET;
    }
    if (sensor_server_socket_ != INVALID_SOCKET) {
        closesocket(sensor_server_socket_);
        sensor_server_socket_ = INVALID_SOCKET;
    }

    // Join threads
    if (frame_server_thread_.joinable()) frame_server_thread_.join();
    if (sensor_server_thread_.joinable()) sensor_server_thread_.join();
    if (sensor_reader_thread_.joinable()) sensor_reader_thread_.join();

#ifdef _WIN32
    WSACleanup();
#endif

    is_shutting_down_.store(false);
    std::cerr << "UsbTransportChannel: Disconnected" << std::endl;
}

bool UsbTransportChannel::IsConnected() const {
    if (!running_.load()) return false;
    std::lock_guard<std::mutex> lock(frame_client_mutex_);
    return frame_client_socket_ != INVALID_SOCKET;
}

// ---------------------------------------------------------------------------
// Server threads
// ---------------------------------------------------------------------------

static bool SetSocketNonBlocking(SOCKET sock) {
#ifdef _WIN32
    u_long mode = 1;
    return ioctlsocket(sock, FIONBIO, &mode) == 0;
#else
    int flags = fcntl(sock, F_GETFL, 0);
    return fcntl(sock, F_SETFL, flags | O_NONBLOCK) >= 0;
#endif
}

void UsbTransportChannel::RunFrameServer() {
    frame_server_socket_ = socket(AF_INET, SOCK_STREAM, 0);
    if (frame_server_socket_ == INVALID_SOCKET) {
        std::cerr << "UsbTransportChannel: Failed to create frame server socket" << std::endl;
        return;
    }

    int opt = 1;
    setsockopt(frame_server_socket_, SOL_SOCKET, SO_REUSEADDR,
               reinterpret_cast<const char*>(&opt), sizeof(opt));

    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_port = htons(USB_FRAME_PORT);
    addr.sin_addr.s_addr = INADDR_ANY;

    if (bind(frame_server_socket_, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) != 0) {
        std::cerr << "UsbTransportChannel: Failed to bind frame server on port "
                  << USB_FRAME_PORT << std::endl;
        closesocket(frame_server_socket_);
        frame_server_socket_ = INVALID_SOCKET;
        return;
    }

    if (listen(frame_server_socket_, TCP_BACKLOG) != 0) {
        std::cerr << "UsbTransportChannel: Failed to listen on frame port" << std::endl;
        closesocket(frame_server_socket_);
        frame_server_socket_ = INVALID_SOCKET;
        return;
    }

    SetSocketNonBlocking(frame_server_socket_);

    std::cerr << "UsbTransportChannel: Frame server listening on port "
              << USB_FRAME_PORT << " (waiting for phone connection)" << std::endl;

    while (running_.load() && !is_shutting_down_.load()) {
        sockaddr_in client_addr{};
        socklen_t client_len = sizeof(client_addr);
        SOCKET client = accept(frame_server_socket_,
                               reinterpret_cast<sockaddr*>(&client_addr), &client_len);

        if (client == INVALID_SOCKET) {
            std::this_thread::sleep_for(std::chrono::milliseconds(ACCEPT_TIMEOUT_MS));
            continue;
        }

        // Close previous client if any
        {
            std::lock_guard<std::mutex> lock(frame_client_mutex_);
            if (frame_client_socket_ != INVALID_SOCKET) {
                closesocket(frame_client_socket_);
            }
            frame_client_socket_ = client;
        }

        std::cerr << "UsbTransportChannel: Phone connected on frame channel" << std::endl;
    }
}

void UsbTransportChannel::RunSensorServer() {
    sensor_server_socket_ = socket(AF_INET, SOCK_STREAM, 0);
    if (sensor_server_socket_ == INVALID_SOCKET) {
        std::cerr << "UsbTransportChannel: Failed to create sensor server socket" << std::endl;
        return;
    }

    int opt = 1;
    setsockopt(sensor_server_socket_, SOL_SOCKET, SO_REUSEADDR,
               reinterpret_cast<const char*>(&opt), sizeof(opt));

    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_port = htons(USB_SENSOR_PORT);
    addr.sin_addr.s_addr = INADDR_ANY;

    if (bind(sensor_server_socket_, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) != 0) {
        std::cerr << "UsbTransportChannel: Failed to bind sensor server on port "
                  << USB_SENSOR_PORT << std::endl;
        closesocket(sensor_server_socket_);
        sensor_server_socket_ = INVALID_SOCKET;
        return;
    }

    if (listen(sensor_server_socket_, TCP_BACKLOG) != 0) {
        std::cerr << "UsbTransportChannel: Failed to listen on sensor port" << std::endl;
        closesocket(sensor_server_socket_);
        sensor_server_socket_ = INVALID_SOCKET;
        return;
    }

    SetSocketNonBlocking(sensor_server_socket_);

    std::cerr << "UsbTransportChannel: Sensor server listening on port "
              << USB_SENSOR_PORT << " (waiting for phone connection)" << std::endl;

    while (running_.load() && !is_shutting_down_.load()) {
        sockaddr_in client_addr{};
        socklen_t client_len = sizeof(client_addr);
        SOCKET client = accept(sensor_server_socket_,
                               reinterpret_cast<sockaddr*>(&client_addr), &client_len);

        if (client == INVALID_SOCKET) {
            std::this_thread::sleep_for(std::chrono::milliseconds(ACCEPT_TIMEOUT_MS));
            continue;
        }

        // Close previous client and start reader
        {
            std::lock_guard<std::mutex> lock(sensor_client_mutex_);
            if (sensor_client_socket_ != INVALID_SOCKET) {
                closesocket(sensor_client_socket_);
            }
            sensor_client_socket_ = client;
        }

        std::cerr << "UsbTransportChannel: Phone connected on sensor channel" << std::endl;

        // Start sensor reader if not already running
        if (sensor_reader_thread_.joinable()) {
            sensor_reader_thread_.join();
        }
        sensor_reader_thread_ = std::thread(&UsbTransportChannel::RunSensorReader, this);
    }
}

void UsbTransportChannel::RunSensorReader() {
    int consecutive_errors = 0;
    const int MAX_CONSECUTIVE_ERRORS = 3;  // Reduced for faster error recovery

    while (running_.load() && !is_shutting_down_.load()) {
        SOCKET sock;
        {
            std::lock_guard<std::mutex> lock(sensor_client_mutex_);
            sock = sensor_client_socket_;
        }

        if (sock == INVALID_SOCKET) {
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
            consecutive_errors = 0;
            continue;
        }

        std::vector<uint8_t> payload;
        if (!RecvTcpMessage(sock, payload)) {
            consecutive_errors++;
            
            // Only close connection if we have multiple consecutive errors
            if (consecutive_errors >= MAX_CONSECUTIVE_ERRORS) {
                std::lock_guard<std::mutex> lock(sensor_client_mutex_);
                if (sensor_client_socket_ == sock) {
                    sensor_client_socket_ = INVALID_SOCKET;
                    closesocket(sock);
                    std::cerr << "UsbTransportChannel: Sensor connection lost after " 
                              << consecutive_errors << " errors" << std::endl;
                }
                consecutive_errors = 0;
                break;
            }
            
            // Brief pause before retry on transient errors
            std::this_thread::sleep_for(std::chrono::milliseconds(50));
            continue;
        }

        consecutive_errors = 0; // Reset error counter on successful read

        std::string json(payload.begin(), payload.end());
        HandleSensorPayload(json);
    }
}

// ---------------------------------------------------------------------------
// Payload handlers
// ---------------------------------------------------------------------------

void UsbTransportChannel::HandleSensorPayload(const std::string& json) {
    try {
        std::size_t pos = json.find('{');
        if (pos == std::string::npos) return;
        std::string clean = json.substr(pos);
        if (clean.empty()) return;

        if (data_callback_) {
            data_callback_(clean);
        }
    } catch (...) {
    }
}

void UsbTransportChannel::HandleVideoPayload(const std::string& json) {
    try {
        std::size_t pos = json.find('{');
        if (pos == std::string::npos) return;
        std::string clean = json.substr(pos);
        if (clean.empty()) return;

        // Parse codec capabilities
        auto parseCodecs = [&](const std::string& key, std::vector<std::string>& out) {
            std::size_t k = clean.find('"' + key + '"');
            if (k == std::string::npos) return;
            std::size_t a = clean.find('[', k);
            std::size_t b = clean.find(']', a);
            std::string arr = clean.substr(a + 1, b - a - 1);
            std::vector<std::string> result;
            std::string current;
            bool in_string = false;
            for (char ch : arr) {
                if (ch == '"') in_string = !in_string;
                else if (in_string) current += ch;
                else if (ch == ',' && !current.empty()) { result.push_back(current); current.clear(); }
            }
            if (!current.empty()) result.push_back(current);
            out = result;
        };

        std::vector<std::string> codecs;
        parseCodecs("codecs", codecs);

        if (!codecs.empty()) {
            bool has_h264 = std::find(codecs.begin(), codecs.end(), "h264") != codecs.end();
            uint8_t new_codec = has_h264 ? 1 : 0;
            selected_codec_.store(new_codec);
            if (codec_callback_) codec_callback_(new_codec);
        }

        if (data_callback_) {
            data_callback_(clean);
        }
    } catch (...) {
    }
}

// ---------------------------------------------------------------------------
// SendFrame / SendSettings
// ---------------------------------------------------------------------------

void UsbTransportChannel::BuildSettingsPacket(const FrameSettings& settings, std::vector<uint8_t>& out) {
    // Use UDP-style settings packet: "VRLI" + type(2) + ls(float BE) + rs(float BE) + ipd(int32 BE)
    out.reserve(4 + 1 + 4 + 4 + 4);
    out.push_back('V'); out.push_back('R'); out.push_back('L'); out.push_back('I');
    out.push_back(2); // settings type

    uint32_t ls_bits = 0;
    std::memcpy(&ls_bits, &settings.ls, sizeof(float));
    ls_bits = htonl(ls_bits);
    out.push_back(static_cast<uint8_t>((ls_bits >> 24) & 0xFF));
    out.push_back(static_cast<uint8_t>((ls_bits >> 16) & 0xFF));
    out.push_back(static_cast<uint8_t>((ls_bits >> 8) & 0xFF));
    out.push_back(static_cast<uint8_t>(ls_bits & 0xFF));

    uint32_t rs_bits = 0;
    std::memcpy(&rs_bits, &settings.rs, sizeof(float));
    rs_bits = htonl(rs_bits);
    out.push_back(static_cast<uint8_t>((rs_bits >> 24) & 0xFF));
    out.push_back(static_cast<uint8_t>((rs_bits >> 16) & 0xFF));
    out.push_back(static_cast<uint8_t>((rs_bits >> 8) & 0xFF));
    out.push_back(static_cast<uint8_t>(rs_bits & 0xFF));

    uint32_t ipd_be = htonl(static_cast<uint32_t>(settings.ipd));
    out.push_back(static_cast<uint8_t>((ipd_be >> 24) & 0xFF));
    out.push_back(static_cast<uint8_t>((ipd_be >> 16) & 0xFF));
    out.push_back(static_cast<uint8_t>((ipd_be >> 8) & 0xFF));
    out.push_back(static_cast<uint8_t>(ipd_be & 0xFF));
}

void UsbTransportChannel::BuildFramePacket(const std::vector<uint8_t>& data, uint8_t codec,
                                           uint32_t frame_id, std::vector<uint8_t>& out) {
    // Single fragment for TCP (Android expects one TCP message = one fragment)
    out.reserve(15 + data.size());
    out.push_back('V'); out.push_back('R'); out.push_back('L'); out.push_back('I');
    out.push_back(1); // image fragment type
    out.push_back(codec);

    out.push_back(static_cast<uint8_t>((frame_id >> 24) & 0xFF));
    out.push_back(static_cast<uint8_t>((frame_id >> 16) & 0xFF));
    out.push_back(static_cast<uint8_t>((frame_id >> 8) & 0xFF));
    out.push_back(static_cast<uint8_t>(frame_id & 0xFF));

    out.push_back(0); // eye type: stereo

    out.push_back(0); out.push_back(1); // total = 1 (big-endian uint16)
    out.push_back(0); out.push_back(0); // index = 0 (big-endian uint16)

    out.insert(out.end(), data.begin(), data.end());
}

void UsbTransportChannel::SendDataFragments(SOCKET sock, const std::vector<uint8_t>& data, uint8_t eye_type, uint32_t fid, uint8_t codec_type) {
    if (data.empty()) return;

    uint16_t total = static_cast<uint16_t>((data.size() + FRAGMENT_SIZE - 1) / FRAGMENT_SIZE);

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

        if (!SendTcpMessage(sock, sendbuf.data(), sendbuf.size())) {
            send_errors++;
        }
    }

    // Log send errors occasionally
    if (++send_log_counter % 100 == 0 && send_errors > 0) {
        std::cerr << "UsbTransportChannel: TCP send errors in last frame: " << send_errors << "/" << total << std::endl;
    }
}

uint32_t UsbTransportChannel::NextFrameId() {
    return g_next_frame_id_.fetch_add(1) % 1000000;
}

bool UsbTransportChannel::SendFrame(const std::vector<uint8_t>& data, uint8_t codec) {
    SOCKET sock;
    {
        std::lock_guard<std::mutex> lock(frame_client_mutex_);
        sock = frame_client_socket_;
    }
    if (sock == INVALID_SOCKET) return false;
    if (data.empty()) return false;

    // Send settings packet ONLY when settings have changed (unlike UDP which sends every frame)
    // UDP sends settings as a separate packet before frame fragments
    if (settings_changed_.load()) {
        FrameSettings settings;
        uint32_t settings_version;
        {
            std::lock_guard<std::mutex> lock(settings_mutex_);
            settings = latest_settings_;
            settings_version = current_settings_version_;
        }

        // Double-check version to avoid race condition
        if (settings_version != last_sent_settings_version_.load()) {
            std::vector<uint8_t> settings_pkt;
            BuildSettingsPacket(settings, settings_pkt);
            if (!SendTcpMessage(sock, settings_pkt.data(), settings_pkt.size())) {
                return false;
            }
            last_sent_settings_version_.store(settings_version);
            settings_changed_.store(false);
        }
    }

    // Send frame packet with UDP-style fragmentation (over TCP for reliability)
    uint32_t fid = NextFrameId();
    SendDataFragments(sock, data, 0, fid, codec); // Eye type 0 for stereo
    return true;
}

bool UsbTransportChannel::SendSettings(const FrameSettings& settings) {
    {
        std::lock_guard<std::mutex> lock(settings_mutex_);
        // Check if settings actually changed
        if (settings.ls != latest_settings_.ls ||
            settings.rs != latest_settings_.rs ||
            settings.ipd != latest_settings_.ipd) {
            latest_settings_ = settings;
            current_settings_version_++;
            settings_changed_.store(true);
        }
    }
    return true;
}

void UsbTransportChannel::SetDataCallback(std::function<void(const std::string&)> callback) {
    data_callback_ = callback;
}

void UsbTransportChannel::SetCodecCallback(std::function<void(uint8_t)> callback) {
    codec_callback_ = callback;
}

} // namespace lightvr

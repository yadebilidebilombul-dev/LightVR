#include "transport_manager.h"
#include "udp_transport_channel.h"
#include "usb_transport_channel.h"

#include <iostream>
#include <sstream>
#include <cstring>
#include <cmath>
#include <chrono>

#ifdef _WIN32
#include <winsock2.h>
#include <ws2tcpip.h>
#pragma comment(lib, "ws2_32.lib")
#else
#include <sys/socket.h>
#include <netinet/in.h>
#include <arpa/inet.h>
#include <unistd.h>
#define SOCKET int
#define INVALID_SOCKET (-1)
#define closesocket close
#endif

namespace lightvr {

TransportManager::TransportManager() {
    std::cerr << "TransportManager: Created" << std::endl;
}

TransportManager::~TransportManager() {
    Stop();
    std::cerr << "TransportManager: Destroyed" << std::endl;
}

void TransportManager::SetTransportType(TransportType type) {
    std::lock_guard<std::mutex> lock(channel_mutex_);
    requested_type_ = type;
    if (current_type_ != type) {
        const char* from = (current_type_ == TransportType::UDP) ? "UDP" :
                           (current_type_ == TransportType::USB) ? "USB" : "AUTO";
        const char* to = (type == TransportType::UDP) ? "UDP" :
                         (type == TransportType::USB) ? "USB" : "AUTO";
        std::cerr << "TransportManager: Switching from " << from << " to " << to << std::endl;
        current_type_ = type;
        if (running_.load()) {
            CreateChannel();
        }
    }
}

void TransportManager::SetTargetAddress(const std::string& address) {
    std::lock_guard<std::mutex> lock(channel_mutex_);
    target_address_ = address;
    std::cerr << "TransportManager: Target address set to " << address << std::endl;
}

void TransportManager::SendFrame(const std::vector<uint8_t>& data, uint8_t codec) {
    std::lock_guard<std::mutex> lock(channel_mutex_);
    if (!running_.load()) return;

    // AUTO mode: try USB first (if connected), fallback to UDP
    if (requested_type_ == TransportType::AUTO) {
        if (usb_channel_ && usb_channel_->IsConnected()) {
            usb_channel_->SendFrame(data, codec);
            return;
        }
        if (channel_) {
            channel_->SendFrame(data, codec);
        }
        return;
    }

    // Explicit mode: use single channel
    if (channel_ && running_.load()) {
        channel_->SendFrame(data, codec);
    }
}

void TransportManager::SendSettings(const FrameSettings& settings) {
    std::lock_guard<std::mutex> lock(channel_mutex_);
    if (!running_.load()) return;

    if (requested_type_ == TransportType::AUTO) {
        if (usb_channel_) usb_channel_->SendSettings(settings);
        if (channel_) channel_->SendSettings(settings);
        return;
    }

    if (channel_) {
        channel_->SendSettings(settings);
    }
}

void TransportManager::SetSensorCallback(std::function<void(const SensorSample&)> callback) {
    sensor_callback_ = callback;
}

void TransportManager::SetSettingsCallback(std::function<void(const FrameSettings&)> callback) {
    settings_callback_ = callback;
}

void TransportManager::SetCodecCallback(std::function<void(uint8_t)> callback) {
    codec_callback_ = callback;
}

uint8_t TransportManager::GetSelectedCodec() const {
    std::lock_guard<std::mutex> lock(channel_mutex_);
    // Check USB first in AUTO mode
    if (usb_channel_) {
        auto* usb_ch = dynamic_cast<UsbTransportChannel*>(usb_channel_.get());
        if (usb_ch) return usb_ch->GetSelectedCodec();
    }
    if (channel_) {
        auto* udp_ch = dynamic_cast<UdpTransportChannel*>(channel_.get());
        if (udp_ch) return udp_ch->GetSelectedCodec();
    }
    return 0;
}

const char* TransportManager::GetActiveTransportName() const {
    std::lock_guard<std::mutex> lock(channel_mutex_);
    if (requested_type_ == TransportType::AUTO) {
        if (usb_channel_ && usb_channel_->IsConnected()) return "USB";
        if (channel_) return channel_->GetChannelName();
    }
    if (channel_) return channel_->GetChannelName();
    return "none";
}

// ---------------------------------------------------------------------------
// Start / Stop
// ---------------------------------------------------------------------------

void TransportManager::Start() {
    std::lock_guard<std::mutex> lock(channel_mutex_);
    if (running_.load()) {
        std::cerr << "TransportManager: Already running" << std::endl;
        return;
    }

    if (requested_type_ == TransportType::AUTO) {
        current_type_ = TransportType::UDP;
        std::cerr << "TransportManager: AUTO mode — starting USB server + UDP" << std::endl;

        // Create USB channel (TCP server, listens on 4048/4049)
        usb_channel_ = std::make_unique<UsbTransportChannel>();
        usb_channel_->SetDataCallback([this](const std::string& data) {
            ProcessDataCallback(data);
        });
        {
            auto* usb_ch = dynamic_cast<UsbTransportChannel*>(usb_channel_.get());
            if (usb_ch) {
                usb_ch->SetCodecCallback([this](uint8_t codec) {
                    if (codec_callback_) codec_callback_(codec);
                });
            }
        }
        if (usb_channel_->Connect("")) {
            std::cerr << "TransportManager: USB server started (ports 4048/4049)" << std::endl;
        } else {
            std::cerr << "TransportManager: USB server failed to start" << std::endl;
        }

        // Create UDP channel (fallback)
        channel_ = std::make_unique<UdpTransportChannel>();
        channel_->SetDataCallback([this](const std::string& data) {
            ProcessDataCallback(data);
        });
        auto* udp_ch = dynamic_cast<UdpTransportChannel*>(channel_.get());
        if (udp_ch) {
            udp_ch->SetCodecCallback([this](uint8_t codec) {
                if (codec_callback_) codec_callback_(codec);
            });
        }
        if (!target_address_.empty()) {
            if (channel_->Connect(target_address_)) {
                std::cerr << "TransportManager: UDP channel started (target: " << target_address_ << ")" << std::endl;
            } else {
                std::cerr << "TransportManager: UDP channel failed to start" << std::endl;
            }
        }
    } else {
        current_type_ = requested_type_;
        CreateChannel();

        if (channel_) {
            channel_->SetDataCallback([this](const std::string& data) {
                ProcessDataCallback(data);
            });
            if (!target_address_.empty()) {
                if (channel_->Connect(target_address_)) {
                    running_.store(true);
                    std::cerr << "TransportManager: Started with "
                              << channel_->GetChannelName() << " channel" << std::endl;
                } else {
                    std::cerr << "TransportManager: Failed to connect" << std::endl;
                }
            } else if (current_type_ == TransportType::USB) {
                running_.store(true);
                std::cerr << "TransportManager: Started USB (listening)" << std::endl;
            }
        }
        return; // Non-AUTO modes return early
    }

    running_.store(true);
    std::cerr << "TransportManager: Started successfully" << std::endl;
}

void TransportManager::Stop() {
    {
        std::lock_guard<std::mutex> lock(channel_mutex_);
        if (!running_.load()) return;
        running_.store(false);

        if (usb_channel_) {
            usb_channel_->Disconnect();
            usb_channel_.reset();
        }
        if (channel_) {
            channel_->Disconnect();
            channel_.reset();
        }
        std::cerr << "TransportManager: Stopped" << std::endl;
    }
}

bool TransportManager::IsRunning() const {
    return running_.load();
}

// ---------------------------------------------------------------------------
// Channel creation (single channel mode only)
// ---------------------------------------------------------------------------

void TransportManager::CreateChannel() {
    if (channel_) {
        channel_->Disconnect();
        channel_.reset();
    }

    switch (current_type_) {
        case TransportType::UDP:
            channel_ = std::make_unique<UdpTransportChannel>();
            std::cerr << "TransportManager: Created UDP channel" << std::endl;
            break;
        case TransportType::USB:
            channel_ = std::make_unique<UsbTransportChannel>();
            std::cerr << "TransportManager: Created USB channel" << std::endl;
            break;
        default:
            break;
    }
}

// ---------------------------------------------------------------------------
// Data processing
// ---------------------------------------------------------------------------

void TransportManager::ProcessDataCallback(const std::string& data) {
    try {
        if (data.find("\"acc\"") != std::string::npos ||
            data.find("\"gyro\"") != std::string::npos) {
            SensorSample sample;
            ParseSensorData(data, sample);
            if (sensor_callback_) sensor_callback_(sample);
        } else if (data.find("\"ls\"") != std::string::npos ||
                   data.find("\"rs\"") != std::string::npos) {
            FrameSettings settings;
            ParseSettingsData(data, settings);
            if (settings_callback_) settings_callback_(settings);
        }
    } catch (const std::exception& e) {
        std::cerr << "TransportManager: Error processing data: " << e.what() << std::endl;
    } catch (...) {
    }
}

void TransportManager::ParseSensorData(const std::string& json, SensorSample& sample) {
    auto parseArray = [&](const std::string& key, float* out, size_t size) {
        std::size_t k = json.find('"' + key + '"');
        if (k == std::string::npos) return;
        std::size_t a = json.find('[', k);
        std::size_t b = json.find(']', a);
        std::string arr = json.substr(a + 1, b - a - 1);
        std::stringstream ss(arr);
        std::string item;
        size_t i = 0;
        while (std::getline(ss, item, ',') && i < size) {
            if (!item.empty()) out[i++] = std::stof(item);
        }
    };

    auto parseValue = [&](const std::string& key, double& out) {
        std::size_t k = json.find('"' + key + '"');
        if (k == std::string::npos) return;
        std::size_t colon = json.find(':', k);
        std::size_t end = json.find(',', colon);
        if (end == std::string::npos) end = json.find('}', colon);
        std::string val = json.substr(colon + 1, end - colon - 1);
        if (!val.empty()) out = std::stod(val);
    };

    auto parseBool = [&](const std::string& key, bool& out) {
        std::size_t k = json.find('"' + key + '"');
        if (k == std::string::npos) return;
        std::size_t colon = json.find(':', k);
        std::size_t end = json.find(',', colon);
        if (end == std::string::npos) end = json.find('}', colon);
        std::string val = json.substr(colon + 1, end - colon - 1);
        out = (val == "true" || val == "1");
    };

    parseArray("acc", sample.acc, 3);
    parseArray("gyro", sample.gyro, 3);
    parseArray("mag", sample.mag, 3);
    parseArray("rot", sample.rot, 4);
    parseArray("pose", sample.pose, 3);
    parseValue("t", sample.t);
    parseValue("pose_t", sample.pose_t);
    parseBool("pose_valid", sample.pose_valid);

    const float x = sample.rot[0];
    const float y = sample.rot[1];
    const float z = sample.rot[2];
    const float w = sample.rot[3];
    const float length = std::sqrt(x * x + y * y + z * z + w * w);
    if (length > 0.0f) {
        sample.rot[0] = x / length;
        sample.rot[1] = y / length;
        sample.rot[2] = z / length;
        sample.rot[3] = w / length;
    }
}

void TransportManager::ParseSettingsData(const std::string& json, FrameSettings& settings) {
    auto parseFloatValue = [&](const std::string& key, float& out) {
        std::size_t k = json.find('"' + key + '"');
        if (k == std::string::npos) return;
        std::size_t colon = json.find(':', k);
        std::size_t end = json.find(',', colon);
        if (end == std::string::npos) end = json.find('}', colon);
        std::string val = json.substr(colon + 1, end - colon - 1);
        if (!val.empty()) out = std::stof(val);
    };

    auto parseIntValue = [&](const std::string& key, int& out) {
        std::size_t k = json.find('"' + key + '"');
        if (k == std::string::npos) return;
        std::size_t colon = json.find(':', k);
        std::size_t end = json.find(',', colon);
        if (end == std::string::npos) end = json.find('}', colon);
        std::string val = json.substr(colon + 1, end - colon - 1);
        if (!val.empty()) out = std::stoi(val);
    };

    parseFloatValue("ls", settings.ls);
    parseFloatValue("rs", settings.rs);
    parseIntValue("ipd", settings.ipd);
}

} // namespace lightvr

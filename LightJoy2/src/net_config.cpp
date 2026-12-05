#include "net_config.h"
#include <Preferences.h>
#include <cstring>

namespace {
constexpr char NVS_NAMESPACE[] = "net_cfg";
constexpr char NVS_KEY[]       = "data";
constexpr uint32_t NET_MAGIC   = 0x4E455431; // "NET1"
constexpr char DEFAULT_UDP_IP[] = "192.168.0.18";
} // namespace

NetConfig::NetConfig() {
    setDefaults();
}

void NetConfig::setDefaults() {
    std::memset(&cfg_, 0, sizeof(cfg_));
    cfg_.magic = NET_MAGIC;
    std::strncpy(cfg_.udpIp, DEFAULT_UDP_IP, sizeof(cfg_.udpIp) - 1);
    cfg_.udpPort = lightjoy::DEFAULT_UDP_PORT;
    cfg_.transport = TransportMode::UART;
}

bool NetConfig::loadFromNVS() {
    Preferences prefs;
    if (!prefs.begin(NVS_NAMESPACE, true)) {
        setDefaults();
        return false;
    }

    size_t len = prefs.getBytesLength(NVS_KEY);
    if (len != sizeof(NetConfigData)) {
        prefs.end();
        setDefaults();
        return false;
    }

    NetConfigData loaded{};
    size_t readLen = prefs.getBytes(NVS_KEY, &loaded, sizeof(loaded));
    prefs.end();

    if (readLen != sizeof(NetConfigData) || loaded.magic != NET_MAGIC) {
        setDefaults();
        return false;
    }

    // Ensure null-termination and valid ranges
    loaded.ssid[sizeof(loaded.ssid) - 1] = '\0';
    loaded.password[sizeof(loaded.password) - 1] = '\0';
    loaded.udpIp[sizeof(loaded.udpIp) - 1] = '\0';
    IPAddress parsed;
    if (!parsed.fromString(loaded.udpIp)) {
        std::strncpy(loaded.udpIp, DEFAULT_UDP_IP, sizeof(loaded.udpIp) - 1);
    }
    if (loaded.udpPort == 0) {
        loaded.udpPort = lightjoy::DEFAULT_UDP_PORT;
    }
    if (loaded.transport != TransportMode::UART && loaded.transport != TransportMode::WIFI) {
        loaded.transport = TransportMode::UART;
    }

    cfg_ = loaded;
    return true;
}

bool NetConfig::saveToNVS() {
    Preferences prefs;
    if (!prefs.begin(NVS_NAMESPACE, false)) {
        return false;
    }
    cfg_.magic = NET_MAGIC;
    size_t written = prefs.putBytes(NVS_KEY, &cfg_, sizeof(cfg_));
    prefs.end();
    return written == sizeof(cfg_);
}

void NetConfig::resetNVS() {
    Preferences prefs;
    if (prefs.begin(NVS_NAMESPACE, false)) {
        prefs.clear();
        prefs.end();
    }
    setDefaults();
}

void NetConfig::printConfig() const {
    Serial.println(F("--- Network & Transport Config (NVS) ---"));
    Serial.printf("  Transport : %s\n", (cfg_.transport == TransportMode::WIFI) ? "wifi (UDP)" : "uart");
    Serial.printf("  WiFi SSID : %s\n", (cfg_.ssid[0] != '\0') ? cfg_.ssid : "<not set>");
    Serial.printf("  WiFi Pass : %s\n", (cfg_.password[0] != '\0') ? "<set>" : "<empty>");
    Serial.printf("  UDP Target: %s:%u\n", cfg_.udpIp, cfg_.udpPort);
}

bool NetConfig::setSsid(const char* ssid) {
    if (!ssid) return false;
    std::memset(cfg_.ssid, 0, sizeof(cfg_.ssid));
    std::strncpy(cfg_.ssid, ssid, sizeof(cfg_.ssid) - 1);
    return saveToNVS();
}

bool NetConfig::setPassword(const char* password) {
    std::memset(cfg_.password, 0, sizeof(cfg_.password));
    if (password) {
        std::strncpy(cfg_.password, password, sizeof(cfg_.password) - 1);
    }
    return saveToNVS();
}

bool NetConfig::setUdpIp(const char* ipStr) {
    if (!ipStr) return false;
    IPAddress addr;
    if (!addr.fromString(ipStr)) {
        return false;
    }
    std::memset(cfg_.udpIp, 0, sizeof(cfg_.udpIp));
    std::strncpy(cfg_.udpIp, ipStr, sizeof(cfg_.udpIp) - 1);
    return saveToNVS();
}

bool NetConfig::setUdpPort(uint16_t port) {
    if (port == 0) return false;
    cfg_.udpPort = port;
    return saveToNVS();
}

bool NetConfig::setTransport(TransportMode mode) {
    cfg_.transport = mode;
    return saveToNVS();
}

bool NetConfig::hasSsid() const {
    return cfg_.ssid[0] != '\0';
}

IPAddress NetConfig::targetIp() const {
    IPAddress addr;
    if (!addr.fromString(cfg_.udpIp)) {
        addr.fromString(DEFAULT_UDP_IP);
    }
    return addr;
}

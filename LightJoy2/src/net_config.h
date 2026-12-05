#pragma once

#include <Arduino.h>
#include <IPAddress.h>
#include "udp_packet.h"

enum class TransportMode : uint8_t {
    UART = 0,
    WIFI = 1
};

struct NetConfigData {
    uint32_t magic;
    char ssid[33];
    char password[65];
    char udpIp[16];
    uint16_t udpPort;
    TransportMode transport;
};

class NetConfig {
public:
    NetConfig();

    bool loadFromNVS();
    bool saveToNVS();
    void resetNVS();
    void printConfig() const;

    bool setSsid(const char* ssid);
    bool setPassword(const char* password);
    bool setUdpIp(const char* ipStr);
    bool setUdpPort(uint16_t port);
    bool setTransport(TransportMode mode);

    bool hasSsid() const;
    IPAddress targetIp() const;
    const NetConfigData& data() const { return cfg_; }

private:
    NetConfigData cfg_;
    void setDefaults();
};

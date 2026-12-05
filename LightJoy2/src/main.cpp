#include <Arduino.h>
#include <WiFi.h>
#include <WiFiUdp.h>
#include <esp_timer.h>
#include <vqf.hpp>
#include "imu_driver.h"
#include "calibration.h"
#include "net_config.h"
#include "udp_packet.h"

// ============================================================================
// VQF & Loop Configuration
// ============================================================================
constexpr uint32_t IMU_LOOP_PERIOD_MS = 4;      // 250 Hz IMU polling
constexpr uint32_t MAG_READ_DIVIDER   = 4;      // 250 / 4 = 62.5 Hz Mag polling
constexpr uint32_t OUTPUT_PERIOD_MS   = 10;     // 100 Hz Serial output

constexpr double VQF_GYR_TS = 1.0 / 250.0;
constexpr double VQF_ACC_TS = 1.0 / 250.0;
constexpr double VQF_MAG_TS = 4.0 / 250.0;      // 1.0 / 62.5

constexpr double VQF_TAU_ACC = 3.0;
constexpr double VQF_TAU_MAG = 9.0;

// ============================================================================
// Shared State & Synchronization
// ============================================================================
enum class ImuCommand : uint8_t {
    NONE = 0,
    CAL_GYRO,
    CAL_ACC,
    CAL_MAG
};

enum class OutputMode : uint8_t {
    QUAT_9D = 0,
    QUAT_6D,
    RAW_CAL
};

struct SharedImuState {
    float q6[4] = {1.0f, 0.0f, 0.0f, 0.0f};
    float q9[4] = {1.0f, 0.0f, 0.0f, 0.0f};
    float acc[3] = {0.0f, 0.0f, 0.0f};
    float gyr[3] = {0.0f, 0.0f, 0.0f};
    float mag[3] = {0.0f, 0.0f, 0.0f};
    float dtSec = 0.0f;
    bool restDetected = false;
    bool magDistDetected = false;
    bool busyCalibrating = false;
};

static ImuDriver imu;
static ImuCalibration cal;
static NetConfig netCfg;
static WiFiUDP udp;
static VQF* vqf = nullptr;

static bool wifiStarted = false;
static bool wifiWasConnected = false;
static uint32_t udpSeq = 0;

static portMUX_TYPE stateMux = portMUX_INITIALIZER_UNLOCKED;
static SharedImuState sharedState;

static volatile ImuCommand pendingCmd = ImuCommand::NONE;
static volatile OutputMode outputMode = OutputMode::QUAT_9D;

// ============================================================================
// Core 1: High-Priority IMU Polling & VQF Task
// ============================================================================
static void imuTask(void* pvParameters) {
    (void)pvParameters;

    TickType_t lastWakeTime = xTaskGetTickCount();
    int64_t prevTimeUs = esp_timer_get_time();
    uint32_t cycleCount = 0;

    float rawAcc[3], rawGyr[3], rawMag[3] = {0.0f, 0.0f, 0.0f};
    float calAcc[3], calGyr[3], calMag[3] = {0.0f, 0.0f, 0.0f};
    vqf_real_t vqfGyr[3], vqfAcc[3], vqfMag[3];
    vqf_real_t q6[4], q9[4];

    for (;;) {
        // Handle pending calibration commands exclusively on Core 1 (owns I2C)
        ImuCommand cmd = pendingCmd;
        if (cmd != ImuCommand::NONE) {
            pendingCmd = ImuCommand::NONE;

            portENTER_CRITICAL(&stateMux);
            sharedState.busyCalibrating = true;
            portEXIT_CRITICAL(&stateMux);

            if (cmd == ImuCommand::CAL_GYRO) {
                cal.calibrateGyro(imu);
            } else if (cmd == ImuCommand::CAL_ACC) {
                cal.calibrateAcc6Pos(imu);
            } else if (cmd == ImuCommand::CAL_MAG) {
                cal.calibrateMag(imu);
            }

            vqf->resetState();

            portENTER_CRITICAL(&stateMux);
            sharedState.busyCalibrating = false;
            portEXIT_CRITICAL(&stateMux);

            lastWakeTime = xTaskGetTickCount();
            prevTimeUs = esp_timer_get_time();
            continue;
        }

        vTaskDelayUntil(&lastWakeTime, pdMS_TO_TICKS(IMU_LOOP_PERIOD_MS));

        int64_t nowUs = esp_timer_get_time();
        float dtSec = static_cast<float>(nowUs - prevTimeUs) * 1e-6f;
        prevTimeUs = nowUs;

        if (!imu.readAccelGyro(rawAcc, rawGyr)) {
            continue;
        }

        cal.applyAcc(rawAcc, calAcc);
        cal.applyGyro(rawGyr, calGyr);

        for (int i = 0; i < 3; ++i) {
            vqfGyr[i] = static_cast<vqf_real_t>(calGyr[i]);
            vqfAcc[i] = static_cast<vqf_real_t>(calAcc[i]);
        }

        bool updateMagNow = ((cycleCount % MAG_READ_DIVIDER) == 0);
        cycleCount++;

        if (updateMagNow && imu.readMag(rawMag)) {
            cal.applyMag(rawMag, calMag);
            for (int i = 0; i < 3; ++i) {
                vqfMag[i] = static_cast<vqf_real_t>(calMag[i]);
            }
            vqf->update(vqfGyr, vqfAcc, vqfMag);
        } else {
            vqf->update(vqfGyr, vqfAcc);
        }

        vqf->getQuat6D(q6);
        vqf->getQuat9D(q9);
        bool rest = vqf->getRestDetected();
        bool magDist = vqf->getMagDistDetected();

        portENTER_CRITICAL(&stateMux);
        for (int i = 0; i < 4; ++i) {
            sharedState.q6[i] = static_cast<float>(q6[i]);
            sharedState.q9[i] = static_cast<float>(q9[i]);
        }
        for (int i = 0; i < 3; ++i) {
            sharedState.acc[i] = calAcc[i];
            sharedState.gyr[i] = calGyr[i];
            sharedState.mag[i] = calMag[i];
        }
        sharedState.dtSec = dtSec;
        sharedState.restDetected = rest;
        sharedState.magDistDetected = magDist;
        portEXIT_CRITICAL(&stateMux);
    }
}

// ============================================================================
// Core 0: WiFi Management & Serial CLI Processing
// ============================================================================
static void startWifiIfConfigured() {
    if (!netCfg.hasSsid()) {
        Serial.println(F("[WIFI] SSID is not set. Use: wifi_ssid <ssid>"));
        return;
    }
    WiFi.mode(WIFI_STA);
    WiFi.setAutoReconnect(true);
    WiFi.begin(netCfg.data().ssid, netCfg.data().password);
    wifiStarted = true;
    wifiWasConnected = false;
    Serial.printf("[WIFI] Connecting to '%s'...\n", netCfg.data().ssid);
}

static void stopWifi() {
    if (wifiStarted || WiFi.status() == WL_CONNECTED) {
        WiFi.disconnect(true);
        WiFi.mode(WIFI_OFF);
    }
    wifiStarted = false;
    wifiWasConnected = false;
}

static void updateWifiStatus() {
    if (netCfg.data().transport != TransportMode::WIFI || !wifiStarted) {
        return;
    }
    bool connected = (WiFi.status() == WL_CONNECTED);
    if (connected && !wifiWasConnected) {
        wifiWasConnected = true;
        udp.begin(0);
        Serial.printf("[WIFI] Connected! IP: %s | UDP -> %s:%u\n",
                      WiFi.localIP().toString().c_str(),
                      netCfg.data().udpIp,
                      netCfg.data().udpPort);
    } else if (!connected && wifiWasConnected) {
        wifiWasConnected = false;
        Serial.println(F("[WIFI] Disconnected, reconnecting..."));
    }
}

static void handleSerialCommand(const String& cmd) {
    if (cmd == "cal_gyro") {
        pendingCmd = ImuCommand::CAL_GYRO;
    } else if (cmd == "cal_acc") {
        pendingCmd = ImuCommand::CAL_ACC;
    } else if (cmd == "cal_mag") {
        pendingCmd = ImuCommand::CAL_MAG;
    } else if (cmd == "cal_show") {
        cal.printCalibration();
    } else if (cmd == "cal_reset") {
        cal.resetNVS();
        Serial.println(F("[NVS] Calibration reset to defaults."));
    } else if (cmd == "mode_6") {
        outputMode = OutputMode::QUAT_6D;
        Serial.println(F("[MODE] Switched to 6-DoF quaternion output."));
    } else if (cmd == "mode_9") {
        outputMode = OutputMode::QUAT_9D;
        Serial.println(F("[MODE] Switched to 9-DoF quaternion output."));
    } else if (cmd == "raw") {
        outputMode = (outputMode == OutputMode::RAW_CAL)
            ? OutputMode::QUAT_9D
            : OutputMode::RAW_CAL;
        Serial.printf("[MODE] %s\n",
                      (outputMode == OutputMode::RAW_CAL) ? "RAW/CAL values" : "Quaternion 9-DoF");
    } else if (cmd.startsWith("wifi_ssid ")) {
        String ssid = cmd.substring(10);
        ssid.trim();
        if (ssid.length() == 0 || ssid.length() > 32) {
            Serial.println(F("[NET] Invalid SSID length (1..32)."));
        } else if (netCfg.setSsid(ssid.c_str())) {
            Serial.printf("[NVS] WiFi SSID saved: '%s'\n", netCfg.data().ssid);
        } else {
            Serial.println(F("[NVS] Failed to save WiFi SSID."));
        }
    } else if (cmd == "wifi_pass" || cmd.startsWith("wifi_pass ")) {
        String pass = (cmd.length() > 10) ? cmd.substring(10) : String("");
        if (pass.length() > 64) {
            Serial.println(F("[NET] Password too long (max 64)."));
        } else if (netCfg.setPassword(pass.c_str())) {
            Serial.println(F("[NVS] WiFi password saved."));
        } else {
            Serial.println(F("[NVS] Failed to save WiFi password."));
        }
    } else if (cmd.startsWith("udp_ip ")) {
        String ip = cmd.substring(7);
        ip.trim();
        if (netCfg.setUdpIp(ip.c_str())) {
            Serial.printf("[NVS] UDP target IP saved: %s\n", netCfg.data().udpIp);
        } else {
            Serial.println(F("[NET] Invalid IPv4 address."));
        }
    } else if (cmd.startsWith("udp_port ")) {
        long port = cmd.substring(9).toInt();
        if (port <= 0 || port > 65535) {
            Serial.println(F("[NET] Invalid UDP port (1..65535)."));
        } else if (netCfg.setUdpPort(static_cast<uint16_t>(port))) {
            Serial.printf("[NVS] UDP target port saved: %u\n", netCfg.data().udpPort);
        } else {
            Serial.println(F("[NVS] Failed to save UDP port."));
        }
    } else if (cmd == "transport uart") {
        netCfg.setTransport(TransportMode::UART);
        stopWifi();
        Serial.println(F("[NVS] Transport set to UART."));
    } else if (cmd == "transport wifi") {
        netCfg.setTransport(TransportMode::WIFI);
        Serial.println(F("[NVS] Transport set to WiFi UDP."));
        startWifiIfConfigured();
    } else if (cmd == "wifi_reconnect") {
        if (netCfg.data().transport == TransportMode::WIFI) {
            startWifiIfConfigured();
        } else {
            Serial.println(F("[WIFI] Transport is UART. Run 'transport wifi' first."));
        }
    } else if (cmd == "net_show") {
        netCfg.printConfig();
        Serial.printf("  WiFi State: %s\n",
                      (WiFi.status() == WL_CONNECTED) ? WiFi.localIP().toString().c_str() : "disconnected");
    } else if (cmd == "net_reset") {
        netCfg.resetNVS();
        stopWifi();
        Serial.println(F("[NVS] Network config reset to defaults (UART, 192.168.0.18:392)."));
    } else if (cmd.length() > 0) {
        Serial.printf("[CLI] Unknown command: '%s'\n", cmd.c_str());
        Serial.println(F("Commands: cal_gyro, cal_acc, cal_mag, cal_show, cal_reset, mode_6, mode_9, raw"));
        Serial.println(F("Net CLI : wifi_ssid <ssid>, wifi_pass [pass], udp_ip <ip>, udp_port <port>, transport <uart|wifi>, wifi_reconnect, net_show, net_reset"));
    }
}

static void processSerialCLI() {
    static String lineBuf;
    while (Serial.available()) {
        char c = static_cast<char>(Serial.read());
        if (c == '\n' || c == '\r') {
            lineBuf.trim();
            if (lineBuf.length() > 0) {
                handleSerialCommand(lineBuf);
                lineBuf = "";
            }
        } else if (lineBuf.length() < 128) {
            lineBuf += c;
        }
    }
}

// ============================================================================
// Setup & Loop (Core 0)
// ============================================================================
void setup() {
    Serial.begin(115200);
    delay(1500);

    Serial.println(F("\n=== LightJoy2 9-DoF IMU (LSM6DSV + QMC6309 + VQF) ==="));

    ImuInitStatus status = imu.begin();
    Serial.printf("LSM6DSV (0x%02X) WHO_AM_I = 0x%02X %s\n",
                  LSM6DSV_ADDR, status.lsmWhoAmI, status.lsmOk ? "[OK]" : "[ERROR]");
    Serial.printf("QMC6309 (0x%02X) WHO_AM_I = 0x%02X %s\n",
                  QMC6309_ADDR, status.qmcWhoAmI, status.qmcOk ? "[OK]" : "[ERROR]");

    if (!status.lsmOk || !status.qmcOk) {
        Serial.println(F("FATAL: Sensor initialization failed. Halting."));
        while (true) {
            delay(1000);
        }
    }

    if (cal.loadFromNVS()) {
        Serial.println(F("NVS Calibration (imu_cal): [LOADED]"));
    } else {
        Serial.println(F("NVS Calibration (imu_cal): [WARNING: Not found, using defaults]"));
    }

    if (netCfg.loadFromNVS()) {
        Serial.println(F("NVS Network Config (net_cfg): [LOADED]"));
    } else {
        Serial.println(F("NVS Network Config (net_cfg): [Not found, using defaults]"));
    }
    netCfg.printConfig();

    if (netCfg.data().transport == TransportMode::WIFI) {
        startWifiIfConfigured();
    }

    // Startup stationary gyro bias estimation (1.5s)
    cal.calibrateGyro(imu, 360);

    // Initialize VQF with configured parameters
    VQFParams params;
    params.tauAcc = VQF_TAU_ACC;
    params.tauMag = VQF_TAU_MAG;
    params.restBiasEstEnabled = true;
    params.magDistRejectionEnabled = true;

    vqf = new VQF(params, VQF_GYR_TS, VQF_ACC_TS, VQF_MAG_TS);

    Serial.println(F("Starting IMU FreeRTOS task on Core 1..."));
    xTaskCreatePinnedToCore(
        imuTask,
        "imu_vqf_task",
        8192,
        nullptr,
        5,
        nullptr,
        1
    );
}

void loop() {
    static uint32_t lastPrintMs = 0;

    SharedImuState snap;
    portENTER_CRITICAL(&stateMux);
    snap = sharedState;
    portEXIT_CRITICAL(&stateMux);

    if (snap.busyCalibrating) {
        delay(20);
        return;
    }

    processSerialCLI();
    updateWifiStatus();

    uint32_t nowMs = millis();
    if (nowMs - lastPrintMs >= OUTPUT_PERIOD_MS) {
        lastPrintMs = nowMs;
        OutputMode mode = outputMode;

        if (netCfg.data().transport == TransportMode::WIFI) {
            if (WiFi.status() == WL_CONNECTED) {
                lightjoy::UdpImuPacket pkt{};
                pkt.magic[0] = lightjoy::UDP_MAGIC_0;
                pkt.magic[1] = lightjoy::UDP_MAGIC_1;
                pkt.version = lightjoy::UDP_PROTO_VER;
                pkt.mode = static_cast<uint8_t>(mode);
                pkt.seq = ++udpSeq;
                pkt.timestampMs = nowMs;

                const float* q = (mode == OutputMode::QUAT_6D) ? snap.q6 : snap.q9;
                for (int i = 0; i < 4; ++i) pkt.q[i] = q[i];
                for (int i = 0; i < 3; ++i) {
                    pkt.acc[i] = snap.acc[i];
                    pkt.gyr[i] = snap.gyr[i];
                    pkt.mag[i] = snap.mag[i];
                }
                pkt.flags = (snap.restDetected ? 0x01 : 0x00) |
                            (snap.magDistDetected ? 0x02 : 0x00);

                udp.beginPacket(netCfg.targetIp(), netCfg.data().udpPort);
                udp.write(reinterpret_cast<const uint8_t*>(&pkt), sizeof(pkt));
                udp.endPacket();
            }
        } else {
            if (mode == OutputMode::RAW_CAL) {
                Serial.printf("%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.2f,%.2f,%.2f\n",
                              snap.acc[0], snap.acc[1], snap.acc[2],
                              snap.gyr[0], snap.gyr[1], snap.gyr[2],
                              snap.mag[0], snap.mag[1], snap.mag[2]);
            } else {
                const float* q = (mode == OutputMode::QUAT_6D) ? snap.q6 : snap.q9;
                Serial.printf("Q: %.4f, %.4f, %.4f, %.4f\n", q[0], q[1], q[2], q[3]);
            }
        }
    }

    delay(1);
}

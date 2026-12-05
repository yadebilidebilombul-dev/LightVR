#include <Arduino.h>
#include <Wire.h>
#include <WiFi.h>
#include <WiFiUdp.h>

// ============================================================
// WIFI
// ============================================================

const char* WIFI_SSID   = "YOUR_WIFI_SSID";
const char* WIFI_PASS   = "YOUR_WIFI_PASSWORD";

const char* TARGET_IP   = "192.168.0.100";
const uint16_t TARGET_PORT = 4210;

WiFiUDP udp;


// ============================================================
// PINS
// ============================================================

static constexpr int I2C_SDA_PIN = 47;
static constexpr int I2C_SCL_PIN = 48;

static constexpr int BUTTON_PIN = 9;


// ============================================================
// I2C
// ============================================================

static constexpr uint32_t I2C_FREQ = 400000;


// ============================================================
// LSM6DSV
// ============================================================

static uint8_t lsmAddr = 0;

// Main page registers
static constexpr uint8_t REG_FUNC_CFG_ACCESS = 0x01;
static constexpr uint8_t REG_IF_CFG           = 0x03;

static constexpr uint8_t REG_WHO_AM_I         = 0x0F;
static constexpr uint8_t REG_CTRL1_XL         = 0x10;
static constexpr uint8_t REG_CTRL2_G          = 0x11;
static constexpr uint8_t REG_CTRL3_C          = 0x12;
static constexpr uint8_t REG_CTRL8_XL         = 0x17;
static constexpr uint8_t REG_STATUS_REG       = 0x1E;

static constexpr uint8_t REG_OUTX_L_G         = 0x22;
static constexpr uint8_t REG_OUTX_L_A         = 0x28;

// Sensor Hub register page
static constexpr uint8_t SHUB_SENSOR_HUB_1    = 0x02;

static constexpr uint8_t SHUB_MASTER_CONFIG   = 0x14;

static constexpr uint8_t SHUB_SLV0_ADD        = 0x15;
static constexpr uint8_t SHUB_SLV0_SUBADD     = 0x16;
static constexpr uint8_t SHUB_SLV0_CONFIG     = 0x17;

static constexpr uint8_t SHUB_DATAWRITE_SLV0  = 0x21;
static constexpr uint8_t SHUB_STATUS_MASTER   = 0x22;


// LSM6DSV WHO_AM_I
static constexpr uint8_t LSM6DSV_WHO_AM_I = 0x70;


// ============================================================
// LSM6DSV SETTINGS
// ============================================================

// ODR 120 Hz = binary 0110 in ODR_XL/G bits
// High-performance mode = OP_MODE = 000
//
// CTRL1_XL:
// bit7 = 0
// bits6:4 = 000  (high performance)
// bits3:0 = 0110 (120 Hz)
//
// => 0x06
//
// CTRL2_G:
// bits6:4 = 000  (high performance)
// bits3:0 = 0110 (120 Hz)
//
// => 0x06

static constexpr uint8_t LSM_CTRL1_XL_120HZ = 0x06;
static constexpr uint8_t LSM_CTRL2_G_120HZ  = 0x06;

// CTRL3_C:
// BDU = bit6
// IF_INC = bit2
//
// 0x44
static constexpr uint8_t LSM_CTRL3_BDU_INC = 0x44;


// ============================================================
// SENSOR HUB SETTINGS
// ============================================================
//
// MASTER_CONFIG:
//
// bit7 RST_MASTER_REGS
// bit6 WRITE_ONCE
// bit5 START_CONFIG
// bit4 PASS_THROUGH
// bit3 reserved
// bit2 MASTER_ON
// bit1 AUX_SENS_ON1
// bit0 AUX_SENS_ON0
//
// One external slave:
// WRITE_ONCE = 1
// MASTER_ON  = 1
//
// => 0x44
//

static constexpr uint8_t SH_MASTER_WRITE_ONCE = 0x44;


// SHUB_ODR:
// 000 = 1.875 Hz
// 001 = 15 Hz
// 010 = 30 Hz
// 011 = 60 Hz
// 100 = 120 Hz
// 101 = 240 Hz
// 110 = 480 Hz
//
// 120 Hz => 100 << 5 = 0x80
//
// Number of operations:
// read 6 bytes => 6
// write 1 byte => 1
//

static constexpr uint8_t SHUB_120HZ = 0x80;


// ============================================================
// QMC6309
// ============================================================

static constexpr uint8_t QMC_ADDR_7BIT = 0x3E;

// 7-bit 0x3E:
//
// write = 0x7C
// read  = 0x7D
//
// Sensor Hub SLV0_ADD uses address bits + R/W bit,
// so these are what we put into the register.

static constexpr uint8_t QMC_ADDR_WRITE = (QMC_ADDR_7BIT << 1);
static constexpr uint8_t QMC_ADDR_READ  = (QMC_ADDR_7BIT << 1) | 1;


// QMC registers
static constexpr uint8_t QMC_REG_CHIP_ID = 0x00;

static constexpr uint8_t QMC_REG_X_LSB = 0x01;
static constexpr uint8_t QMC_REG_Y_LSB = 0x03;
static constexpr uint8_t QMC_REG_Z_LSB = 0x05;

static constexpr uint8_t QMC_REG_STATUS = 0x09;

static constexpr uint8_t QMC_REG_CTRL1 = 0x0A;
static constexpr uint8_t QMC_REG_CTRL2 = 0x0B;

static constexpr uint8_t QMC_CHIP_ID = 0x90;


// QMC CTRL1
//
// OSR2 = 8
// OSR1 = 8
// MODE = Continuous
//
// 0110 0011
//    ^^^ ^^ ^^^
//      0x63
//
// QMC datasheet example uses 0x63 for continuous mode.
//
static constexpr uint8_t QMC_CTRL1_CONTINUOUS = 0x63;


// QMC CTRL2
//
// ODR = 200 Hz
// RNG = ±32 Gauss
// SET/RESET = normal
//
// ODR=200Hz => 100 << 4 = 0x40
//
// => 0x40
//
static constexpr uint8_t QMC_CTRL2_200HZ_32G = 0x40;


// ============================================================
// SENSOR HUB
// ============================================================

static bool sensorHubAccess(bool enable)
{
    if (enable)
    {
        return writeReg8(
            REG_FUNC_CFG_ACCESS,
            0x40
        );
    }
    else
    {
        return writeReg8(
            REG_FUNC_CFG_ACCESS,
            0x00
        );
    }
}


// ============================================================
// LOW LEVEL I2C
// ============================================================

bool writeReg8(uint8_t reg, uint8_t value)
{
    Wire.beginTransmission(lsmAddr);
    Wire.write(reg);
    Wire.write(value);

    return Wire.endTransmission() == 0;
}


bool readReg8(uint8_t reg, uint8_t& value)
{
    Wire.beginTransmission(lsmAddr);
    Wire.write(reg);

    if (Wire.endTransmission(false) != 0)
        return false;

    if (Wire.requestFrom(lsmAddr, (uint8_t)1) != 1)
        return false;

    value = Wire.read();

    return true;
}


bool readRegs(uint8_t reg, uint8_t* data, size_t len)
{
    Wire.beginTransmission(lsmAddr);
    Wire.write(reg);

    if (Wire.endTransmission(false) != 0)
        return false;

    size_t received = Wire.requestFrom(
        lsmAddr,
        (uint8_t)len
    );

    if (received != len)
        return false;

    for (size_t i = 0; i < len; ++i)
        data[i] = Wire.read();

    return true;
}


// ============================================================
// FIND LSM6DSV
// ============================================================

bool detectLSM6DSV()
{
    const uint8_t addresses[] = {
        0x6A,
        0x6B
    };

    for (uint8_t addr : addresses)
    {
        lsmAddr = addr;

        uint8_t who = 0;

        if (!readReg8(REG_WHO_AM_I, who))
            continue;

        if (who == LSM6DSV_WHO_AM_I)
        {
            Serial.print("LSM6DSV found at 0x");
            Serial.println(lsmAddr, HEX);

            return true;
        }
    }

    return false;
}


// ============================================================
// SENSOR HUB CONFIGURATION HELPERS
// ============================================================

bool hubWriteRegister(uint8_t reg, uint8_t value)
{
    // Disable master first.
    if (!sensorHubAccess(true))
        return false;

    // Keep MASTER_ON off while reconfiguring.
    if (!writeReg8(SHUB_MASTER_CONFIG, 0x00))
        return false;

    delayMicroseconds(400);

    // Slave 0 write address.
    if (!writeReg8(
            SHUB_SLV0_ADD,
            QMC_ADDR_WRITE))
        return false;

    // Target register.
    if (!writeReg8(
            SHUB_SLV0_SUBADD,
            reg))
        return false;

    // One operation only.
    if (!writeReg8(
            SHUB_SLV0_CONFIG,
            SHUB_120HZ | 0x01))
        return false;

    // Data to QMC.
    if (!writeReg8(
            SHUB_DATAWRITE_SLV0,
            value))
        return false;

    // Enable master + WRITE_ONCE.
    if (!writeReg8(
            SHUB_MASTER_CONFIG,
            SH_MASTER_WRITE_ONCE))
        return false;

    // Wait for sensor hub transaction.
    const uint32_t timeoutMs = 100;

    uint32_t start = millis();

    while ((millis() - start) < timeoutMs)
    {
        uint8_t status = 0;

        if (!readReg8(
                SHUB_STATUS_MASTER,
                status))
        {
            break;
        }

        if (status & 0x01)
        {
            // SENS_HUB_ENDOP
            // reached
            break;
        }

        delay(1);
    }

    // Disable master.
    writeReg8(
        SHUB_MASTER_CONFIG,
        0x00
    );

    delayMicroseconds(400);

    sensorHubAccess(false);

    return true;
}


// ============================================================
// QMC READ ONE REGISTER USING SENSOR HUB
// ============================================================

bool hubReadRegister(
    uint8_t reg,
    uint8_t* out,
    uint8_t len
)
{
    if (len == 0 || len > 18)
        return false;

    if (!sensorHubAccess(true))
        return false;

    // Disable master while changing
    // slave configuration.
    if (!writeReg8(
            SHUB_MASTER_CONFIG,
            0x00))
    {
        sensorHubAccess(false);
        return false;
    }

    delayMicroseconds(400);

    // Read address.
    if (!writeReg8(
            SHUB_SLV0_ADD,
            QMC_ADDR_READ))
    {
        sensorHubAccess(false);
        return false;
    }

    // Starting register.
    if (!writeReg8(
            SHUB_SLV0_SUBADD,
            reg))
    {
        sensorHubAccess(false);
        return false;
    }

    // 120 Hz + number of bytes.
    if (!writeReg8(
            SHUB_SLV0_CONFIG,
            SHUB_120HZ | (len & 0x07)))
    {
        sensorHubAccess(false);
        return false;
    }

    // Enable master.
    if (!writeReg8(
            SHUB_MASTER_CONFIG,
            SH_MASTER_WRITE_ONCE))
    {
        sensorHubAccess(false);
        return false;
    }

    // Wait for transaction.
    const uint32_t timeoutMs = 100;

    uint32_t start = millis();
    bool completed = false;

    while ((millis() - start) < timeoutMs)
    {
        uint8_t status = 0;

        if (!readReg8(
                SHUB_STATUS_MASTER,
                status))
        {
            break;
        }

        if (status & 0x01)
        {
            completed = true;
            break;
        }

        delay(1);
    }

    if (!completed)
    {
        writeReg8(
            SHUB_MASTER_CONFIG,
            0x00
        );

        delayMicroseconds(400);

        sensorHubAccess(false);

        return false;
    }

    // Read Sensor Hub output.
    bool ok = readRegs(
        SHUB_SENSOR_HUB_1,
        out,
        len
    );

    // Disable master.
    writeReg8(
        SHUB_MASTER_CONFIG,
        0x00
    );

    delayMicroseconds(400);

    sensorHubAccess(false);

    return ok;
}


// ============================================================
// CONFIGURE QMC6309
// ============================================================

bool configureQMC6309()
{
    Serial.println("Configuring QMC6309 via LSM6DSV Sensor Hub...");

    // Soft-reset QMC.
    //
    // CTRL2 bit7 = soft reset
    //
    if (!hubWriteRegister(
            QMC_REG_CTRL2,
            0x80))
    {
        Serial.println("QMC soft reset failed");
        return false;
    }

    delay(5);

    // Clear reset bit.
    if (!hubWriteRegister(
            QMC_REG_CTRL2,
            0x00))
    {
        Serial.println("QMC reset clear failed");
        return false;
    }

    delay(5);

    // Continuous mode:
    // OSR1=8
    // OSR2=8
    // continuous
    if (!hubWriteRegister(
            QMC_REG_CTRL1,
            QMC_CTRL1_CONTINUOUS))
    {
        Serial.println("QMC CTRL1 failed");
        return false;
    }

    // 200 Hz, ±32 G.
    if (!hubWriteRegister(
            QMC_REG_CTRL2,
            QMC_CTRL2_200HZ_32G))
    {
        Serial.println("QMC CTRL2 failed");
        return false;
    }

    Serial.println("QMC6309 configured.");

    return true;
}


// ============================================================
// START CONTINUOUS QMC READ THROUGH SENSOR HUB
// ============================================================

bool startQMCContinuousRead()
{
    if (!sensorHubAccess(true))
        return false;

    // Disable master while configuring.
    if (!writeReg8(
            SHUB_MASTER_CONFIG,
            0x00))
    {
        sensorHubAccess(false);
        return false;
    }

    delayMicroseconds(400);

    // Slave 0 read address.
    if (!writeReg8(
            SHUB_SLV0_ADD,
            QMC_ADDR_READ))
    {
        sensorHubAccess(false);
        return false;
    }

    // QMC XYZ starts at 0x01.
    if (!writeReg8(
            SHUB_SLV0_SUBADD,
            QMC_REG_X_LSB))
    {
        sensorHubAccess(false);
        return false;
    }

    // 120 Hz Sensor Hub.
    // Read 6 consecutive registers.
    //
    // 0x80 = 120 Hz
    // 0x06 = six bytes
    //
    if (!writeReg8(
            SHUB_SLV0_CONFIG,
            SHUB_120HZ | 0x06))
    {
        sensorHubAccess(false);
        return false;
    }

    // Start master.
    if (!writeReg8(
            SHUB_MASTER_CONFIG,
            SH_MASTER_WRITE_ONCE))
    {
        sensorHubAccess(false);
        return false;
    }

    // IMPORTANT:
    //
    // Keep sensor hub access disabled while
    // normal LSM6DSV registers are being read.
    //
    sensorHubAccess(false);

    Serial.println("QMC6309 continuous Sensor Hub read started.");

    return true;
}


// ============================================================
// READ CURRENT QMC XYZ
// ============================================================

bool readQMC(
    int16_t& x,
    int16_t& y,
    int16_t& z
)
{
    uint8_t raw[6];

    // Enter sensor hub register page.
    if (!sensorHubAccess(true))
        return false;

    bool ok = readRegs(
        SHUB_SENSOR_HUB_1,
        raw,
        6
    );

    // Return to main page.
    sensorHubAccess(false);

    if (!ok)
        return false;

    x = (int16_t)(
        ((uint16_t)raw[1] << 8) |
        raw[0]
    );

    y = (int16_t)(
        ((uint16_t)raw[3] << 8) |
        raw[2]
    );

    z = (int16_t)(
        ((uint16_t)raw[5] << 8) |
        raw[4]
    );

    return true;
}


// ============================================================
// LSM6DSV INITIALIZATION
// ============================================================

bool configureLSM6DSV()
{
    uint8_t who = 0;

    if (!readReg8(
            REG_WHO_AM_I,
            who))
    {
        return false;
    }

    if (who != LSM6DSV_WHO_AM_I)
    {
        return false;
    }


    // --------------------------------------------------------
    // Software reset
    // --------------------------------------------------------

    if (!writeReg8(
            REG_CTRL3_C,
            0x01))
    {
        return false;
    }

    delay(20);


    // BDU + auto increment.
    if (!writeReg8(
            REG_CTRL3_C,
            LSM_CTRL3_BDU_INC))
    {
        return false;
    }


    // --------------------------------------------------------
    // Accelerometer
    // --------------------------------------------------------
    //
    // 120 Hz
    // ±2g default
    // high performance
    //

    if (!writeReg8(
            REG_CTRL1_XL,
            LSM_CTRL1_XL_120HZ))
    {
        return false;
    }


    // --------------------------------------------------------
    // Gyroscope
    // --------------------------------------------------------
    //
    // 120 Hz
    // ±250 dps default
    // high performance
    //

    if (!writeReg8(
            REG_CTRL2_G,
            LSM_CTRL2_G_120HZ))
    {
        return false;
    }


    // --------------------------------------------------------
    // Enable internal pull-ups for Sensor Hub
    // --------------------------------------------------------
    //
    // IF_CFG bit6 = SHUB_PU_EN
    //
    // This enables the LSM6DSV internal pull-up
    // on the auxiliary Sensor Hub I2C bus.
    //

    uint8_t ifCfg = 0;

    if (!readReg8(
            REG_IF_CFG,
            ifCfg))
    {
        return false;
    }

    ifCfg |= (1 << 6);

    if (!writeReg8(
            REG_IF_CFG,
            ifCfg))
    {
        return false;
    }


    Serial.println("LSM6DSV configured.");

    return true;
}


// ============================================================
// READ LSM ACCEL + GYRO
// ============================================================

bool readIMU(
    int16_t accel[3],
    int16_t gyro[3]
)
{
    uint8_t raw[12];

    // Burst read:
    //
    // gyro XYZ = 0x22..0x27
    // accel XYZ = 0x28..0x2D
    //
    if (!readRegs(
            REG_OUTX_L_G,
            raw,
            12))
    {
        return false;
    }


    gyro[0] = (int16_t)(
        ((uint16_t)raw[1] << 8) |
        raw[0]
    );

    gyro[1] = (int16_t)(
        ((uint16_t)raw[3] << 8) |
        raw[2]
    );

    gyro[2] = (int16_t)(
        ((uint16_t)raw[5] << 8) |
        raw[4]
    );


    accel[0] = (int16_t)(
        ((uint16_t)raw[7] << 8) |
        raw[6]
    );

    accel[1] = (int16_t)(
        ((uint16_t)raw[9] << 8) |
        raw[8]
    );

    accel[2] = (int16_t)(
        ((uint16_t)raw[11] << 8) |
        raw[10]
    );


    return true;
}


// ============================================================
// BUTTON DEBOUNCE
// ============================================================

static bool buttonRaw = false;
static bool buttonStable = false;

static uint32_t buttonLastChangeMs = 0;

static constexpr uint32_t BUTTON_DEBOUNCE_MS = 25;


void updateButton()
{
    // INPUT_PULLUP:
    //
    // released = HIGH
    // pressed  = LOW
    //

    bool current = (digitalRead(BUTTON_PIN) == LOW);

    if (current != buttonRaw)
    {
        buttonRaw = current;

        buttonLastChangeMs = millis();
    }


    if ((millis() - buttonLastChangeMs) >=
        BUTTON_DEBOUNCE_MS)
    {
        buttonStable = buttonRaw;
    }
}


// ============================================================
// DATA STRUCTURE
// ============================================================

struct SensorData
{
    int16_t ax;
    int16_t ay;
    int16_t az;

    int16_t gx;
    int16_t gy;
    int16_t gz;

    int16_t mx;
    int16_t my;
    int16_t mz;

    bool button;
};


SensorData sensorData;


// ============================================================
// UDP JSON
// ============================================================

uint32_t sequenceNumber = 0;


void sendUDP()
{
    char packet[512];

    uint32_t timestampUs = micros();


    // --------------------------------------------------------
    // Conversion:
    //
    // LSM6DSV:
    //
    // accel ±2g:
    // 0.061 mg/LSB
    //
    // gyro ±250 dps:
    // 8.75 mdps/LSB
    //
    // QMC6309 ±32G:
    // 1000 LSB/G
    // = 0.1 mG / LSB
    // = 0.01 uT / LSB
    // --------------------------------------------------------

    float ax_g = sensorData.ax * 0.000061f;
    float ay_g = sensorData.ay * 0.000061f;
    float az_g = sensorData.az * 0.000061f;

    float gx_dps = sensorData.gx * 0.00875f;
    float gy_dps = sensorData.gy * 0.00875f;
    float gz_dps = sensorData.gz * 0.00875f;

    float mx_uT = sensorData.mx * 0.01f;
    float my_uT = sensorData.my * 0.01f;
    float mz_uT = sensorData.mz * 0.01f;


    int len = snprintf(
        packet,
        sizeof(packet),

        "{"
        "\"seq\":%lu,"
        "\"t_us\":%lu,"

        "\"accel\":{"
        "\"x\":%.6f,"
        "\"y\":%.6f,"
        "\"z\":%.6f"
        "},"

        "\"gyro\":{"
        "\"x\":%.5f,"
        "\"y\":%.5f,"
        "\"z\":%.5f"
        "},"

        "\"mag\":{"
        "\"x\":%.3f,"
        "\"y\":%.3f,"
        "\"z\":%.3f"
        "},"

        "\"accel_raw\":{"
        "\"x\":%d,"
        "\"y\":%d,"
        "\"z\":%d"
        "},"

        "\"gyro_raw\":{"
        "\"x\":%d,"
        "\"y\":%d,"
        "\"z\":%d"
        "},"

        "\"mag_raw\":{"
        "\"x\":%d,"
        "\"y\":%d,"
        "\"z\":%d"
        "},"

        "\"button\":%s"
        "}",

        (unsigned long)sequenceNumber,
        (unsigned long)timestampUs,

        ax_g,
        ay_g,
        az_g,

        gx_dps,
        gy_dps,
        gz_dps,

        mx_uT,
        my_uT,
        mz_uT,

        sensorData.ax,
        sensorData.ay,
        sensorData.az,

        sensorData.gx,
        sensorData.gy,
        sensorData.gz,

        sensorData.mx,
        sensorData.my,
        sensorData.mz,

        sensorData.button ? "true" : "false"
    );


    if (len <= 0 || len >= (int)sizeof(packet))
        return;


    udp.beginPacket(
        TARGET_IP,
        TARGET_PORT
    );

    udp.write(
        (const uint8_t*)packet,
        len
    );

    udp.endPacket();


    sequenceNumber++;
}


// ============================================================
// WIFI
// ============================================================

void connectWiFi()
{
    WiFi.mode(WIFI_STA);

    WiFi.setSleep(false);

    WiFi.begin(
        WIFI_SSID,
        WIFI_PASS
    );

    Serial.print("Connecting WiFi");

    uint32_t start = millis();

    while (
        WiFi.status() != WL_CONNECTED &&
        (millis() - start) < 20000
    )
    {
        delay(250);
        Serial.print(".");
    }

    Serial.println();


    if (WiFi.status() == WL_CONNECTED)
    {
        Serial.println("WiFi connected.");

        Serial.print("ESP32 IP: ");
        Serial.println(WiFi.localIP());

        Serial.print("Target: ");
        Serial.print(TARGET_IP);
        Serial.print(":");
        Serial.println(TARGET_PORT);
    }
    else
    {
        Serial.println("WiFi connection failed.");
    }
}


// ============================================================
// SETUP
// ============================================================

void setup()
{
    Serial.begin(115200);
    delay(1000);

    Serial.println();
    Serial.println("==============================");
    Serial.println("ESP32-S3 LSM6DSV + QMC6309");
    Serial.println("==============================");


    // --------------------------------------------------------
    // Button
    // --------------------------------------------------------

    pinMode(
        BUTTON_PIN,
        INPUT_PULLUP
    );

    buttonRaw = (
        digitalRead(BUTTON_PIN) == LOW
    );

    buttonStable = buttonRaw;

    buttonLastChangeMs = millis();


    // --------------------------------------------------------
    // I2C
    // --------------------------------------------------------

    Wire.begin(
        I2C_SDA_PIN,
        I2C_SCL_PIN,
        I2C_FREQ
    );

    delay(50);

    Serial.println("I2C initialized.");


    // --------------------------------------------------------
    // LSM6DSV
    // --------------------------------------------------------

    if (!detectLSM6DSV())
    {
        Serial.println(
            "ERROR: LSM6DSV not found!"
        );

        while (true)
        {
            delay(1000);
        }
    }


    if (!configureLSM6DSV())
    {
        Serial.println(
            "ERROR: LSM6DSV configuration failed!"
        );

        while (true)
        {
            delay(1000);
        }
    }


    // --------------------------------------------------------
    // QMC6309
    // --------------------------------------------------------

    if (!configureQMC6309())
    {
        Serial.println(
            "WARNING: QMC6309 configuration failed."
        );

        Serial.println(
            "Check Sensor Hub wiring."
        );
    }


    // --------------------------------------------------------
    // Start continuous QMC Sensor Hub read
    // --------------------------------------------------------

    if (!startQMCContinuousRead())
    {
        Serial.println(
            "ERROR: Sensor Hub start failed!"
        );
    }


    // --------------------------------------------------------
    // WiFi
    // --------------------------------------------------------

    connectWiFi();

    udp.begin(
        4211
    );


    Serial.println();
    Serial.println("System ready.");
    Serial.println();
}


// ============================================================
// LOOP
// ============================================================

void loop()
{
    // --------------------------------------------------------
    // Button
    // --------------------------------------------------------

    updateButton();


    // --------------------------------------------------------
    // Read IMU
    // --------------------------------------------------------

    int16_t accel[3];
    int16_t gyro[3];

    if (!readIMU(
            accel,
            gyro))
    {
        return;
    }


    sensorData.ax = accel[0];
    sensorData.ay = accel[1];
    sensorData.az = accel[2];

    sensorData.gx = gyro[0];
    sensorData.gy = gyro[1];
    sensorData.gz = gyro[2];


    // --------------------------------------------------------
    // Read Sensor Hub QMC
    // --------------------------------------------------------

    int16_t mx;
    int16_t my;
    int16_t mz;

    if (readQMC(
            mx,
            my,
            mz))
    {
        sensorData.mx = mx;
        sensorData.my = my;
        sensorData.mz = mz;
    }


    // --------------------------------------------------------
    // Button state
    // --------------------------------------------------------

    sensorData.button =
        buttonStable;


    // --------------------------------------------------------
    // UDP
    // --------------------------------------------------------

    if (WiFi.status() == WL_CONNECTED)
    {
        sendUDP();
    }


    // --------------------------------------------------------
    // 120 Hz
    // --------------------------------------------------------
    //
    // 1 / 120 Hz = 8.333 ms
    //
    delayMicroseconds(300);
}
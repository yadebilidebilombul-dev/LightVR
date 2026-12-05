#pragma once

#include <Arduino.h>
#include <Wire.h>

// ============================================================================
// Hardware & I2C Configuration
// ============================================================================
constexpr uint8_t IMU_I2C_SDA = 47;
constexpr uint8_t IMU_I2C_SCL = 48;
constexpr uint32_t IMU_I2C_INIT_HZ = 100000;
constexpr uint32_t IMU_I2C_FAST_HZ = 400000;

constexpr uint8_t LSM6DSV_ADDR = 0x6A;  // SDO -> GND
constexpr uint8_t QMC6309_ADDR = 0x7C;

constexpr uint8_t LSM6DSV_WHO_AM_I_VAL = 0x70;
constexpr uint8_t QMC6309_WHO_AM_I_VAL = 0x90;

// ============================================================================
// Sampling & Physical Constants
// ============================================================================
constexpr float GRAVITY_MS2 = 9.80665f;
constexpr float DEG_TO_RAD_F = 0.01745329251994329577f;

// LSM6DSV: Gyro ±2000 dps (70 mdps/LSB), Accel ±16g (0.488 mg/LSB)
constexpr float LSM6DSV_GYRO_SENS_RAD_S = 0.070f * DEG_TO_RAD_F;
constexpr float LSM6DSV_ACC_SENS_MS2    = 0.000488f * GRAVITY_MS2;

// QMC6309: ±8G (4000 LSB/G -> 1 G = 100 µT -> 0.025 µT/LSB)
constexpr float QMC6309_MAG_SENS_UT     = 0.025f;

// ============================================================================
// Axis Alignment (Right-Handed Coordinate System)
// ============================================================================
// Edit these tables to match QMC6309 orientation relative to LSM6DSV on your PCB.
// Each entry in MAG_AXIS_MAP selects which raw QMC6309 axis (0=X, 1=Y, 2=Z)
// maps to IMU X, Y, Z. MAG_AXIS_SIGN applies +1 or -1 after permutation.
//
// Example:
//   IMU_X = MAG_AXIS_SIGN[0] * raw_mag[MAG_AXIS_MAP[0]]
//   IMU_Y = MAG_AXIS_SIGN[1] * raw_mag[MAG_AXIS_MAP[1]]
//   IMU_Z = MAG_AXIS_SIGN[2] * raw_mag[MAG_AXIS_MAP[2]]
constexpr uint8_t MAG_AXIS_MAP[3]  = { 0,  1,  2};
constexpr int8_t  MAG_AXIS_SIGN[3] = { 1,  1,  1};

// Optional LSM6DSV axis remapping (default: identity right-handed)
constexpr uint8_t IMU_AXIS_MAP[3]  = { 0,  1,  2};
constexpr int8_t  IMU_AXIS_SIGN[3] = { 1,  1,  1};

struct ImuInitStatus {
    bool lsmOk = false;
    bool qmcOk = false;
    uint8_t lsmWhoAmI = 0xFF;
    uint8_t qmcWhoAmI = 0xFF;
};

class ImuDriver {
public:
    /**
     * @brief Initialize I2C bus, LSM6DSV (with Sensor Hub Pass-Through), and QMC6309.
     * Switches I2C to 400 kHz after initialization.
     */
    ImuInitStatus begin();

    /**
     * @brief Burst-read 12 bytes (6 gyro + 6 accel) from LSM6DSV.
     * Outputs are aligned to the common right-handed frame in rad/s and m/s^2.
     */
    bool readAccelGyro(float accMs2[3], float gyrRadS[3]);

    /**
     * @brief Read 6 bytes from QMC6309.
     * Outputs are aligned to the common right-handed frame in uT.
     */
    bool readMag(float magUt[3]);

private:
    bool writeReg(uint8_t addr, uint8_t reg, uint8_t val);
    uint8_t readReg(uint8_t addr, uint8_t reg);
    bool readBytes(uint8_t addr, uint8_t startReg, uint8_t* buf, size_t len);
    bool enablePassThrough();
    bool initLSM6DSV();
    bool initQMC6309();
};

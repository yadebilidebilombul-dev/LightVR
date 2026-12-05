#pragma once

#include <Arduino.h>
#include "imu_driver.h"

struct ImuCalibrationData {
    uint32_t magic;
    float gyroBias[3];       // rad/s
    float accOffset[3];      // m/s^2
    float accScale[3];       // dimensionless
    float magHardIron[3];    // b (uT)
    float magSoftIron[3][3]; // A (dimensionless, preserves uT scale)
};

class ImuCalibration {
public:
    ImuCalibration();

    /**
     * @brief Load calibration from NVS ("imu_cal").
     * @return true if valid calibration was found, false if defaults were loaded.
     */
    bool loadFromNVS();

    /**
     * @brief Save current calibration to NVS ("imu_cal").
     */
    bool saveToNVS();

    /**
     * @brief Clear NVS ("imu_cal") and reset to default identity calibration.
     */
    void resetNVS();

    /**
     * @brief Print current calibration parameters to Serial.
     */
    void printCalibration() const;

    /**
     * @brief Apply calibration in runtime.
     */
    void applyGyro(const float raw[3], float out[3]) const;
    void applyAcc(const float raw[3], float out[3]) const;
    void applyMag(const float raw[3], float out[3]) const;

    /**
     * @brief Calibrate gyroscope zero-rate bias (requires stationary sensor).
     */
    bool calibrateGyro(ImuDriver& imu, uint32_t numSamples = 360);

    /**
     * @brief Interactive 6-position accelerometer calibration (+X, -X, +Y, -Y, +Z, -Z).
     */
    bool calibrateAcc6Pos(ImuDriver& imu);

    /**
     * @brief Interactive 20-second magnetometer Hard Iron + Soft Iron calibration.
     */
    bool calibrateMag(ImuDriver& imu, uint32_t durationMs = 20000);

    const ImuCalibrationData& data() const { return cal_; }

private:
    ImuCalibrationData cal_;
    void setDefaults();
    bool fitEllipsoid(const float (*pts)[3], size_t count, float outB[3], float outA[3][3]);
};

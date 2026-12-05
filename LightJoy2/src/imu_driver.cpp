#include "imu_driver.h"

namespace {
// LSM6DSV Registers
constexpr uint8_t LSM_REG_FUNC_CFG_ACCESS = 0x01;
constexpr uint8_t LSM_REG_WHO_AM_I        = 0x0F;
constexpr uint8_t LSM_REG_CTRL1           = 0x10;
constexpr uint8_t LSM_REG_CTRL2           = 0x11;
constexpr uint8_t LSM_REG_CTRL3           = 0x12;
constexpr uint8_t LSM_REG_CTRL6           = 0x15;
constexpr uint8_t LSM_REG_CTRL8           = 0x17;
constexpr uint8_t LSM_REG_OUTX_L_G        = 0x22;  // 12 bytes: G(6) + A(6)

// LSM6DSV Sensor Hub Bank Register
constexpr uint8_t LSM_SHUB_MASTER_CONFIG  = 0x14;

// QMC6309 Registers
constexpr uint8_t QMC_REG_CHIP_ID         = 0x00;
constexpr uint8_t QMC_REG_OUTX_L          = 0x01;  // 6 bytes: X, Y, Z (L, H)
constexpr uint8_t QMC_REG_STATUS          = 0x09;
constexpr uint8_t QMC_REG_CTRL1           = 0x0A;
constexpr uint8_t QMC_REG_CTRL2           = 0x0B;

inline int16_t toInt16LE(uint8_t lo, uint8_t hi) {
    return static_cast<int16_t>((static_cast<uint16_t>(hi) << 8) | lo);
}
}  // namespace

bool ImuDriver::writeReg(uint8_t addr, uint8_t reg, uint8_t val) {
    Wire.beginTransmission(addr);
    Wire.write(reg);
    Wire.write(val);
    return Wire.endTransmission() == 0;
}

uint8_t ImuDriver::readReg(uint8_t addr, uint8_t reg) {
    Wire.beginTransmission(addr);
    Wire.write(reg);
    if (Wire.endTransmission(false) != 0) {
        return 0xFF;
    }
    if (Wire.requestFrom(addr, static_cast<uint8_t>(1)) != 1) {
        return 0xFF;
    }
    return Wire.available() ? Wire.read() : 0xFF;
}

bool ImuDriver::readBytes(uint8_t addr, uint8_t startReg, uint8_t* buf, size_t len) {
    Wire.beginTransmission(addr);
    Wire.write(startReg);
    if (Wire.endTransmission(false) != 0) {
        return false;
    }
    size_t received = Wire.requestFrom(addr, static_cast<uint8_t>(len));
    if (received != len) {
        return false;
    }
    for (size_t i = 0; i < len; ++i) {
        buf[i] = Wire.read();
    }
    return true;
}

bool ImuDriver::enablePassThrough() {
    // Enable Sensor Hub register bank access
    if (!writeReg(LSM6DSV_ADDR, LSM_REG_FUNC_CFG_ACCESS, 0x40)) return false;
    // MASTER_CONFIG: PASS_THROUGH_MODE = 1 (bit 4)
    if (!writeReg(LSM6DSV_ADDR, LSM_SHUB_MASTER_CONFIG, 0x10)) return false;
    // Return to main register bank
    if (!writeReg(LSM6DSV_ADDR, LSM_REG_FUNC_CFG_ACCESS, 0x00)) return false;
    delay(20);
    return true;
}

bool ImuDriver::initLSM6DSV() {
    // CTRL3: BDU = 1 (bit 6), IF_INC = 1 (bit 2) -> 0x44
    if (!writeReg(LSM6DSV_ADDR, LSM_REG_CTRL3, 0x44)) return false;
    // CTRL1: Accel High-Performance mode, ODR = 480 Hz (0x08)
    if (!writeReg(LSM6DSV_ADDR, LSM_REG_CTRL1, 0x08)) return false;
    // CTRL2: Gyro High-Performance mode, ODR = 480 Hz (0x08)
    if (!writeReg(LSM6DSV_ADDR, LSM_REG_CTRL2, 0x08)) return false;
    // CTRL6: Gyro Full-Scale = ±2000 dps (FS_G = 0x04)
    if (!writeReg(LSM6DSV_ADDR, LSM_REG_CTRL6, 0x04)) return false;
    // CTRL8: Accel Full-Scale = ±16g (FS_XL = 0x03)
    if (!writeReg(LSM6DSV_ADDR, LSM_REG_CTRL8, 0x03)) return false;
    return true;
}

bool ImuDriver::initQMC6309() {
    // Soft reset: set bit 7 then clear it
    if (!writeReg(QMC6309_ADDR, QMC_REG_CTRL2, 0x80)) return false;
    delay(10);
    if (!writeReg(QMC6309_ADDR, QMC_REG_CTRL2, 0x00)) return false;
    delay(10);

    // CTRL2 (0x0B): RNG[1:0] = 10 (±8G, 4000 LSB/G), SET/RESET = on (00) -> 0x08
    if (!writeReg(QMC6309_ADDR, QMC_REG_CTRL2, 0x08)) return false;
    // CTRL1 (0x0A): OSR2=3 (011), OSR1=8 (00), MODE=Continuous (11) -> 0x63
    if (!writeReg(QMC6309_ADDR, QMC_REG_CTRL1, 0x63)) return false;
    return true;
}

ImuInitStatus ImuDriver::begin() {
    ImuInitStatus status;

    Wire.begin(IMU_I2C_SDA, IMU_I2C_SCL);
    Wire.setClock(IMU_I2C_INIT_HZ);
    Wire.setTimeOut(50);

    status.lsmWhoAmI = readReg(LSM6DSV_ADDR, LSM_REG_WHO_AM_I);
    if (status.lsmWhoAmI != LSM6DSV_WHO_AM_I_VAL) {
        return status;
    }

    if (!initLSM6DSV()) {
        return status;
    }
    status.lsmOk = true;

    if (!enablePassThrough()) {
        return status;
    }

    status.qmcWhoAmI = readReg(QMC6309_ADDR, QMC_REG_CHIP_ID);
    if (status.qmcWhoAmI != QMC6309_WHO_AM_I_VAL) {
        return status;
    }

    if (!initQMC6309()) {
        return status;
    }
    status.qmcOk = true;

    // Switch to 400 kHz Fast Mode after reliable initialization
    Wire.setClock(IMU_I2C_FAST_HZ);
    return status;
}

bool ImuDriver::readAccelGyro(float accMs2[3], float gyrRadS[3]) {
    uint8_t raw[12];
    if (!readBytes(LSM6DSV_ADDR, LSM_REG_OUTX_L_G, raw, sizeof(raw))) {
        return false;
    }

    float gRaw[3] = {
        toInt16LE(raw[0], raw[1]) * LSM6DSV_GYRO_SENS_RAD_S,
        toInt16LE(raw[2], raw[3]) * LSM6DSV_GYRO_SENS_RAD_S,
        toInt16LE(raw[4], raw[5]) * LSM6DSV_GYRO_SENS_RAD_S
    };
    float aRaw[3] = {
        toInt16LE(raw[6], raw[7])  * LSM6DSV_ACC_SENS_MS2,
        toInt16LE(raw[8], raw[9])  * LSM6DSV_ACC_SENS_MS2,
        toInt16LE(raw[10], raw[11]) * LSM6DSV_ACC_SENS_MS2
    };

    for (int i = 0; i < 3; ++i) {
        gyrRadS[i] = IMU_AXIS_SIGN[i] * gRaw[IMU_AXIS_MAP[i]];
        accMs2[i]  = IMU_AXIS_SIGN[i] * aRaw[IMU_AXIS_MAP[i]];
    }
    return true;
}

bool ImuDriver::readMag(float magUt[3]) {
    uint8_t raw[6];
    if (!readBytes(QMC6309_ADDR, QMC_REG_OUTX_L, raw, sizeof(raw))) {
        return false;
    }

    float mRaw[3] = {
        toInt16LE(raw[0], raw[1]) * QMC6309_MAG_SENS_UT,
        toInt16LE(raw[2], raw[3]) * QMC6309_MAG_SENS_UT,
        toInt16LE(raw[4], raw[5]) * QMC6309_MAG_SENS_UT
    };

    for (int i = 0; i < 3; ++i) {
        magUt[i] = MAG_AXIS_SIGN[i] * mRaw[MAG_AXIS_MAP[i]];
    }
    return true;
}

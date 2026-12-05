#include "calibration.h"
#include <Preferences.h>
#include <cmath>
#include <cstring>

namespace {
constexpr char NVS_NAMESPACE[] = "imu_cal";
constexpr char NVS_KEY[]       = "data";
constexpr uint32_t CAL_MAGIC   = 0x494D5531;  // "IMU1"

constexpr size_t MAX_MAG_POINTS   = 320;
constexpr float  MAG_MIN_DIST_UT  = 2.0f;
constexpr float  MAG_MIN_NORM_UT  = 5.0f;
constexpr float  MAG_MAX_NORM_UT  = 500.0f;

// Solve N x N linear system A * x = b in-place using Gauss-Jordan with partial pivoting
template <size_t N>
bool solveLinearSystem(double A[N][N], double b[N], double x[N]) {
    double aug[N][N + 1];
    for (size_t i = 0; i < N; ++i) {
        for (size_t j = 0; j < N; ++j) {
            aug[i][j] = A[i][j];
        }
        aug[i][N] = b[i];
    }

    for (size_t col = 0; col < N; ++col) {
        size_t pivot = col;
        double maxVal = std::fabs(aug[col][col]);
        for (size_t row = col + 1; row < N; ++row) {
            double v = std::fabs(aug[row][col]);
            if (v > maxVal) {
                maxVal = v;
                pivot = row;
            }
        }
        if (maxVal < 1e-12) {
            return false;
        }
        if (pivot != col) {
            for (size_t j = col; j <= N; ++j) {
                std::swap(aug[col][j], aug[pivot][j]);
            }
        }
        double div = aug[col][col];
        for (size_t j = col; j <= N; ++j) {
            aug[col][j] /= div;
        }
        for (size_t row = 0; row < N; ++row) {
            if (row == col) continue;
            double factor = aug[row][col];
            for (size_t j = col; j <= N; ++j) {
                aug[row][j] -= factor * aug[col][j];
            }
        }
    }

    for (size_t i = 0; i < N; ++i) {
        x[i] = aug[i][N];
    }
    return true;
}

// Jacobi eigenvalue decomposition for 3x3 real symmetric matrix M = V * diag(d) * V^T
void jacobiEigen3x3(const double M_in[3][3], double d[3], double V[3][3]) {
    double A[3][3];
    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) {
            A[i][j] = M_in[i][j];
            V[i][j] = (i == j) ? 1.0 : 0.0;
        }
    }

    for (int iter = 0; iter < 50; ++iter) {
        int p = 0, q = 1;
        double maxOff = std::fabs(A[0][1]);
        if (std::fabs(A[0][2]) > maxOff) { maxOff = std::fabs(A[0][2]); p = 0; q = 2; }
        if (std::fabs(A[1][2]) > maxOff) { maxOff = std::fabs(A[1][2]); p = 1; q = 2; }
        if (maxOff < 1e-12) break;

        double app = A[p][p];
        double aqq = A[q][q];
        double apq = A[p][q];
        double tau = (aqq - app) / (2.0 * apq);
        double t = (tau >= 0.0)
            ? (1.0 / (tau + std::sqrt(1.0 + tau * tau)))
            : (-1.0 / (-tau + std::sqrt(1.0 + tau * tau)));
        double c = 1.0 / std::sqrt(1.0 + t * t);
        double s = t * c;

        A[p][p] = app - t * apq;
        A[q][q] = aqq + t * apq;
        A[p][q] = 0.0;
        A[q][p] = 0.0;

        for (int r = 0; r < 3; ++r) {
            if (r != p && r != q) {
                double arp = A[r][p];
                double arq = A[r][q];
                A[r][p] = A[p][r] = c * arp - s * arq;
                A[r][q] = A[q][r] = s * arp + c * arq;
            }
            double vrp = V[r][p];
            double vrq = V[r][q];
            V[r][p] = c * vrp - s * vrq;
            V[r][q] = s * vrp + c * vrq;
        }
    }

    for (int i = 0; i < 3; ++i) {
        d[i] = A[i][i];
    }
}

void flushSerialInput() {
    while (Serial.available()) {
        Serial.read();
    }
}

void waitForEnterKey() {
    flushSerialInput();
    while (true) {
        if (Serial.available()) {
            int c = Serial.read();
            if (c == '\n' || c == '\r') {
                flushSerialInput();
                return;
            }
        }
        vTaskDelay(pdMS_TO_TICKS(20));
    }
}
}  // namespace

ImuCalibration::ImuCalibration() {
    setDefaults();
}

void ImuCalibration::setDefaults() {
    std::memset(&cal_, 0, sizeof(cal_));
    cal_.magic = CAL_MAGIC;
    for (int i = 0; i < 3; ++i) {
        cal_.accScale[i] = 1.0f;
        cal_.magSoftIron[i][i] = 1.0f;
    }
}

bool ImuCalibration::loadFromNVS() {
    Preferences prefs;
    if (!prefs.begin(NVS_NAMESPACE, true)) {
        setDefaults();
        return false;
    }

    size_t len = prefs.getBytesLength(NVS_KEY);
    if (len != sizeof(ImuCalibrationData)) {
        prefs.end();
        setDefaults();
        return false;
    }

    ImuCalibrationData loaded;
    size_t readLen = prefs.getBytes(NVS_KEY, &loaded, sizeof(ImuCalibrationData));
    prefs.end();

    if (readLen != sizeof(ImuCalibrationData) || loaded.magic != CAL_MAGIC) {
        setDefaults();
        return false;
    }

    cal_ = loaded;
    return true;
}

bool ImuCalibration::saveToNVS() {
    Preferences prefs;
    if (!prefs.begin(NVS_NAMESPACE, false)) {
        return false;
    }
    cal_.magic = CAL_MAGIC;
    size_t written = prefs.putBytes(NVS_KEY, &cal_, sizeof(ImuCalibrationData));
    prefs.end();
    return written == sizeof(ImuCalibrationData);
}

void ImuCalibration::resetNVS() {
    Preferences prefs;
    if (prefs.begin(NVS_NAMESPACE, false)) {
        prefs.clear();
        prefs.end();
    }
    setDefaults();
}

void ImuCalibration::printCalibration() const {
    Serial.println(F("\n=== IMU Calibration (NVS: imu_cal) ==="));
    Serial.printf("Gyro Bias [rad/s]:   %.6f, %.6f, %.6f\n",
                  cal_.gyroBias[0], cal_.gyroBias[1], cal_.gyroBias[2]);
    Serial.printf("Acc Offset [m/s^2]:  %.5f, %.5f, %.5f\n",
                  cal_.accOffset[0], cal_.accOffset[1], cal_.accOffset[2]);
    Serial.printf("Acc Scale:           %.5f, %.5f, %.5f\n",
                  cal_.accScale[0], cal_.accScale[1], cal_.accScale[2]);
    Serial.printf("Mag Hard Iron [uT]:  %.3f, %.3f, %.3f\n",
                  cal_.magHardIron[0], cal_.magHardIron[1], cal_.magHardIron[2]);
    Serial.println(F("Mag Soft Iron Matrix A:"));
    for (int r = 0; r < 3; ++r) {
        Serial.printf("  [ %8.5f  %8.5f  %8.5f ]\n",
                      cal_.magSoftIron[r][0], cal_.magSoftIron[r][1], cal_.magSoftIron[r][2]);
    }
    Serial.println(F("======================================\n"));
}

void ImuCalibration::applyGyro(const float raw[3], float out[3]) const {
    for (int i = 0; i < 3; ++i) {
        out[i] = raw[i] - cal_.gyroBias[i];
    }
}

void ImuCalibration::applyAcc(const float raw[3], float out[3]) const {
    for (int i = 0; i < 3; ++i) {
        out[i] = (raw[i] - cal_.accOffset[i]) * cal_.accScale[i];
    }
}

void ImuCalibration::applyMag(const float raw[3], float out[3]) const {
    float d[3];
    for (int i = 0; i < 3; ++i) {
        d[i] = raw[i] - cal_.magHardIron[i];
    }
    for (int r = 0; r < 3; ++r) {
        out[r] = cal_.magSoftIron[r][0] * d[0]
               + cal_.magSoftIron[r][1] * d[1]
               + cal_.magSoftIron[r][2] * d[2];
    }
}

bool ImuCalibration::calibrateGyro(ImuDriver& imu, uint32_t numSamples) {
    Serial.println(F("[cal_gyro] Keep sensor completely stationary..."));
    double sum[3] = {0.0, 0.0, 0.0};
    uint32_t valid = 0;
    float acc[3], gyr[3];

    for (uint32_t i = 0; i < numSamples; ++i) {
        if (imu.readAccelGyro(acc, gyr)) {
            sum[0] += gyr[0];
            sum[1] += gyr[1];
            sum[2] += gyr[2];
            valid++;
        }
        vTaskDelay(pdMS_TO_TICKS(4));
    }

    if (valid < numSamples / 2) {
        Serial.println(F("[cal_gyro] ERROR: Failed to read enough samples."));
        return false;
    }

    for (int i = 0; i < 3; ++i) {
        cal_.gyroBias[i] = static_cast<float>(sum[i] / valid);
    }

    bool saved = saveToNVS();
    Serial.printf("[cal_gyro] Done (%lu samples). Bias = [%.6f, %.6f, %.6f] rad/s. NVS: %s\n",
                  static_cast<unsigned long>(valid),
                  cal_.gyroBias[0], cal_.gyroBias[1], cal_.gyroBias[2],
                  saved ? "SAVED" : "SAVE FAILED");
    return true;
}

bool ImuCalibration::calibrateAcc6Pos(ImuDriver& imu) {
    static const char* const labels[6] = {
        "+X UP", "-X UP", "+Y UP", "-Y UP", "+Z UP", "-Z UP"
    };
    double posMean[3] = {0.0, 0.0, 0.0};
    double negMean[3] = {0.0, 0.0, 0.0};

    Serial.println(F("\n=== 6-Position Accelerometer Calibration ==="));
    Serial.println(F("Place the module flat on each requested face and press ENTER."));

    for (int step = 0; step < 6; ++step) {
        int axis = step / 2;
        bool isPos = (step % 2) == 0;

        Serial.printf("[cal_acc] Step %d/6: Orient %s, hold still, then press ENTER...\n",
                      step + 1, labels[step]);
        waitForEnterKey();

        Serial.println(F("[cal_acc] Sampling for 2 seconds..."));
        double sum = 0.0;
        uint32_t valid = 0;
        float acc[3], gyr[3];

        // ~2 seconds at 250 Hz (4 ms period)
        for (uint32_t i = 0; i < 500; ++i) {
            if (imu.readAccelGyro(acc, gyr)) {
                sum += acc[axis];
                valid++;
            }
            vTaskDelay(pdMS_TO_TICKS(4));
        }

        if (valid < 100) {
            Serial.println(F("[cal_acc] ERROR: I2C read failure during sampling."));
            return false;
        }

        double meanVal = sum / valid;
        if (isPos) {
            posMean[axis] = meanVal;
        } else {
            negMean[axis] = meanVal;
        }
        Serial.printf("[cal_acc] %s mean = %.4f m/s^2\n", labels[step], meanVal);
    }

    for (int i = 0; i < 3; ++i) {
        double span = posMean[i] - negMean[i];
        if (std::fabs(span) < 10.0) {
            Serial.printf("[cal_acc] ERROR: Axis %d span too small (%.2f). Aborting.\n", i, span);
            return false;
        }
        cal_.accOffset[i] = static_cast<float>(0.5 * (posMean[i] + negMean[i]));
        cal_.accScale[i]  = static_cast<float>((2.0 * GRAVITY_MS2) / span);
    }

    bool saved = saveToNVS();
    Serial.printf("[cal_acc] Done! NVS: %s\n", saved ? "SAVED" : "SAVE FAILED");
    printCalibration();
    return true;
}

bool ImuCalibration::fitEllipsoid(const float (*pts)[3], size_t count, float outB[3], float outA[3][3]) {
    // Fit: A_q x^2 + B_q y^2 + C_q z^2 + 2 D_q xy + 2 E_q xz + 2 F_q yz + 2 G_q x + 2 H_q y + 2 I_q z = 1
    double MtM[9][9] = {};
    double Mt1[9] = {};

    for (size_t k = 0; k < count; ++k) {
        double x = pts[k][0];
        double y = pts[k][1];
        double z = pts[k][2];
        double row[9] = {
            x * x, y * y, z * z,
            2.0 * x * y, 2.0 * x * z, 2.0 * y * z,
            2.0 * x, 2.0 * y, 2.0 * z
        };
        for (int i = 0; i < 9; ++i) {
            Mt1[i] += row[i];
            for (int j = i; j < 9; ++j) {
                MtM[i][j] += row[i] * row[j];
            }
        }
    }
    for (int i = 0; i < 9; ++i) {
        for (int j = 0; j < i; ++j) {
            MtM[i][j] = MtM[j][i];
        }
    }

    double v[9];
    if (!solveLinearSystem<9>(MtM, Mt1, v)) {
        return false;
    }

    double Q[3][3] = {
        { v[0], v[3], v[4] },
        { v[3], v[1], v[5] },
        { v[4], v[5], v[2] }
    };
    double u[3] = { v[6], v[7], v[8] };

    // Center b = -Q^{-1} * u
    double negU[3] = { -u[0], -u[1], -u[2] };
    double b[3];
    if (!solveLinearSystem<3>(Q, negU, b)) {
        return false;
    }

    // (x - b)^T Q (x - b) = 1 + b^T Q b = denom
    double bQb = 0.0;
    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) {
            bQb += b[i] * Q[i][j] * b[j];
        }
    }
    double denom = 1.0 + bQb;
    if (denom <= 1e-9) {
        return false;
    }

    double Qnorm[3][3];
    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) {
            Qnorm[i][j] = Q[i][j] / denom;
        }
    }

    double eigVal[3], V[3][3];
    jacobiEigen3x3(Qnorm, eigVal, V);

    for (int i = 0; i < 3; ++i) {
        if (eigVal[i] <= 1e-9) {
            return false;
        }
    }

    // Average semi-axis length in uT to preserve physical uT scale
    double avgRadius = (1.0 / std::sqrt(eigVal[0]) +
                        1.0 / std::sqrt(eigVal[1]) +
                        1.0 / std::sqrt(eigVal[2])) / 3.0;

    // A = avgRadius * V * diag(sqrt(eigVal)) * V^T
    double sqrtEig[3] = {
        avgRadius * std::sqrt(eigVal[0]),
        avgRadius * std::sqrt(eigVal[1]),
        avgRadius * std::sqrt(eigVal[2])
    };

    for (int i = 0; i < 3; ++i) {
        outB[i] = static_cast<float>(b[i]);
        for (int j = 0; j < 3; ++j) {
            double sum = 0.0;
            for (int k = 0; k < 3; ++k) {
                sum += V[i][k] * sqrtEig[k] * V[j][k];
            }
            outA[i][j] = static_cast<float>(sum);
        }
    }
    return true;
}

bool ImuCalibration::calibrateMag(ImuDriver& imu, uint32_t durationMs) {
    Serial.println(F("\n=== Magnetometer Calibration (Hard + Soft Iron) ==="));
    Serial.printf("Rotate the module in a figure-8 in ALL 3D planes for %lu s...\n",
                  static_cast<unsigned long>(durationMs / 1000));

    float (*pts)[3] = new float[MAX_MAG_POINTS][3];
    if (!pts) {
        Serial.println(F("[cal_mag] ERROR: Out of memory."));
        return false;
    }

    size_t count = 0;
    uint32_t startMs = millis();
    uint32_t lastPrintMs = startMs;
    float minVal[3] = { 1e6f,  1e6f,  1e6f};
    float maxVal[3] = {-1e6f, -1e6f, -1e6f};

    while ((millis() - startMs) < durationMs) {
        float m[3];
        if (imu.readMag(m)) {
            float norm = std::sqrt(m[0] * m[0] + m[1] * m[1] + m[2] * m[2]);
            if (norm >= MAG_MIN_NORM_UT && norm <= MAG_MAX_NORM_UT) {
                for (int i = 0; i < 3; ++i) {
                    if (m[i] < minVal[i]) minVal[i] = m[i];
                    if (m[i] > maxVal[i]) maxVal[i] = m[i];
                }

                bool tooClose = false;
                const float minDistSq = MAG_MIN_DIST_UT * MAG_MIN_DIST_UT;
                for (size_t k = 0; k < count; ++k) {
                    float dx = m[0] - pts[k][0];
                    float dy = m[1] - pts[k][1];
                    float dz = m[2] - pts[k][2];
                    if (dx * dx + dy * dy + dz * dz < minDistSq) {
                        tooClose = true;
                        break;
                    }
                }

                if (!tooClose && count < MAX_MAG_POINTS) {
                    pts[count][0] = m[0];
                    pts[count][1] = m[1];
                    pts[count][2] = m[2];
                    count++;
                }
            }
        }

        uint32_t now = millis();
        if (now - lastPrintMs >= 1000) {
            lastPrintMs = now;
            Serial.printf("[cal_mag] %lus / %lus | points: %u\n",
                          static_cast<unsigned long>((now - startMs) / 1000),
                          static_cast<unsigned long>(durationMs / 1000),
                          static_cast<unsigned>(count));
        }
        vTaskDelay(pdMS_TO_TICKS(18));
    }

    bool ok = false;
    if (count >= 30) {
        float b[3];
        float A[3][3];
        if (fitEllipsoid(pts, count, b, A)) {
            for (int i = 0; i < 3; ++i) {
                cal_.magHardIron[i] = b[i];
                for (int j = 0; j < 3; ++j) {
                    cal_.magSoftIron[i][j] = A[i][j];
                }
            }
            ok = true;
            Serial.printf("[cal_mag] Ellipsoid fit succeeded (%u points).\n", static_cast<unsigned>(count));
        } else {
            Serial.println(F("[cal_mag] WARNING: Ellipsoid fit failed (insufficient 3D coverage). Falling back to Hard Iron min/max."));
        }
    } else {
        Serial.printf("[cal_mag] WARNING: Too few points (%u). Falling back to Hard Iron min/max.\n", static_cast<unsigned>(count));
    }

    if (!ok && count > 0) {
        for (int i = 0; i < 3; ++i) {
            cal_.magHardIron[i] = 0.5f * (minVal[i] + maxVal[i]);
            for (int j = 0; j < 3; ++j) {
                cal_.magSoftIron[i][j] = (i == j) ? 1.0f : 0.0f;
            }
        }
        ok = true;
    }

    delete[] pts;

    if (ok) {
        bool saved = saveToNVS();
        Serial.printf("[cal_mag] NVS: %s\n", saved ? "SAVED" : "SAVE FAILED");
        printCalibration();
    }
    return ok;
}

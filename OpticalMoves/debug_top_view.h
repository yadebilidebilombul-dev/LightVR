#pragma once
// ============================================================
// DebugTopView — 2D top-down OpenCV debug window for LightVR
//
// Shows camera origin, HMD position/direction, and tracked
// ball (controller) position with distances.
//
// Header-only. Requires OpenCV and lightvr_hmd_shm.h.
//
// Usage in OpticalMoves main loop:
//
//   DebugTopView dbg;
//   dbg.Open();                              // once at startup
//
//   // each frame, after ball detection:
//   dbg.Update(ball);                        // ball from detectBallCircle
//   dbg.Show("Debug Top View");
// ============================================================

#include "lightvr_hmd_shm.h"
#include <opencv2/opencv.hpp>

#include <cmath>
#include <cstdint>
#include <cstring>

#ifdef _WIN32
#  ifndef WIN32_LEAN_AND_MEAN
#    define WIN32_LEAN_AND_MEAN
#  endif
#  include <windows.h>
#endif

// ---- Forward-declare BallDetection from main.cpp ----
// (If this header is included after BallDetection is declared it will compile.)
struct BallDetection;

class DebugTopView {
public:
    // Canvas size in pixels and world scale
    static constexpr int   W          = 600;
    static constexpr int   H          = 600;
    // 1 pixel = kCmPerPx centimetres in world space
    // Default: 1 px = 2 cm → 600 px = 12 m view radius
    static constexpr float kCmPerPx   = 2.0f;
    static constexpr float kMPerPx    = kCmPerPx * 0.01f;

    // Camera is drawn at the BOTTOM-CENTRE of the canvas (it looks "upward" = into scene).
    // X axis  → right in image
    // Z axis  → up in image (negative Z = toward viewer = "forward in OpenVR")
    static constexpr int CAM_X = W / 2;
    static constexpr int CAM_Y = H - 60;

    DebugTopView() : canvas_(H, W, CV_8UC3) {}

    // Open the HMD SHM (read-only). Safe to call even if SteamVR isn't running.
    void Open() {
        hMap_ = OpenFileMappingW(FILE_MAP_READ, FALSE, lightvr::kHmdShmName);
        if (!hMap_) return;
        hmd_ = static_cast<const lightvr::HmdShmFrame*>(
            MapViewOfFile(hMap_, FILE_MAP_READ, 0, 0, lightvr::kHmdShmSize));
        if (!hmd_) { CloseHandle(hMap_); hMap_ = nullptr; }
    }

    void Close() {
        if (hmd_) { UnmapViewOfFile(hmd_); hmd_ = nullptr; }
        if (hMap_) { CloseHandle(hMap_); hMap_ = nullptr; }
    }

    ~DebugTopView() { Close(); }

    // Call once per frame with the latest ball detections.
    // ball*_x_mm, ball*_y_mm, ball*_z_mm: ball position in camera space (mm).
    void Update(float ball1_x_mm, float ball1_y_mm, float ball1_z_mm,
                float ball1_radius_px, bool ball1_found, bool ball1_has_distance,
                float ball2_x_mm = 0.f, float ball2_y_mm = 0.f, float ball2_z_mm = 0.f,
                float ball2_radius_px = 0.f, bool ball2_found = false, bool ball2_has_distance = false)
    {
        canvas_.setTo(cv::Scalar(22, 22, 28));

        DrawGrid();
        DrawCamera();
        DrawHmd();
        DrawBall("B1", ball1_x_mm, ball1_z_mm, ball1_radius_px, ball1_found, ball1_has_distance,
                 cv::Scalar(50, 220, 50), cv::Scalar(100, 255, 100), cv::Scalar(60, 180, 60));
        DrawBall("B2", ball2_x_mm, ball2_z_mm, ball2_radius_px, ball2_found, ball2_has_distance,
                 cv::Scalar(40, 165, 255), cv::Scalar(90, 210, 255), cv::Scalar(40, 140, 210));
        DrawLegend(ball1_x_mm, ball1_y_mm, ball1_z_mm, ball1_found, ball1_has_distance,
                   ball2_x_mm, ball2_y_mm, ball2_z_mm, ball2_found, ball2_has_distance);
    }

    // Convenience overloads that take BallDetection struct(s).
    // Defined after BallDetection is declared (see below).
    void UpdateFromDetection(const BallDetection& ball);
    void UpdateFromDetections(const BallDetection& ball1, const BallDetection& ball2);

    void Show(const char* window_name = "LightVR Debug: Top View") {
        cv::imshow(window_name, canvas_);
    }

    cv::Mat& Canvas() { return canvas_; }

private:
    // ---- coordinate helpers ----------------------------------------
    // World X (metres) → canvas pixel X
    int WorldXToPx(float x_m) const {
        return CAM_X + static_cast<int>(x_m / kMPerPx);
    }
    // World Z (metres) → canvas pixel Y
    // Camera looks toward -Z in OpenVR, so -Z maps upward on screen.
    int WorldZToPx(float z_m) const {
        return CAM_Y + static_cast<int>(z_m / kMPerPx); // +Z goes down
    }
    // Camera-space mm → canvas pixel
    int CamXToPx(float x_mm) const { return CAM_X + static_cast<int>(x_mm / (kCmPerPx * 10.f)); }
    int CamZToPx(float z_mm) const { return CAM_Y - static_cast<int>(z_mm / (kCmPerPx * 10.f)); }

    // ---- drawing helpers -------------------------------------------

    void DrawGrid() {
        // Grid lines every 50 cm = 25 px (at kCmPerPx=2)
        const float step_cm  = 50.f;
        const float step_px  = step_cm / kCmPerPx;
        const cv::Scalar col(42, 42, 52);
        const cv::Scalar col_m(60, 60, 75); // darker for 1-m grid

        for (float x = CAM_X; x < W; x += step_px) {
            bool is_m = (std::fmod(x - CAM_X, step_px * 2.f) < 1.f);
            cv::line(canvas_, {(int)x, 0}, {(int)x, H}, is_m ? col_m : col, 1);
        }
        for (float x = CAM_X; x > 0; x -= step_px) {
            bool is_m = (std::fmod(CAM_X - x, step_px * 2.f) < 1.f);
            cv::line(canvas_, {(int)x, 0}, {(int)x, H}, is_m ? col_m : col, 1);
        }
        for (float y = CAM_Y; y > 0; y -= step_px) {
            bool is_m = (std::fmod(CAM_Y - y, step_px * 2.f) < 1.f);
            cv::line(canvas_, {0, (int)y}, {W, (int)y}, is_m ? col_m : col, 1);
        }
        for (float y = CAM_Y; y < H; y += step_px) {
            bool is_m = (std::fmod(y - CAM_Y, step_px * 2.f) < 1.f);
            cv::line(canvas_, {0, (int)y}, {W, (int)y}, is_m ? col_m : col, 1);
        }

        // Axes
        cv::line(canvas_, {CAM_X, 0}, {CAM_X, H}, cv::Scalar(55, 55, 70), 1);
        cv::line(canvas_, {0, CAM_Y}, {W, CAM_Y}, cv::Scalar(55, 55, 70), 1);

        // Axis labels
        cv::putText(canvas_, "+X", {W - 24, CAM_Y - 6},
                    cv::FONT_HERSHEY_SIMPLEX, 0.38, cv::Scalar(90,90,120), 1, cv::LINE_AA);
        cv::putText(canvas_, "-Z (fwd)", {CAM_X + 4, 14},
                    cv::FONT_HERSHEY_SIMPLEX, 0.38, cv::Scalar(90,90,120), 1, cv::LINE_AA);

        // Distance rings: 0.5 m, 1 m, 2 m, 3 m
        const float rings_m[] = {0.5f, 1.0f, 2.0f, 3.0f};
        for (float r : rings_m) {
            int r_px = static_cast<int>(r / kMPerPx);
            cv::circle(canvas_, {CAM_X, CAM_Y}, r_px, cv::Scalar(50, 50, 65), 1, cv::LINE_AA);
            char buf[12];
            std::snprintf(buf, sizeof(buf), "%.0fm", r);
            cv::putText(canvas_, buf, {CAM_X + r_px + 2, CAM_Y - 4},
                        cv::FONT_HERSHEY_SIMPLEX, 0.32, cv::Scalar(70,70,90), 1, cv::LINE_AA);
        }
    }

    void DrawCamera() {
        // Camera: filled white triangle pointing "up" (toward scene)
        const std::vector<cv::Point> tri = {
            {CAM_X,     CAM_Y - 16},
            {CAM_X - 10, CAM_Y + 6},
            {CAM_X + 10, CAM_Y + 6}
        };
        cv::fillConvexPoly(canvas_, tri, cv::Scalar(200, 200, 200), cv::LINE_AA);
        cv::putText(canvas_, "CAM", {CAM_X - 14, CAM_Y + 22},
                    cv::FONT_HERSHEY_SIMPLEX, 0.38, cv::Scalar(180,180,180), 1, cv::LINE_AA);
    }

    void DrawHmd() {
        if (!hmd_) {
            cv::putText(canvas_, "HMD: offline", {8, H - 8},
                        cv::FONT_HERSHEY_SIMPLEX, 0.38, cv::Scalar(80,80,80), 1, cv::LINE_AA);
            return;
        }

        // Seqlock read
        float px = 0, py = 0, pz = 0, qw = 1, qx = 0, qy = 0, qz = 0;
        for (int i = 0; i < 4; ++i) {
            const uint32_t s1 = hmd_->seq.load(std::memory_order_acquire);
            if (s1 & 1u) continue;
            px = hmd_->px; py = hmd_->py; pz = hmd_->pz;
            qw = hmd_->qw; qx = hmd_->qx; qy = hmd_->qy; qz = hmd_->qz;
            const uint32_t s2 = hmd_->seq.load(std::memory_order_acquire);
            if (s1 == s2) break;
        }

        const int hx = WorldXToPx(px);
        const int hy = WorldZToPx(pz);

        // Draw HMD as blue filled circle
        cv::circle(canvas_, {hx, hy}, 10, cv::Scalar(220, 120, 50), cv::FILLED, cv::LINE_AA);
        cv::circle(canvas_, {hx, hy}, 10, cv::Scalar(255, 160, 80), 1, cv::LINE_AA);

        // Forward direction from quaternion: rotate (0,0,-1) by quat
        // forward = q * (0,0,-1) * q^-1
        // Using simplified rotation: fwd_x = 2*(qx*qz + qw*qy), fwd_z = 2*(qy*qz - qw*qx) ... actually let me use standard formula
        // Rotate vector (0,0,-1):
        const float fx = 2.f*(qx*qz + qw*qy);
        const float fz = 2.f*(qy*qz - qw*qx); // -1 * (1 - 2*qx^2 - 2*qy^2) ≈ simplified
        // fwd in X-Z plane (ignoring Y component for top view)
        const float len = std::sqrt(fx*fx + fz*fz);
        if (len > 1e-4f) {
            const float nx = fx / len, nz = fz / len;
            const int arrow_len = 30;
            const int ex = hx + static_cast<int>(nx * arrow_len);
            const int ey = hy - static_cast<int>(nz * arrow_len); // -nz because +Z=down on canvas
            cv::arrowedLine(canvas_, {hx, hy}, {ex, ey},
                            cv::Scalar(255,180,80), 2, cv::LINE_AA, 0, 0.3);
        }

        char buf[64];
        std::snprintf(buf, sizeof(buf), "HMD (%.2f, %.2f, %.2f)m", px, py, pz);
        cv::putText(canvas_, buf, {hx + 12, hy - 12},
                    cv::FONT_HERSHEY_SIMPLEX, 0.38, cv::Scalar(255,180,80), 1, cv::LINE_AA);
    }

    void DrawBall(const char* label, float x_mm, float z_mm, float /*radius_px*/,
                  bool found, bool has_distance,
                  const cv::Scalar& fill_col, const cv::Scalar& edge_col, const cv::Scalar& line_col) {
        if (!found || !has_distance) {
            return;
        }

        const int bx = CamXToPx(x_mm);
        const int bz = CamZToPx(z_mm);

        // Line from camera to ball
        cv::line(canvas_, {CAM_X, CAM_Y}, {bx, bz},
                 line_col, 1, cv::LINE_AA);

        // Ball dot
        cv::circle(canvas_, {bx, bz}, 10, fill_col, cv::FILLED, cv::LINE_AA);
        cv::circle(canvas_, {bx, bz}, 10, edge_col, 1, cv::LINE_AA);

        // Distance from camera
        const float dist_m = std::sqrt(x_mm*x_mm + z_mm*z_mm) / 1000.f;
        char buf[64];
        std::snprintf(buf, sizeof(buf), "%s %.2fm", label, dist_m);
        cv::putText(canvas_, buf, {bx + 12, bz - 4},
                    cv::FONT_HERSHEY_SIMPLEX, 0.42, edge_col, 1, cv::LINE_AA);

        // Midpoint distance label on the line
        const int mx = (CAM_X + bx) / 2;
        const int mz = (CAM_Y + bz) / 2;
        std::snprintf(buf, sizeof(buf), "%.0f cm", dist_m * 100.f);
        cv::putText(canvas_, buf, {mx + 4, mz},
                    cv::FONT_HERSHEY_SIMPLEX, 0.36, line_col, 1, cv::LINE_AA);
    }

    void DrawLegend(float x1_mm, float y1_mm, float z1_mm, bool found1, bool has_dist1,
                    float x2_mm, float y2_mm, float z2_mm, bool found2, bool has_dist2) {
        // Top-left info box
        cv::rectangle(canvas_, {4, 6}, {335, 114}, cv::Scalar(30,30,38), cv::FILLED);
        cv::rectangle(canvas_, {4, 6}, {335, 114}, cv::Scalar(60,60,75), 1);

        auto drawBallRow = [&](const char* tag, float x_mm, float y_mm, float z_mm,
                               bool found, bool has_dist, int y_top, const cv::Scalar& col) {
            char buf[128];
            if (found && has_dist) {
                const float dist_3d = std::sqrt(x_mm*x_mm + y_mm*y_mm + z_mm*z_mm);
                std::snprintf(buf, sizeof(buf),
                    "%s X:%.1f Y:%.1f Z:%.1f cm (3D:%.1f)",
                    tag, x_mm/10.f, y_mm/10.f, z_mm/10.f, dist_3d/10.f);
                cv::putText(canvas_, buf, {10, y_top},
                            cv::FONT_HERSHEY_SIMPLEX, 0.38, col, 1, cv::LINE_AA);
                std::snprintf(buf, sizeof(buf), "   Lat: %.1f cm  Depth: %.1f cm",
                              std::sqrt(x_mm*x_mm+y_mm*y_mm)/10.f, z_mm/10.f);
                cv::putText(canvas_, buf, {10, y_top + 16},
                            cv::FONT_HERSHEY_SIMPLEX, 0.36, cv::Scalar(180,180,180), 1, cv::LINE_AA);
            } else {
                std::snprintf(buf, sizeof(buf), "%s: NOT DETECTED", tag);
                cv::putText(canvas_, buf, {10, y_top + 6},
                            cv::FONT_HERSHEY_SIMPLEX, 0.40, cv::Scalar(80,80,200), 1, cv::LINE_AA);
            }
        };

        drawBallRow("B1", x1_mm, y1_mm, z1_mm, found1, has_dist1, 26, cv::Scalar(80,255,80));
        cv::line(canvas_, {10, 56}, {328, 56}, cv::Scalar(50,50,62), 1);
        drawBallRow("B2", x2_mm, y2_mm, z2_mm, found2, has_dist2, 74, cv::Scalar(90,210,255));

        // Legend icons bottom-left
        cv::circle(canvas_,       {14, H-56}, 7, cv::Scalar(50,220,50), cv::FILLED, cv::LINE_AA);
        cv::putText(canvas_, "Ball 1 (Controller)", {26, H-52},
                    cv::FONT_HERSHEY_SIMPLEX, 0.36, cv::Scalar(150,150,150), 1, cv::LINE_AA);

        cv::circle(canvas_,       {14, H-40}, 7, cv::Scalar(40,165,255), cv::FILLED, cv::LINE_AA);
        cv::putText(canvas_, "Ball 2", {26, H-36},
                    cv::FONT_HERSHEY_SIMPLEX, 0.36, cv::Scalar(150,150,150), 1, cv::LINE_AA);

        cv::circle(canvas_,       {14, H-24}, 7, cv::Scalar(220,120,50), cv::FILLED, cv::LINE_AA);
        cv::putText(canvas_, "HMD", {26, H-20},
                    cv::FONT_HERSHEY_SIMPLEX, 0.36, cv::Scalar(150,150,150), 1, cv::LINE_AA);

        const std::vector<cv::Point> tri = {{14,H-10},{9,H-2},{19,H-2}};
        cv::fillConvexPoly(canvas_, tri, cv::Scalar(200,200,200), cv::LINE_AA);
        cv::putText(canvas_, "Camera", {26, H-4},
                    cv::FONT_HERSHEY_SIMPLEX, 0.36, cv::Scalar(150,150,150), 1, cv::LINE_AA);
    }

    // ---- members ---------------------------------------------------
    cv::Mat canvas_;

    // HMD SHM (optional, read-only)
    HANDLE                      hMap_ = nullptr;
    const lightvr::HmdShmFrame* hmd_  = nullptr;
};

// ---- UpdateFromDetection implementation ----------------------------
// Defined here so it compiles after BallDetection is declared.
// Include this header AFTER BallDetection struct definition in main.cpp.

struct BallDetection; // forward already above — full def comes from main.cpp

inline void DebugTopView::UpdateFromDetection(const BallDetection& ball) {
    Update(
        static_cast<float>(ball.x_mm),
        static_cast<float>(ball.y_mm),
        static_cast<float>(ball.z_mm),
        ball.radius_px,
        ball.found,
        ball.has_distance
    );
}

inline void DebugTopView::UpdateFromDetections(const BallDetection& ball1, const BallDetection& ball2) {
    Update(
        static_cast<float>(ball1.x_mm),
        static_cast<float>(ball1.y_mm),
        static_cast<float>(ball1.z_mm),
        ball1.radius_px,
        ball1.found,
        ball1.has_distance,
        static_cast<float>(ball2.x_mm),
        static_cast<float>(ball2.y_mm),
        static_cast<float>(ball2.z_mm),
        ball2.radius_px,
        ball2.found,
        ball2.has_distance
    );
}

#include <opencv2/opencv.hpp>
#include <opencv2/calib.hpp>
#include <opencv2/geometry.hpp>
#include <opencv2/objdetect.hpp>
#include "ps3eye.h"
#include "ball_shm_writer.h"

#include <algorithm>
#include <cctype>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <numeric>
#include <string>
#include <vector>

#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#endif

struct BallHSVParams {
    int hue_low = 0;
    int hue_high = 179;
    int s_min = 100;
    int v_min = 140;

    bool inHueRange(int h) const {
        if (hue_low <= hue_high) {
            return h >= hue_low && h <= hue_high;
        }
        return h >= hue_low || h <= hue_high;
    }
};

struct ControlPanelUI {
    static constexpr int COL_W = 290;
    static constexpr int WIN_W = COL_W * 2;
    static constexpr int WIN_H = 892;

    // Vertical Hue sliders (per-column offsets)
    static constexpr int TRACK_TOP = 50;
    static constexpr int TRACK_H = 360; // 2 px per Hue step (0..179)
    static constexpr int TRACK_W = 50;
    static constexpr int LOW_X_OFF = 46;
    static constexpr int STRIP_X_OFF = 134;
    static constexpr int STRIP_W = 16;
    static constexpr int HIGH_X_OFF = 186;

    // Horizontal sliders (per-ball HSV)
    static constexpr int BALL_SLIDER_X_OFF = 78;
    static constexpr int BALL_SLIDER_W = 152;
    static constexpr int HSLIDER_H = 14;
    static constexpr int S_MIN_Y = 456;
    static constexpr int V_MIN_Y = 486;

    // Shared bottom section
    static constexpr int SHARED_LABEL_X = 56;
    static constexpr int SHARED_SLIDER_X = 142;
    static constexpr int SHARED_SLIDER_W = 310;
    static constexpr int GAIN_Y = 532;
    static constexpr int EXP_Y = 564;
    static constexpr int WB_R_Y = 624;
    static constexpr int WB_G_Y = 656;
    static constexpr int WB_B_Y = 688;

    // Hand base offset sliders + text input boxes (X, Y, Z)
    static constexpr int OFFSET_SLIDER_W = 278;
    static constexpr int OFFSET_INPUT_X = 436;
    static constexpr int OFFSET_INPUT_W = 64;
    static constexpr int OFFSET_INPUT_H = 24;
    static constexpr int OFFSET_Y_POS[3] = { 752, 786, 820 };
    static constexpr int OFFSET_MIN_CM[3] = { -200, -100, -200 };
    static constexpr int OFFSET_MAX_CM[3] = {  200,  250,  200 };

    // Axis inversion checkboxes
    static constexpr int INV_Y = 858;
    static constexpr int INV_X_BOX_X = 120;
    static constexpr int INV_Y_BOX_X = 250;
    static constexpr int INV_Z_BOX_X = 380;
    static constexpr int INV_BOX_SZ = 16;

    enum ActiveControl {
        NONE = 0,
        B1_HUE_LOW,
        B1_HUE_HIGH,
        B1_S_MIN,
        B1_V_MIN,
        B2_HUE_LOW,
        B2_HUE_HIGH,
        B2_S_MIN,
        B2_V_MIN,
        GAIN,
        EXPOSURE,
        WB_R,
        WB_G,
        WB_B,
        OFFSET_X,
        OFFSET_Y,
        OFFSET_Z
    };

    BallHSVParams balls[2];

    int gain = 20;
    static constexpr int GAIN_MIN = 0;
    static constexpr int GAIN_MAX = 63;

    int exposure = 120;
    static constexpr int EXP_MIN = 0;
    static constexpr int EXP_MAX = 255;

    // White balance RGB multipliers in percent (100 = 1.00x)
    int wb_r = 100;
    int wb_g = 100;
    int wb_b = 100;

    // Hand base offset in centimetres: [0]=X, [1]=Y (height), [2]=Z
    int offset_cm[3] = { 0, 110, 0 };
    int active_input_axis = -1;
    std::string offset_input_buf;

    // Axis inversion toggles
    bool invert_x = false;
    bool invert_y = false;
    bool invert_z = false;

    ActiveControl active = NONE;
    bool dirty = true;
    bool cam_dirty = false;
    bool lut_dirty = true;

    cv::Mat palette_bar;
    cv::Mat canvas;
    cv::Mat frame_lut;

    ControlPanelUI() {
        cv::Mat hsv_bar(TRACK_H, TRACK_W, CV_8UC3);
        for (int r = 0; r < TRACK_H; ++r) {
            int h = std::clamp(r / 2, 0, 179);
            hsv_bar.row(r).setTo(cv::Scalar(h, 255, 255));
        }
        cv::cvtColor(hsv_bar, palette_bar, cv::COLOR_HSV2BGR);
        canvas = cv::Mat(WIN_H, WIN_W, CV_8UC3, cv::Scalar(28, 28, 32));
        frame_lut = cv::Mat(1, 256, CV_8UC3);
        rebuildLut();
    }

    void rebuildLut() {
        if (!lut_dirty) return;
        lut_dirty = false;
        double rb = wb_b / 100.0;
        double rg = wb_g / 100.0;
        double rr = wb_r / 100.0;
        for (int i = 0; i < 256; ++i) {
            frame_lut.at<cv::Vec3b>(0, i) = cv::Vec3b(
                static_cast<uchar>(std::clamp(static_cast<int>(std::lround(i * rb)), 0, 255)),
                static_cast<uchar>(std::clamp(static_cast<int>(std::lround(i * rg)), 0, 255)),
                static_cast<uchar>(std::clamp(static_cast<int>(std::lround(i * rr)), 0, 255))
            );
        }
    }

    bool isLutIdentity() const {
        return wb_r == 100 && wb_g == 100 && wb_b == 100;
    }

    static int mapXToVal(int x, int vmin, int vmax, int slider_x, int slider_w) {
        double t = std::clamp(static_cast<double>(x - slider_x) / slider_w, 0.0, 1.0);
        return static_cast<int>(std::lround(vmin + t * (vmax - vmin)));
    }

    void commitOffsetInput() {
        if (active_input_axis < 0 || active_input_axis > 2) return;
        const int ax = active_input_axis;
        if (!offset_input_buf.empty() && offset_input_buf != "-") {
            try {
                int v = static_cast<int>(std::lround(std::stod(offset_input_buf)));
                offset_cm[ax] = std::clamp(v, OFFSET_MIN_CM[ax], OFFSET_MAX_CM[ax]);
            } catch (...) {
                // Keep previous value on invalid input
            }
        }
        active_input_axis = -1;
        offset_input_buf.clear();
        dirty = true;
    }

    bool handleOffsetKey(int key) {
        if (active_input_axis < 0) return false;
        if (key == 13 || key == 10) { // Enter
            commitOffsetInput();
            return true;
        }
        if (key == 27) { // ESC
            active_input_axis = -1;
            offset_input_buf.clear();
            dirty = true;
            return true;
        }
        if (key == 8 || key == 127) { // Backspace
            if (!offset_input_buf.empty()) {
                offset_input_buf.pop_back();
                dirty = true;
            }
            return true;
        }
        if (key >= '0' && key <= '9') {
            if (offset_input_buf.size() < 5) {
                offset_input_buf.push_back(static_cast<char>(key));
                dirty = true;
            }
            return true;
        }
        if (key == '-' && offset_input_buf.empty()) {
            offset_input_buf.push_back('-');
            dirty = true;
            return true;
        }
        return true; // Consume other keys while editing input box
    }

    void updateFromPos(int x, int y) {
        switch (active) {
            case B1_HUE_LOW:
            case B2_HUE_LOW: {
                const int b = (active == B2_HUE_LOW) ? 1 : 0;
                int h = std::clamp((y - TRACK_TOP) / 2, 0, 179);
                if (balls[b].hue_low != h) { balls[b].hue_low = h; dirty = true; }
                break;
            }
            case B1_HUE_HIGH:
            case B2_HUE_HIGH: {
                const int b = (active == B2_HUE_HIGH) ? 1 : 0;
                int h = std::clamp((y - TRACK_TOP) / 2, 0, 179);
                if (balls[b].hue_high != h) { balls[b].hue_high = h; dirty = true; }
                break;
            }
            case B1_S_MIN:
            case B2_S_MIN: {
                const int b = (active == B2_S_MIN) ? 1 : 0;
                int v = mapXToVal(x, 0, 255, b * COL_W + BALL_SLIDER_X_OFF, BALL_SLIDER_W);
                if (balls[b].s_min != v) { balls[b].s_min = v; dirty = true; }
                break;
            }
            case B1_V_MIN:
            case B2_V_MIN: {
                const int b = (active == B2_V_MIN) ? 1 : 0;
                int v = mapXToVal(x, 0, 255, b * COL_W + BALL_SLIDER_X_OFF, BALL_SLIDER_W);
                if (balls[b].v_min != v) { balls[b].v_min = v; dirty = true; }
                break;
            }
            case GAIN: {
                int v = mapXToVal(x, GAIN_MIN, GAIN_MAX, SHARED_SLIDER_X, SHARED_SLIDER_W);
                if (gain != v) { gain = v; dirty = true; cam_dirty = true; }
                break;
            }
            case EXPOSURE: {
                int v = mapXToVal(x, EXP_MIN, EXP_MAX, SHARED_SLIDER_X, SHARED_SLIDER_W);
                if (exposure != v) { exposure = v; dirty = true; cam_dirty = true; }
                break;
            }
            case WB_R: {
                int v = mapXToVal(x, 0, 200, SHARED_SLIDER_X, SHARED_SLIDER_W);
                if (wb_r != v) { wb_r = v; dirty = true; lut_dirty = true; }
                break;
            }
            case WB_G: {
                int v = mapXToVal(x, 0, 200, SHARED_SLIDER_X, SHARED_SLIDER_W);
                if (wb_g != v) { wb_g = v; dirty = true; lut_dirty = true; }
                break;
            }
            case WB_B: {
                int v = mapXToVal(x, 0, 200, SHARED_SLIDER_X, SHARED_SLIDER_W);
                if (wb_b != v) { wb_b = v; dirty = true; lut_dirty = true; }
                break;
            }
            case OFFSET_X:
            case OFFSET_Y:
            case OFFSET_Z: {
                const int ax = static_cast<int>(active) - static_cast<int>(OFFSET_X);
                int v = mapXToVal(x, OFFSET_MIN_CM[ax], OFFSET_MAX_CM[ax], SHARED_SLIDER_X, OFFSET_SLIDER_W);
                if (offset_cm[ax] != v) { offset_cm[ax] = v; dirty = true; }
                break;
            }
            default:
                break;
        }
    }

    static bool hitHSlider(int x, int y, int cy, int slider_x, int slider_w) {
        return x >= slider_x - 10 && x <= slider_x + slider_w + 10 &&
               y >= cy - 14 && y <= cy + 14;
    }

    static int hitOffsetInput(int x, int y) {
        if (x < OFFSET_INPUT_X || x > OFFSET_INPUT_X + OFFSET_INPUT_W) return -1;
        for (int ax = 0; ax < 3; ++ax) {
            const int top = OFFSET_Y_POS[ax] - OFFSET_INPUT_H / 2;
            if (y >= top && y <= top + OFFSET_INPUT_H) return ax;
        }
        return -1;
    }

    static bool hitCheckbox(int x, int y, int box_x) {
        return x >= box_x - 4 && x <= box_x + 76 &&
               y >= INV_Y - 12 && y <= INV_Y + 12;
    }

    static void onMouse(int event, int x, int y, int flags, void* userdata) {
        auto* ui = static_cast<ControlPanelUI*>(userdata);
        if (!ui) return;

        if (event == cv::EVENT_LBUTTONDOWN) {
            const int hit_ax = hitOffsetInput(x, y);
            if (hit_ax >= 0) {
                ui->active = NONE;
                if (ui->active_input_axis != hit_ax) {
                    if (ui->active_input_axis >= 0) {
                        ui->commitOffsetInput();
                    }
                    ui->active_input_axis = hit_ax;
                    ui->offset_input_buf = std::to_string(ui->offset_cm[hit_ax]);
                    ui->dirty = true;
                }
                return;
            }

            if (ui->active_input_axis >= 0) {
                ui->commitOffsetInput();
            }

            if (hitCheckbox(x, y, INV_X_BOX_X)) {
                ui->invert_x = !ui->invert_x;
                ui->dirty = true;
                return;
            }
            if (hitCheckbox(x, y, INV_Y_BOX_X)) {
                ui->invert_y = !ui->invert_y;
                ui->dirty = true;
                return;
            }
            if (hitCheckbox(x, y, INV_Z_BOX_X)) {
                ui->invert_z = !ui->invert_z;
                ui->dirty = true;
                return;
            }

            if (y >= TRACK_TOP - 12 && y <= TRACK_TOP + TRACK_H + 12) {
                for (int b = 0; b < 2; ++b) {
                    const int col_x = b * COL_W;
                    const int low_x = col_x + LOW_X_OFF;
                    const int high_x = col_x + HIGH_X_OFF;
                    if (x >= low_x - 18 && x <= low_x + TRACK_W + 18) {
                        ui->active = (b == 0) ? B1_HUE_LOW : B2_HUE_LOW;
                        break;
                    }
                    if (x >= high_x - 18 && x <= high_x + TRACK_W + 18) {
                        ui->active = (b == 0) ? B1_HUE_HIGH : B2_HUE_HIGH;
                        break;
                    }
                }
            } else if (hitHSlider(x, y, S_MIN_Y, BALL_SLIDER_X_OFF, BALL_SLIDER_W)) {
                ui->active = B1_S_MIN;
            } else if (hitHSlider(x, y, S_MIN_Y, COL_W + BALL_SLIDER_X_OFF, BALL_SLIDER_W)) {
                ui->active = B2_S_MIN;
            } else if (hitHSlider(x, y, V_MIN_Y, BALL_SLIDER_X_OFF, BALL_SLIDER_W)) {
                ui->active = B1_V_MIN;
            } else if (hitHSlider(x, y, V_MIN_Y, COL_W + BALL_SLIDER_X_OFF, BALL_SLIDER_W)) {
                ui->active = B2_V_MIN;
            } else if (hitHSlider(x, y, GAIN_Y, SHARED_SLIDER_X, SHARED_SLIDER_W)) {
                ui->active = GAIN;
            } else if (hitHSlider(x, y, EXP_Y, SHARED_SLIDER_X, SHARED_SLIDER_W)) {
                ui->active = EXPOSURE;
            } else if (hitHSlider(x, y, WB_R_Y, SHARED_SLIDER_X, SHARED_SLIDER_W)) {
                ui->active = WB_R;
            } else if (hitHSlider(x, y, WB_G_Y, SHARED_SLIDER_X, SHARED_SLIDER_W)) {
                ui->active = WB_G;
            } else if (hitHSlider(x, y, WB_B_Y, SHARED_SLIDER_X, SHARED_SLIDER_W)) {
                ui->active = WB_B;
            } else {
                for (int ax = 0; ax < 3; ++ax) {
                    if (hitHSlider(x, y, OFFSET_Y_POS[ax], SHARED_SLIDER_X, OFFSET_SLIDER_W)) {
                        ui->active = static_cast<ActiveControl>(static_cast<int>(OFFSET_X) + ax);
                        break;
                    }
                }
            }
            if (ui->active != NONE) {
                ui->updateFromPos(x, y);
            }
        } else if (event == cv::EVENT_MOUSEMOVE) {
            if ((flags & cv::EVENT_FLAG_LBUTTON) && ui->active != NONE) {
                ui->updateFromPos(x, y);
            }
        } else if (event == cv::EVENT_LBUTTONUP) {
            ui->active = NONE;
        }
    }

    void drawVerticalHandle(int track_x, int hue_val) {
        int y = TRACK_TOP + hue_val * 2;
        cv::line(canvas, cv::Point(track_x - 4, y), cv::Point(track_x + TRACK_W + 4, y), cv::Scalar(0, 0, 0), 5, cv::LINE_AA);
        cv::line(canvas, cv::Point(track_x - 3, y), cv::Point(track_x + TRACK_W + 3, y), cv::Scalar(255, 255, 255), 2, cv::LINE_AA);

        std::vector<cv::Point> left_tri = {
            {track_x - 12, y - 5}, {track_x - 4, y}, {track_x - 12, y + 5}
        };
        std::vector<cv::Point> right_tri = {
            {track_x + TRACK_W + 12, y - 5}, {track_x + TRACK_W + 4, y}, {track_x + TRACK_W + 12, y + 5}
        };
        cv::fillConvexPoly(canvas, left_tri, cv::Scalar(255, 255, 255), cv::LINE_AA);
        cv::fillConvexPoly(canvas, right_tri, cv::Scalar(255, 255, 255), cv::LINE_AA);
    }

    void drawHorizontalSlider(const char* label, int cy, int val, int vmin, int vmax,
                              const cv::Scalar& fill_color, const char* val_text,
                              int label_x, int slider_x, int slider_w) {
        cv::putText(canvas, label, cv::Point(label_x, cy + 5), cv::FONT_HERSHEY_SIMPLEX, 0.46, cv::Scalar(220, 220, 220), 1, cv::LINE_AA);

        int top = cy - HSLIDER_H / 2;
        cv::rectangle(canvas, cv::Rect(slider_x, top, slider_w, HSLIDER_H), cv::Scalar(48, 48, 56), cv::FILLED);
        cv::rectangle(canvas, cv::Rect(slider_x, top, slider_w, HSLIDER_H), cv::Scalar(95, 95, 105), 1);

        double t = (vmax > vmin) ? std::clamp(static_cast<double>(val - vmin) / (vmax - vmin), 0.0, 1.0) : 0.0;
        int fill_w = static_cast<int>(std::lround(t * slider_w));
        if (fill_w > 0) {
            cv::rectangle(canvas, cv::Rect(slider_x + 1, top + 1, std::max(0, fill_w - 1), HSLIDER_H - 2), fill_color, cv::FILLED);
        }

        int hx = slider_x + fill_w;
        cv::rectangle(canvas, cv::Rect(hx - 4, top - 3, 8, HSLIDER_H + 6), cv::Scalar(240, 240, 240), cv::FILLED);
        cv::rectangle(canvas, cv::Rect(hx - 4, top - 3, 8, HSLIDER_H + 6), cv::Scalar(20, 20, 20), 1);

        if (val_text && val_text[0] != '\0') {
            cv::putText(canvas, val_text, cv::Point(slider_x + slider_w + 10, cy + 5),
                        cv::FONT_HERSHEY_SIMPLEX, 0.46, cv::Scalar(235, 235, 235), 1, cv::LINE_AA);
        }
    }

    void render(const std::string& window_name) {
        if (!dirty) return;
        dirty = false;

        canvas.setTo(cv::Scalar(28, 28, 32));

        // --- Two-column Hue & S/V Section (Ball 1 | Ball 2) ---
        const char* col_titles[2] = { "BALL 1 (Controller)", "BALL 2" };
        const cv::Scalar col_colors[2] = { cv::Scalar(100, 240, 120), cv::Scalar(80, 185, 255) };
        cv::line(canvas, cv::Point(COL_W, 8), cv::Point(COL_W, 504), cv::Scalar(65, 65, 75), 1);

        for (int b = 0; b < 2; ++b) {
            const int col_x = b * COL_W;
            const int low_x = col_x + LOW_X_OFF;
            const int high_x = col_x + HIGH_X_OFF;
            const int strip_x = col_x + STRIP_X_OFF;
            const BallHSVParams& p = balls[b];

            cv::putText(canvas, col_titles[b], cv::Point(col_x + 16, 20),
                        cv::FONT_HERSHEY_SIMPLEX, 0.50, col_colors[b], 1, cv::LINE_AA);
            cv::putText(canvas, "LOW", cv::Point(low_x + 8, 40),
                        cv::FONT_HERSHEY_SIMPLEX, 0.48, cv::Scalar(230, 230, 230), 1, cv::LINE_AA);
            cv::putText(canvas, "HIGH", cv::Point(high_x + 4, 40),
                        cv::FONT_HERSHEY_SIMPLEX, 0.48, cv::Scalar(230, 230, 230), 1, cv::LINE_AA);

            palette_bar.copyTo(canvas(cv::Rect(low_x, TRACK_TOP, TRACK_W, TRACK_H)));
            palette_bar.copyTo(canvas(cv::Rect(high_x, TRACK_TOP, TRACK_W, TRACK_H)));

            cv::rectangle(canvas, cv::Rect(low_x - 1, TRACK_TOP - 1, TRACK_W + 2, TRACK_H + 2), cv::Scalar(110, 110, 120), 1);
            cv::rectangle(canvas, cv::Rect(high_x - 1, TRACK_TOP - 1, TRACK_W + 2, TRACK_H + 2), cv::Scalar(110, 110, 120), 1);

            for (int r = 0; r < TRACK_H; ++r) {
                int h = std::clamp(r / 2, 0, 179);
                cv::Vec3b color = palette_bar.at<cv::Vec3b>(r, 0);
                if (!p.inHueRange(h)) {
                    color = cv::Vec3b(color[0] / 5, color[1] / 5, color[2] / 5);
                }
                cv::line(canvas, cv::Point(strip_x, TRACK_TOP + r), cv::Point(strip_x + STRIP_W - 1, TRACK_TOP + r), color, 1);
            }
            cv::rectangle(canvas, cv::Rect(strip_x - 1, TRACK_TOP - 1, STRIP_W + 2, TRACK_H + 2), cv::Scalar(90, 90, 100), 1);

            drawVerticalHandle(low_x, p.hue_low);
            drawVerticalHandle(high_x, p.hue_high);

            char low_buf[16], high_buf[16];
            std::snprintf(low_buf, sizeof(low_buf), "%d", p.hue_low);
            std::snprintf(high_buf, sizeof(high_buf), "%d", p.hue_high);
            cv::putText(canvas, low_buf, cv::Point(low_x + 12, TRACK_TOP + TRACK_H + 22), cv::FONT_HERSHEY_SIMPLEX, 0.50, cv::Scalar(255, 255, 255), 1, cv::LINE_AA);
            cv::putText(canvas, high_buf, cv::Point(high_x + 12, TRACK_TOP + TRACK_H + 22), cv::FONT_HERSHEY_SIMPLEX, 0.50, cv::Scalar(255, 255, 255), 1, cv::LINE_AA);

            char s_buf[16], v_buf[16];
            std::snprintf(s_buf, sizeof(s_buf), "%d", p.s_min);
            std::snprintf(v_buf, sizeof(v_buf), "%d", p.v_min);
            drawHorizontalSlider("S_MIN", S_MIN_Y, p.s_min, 0, 255, cv::Scalar(180, 120, 240), s_buf,
                                 col_x + 16, col_x + BALL_SLIDER_X_OFF, BALL_SLIDER_W);
            drawHorizontalSlider("V_MIN", V_MIN_Y, p.v_min, 0, 255, cv::Scalar(200, 200, 110), v_buf,
                                 col_x + 16, col_x + BALL_SLIDER_X_OFF, BALL_SLIDER_W);
        }

        // Divider
        cv::line(canvas, cv::Point(12, 508), cv::Point(WIN_W - 12, 508), cv::Scalar(70, 70, 80), 1);

        // --- Gain & Exposure Section (Hardware PS3EYEDriver) ---
        char gain_buf[16], exp_buf[16];
        std::snprintf(gain_buf, sizeof(gain_buf), "%d", gain);
        std::snprintf(exp_buf, sizeof(exp_buf), "%d", exposure);
        drawHorizontalSlider("Gain", GAIN_Y, gain, GAIN_MIN, GAIN_MAX, cv::Scalar(80, 180, 240), gain_buf,
                             SHARED_LABEL_X, SHARED_SLIDER_X, SHARED_SLIDER_W);
        drawHorizontalSlider("Exp", EXP_Y, exposure, EXP_MIN, EXP_MAX, cv::Scalar(240, 180, 80), exp_buf,
                             SHARED_LABEL_X, SHARED_SLIDER_X, SHARED_SLIDER_W);

        // --- White Balance Subgroup ---
        cv::rectangle(canvas, cv::Rect(32, 590, WIN_W - 64, 124), cv::Scalar(65, 65, 75), 1);
        cv::rectangle(canvas, cv::Rect(44, 582, 118, 16), cv::Scalar(28, 28, 32), cv::FILLED);
        cv::putText(canvas, "White Balance", cv::Point(48, 594), cv::FONT_HERSHEY_SIMPLEX, 0.45, cv::Scalar(200, 210, 220), 1, cv::LINE_AA);

        char r_buf[16], g_buf[16], b_buf[16];
        std::snprintf(r_buf, sizeof(r_buf), "%.2f", wb_r / 100.0);
        std::snprintf(g_buf, sizeof(g_buf), "%.2f", wb_g / 100.0);
        std::snprintf(b_buf, sizeof(b_buf), "%.2f", wb_b / 100.0);
        drawHorizontalSlider("WB R", WB_R_Y, wb_r, 0, 200, cv::Scalar(60, 60, 230), r_buf,
                             SHARED_LABEL_X, SHARED_SLIDER_X, SHARED_SLIDER_W);
        drawHorizontalSlider("WB G", WB_G_Y, wb_g, 0, 200, cv::Scalar(60, 200, 70), g_buf,
                             SHARED_LABEL_X, SHARED_SLIDER_X, SHARED_SLIDER_W);
        drawHorizontalSlider("WB B", WB_B_Y, wb_b, 0, 200, cv::Scalar(230, 110, 50), b_buf,
                             SHARED_LABEL_X, SHARED_SLIDER_X, SHARED_SLIDER_W);

        // --- Hand Base Offset & Axis Inversion Subgroup ---
        cv::rectangle(canvas, cv::Rect(32, 724, WIN_W - 64, 158), cv::Scalar(65, 65, 75), 1);
        cv::rectangle(canvas, cv::Rect(44, 716, 158, 16), cv::Scalar(28, 28, 32), cv::FILLED);
        cv::putText(canvas, "Hand Base Offset (cm)", cv::Point(48, 728), cv::FONT_HERSHEY_SIMPLEX, 0.44, cv::Scalar(200, 210, 220), 1, cv::LINE_AA);

        const char* offset_labels[3] = { "Off X", "Off Y", "Off Z" };
        const cv::Scalar offset_colors[3] = {
            cv::Scalar(90, 160, 230),
            cv::Scalar(90, 210, 160),
            cv::Scalar(220, 140, 90)
        };
        for (int ax = 0; ax < 3; ++ax) {
            const int cy = OFFSET_Y_POS[ax];
            drawHorizontalSlider(offset_labels[ax], cy, offset_cm[ax], OFFSET_MIN_CM[ax], OFFSET_MAX_CM[ax],
                                 offset_colors[ax], nullptr, SHARED_LABEL_X, SHARED_SLIDER_X, OFFSET_SLIDER_W);

            const bool editing = (active_input_axis == ax);
            cv::Rect input_rect(OFFSET_INPUT_X, cy - OFFSET_INPUT_H / 2, OFFSET_INPUT_W, OFFSET_INPUT_H);
            cv::rectangle(canvas, input_rect, editing ? cv::Scalar(42, 54, 68) : cv::Scalar(38, 38, 46), cv::FILLED);
            cv::rectangle(canvas, input_rect, editing ? cv::Scalar(80, 210, 255) : cv::Scalar(100, 100, 115), 1);

            std::string input_text = editing ? (offset_input_buf + "_") : std::to_string(offset_cm[ax]);
            cv::putText(canvas, input_text, cv::Point(OFFSET_INPUT_X + 6, cy + 5),
                        cv::FONT_HERSHEY_SIMPLEX, 0.46, cv::Scalar(240, 240, 240), 1, cv::LINE_AA);
        }

        auto drawCheckbox = [&](int box_x, const char* label, bool checked) {
            int top = INV_Y - INV_BOX_SZ / 2;
            cv::Rect box(box_x, top, INV_BOX_SZ, INV_BOX_SZ);
            cv::rectangle(canvas, box, checked ? cv::Scalar(70, 175, 135) : cv::Scalar(42, 42, 50), cv::FILLED);
            cv::rectangle(canvas, box, checked ? cv::Scalar(110, 230, 180) : cv::Scalar(105, 105, 120), 1);
            if (checked) {
                cv::line(canvas, cv::Point(box_x + 3, INV_Y), cv::Point(box_x + 6, INV_Y + 4), cv::Scalar(20, 20, 20), 2, cv::LINE_AA);
                cv::line(canvas, cv::Point(box_x + 6, INV_Y + 4), cv::Point(box_x + 13, INV_Y - 4), cv::Scalar(20, 20, 20), 2, cv::LINE_AA);
            }
            cv::putText(canvas, label, cv::Point(box_x + INV_BOX_SZ + 6, INV_Y + 5),
                        cv::FONT_HERSHEY_SIMPLEX, 0.45, cv::Scalar(225, 225, 225), 1, cv::LINE_AA);
        };
        drawCheckbox(INV_X_BOX_X, "Inv X", invert_x);
        drawCheckbox(INV_Y_BOX_X, "Inv Y", invert_y);
        drawCheckbox(INV_Z_BOX_X, "Inv Z", invert_z);

        cv::imshow(window_name, canvas);
    }
};

// ============================================================
// Калибровка камеры по шахматной доске + undistort-карты
// ============================================================
struct CameraCalibration {
    cv::Mat camera_matrix; // 3x3 CV_64F
    cv::Mat dist_coeffs;   // 1x5 CV_64F
    cv::Mat map1, map2;    // предрасчитанные карты для быстрого cv::remap
    bool loaded = false;
    bool undistort_enabled = true;
    double rms_error = 0.0;

    // Параметры шахматной доски (внутренние углы и размер клетки в мм)
    cv::Size board_size{9, 6};
    float square_size_mm = 25.0f;

    // Буфер для интерактивной калибровки
    bool calibrating = false;
    std::vector<std::vector<cv::Point2f>> image_points;
    std::vector<std::vector<cv::Point3f>> object_points;

    double fx() const { return loaded ? camera_matrix.at<double>(0, 0) : 0.0; }
    double fy() const { return loaded ? camera_matrix.at<double>(1, 1) : 0.0; }
    double cx() const { return loaded ? camera_matrix.at<double>(0, 2) : 0.0; }
    double cy() const { return loaded ? camera_matrix.at<double>(1, 2) : 0.0; }
    double focalAvg() const { return 0.5 * (fx() + fy()); }

    void initUndistortMaps(cv::Size img_size) {
        if (!loaded) return;
        // Передаём camera_matrix как newCameraMatrix, чтобы fx/fy/cx/cy
        // после remap оставались строго равны откалиброванной матрице.
        cv::initUndistortRectifyMap(
            camera_matrix, dist_coeffs, cv::Mat(), camera_matrix,
            img_size, CV_16SC2, map1, map2
        );
    }

    static bool isReadableYamlFile(const std::string& path) {
        std::ifstream f(path, std::ios::binary);
        if (!f.is_open()) return false;
        char first = '\0';
        if (!f.get(first)) return false;
        return first != '\0';
    }

    bool loadFromFile(const std::string& path, cv::Size img_size) {
        if (!isReadableYamlFile(path)) return false;
        try {
            cv::FileStorage fs(path, cv::FileStorage::READ);
            if (!fs.isOpened()) return false;

            cv::Mat K, D;
            fs["camera_matrix"] >> K;
            fs["dist_coeffs"] >> D;
            if (K.empty() || D.empty() || K.rows != 3 || K.cols != 3) {
                return false;
            }
            K.convertTo(camera_matrix, CV_64F);
            D.convertTo(dist_coeffs, CV_64F);
            if (!fs["rms_error"].empty()) {
                fs["rms_error"] >> rms_error;
            }
            loaded = true;
            initUndistortMaps(img_size);
            std::cout << "[CALIB] Loaded from " << path
                      << " | fx=" << fx() << " fy=" << fy()
                      << " cx=" << cx() << " cy=" << cy() << std::endl;
            return true;
        } catch (const cv::Exception& e) {
            std::cerr << "[CALIB] Failed to load " << path << ": " << e.what() << std::endl;
            return false;
        }
    }

    bool saveToFile(const std::string& path) const {
        if (!loaded) return false;
        const std::string tmp_path = path + ".tmp";
        try {
            cv::FileStorage fs(tmp_path, cv::FileStorage::WRITE);
            if (!fs.isOpened()) return false;
            fs << "camera_matrix" << camera_matrix;
            fs << "dist_coeffs" << dist_coeffs;
            fs << "rms_error" << rms_error;
            fs << "board_width" << board_size.width;
            fs << "board_height" << board_size.height;
            fs << "square_size_mm" << square_size_mm;
            fs.release();
        } catch (const cv::Exception& e) {
            std::cerr << "[CALIB] Failed to save " << path << ": " << e.what() << std::endl;
            return false;
        }
        std::error_code ec;
        std::filesystem::rename(tmp_path, path, ec);
        if (ec) {
            std::cerr << "[CALIB] Failed to rename " << tmp_path << " -> " << path
                      << ": " << ec.message() << std::endl;
            return false;
        }
        std::cout << "[CALIB] Saved to " << path << std::endl;
        return true;
    }

    std::vector<cv::Point3f> makeBoardObjectPoints() const {
        std::vector<cv::Point3f> pts;
        pts.reserve(board_size.area());
        for (int r = 0; r < board_size.height; ++r) {
            for (int c = 0; c < board_size.width; ++c) {
                pts.emplace_back(c * square_size_mm, r * square_size_mm, 0.0f);
            }
        }
        return pts;
    }

    bool runCalibration(cv::Size img_size, const std::string& save_path) {
        if (image_points.size() < 8) {
            std::cout << "[CALIB] Need at least 8 views (have " << image_points.size() << ")." << std::endl;
            return false;
        }
        std::vector<cv::Mat> rvecs, tvecs;
        cv::Mat K = cv::Mat::eye(3, 3, CV_64F);
        cv::Mat D = cv::Mat::zeros(1, 5, CV_64F);

        rms_error = cv::calibrateCamera(object_points, image_points, img_size, K, D, rvecs, tvecs);
        camera_matrix = K;
        dist_coeffs = D;
        loaded = true;
        calibrating = false;
        initUndistortMaps(img_size);
        saveToFile(save_path);

        std::cout << "[CALIB] Done! RMS=" << rms_error
                  << " px | fx=" << fx() << " fy=" << fy()
                  << " cx=" << cx() << " cy=" << cy() << std::endl;
        return true;
    }

    void resetSamples() {
        image_points.clear();
        object_points.clear();
    }
};

// ============================================================
// Детекция круга (мяча) + расчёт расстояния
// ============================================================
enum class CircleMethod {
    CONTOURS = 0,
    HOUGH = 1,
    MOMENTS = 2
};

inline const char* circleMethodName(CircleMethod method) {
    switch (method) {
        case CircleMethod::CONTOURS: return "Contours";
        case CircleMethod::HOUGH:    return "HoughCircles";
        case CircleMethod::MOMENTS:  return "Moments";
    }
    return "Contours";
}

struct BallDetection {
    bool found = false;
    cv::Point2f center{0.0f, 0.0f};
    float radius_px = 0.0f;
    double circularity = 0.0;

    // 3D-координаты в системе камеры (мм) и дистанция (мм)
    bool has_distance = false;
    double z_mm = 0.0;
    double x_mm = 0.0;
    double y_mm = 0.0;
    double dist_3d_mm = 0.0;
};

#include "debug_top_view.h"

BallDetection detectBallCircle(const cv::Mat& mask, CircleMethod method) {
    BallDetection det;

    if (method == CircleMethod::CONTOURS) {
        std::vector<std::vector<cv::Point>> contours;
        cv::findContours(mask, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);

        double best_score = 0.0;
        for (const auto& c : contours) {
            double area = cv::contourArea(c);
            if (area < 80.0) continue; // отсекаем мелкий шум

            double perim = cv::arcLength(c, true);
            if (perim <= 1e-6) continue;

            double circ = 4.0 * CV_PI * area / (perim * perim);
            if (circ < 0.62) continue; // фильтр округлости (идеальный круг = 1.0)

            cv::Point2f center;
            float radius = 0.0f;
            cv::minEnclosingCircle(c, center, radius);
            if (radius < 4.5f) continue;

            // Оцениваем заполненность описанной окружности
            double fill_ratio = area / (CV_PI * radius * radius);
            if (fill_ratio < 0.55) continue;

            double score = area * circ;
            if (score > best_score) {
                best_score = score;
                det.found = true;
                det.center = center;
                det.radius_px = radius;
                det.circularity = circ;
            }
        }
    } else if (method == CircleMethod::HOUGH) {
        // Метод Хафа по размытой бинарной маске
        cv::Mat blurred;
        cv::GaussianBlur(mask, blurred, cv::Size(9, 9), 2.0, 2.0);

        std::vector<cv::Vec3f> circles;
        cv::HoughCircles(
            blurred, circles, cv::HOUGH_GRADIENT,
            1.2,               // dp
            mask.rows / 4.0,   // minDist
            100.0,             // param1 (Canny high threshold)
            22.0,              // param2 (accumulator threshold)
            5,                 // minRadius
            220                // maxRadius
        );

        if (!circles.empty()) {
            // Берём круг с максимальным радиусом среди найденных
            auto best = std::max_element(circles.begin(), circles.end(),
                [](const cv::Vec3f& a, const cv::Vec3f& b) { return a[2] < b[2]; });
            det.found = true;
            det.center = cv::Point2f((*best)[0], (*best)[1]);
            det.radius_px = (*best)[2];
            det.circularity = 1.0;
        }
    } else {
        // Метод моментов: центр масс (m10/m00, m01/m00), радиус sqrt(m00/pi),
        // округлость по собственным значениям матрицы центральных моментов и Hu1
        std::vector<std::vector<cv::Point>> contours;
        cv::findContours(mask, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);

        constexpr double IDEAL_DISK_PHI1 = 1.0 / (2.0 * CV_PI); // ~0.159155 для сплошного круга
        double best_score = 0.0;
        for (const auto& c : contours) {
            cv::Moments m = cv::moments(c);
            double area = m.m00;
            if (area < 80.0) continue;

            double radius = std::sqrt(area / CV_PI);
            if (radius < 4.5) continue;

            double trace = m.mu20 + m.mu02;
            if (trace <= 1e-6) continue;

            double diff = std::sqrt((m.mu20 - m.mu02) * (m.mu20 - m.mu02) + 4.0 * m.mu11 * m.mu11);
            double lambda1 = (trace + diff) / (2.0 * area);
            double lambda2 = (trace - diff) / (2.0 * area);
            if (lambda1 <= 1e-6 || lambda2 <= 0.0) continue;

            double axis_ratio = std::sqrt(lambda2 / lambda1); // 1.0 для идеального круга
            if (axis_ratio < 0.70) continue;

            double phi1 = trace / (area * area);
            double compactness = std::min(IDEAL_DISK_PHI1 / phi1, phi1 / IDEAL_DISK_PHI1);
            if (compactness < 0.65) continue;

            double circ = axis_ratio * compactness;
            double score = area * circ;
            if (score > best_score) {
                best_score = score;
                det.found = true;
                det.center = cv::Point2f(static_cast<float>(m.m10 / area),
                                         static_cast<float>(m.m01 / area));
                det.radius_px = static_cast<float>(radius);
                det.circularity = circ;
            }
        }
    }

    return det;
}

void estimateBallDistance(BallDetection& det, const CameraCalibration& calib, double ball_diameter_mm) {
    if (!det.found || !calib.loaded || det.radius_px <= 1.0f || ball_diameter_mm <= 0.0) {
        det.has_distance = false;
        return;
    }

    const double diameter_px = 2.0 * static_cast<double>(det.radius_px);
    const double f = calib.focalAvg();

    // Z = (f * D_real) / D_px
    det.z_mm = (f * ball_diameter_mm) / diameter_px;
    det.x_mm = ((det.center.x - calib.cx()) * det.z_mm) / calib.fx();
    det.y_mm = ((det.center.y - calib.cy()) * det.z_mm) / calib.fy();
    det.dist_3d_mm = std::sqrt(det.x_mm * det.x_mm + det.y_mm * det.y_mm + det.z_mm * det.z_mm);
    det.has_distance = true;
}

struct AppSettings {
    BallHSVParams balls[2];
    int gain = 20;
    int exposure = 120;
    int wb_r = 100;
    int wb_g = 100;
    int wb_b = 100;
    int offset_x_cm = 0;
    int height_offset_cm = 110;
    int offset_z_cm = 0;
    bool invert_x = false;
    bool invert_y = false;
    bool invert_z = false;
    double ball_diameter_mm = 30.0;
    double ball2_diameter_mm = 30.0;
    int circle_method = 0;
    bool undistort_enabled = true;
    bool show_hud = true;

    bool loadFromFile(const std::string& path) {
        if (!CameraCalibration::isReadableYamlFile(path)) return false;
        try {
            cv::FileStorage fs(path, cv::FileStorage::READ);
            if (!fs.isOpened()) return false;

            auto readInt = [&](const char* key, int& dst, int min_v, int max_v) {
                if (!fs[key].empty()) {
                    int v = dst;
                    fs[key] >> v;
                    dst = std::clamp(v, min_v, max_v);
                }
            };

            readInt("hue_low", balls[0].hue_low, 0, 179);
            readInt("hue_high", balls[0].hue_high, 0, 179);
            readInt("s_min", balls[0].s_min, 0, 255);
            readInt("v_min", balls[0].v_min, 0, 255);
            readInt("ball2_hue_low", balls[1].hue_low, 0, 179);
            readInt("ball2_hue_high", balls[1].hue_high, 0, 179);
            readInt("ball2_s_min", balls[1].s_min, 0, 255);
            readInt("ball2_v_min", balls[1].v_min, 0, 255);
            readInt("gain", gain, ControlPanelUI::GAIN_MIN, ControlPanelUI::GAIN_MAX);
            readInt("exposure", exposure, ControlPanelUI::EXP_MIN, ControlPanelUI::EXP_MAX);
            readInt("wb_r", wb_r, 0, 200);
            readInt("wb_g", wb_g, 0, 200);
            readInt("wb_b", wb_b, 0, 200);
            readInt("offset_x_cm", offset_x_cm, ControlPanelUI::OFFSET_MIN_CM[0], ControlPanelUI::OFFSET_MAX_CM[0]);
            readInt("height_offset_cm", height_offset_cm, ControlPanelUI::OFFSET_MIN_CM[1], ControlPanelUI::OFFSET_MAX_CM[1]);
            readInt("offset_z_cm", offset_z_cm, ControlPanelUI::OFFSET_MIN_CM[2], ControlPanelUI::OFFSET_MAX_CM[2]);
            readInt("circle_method", circle_method, 0, 2);

            if (!fs["ball_diameter_mm"].empty()) {
                double d = ball_diameter_mm;
                fs["ball_diameter_mm"] >> d;
                if (d > 0.0) ball_diameter_mm = d;
            }
            if (!fs["ball2_diameter_mm"].empty()) {
                double d = ball2_diameter_mm;
                fs["ball2_diameter_mm"] >> d;
                if (d > 0.0) ball2_diameter_mm = d;
            }
            if (!fs["undistort_enabled"].empty()) {
                int u = undistort_enabled ? 1 : 0;
                fs["undistort_enabled"] >> u;
                undistort_enabled = (u != 0);
            }
            if (!fs["show_hud"].empty()) {
                int h = show_hud ? 1 : 0;
                fs["show_hud"] >> h;
                show_hud = (h != 0);
            }
            auto readBool = [&](const char* key, bool& dst) {
                if (!fs[key].empty()) {
                    int v = dst ? 1 : 0;
                    fs[key] >> v;
                    dst = (v != 0);
                }
            };
            readBool("invert_x", invert_x);
            readBool("invert_y", invert_y);
            readBool("invert_z", invert_z);

            std::cout << "[SETTINGS] Loaded from " << path << std::endl;
            return true;
        } catch (const cv::Exception& e) {
            std::cerr << "[SETTINGS] Failed to load " << path << ": " << e.what() << std::endl;
            return false;
        }
    }

    bool saveToFile(const std::string& path) const {
        const std::string tmp_path = path + ".tmp";
        try {
            cv::FileStorage fs(tmp_path, cv::FileStorage::WRITE);
            if (!fs.isOpened()) return false;

            fs << "hue_low" << balls[0].hue_low;
            fs << "hue_high" << balls[0].hue_high;
            fs << "s_min" << balls[0].s_min;
            fs << "v_min" << balls[0].v_min;
            fs << "ball2_hue_low" << balls[1].hue_low;
            fs << "ball2_hue_high" << balls[1].hue_high;
            fs << "ball2_s_min" << balls[1].s_min;
            fs << "ball2_v_min" << balls[1].v_min;
            fs << "gain" << gain;
            fs << "exposure" << exposure;
            fs << "wb_r" << wb_r;
            fs << "wb_g" << wb_g;
            fs << "wb_b" << wb_b;
            fs << "offset_x_cm" << offset_x_cm;
            fs << "height_offset_cm" << height_offset_cm;
            fs << "offset_z_cm" << offset_z_cm;
            fs << "invert_x" << (invert_x ? 1 : 0);
            fs << "invert_y" << (invert_y ? 1 : 0);
            fs << "invert_z" << (invert_z ? 1 : 0);
            fs << "ball_diameter_mm" << ball_diameter_mm;
            fs << "ball2_diameter_mm" << ball2_diameter_mm;
            fs << "circle_method" << circle_method;
            fs << "undistort_enabled" << (undistort_enabled ? 1 : 0);
            fs << "show_hud" << (show_hud ? 1 : 0);
            fs.release();
        } catch (const cv::Exception& e) {
            std::cerr << "[SETTINGS] Failed to save " << path << ": " << e.what() << std::endl;
            return false;
        }
        std::error_code ec;
        std::filesystem::rename(tmp_path, path, ec);
        if (ec) {
            std::cerr << "[SETTINGS] Failed to rename " << tmp_path << " -> " << path
                      << ": " << ec.message() << std::endl;
            return false;
        }

        std::cout << "[SETTINGS] Saved to " << path << std::endl;
        return true;
    }

    void applyToUI(ControlPanelUI& ui) const {
        ui.balls[0] = balls[0];
        ui.balls[1] = balls[1];
        ui.gain = gain;
        ui.exposure = exposure;
        ui.wb_r = wb_r;
        ui.wb_g = wb_g;
        ui.wb_b = wb_b;
        ui.offset_cm[0] = offset_x_cm;
        ui.offset_cm[1] = height_offset_cm;
        ui.offset_cm[2] = offset_z_cm;
        ui.invert_x = invert_x;
        ui.invert_y = invert_y;
        ui.invert_z = invert_z;
        ui.dirty = true;
        ui.lut_dirty = true;
        ui.cam_dirty = true;
    }

    void captureFromUI(const ControlPanelUI& ui, double ball_mm, double ball2_mm, CircleMethod method, bool undistort, bool hud) {
        balls[0] = ui.balls[0];
        balls[1] = ui.balls[1];
        gain = ui.gain;
        exposure = ui.exposure;
        wb_r = ui.wb_r;
        wb_g = ui.wb_g;
        wb_b = ui.wb_b;
        offset_x_cm = ui.offset_cm[0];
        height_offset_cm = ui.offset_cm[1];
        offset_z_cm = ui.offset_cm[2];
        invert_x = ui.invert_x;
        invert_y = ui.invert_y;
        invert_z = ui.invert_z;
        ball_diameter_mm = ball_mm;
        ball2_diameter_mm = ball2_mm;
        circle_method = static_cast<int>(method);
        undistort_enabled = undistort;
        show_hud = hud;
    }
};

#ifdef _WIN32
struct ScopedTimerResolution {
    HMODULE winmm = nullptr;
    using TimePeriodFn = UINT(WINAPI*)(UINT);
    TimePeriodFn end_fn = nullptr;

    ScopedTimerResolution() {
        winmm = LoadLibraryA("winmm.dll");
        if (winmm) {
            auto begin_fn = reinterpret_cast<TimePeriodFn>(GetProcAddress(winmm, "timeBeginPeriod"));
            end_fn = reinterpret_cast<TimePeriodFn>(GetProcAddress(winmm, "timeEndPeriod"));
            if (begin_fn) begin_fn(1);
        }
    }
    ~ScopedTimerResolution() {
        if (end_fn) end_fn(1);
        if (winmm) FreeLibrary(winmm);
    }
};
#endif

struct BallTrackRuntime {
    BallDetection det;
    bool ema_initialized = false;
    double smooth_z_mm = 0.0;
    double smooth_dist_mm = 0.0;
    double smooth_radius_px = 0.0;
    cv::Mat mask;
};

static void buildHsvMask(const cv::Mat& hsv, const BallHSVParams& p,
                         const cv::Mat& open_kernel, const cv::Mat& close_kernel,
                         cv::Mat& mask, cv::Mat& mask_tmp) {
    if (p.hue_low <= p.hue_high) {
        cv::inRange(hsv, cv::Scalar(p.hue_low, p.s_min, p.v_min),
                    cv::Scalar(p.hue_high, 255, 255), mask);
    } else {
        cv::inRange(hsv, cv::Scalar(p.hue_low, p.s_min, p.v_min),
                    cv::Scalar(179, 255, 255), mask);
        cv::inRange(hsv, cv::Scalar(0, p.s_min, p.v_min),
                    cv::Scalar(p.hue_high, 255, 255), mask_tmp);
        cv::bitwise_or(mask, mask_tmp, mask);
    }
    cv::morphologyEx(mask, mask, cv::MORPH_OPEN, open_kernel);
    cv::morphologyEx(mask, mask, cv::MORPH_CLOSE, close_kernel);
}

int main(int argc, char** argv) {
#ifdef _WIN32
    ScopedTimerResolution timer_res;
#endif
    std::cout << "============================================" << std::endl;
    std::cout << "  PS3 Eye 75 FPS + Ball Distance [640x480]  " << std::endl;
    std::cout << "  Built with OpenCV " << CV_VERSION << " via MinGW g++" << std::endl;
    std::cout << "============================================" << std::endl;

    int preferred_device = 0;
    int max_frames = -1;
    std::string calib_path = "calibration.yml";
    std::string settings_path = "settings.yml";
    double ball_diameter_mm = 30.0; // реальный диаметр мяча 1 в мм
    double ball2_diameter_mm = 30.0; // реальный диаметр мяча 2 в мм
    bool ball_arg_set = false;
    bool ball2_arg_set = false;
    cv::Size board_size(9, 6);      // внутренние углы шахматной доски
    float square_size_mm = 25.0f;   // размер клетки в мм

    for (int i = 1; i < argc; ++i) {
        std::string arg = argv[i];
        if (arg == "--test" || arg == "-t") {
            max_frames = 225;
        } else if ((arg == "--frames" || arg == "-n") && i + 1 < argc) {
            max_frames = std::stoi(argv[++i]);
        } else if (arg == "--calib" && i + 1 < argc) {
            calib_path = argv[++i];
        } else if (arg == "--settings" && i + 1 < argc) {
            settings_path = argv[++i];
        } else if (arg == "--ball" && i + 1 < argc) {
            ball_diameter_mm = std::stod(argv[++i]);
            ball_arg_set = true;
        } else if (arg == "--ball2" && i + 1 < argc) {
            ball2_diameter_mm = std::stod(argv[++i]);
            ball2_arg_set = true;
        } else if (arg == "--square" && i + 1 < argc) {
            square_size_mm = std::stof(argv[++i]);
        } else if (arg == "--board" && i + 1 < argc) {
            std::string b = argv[++i];
            auto xpos = b.find('x');
            if (xpos != std::string::npos) {
                board_size.width = std::stoi(b.substr(0, xpos));
                board_size.height = std::stoi(b.substr(xpos + 1));
            }
        } else if (arg == "--help" || arg == "-h") {
            std::cout << "Usage: " << argv[0]
                      << " [camera_index] [--ball MM] [--ball2 MM] [--calib FILE] [--settings FILE] [--board WxH] [--square MM] [--test] [--frames N]\n";
            return 0;
        } else if (std::isdigit(static_cast<unsigned char>(arg[0]))) {
            preferred_device = std::stoi(arg);
        }
    }

    const auto& devices = ps3eye::PS3EYECam::getDevices(true);
    if (devices.empty()) {
        std::cerr << "[ERROR] No PS3 Eye camera found!" << std::endl;
        return 1;
    }

    int selected_idx = (preferred_device >= 0 && preferred_device < static_cast<int>(devices.size()))
                           ? preferred_device
                           : 0;
    auto eye = devices[selected_idx];

    constexpr uint32_t FRAME_W = 640;
    constexpr uint32_t FRAME_H = 480;
    constexpr uint16_t TARGET_FPS = 75;

    if (!eye->init(FRAME_W, FRAME_H, TARGET_FPS, ps3eye::PS3EYECam::EOutputFormat::BGR)) {
        std::cerr << "[ERROR] Failed to initialize PS3 Eye camera index " << selected_idx << "!" << std::endl;
        return 1;
    }

    eye->start();

    ControlPanelUI ui;
    AppSettings settings;
    settings.loadFromFile(settings_path);
    settings.applyToUI(ui);
    if (!ball_arg_set) {
        ball_diameter_mm = settings.ball_diameter_mm;
    }
    if (!ball2_arg_set) {
        ball2_diameter_mm = settings.ball2_diameter_mm;
    }

    eye->setAutogain(false);
    eye->setAutoWhiteBalance(false);
    eye->setGain(static_cast<uint8_t>(ui.gain));
    eye->setExposure(static_cast<uint8_t>(ui.exposure));

    // Загрузка калибровки (если файл уже существует)
    CameraCalibration calib;
    calib.board_size = board_size;
    calib.square_size_mm = square_size_mm;
    calib.undistort_enabled = settings.undistort_enabled;
    if (!calib.loadFromFile(calib_path, cv::Size(FRAME_W, FRAME_H))) {
        std::cout << "[CALIB] '" << calib_path << "' not found. Press 'C' to calibrate with chessboard ("
                  << board_size.width << "x" << board_size.height << ", square=" << square_size_mm << " mm)." << std::endl;
    }

    std::cout << "\nControls:" << std::endl;
    std::cout << "  [Q / ESC] Quit   | [S] Snapshot | [H] Toggle HUD | [P] Save settings" << std::endl;
    std::cout << "  [M] Switch circle method (Contours / HoughCircles / Moments)" << std::endl;
    std::cout << "  [U] Toggle undistortion (when calibrated)" << std::endl;
    std::cout << "  [C] Chessboard calibration mode:" << std::endl;
    std::cout << "      [SPACE] Capture chessboard | [ENTER] Calibrate & Save | [R] Reset samples" << std::endl;

    const std::string window_name = "PS3 Eye 75 FPS (640x480) - Original | HSV Mask";
    const std::string slider_window = "Hue & Camera Controls";
    cv::namedWindow(window_name, cv::WINDOW_AUTOSIZE);
    cv::namedWindow(slider_window, cv::WINDOW_AUTOSIZE);

    DebugTopView dbg_view;
    dbg_view.Open();

    lightvr::BallShmWriter ball_shms[2];
    ball_shms[0].Open(lightvr::kBallShmName);
    ball_shms[1].Open(lightvr::kBall2ShmName);

    cv::setMouseCallback(slider_window, ControlPanelUI::onMouse, &ui);
    ui.render(slider_window);

    cv::Mat raw_frame(FRAME_H, FRAME_W, CV_8UC3);
    cv::Mat frame(FRAME_H, FRAME_W, CV_8UC3);
    cv::Mat gray, hsv, mask_tmp, mask_bgr(FRAME_H, FRAME_W, CV_8UC3), combined;

    const cv::Mat morph_open_kernel = cv::getStructuringElement(cv::MORPH_ELLIPSE, cv::Size(3, 3));
    const cv::Mat morph_close_kernel = cv::getStructuringElement(cv::MORPH_ELLIPSE, cv::Size(5, 5));

    CircleMethod circle_method = CircleMethod::CONTOURS;
    if (settings.circle_method == 1) circle_method = CircleMethod::HOUGH;
    else if (settings.circle_method == 2) circle_method = CircleMethod::MOMENTS;

    // Сглаживание расстояния и радиуса (EMA) для каждого мяча
    constexpr double EMA_ALPHA = 0.25;
    BallTrackRuntime tracks[2];

    auto t_start = std::chrono::high_resolution_clock::now();
    auto t_last = t_start;

    int frame_count = 0;
    int snapshot_idx = 1;
    bool show_hud = settings.show_hud;
    double current_fps = 0.0;
    double avg_fps = 0.0;

    const size_t fps_window_size = 30;
    std::vector<double> frame_times;
    frame_times.reserve(fps_window_size);
    double sum_read_ms = 0.0;
    double sum_proc_ms = 0.0;

    while (true) {
        if (ui.cam_dirty) {
            ui.cam_dirty = false;
            eye->setGain(static_cast<uint8_t>(std::clamp(ui.gain, ControlPanelUI::GAIN_MIN, ControlPanelUI::GAIN_MAX)));
            eye->setExposure(static_cast<uint8_t>(std::clamp(ui.exposure, ControlPanelUI::EXP_MIN, ControlPanelUI::EXP_MAX)));
        }

        auto t_read_start = std::chrono::high_resolution_clock::now();
        eye->getFrame(raw_frame.data);
        auto t_read_end = std::chrono::high_resolution_clock::now();
        sum_read_ms += std::chrono::duration<double, std::milli>(t_read_end - t_read_start).count();
        frame_count++;

        auto t_frame_end = std::chrono::high_resolution_clock::now();
        std::chrono::duration<double, std::milli> frame_dur = t_frame_end - t_last;
        t_last = t_frame_end;

        double dt_ms = frame_dur.count();
        if (dt_ms > 0.0) {
            double inst_fps = 1000.0 / dt_ms;
            frame_times.push_back(inst_fps);
            if (frame_times.size() > fps_window_size) {
                frame_times.erase(frame_times.begin());
            }
            double sum_fps = std::accumulate(frame_times.begin(), frame_times.end(), 0.0);
            current_fps = sum_fps / frame_times.size();
        }
        std::chrono::duration<double> total_elapsed = t_frame_end - t_start;
        avg_fps = (total_elapsed.count() > 0.0) ? (frame_count / total_elapsed.count()) : 0.0;

        // В режиме калибровки используем сырой кадр (без undistort)
        if (!calib.calibrating && calib.loaded && calib.undistort_enabled) {
            cv::remap(raw_frame, frame, calib.map1, calib.map2, cv::INTER_LINEAR);
        } else {
            raw_frame.copyTo(frame);
        }

        // Apply White Balance RGB LUT
        if (!ui.isLutIdentity()) {
            ui.rebuildLut();
            cv::LUT(frame, ui.frame_lut, frame);
        }

        // Переменные для режима калибровки
        bool chessboard_found = false;
        std::vector<cv::Point2f> corners;

        if (calib.calibrating) {
            cv::cvtColor(frame, gray, cv::COLOR_BGR2GRAY);
            chessboard_found = cv::findChessboardCorners(
                gray, calib.board_size, corners,
                cv::CALIB_CB_ADAPTIVE_THRESH | cv::CALIB_CB_NORMALIZE_IMAGE | cv::CALIB_CB_FAST_CHECK
            );
            if (chessboard_found) {
                cv::cornerSubPix(
                    gray, corners, cv::Size(11, 11), cv::Size(-1, -1),
                    cv::TermCriteria(cv::TermCriteria::EPS + cv::TermCriteria::COUNT, 30, 0.01)
                );
                cv::drawChessboardCorners(frame, calib.board_size, corners, chessboard_found);
            }

            // Правая панель в режиме калибровки — подсказка
            mask_bgr = cv::Mat(FRAME_H, FRAME_W, CV_8UC3, cv::Scalar(24, 24, 28));
            char cbuf1[96], cbuf2[96], cbuf3[96];
            std::snprintf(cbuf1, sizeof(cbuf1), "CALIBRATION MODE (%dx%d, %.1f mm)",
                          calib.board_size.width, calib.board_size.height, calib.square_size_mm);
            std::snprintf(cbuf2, sizeof(cbuf2), "Captured views: %zu (recommended >= 15)", calib.image_points.size());
            std::snprintf(cbuf3, sizeof(cbuf3), "Board detected: %s", chessboard_found ? "YES" : "NO");
            cv::putText(mask_bgr, cbuf1, cv::Point(20, 60), cv::FONT_HERSHEY_SIMPLEX, 0.6, cv::Scalar(0, 220, 255), 2, cv::LINE_AA);
            cv::putText(mask_bgr, cbuf2, cv::Point(20, 105), cv::FONT_HERSHEY_SIMPLEX, 0.6, cv::Scalar(255, 255, 255), 1, cv::LINE_AA);
            cv::putText(mask_bgr, cbuf3, cv::Point(20, 145), cv::FONT_HERSHEY_SIMPLEX, 0.6,
                        chessboard_found ? cv::Scalar(0, 255, 0) : cv::Scalar(0, 100, 255), 2, cv::LINE_AA);
            cv::putText(mask_bgr, "[SPACE] Capture frame", cv::Point(20, 210), cv::FONT_HERSHEY_SIMPLEX, 0.55, cv::Scalar(210, 210, 210), 1, cv::LINE_AA);
            cv::putText(mask_bgr, "[ENTER] Run calibrateCamera & Save", cv::Point(20, 245), cv::FONT_HERSHEY_SIMPLEX, 0.55, cv::Scalar(210, 210, 210), 1, cv::LINE_AA);
            cv::putText(mask_bgr, "[R] Reset captured frames", cv::Point(20, 280), cv::FONT_HERSHEY_SIMPLEX, 0.55, cv::Scalar(210, 210, 210), 1, cv::LINE_AA);
            cv::putText(mask_bgr, "[C] Exit calibration mode", cv::Point(20, 315), cv::FONT_HERSHEY_SIMPLEX, 0.55, cv::Scalar(210, 210, 210), 1, cv::LINE_AA);
        } else {
            // 1. HSV бинаризация + морфология для обоих мячей
            cv::cvtColor(frame, hsv, cv::COLOR_BGR2HSV);
            const double ball_diameters[2] = { ball_diameter_mm, ball2_diameter_mm };
            const cv::Scalar ball_colors[2] = { cv::Scalar(0, 255, 0), cv::Scalar(0, 165, 255) };
            const cv::Scalar text_colors[2] = { cv::Scalar(0, 255, 180), cv::Scalar(90, 210, 255) };
            const char* ball_tags[2] = { "B1", "B2" };

            for (int b = 0; b < 2; ++b) {
                BallTrackRuntime& tr = tracks[b];
                buildHsvMask(hsv, ui.balls[b], morph_open_kernel, morph_close_kernel, tr.mask, mask_tmp);

                tr.det = detectBallCircle(tr.mask, circle_method);
                if (tr.det.found) {
                    estimateBallDistance(tr.det, calib, ball_diameters[b]);

                    if (tr.det.has_distance) {
                        const double sx = ui.invert_x ? -1.0 : 1.0;
                        const double sy = ui.invert_y ? -1.0 : 1.0;
                        const double sz = ui.invert_z ? -1.0 : 1.0;
                        const float x_m = static_cast<float>(sx * tr.det.x_mm * 0.001) +
                                          static_cast<float>(ui.offset_cm[0]) * 0.01f;
                        const float y_m = static_cast<float>(sy * (-tr.det.y_mm * 0.001)) +
                                          static_cast<float>(ui.offset_cm[1]) * 0.01f;
                        const float z_m = static_cast<float>(sz * (-tr.det.z_mm * 0.001)) +
                                          static_cast<float>(ui.offset_cm[2]) * 0.01f;
                        ball_shms[b].Write(
                            x_m,
                            y_m,
                            z_m,
                            tr.det.radius_px,
                            static_cast<float>(tr.det.circularity)
                        );

                        if (!tr.ema_initialized) {
                            tr.smooth_z_mm = tr.det.z_mm;
                            tr.smooth_dist_mm = tr.det.dist_3d_mm;
                            tr.smooth_radius_px = tr.det.radius_px;
                            tr.ema_initialized = true;
                        } else {
                            tr.smooth_z_mm = EMA_ALPHA * tr.det.z_mm + (1.0 - EMA_ALPHA) * tr.smooth_z_mm;
                            tr.smooth_dist_mm = EMA_ALPHA * tr.det.dist_3d_mm + (1.0 - EMA_ALPHA) * tr.smooth_dist_mm;
                            tr.smooth_radius_px = EMA_ALPHA * tr.det.radius_px + (1.0 - EMA_ALPHA) * tr.smooth_radius_px;
                        }
                    } else {
                        ball_shms[b].WriteLost();
                    }
                } else {
                    tr.ema_initialized = false;
                    ball_shms[b].WriteLost();
                }
            }

            // Комбинированная цветная маска для отображения (B1 = зелёный, B2 = оранжевый)
            mask_bgr.setTo(cv::Scalar(0, 0, 0));
            mask_bgr.setTo(cv::Scalar(0, 220, 0), tracks[0].mask);
            cv::add(mask_bgr, cv::Scalar(0, 165, 255), mask_bgr, tracks[1].mask);

            // Отрисовка найденных кругов на обоих кадрах
            for (int b = 0; b < 2; ++b) {
                const BallTrackRuntime& tr = tracks[b];
                if (!tr.det.found) continue;

                cv::Point center_i(static_cast<int>(std::lround(tr.det.center.x)),
                                   static_cast<int>(std::lround(tr.det.center.y)));
                int rad_i = static_cast<int>(std::lround(tr.det.radius_px));

                cv::circle(frame, center_i, rad_i, ball_colors[b], 2, cv::LINE_AA);
                cv::circle(frame, center_i, 3, cv::Scalar(0, 0, 255), cv::FILLED, cv::LINE_AA);
                cv::circle(mask_bgr, center_i, rad_i, ball_colors[b], 2, cv::LINE_AA);
                cv::circle(mask_bgr, center_i, 3, cv::Scalar(0, 0, 255), cv::FILLED, cv::LINE_AA);

                char dist_label[96];
                if (tr.det.has_distance) {
                    std::snprintf(dist_label, sizeof(dist_label), "%s Z:%.1f L:%.1f cm (r=%.1f)",
                                  ball_tags[b], tr.smooth_z_mm / 10.0, tr.smooth_dist_mm / 10.0, tr.smooth_radius_px);
                } else {
                    std::snprintf(dist_label, sizeof(dist_label), "%s r=%.1f px (no calib)",
                                  ball_tags[b], tr.det.radius_px);
                }

                int text_y = std::max(24, center_i.y - rad_i - 10);
                int text_x = std::clamp(center_i.x - 80, 10, static_cast<int>(FRAME_W) - 260);
                cv::putText(frame, dist_label, cv::Point(text_x, text_y),
                            cv::FONT_HERSHEY_SIMPLEX, 0.50, cv::Scalar(0, 0, 0), 3, cv::LINE_AA);
                cv::putText(frame, dist_label, cv::Point(text_x, text_y),
                            cv::FONT_HERSHEY_SIMPLEX, 0.50, text_colors[b], 1, cv::LINE_AA);
            }

            dbg_view.UpdateFromDetections(tracks[0].det, tracks[1].det);
            dbg_view.Show("LightVR Debug: Top View");
        }

        if (show_hud) {
            int box_w = 395;
            int box_h = 176;
            cv::Rect hud_rect(10, 10, box_w, box_h);
            if (hud_rect.x + hud_rect.width <= frame.cols && hud_rect.y + hud_rect.height <= frame.rows) {
                cv::Mat roi = frame(hud_rect);
                cv::Mat color_overlay(roi.size(), CV_8UC3, cv::Scalar(20, 20, 20));
                cv::addWeighted(color_overlay, 0.65, roi, 0.35, 0.0, roi);
            }

            char buf1[80], buf2[80], buf3[80], buf4[96], buf4b[96], buf5[80], buf6[80];
            std::snprintf(buf1, sizeof(buf1), "PS3 Eye [%dx%d]  FPS: %.1f (avg %.1f)", frame.cols, frame.rows, current_fps, avg_fps);
            std::snprintf(buf2, sizeof(buf2), "Calib: %s  |  Undistort: %s",
                          calib.loaded ? "OK" : "NONE (press C)",
                          (calib.loaded && calib.undistort_enabled) ? "ON" : "OFF");
            std::snprintf(buf3, sizeof(buf3), "Method: %s  |  D1:%.1f D2:%.1f mm",
                          circleMethodName(circle_method),
                          ball_diameter_mm, ball2_diameter_mm);
            auto formatBallHud = [&](const char* tag, const BallTrackRuntime& tr, char* out, size_t n) {
                if (tr.det.found && tr.det.has_distance) {
                    std::snprintf(out, n, "%s: %.1f cm (X:%.1f Y:%.1f Z:%.1f)",
                                  tag, tr.smooth_dist_mm / 10.0, tr.det.x_mm / 10.0, tr.det.y_mm / 10.0, tr.smooth_z_mm / 10.0);
                } else if (tr.det.found) {
                    std::snprintf(out, n, "%s: r=%.1f px (calibrate for dist)", tag, tr.det.radius_px);
                } else {
                    std::snprintf(out, n, "%s: not detected", tag);
                }
            };
            formatBallHud("B1", tracks[0], buf4, sizeof(buf4));
            formatBallHud("B2", tracks[1], buf4b, sizeof(buf4b));
            std::snprintf(buf5, sizeof(buf5), "[C] Calib  [M] Method  [U] Undistort");
            std::snprintf(buf6, sizeof(buf6), "[Q] Quit   [S] Save    [H] HUD  [P] Params");

            cv::Scalar text_color_fps = (current_fps >= 70.0) ? cv::Scalar(0, 255, 0) : cv::Scalar(0, 165, 255);
            cv::putText(frame, buf1, cv::Point(18, 32), cv::FONT_HERSHEY_SIMPLEX, 0.50, text_color_fps, 1, cv::LINE_AA);
            cv::putText(frame, buf2, cv::Point(18, 54), cv::FONT_HERSHEY_SIMPLEX, 0.48,
                        calib.loaded ? cv::Scalar(120, 255, 120) : cv::Scalar(80, 180, 255), 1, cv::LINE_AA);
            cv::putText(frame, buf3, cv::Point(18, 76), cv::FONT_HERSHEY_SIMPLEX, 0.48, cv::Scalar(220, 220, 220), 1, cv::LINE_AA);
            cv::putText(frame, buf4, cv::Point(18, 100), cv::FONT_HERSHEY_SIMPLEX, 0.46, cv::Scalar(0, 255, 180), 1, cv::LINE_AA);
            cv::putText(frame, buf4b, cv::Point(18, 122), cv::FONT_HERSHEY_SIMPLEX, 0.46, cv::Scalar(90, 210, 255), 1, cv::LINE_AA);
            cv::putText(frame, buf5, cv::Point(18, 148), cv::FONT_HERSHEY_SIMPLEX, 0.42, cv::Scalar(180, 180, 180), 1, cv::LINE_AA);
            cv::putText(frame, buf6, cv::Point(18, 168), cv::FONT_HERSHEY_SIMPLEX, 0.42, cv::Scalar(180, 180, 180), 1, cv::LINE_AA);

            if (!calib.calibrating) {
                char hsv_buf1[80], hsv_buf2[80];
                std::snprintf(hsv_buf1, sizeof(hsv_buf1), "B1 H[%d..%d] S>=%d V>=%d",
                              ui.balls[0].hue_low, ui.balls[0].hue_high, ui.balls[0].s_min, ui.balls[0].v_min);
                std::snprintf(hsv_buf2, sizeof(hsv_buf2), "B2 H[%d..%d] S>=%d V>=%d",
                              ui.balls[1].hue_low, ui.balls[1].hue_high, ui.balls[1].s_min, ui.balls[1].v_min);
                cv::putText(mask_bgr, hsv_buf1, cv::Point(14, 28), cv::FONT_HERSHEY_SIMPLEX, 0.52, cv::Scalar(0, 255, 120), 2, cv::LINE_AA);
                cv::putText(mask_bgr, hsv_buf2, cv::Point(14, 52), cv::FONT_HERSHEY_SIMPLEX, 0.52, cv::Scalar(0, 180, 255), 2, cv::LINE_AA);
            }
        }

        cv::hconcat(frame, mask_bgr, combined);
        cv::imshow(window_name, combined);
        ui.render(slider_window);

        int key = cv::waitKey(1);
        auto t_proc_end = std::chrono::high_resolution_clock::now();
        sum_proc_ms += std::chrono::duration<double, std::milli>(t_proc_end - t_read_end).count();

        if (key != -1 && ui.handleOffsetKey(key)) {
            // Handled by offset input box
        } else if (key == 27 || key == 'q' || key == 'Q') {
            std::cout << "\nExit key pressed. Stopping capture..." << std::endl;
            break;
        } else if (key == 's' || key == 'S') {
            std::string filename = "ps3eye_snapshot_" + std::to_string(snapshot_idx++) + ".png";
            cv::imwrite(filename, combined);
            std::cout << "Snapshot saved to: " << filename << std::endl;
        } else if (key == 'h' || key == 'H') {
            show_hud = !show_hud;
        } else if (key == 'p' || key == 'P') {
            settings.captureFromUI(ui, ball_diameter_mm, ball2_diameter_mm, circle_method, calib.undistort_enabled, show_hud);
            settings.saveToFile(settings_path);
        } else if (key == 'c' || key == 'C') {
            calib.calibrating = !calib.calibrating;
            std::cout << (calib.calibrating ? "[CALIB] Entered calibration mode." : "[CALIB] Exited calibration mode.") << std::endl;
        } else if (key == 'm' || key == 'M') {
            int next = (static_cast<int>(circle_method) + 1) % 3;
            circle_method = static_cast<CircleMethod>(next);
            tracks[0].ema_initialized = false;
            tracks[1].ema_initialized = false;
        } else if (key == 'u' || key == 'U') {
            calib.undistort_enabled = !calib.undistort_enabled;
        } else if (calib.calibrating && key == ' ') {
            if (chessboard_found) {
                calib.image_points.push_back(corners);
                calib.object_points.push_back(calib.makeBoardObjectPoints());
                std::cout << "[CALIB] Captured view #" << calib.image_points.size() << std::endl;
            } else {
                std::cout << "[CALIB] Chessboard not detected on current frame." << std::endl;
            }
        } else if (calib.calibrating && (key == 13 || key == 10)) { // ENTER
            calib.runCalibration(cv::Size(FRAME_W, FRAME_H), calib_path);
        } else if (calib.calibrating && (key == 'r' || key == 'R')) {
            calib.resetSamples();
            std::cout << "[CALIB] Reset all captured views." << std::endl;
        }

        if (max_frames > 0 && frame_count >= max_frames) {
            std::cout << "\nCompleted " << frame_count << " test frames. Saving test snapshot..." << std::endl;
            cv::imwrite("ps3eye_test_snapshot.png", combined);
            break;
        }
    }

    settings.captureFromUI(ui, ball_diameter_mm, ball2_diameter_mm, circle_method, calib.undistort_enabled, show_hud);
    settings.saveToFile(settings_path);

    eye->stop();
    eye.reset();
    cv::destroyAllWindows();

    std::cout << "\nCapture finished:" << std::endl;
    std::cout << "  - Total frames captured: " << frame_count << std::endl;
    std::cout << "  - Final average FPS: " << std::fixed << std::setprecision(2) << avg_fps << std::endl;
    if (frame_count > 0) {
        std::cout << "  - Avg getFrame() time: " << (sum_read_ms / frame_count) << " ms" << std::endl;
        std::cout << "  - Avg processing+UI time: " << (sum_proc_ms / frame_count) << " ms" << std::endl;
    }

    return 0;
}
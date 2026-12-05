#define WIN32_LEAN_AND_MEAN
#include <winsock2.h>
#include <ws2tcpip.h>
#include <windows.h>
#include <GL/gl.h>

#include "../include/udp_packet.h"

#include <atomic>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <iostream>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

// ============================================================================
// Control IDs
// ============================================================================
enum : int {
    IDC_LOG_EDIT     = 101,
    IDC_INPUT_EDIT   = 102,
    IDC_SEND_BTN     = 103,
    IDC_BTN_MODE6    = 104,
    IDC_BTN_MODE9    = 105,
    IDC_BTN_RAW      = 106,
    IDC_BTN_CAL_GYRO = 107,
    IDC_BTN_CAL_ACC  = 108,
    IDC_BTN_CAL_MAG  = 109,
    IDC_BTN_CAL_SHOW = 110,
    IDC_BTN_TARE     = 111,
    IDC_BTN_CLEAR    = 112,
    IDC_CHK_SHOW_Q   = 113,
    IDC_BTN_TX_UART  = 114,
    IDC_BTN_TX_WIFI  = 115
};

// ============================================================================
// Quaternion & Math Helpers
// ============================================================================
struct Quat {
    float w = 1.0f, x = 0.0f, y = 0.0f, z = 0.0f;
};

static Quat normalizeQuat(const Quat& q) {
    float n = std::sqrt(q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z);
    if (n < 1e-6f) return {1.0f, 0.0f, 0.0f, 0.0f};
    float inv = 1.0f / n;
    return {q.w * inv, q.x * inv, q.y * inv, q.z * inv};
}

static Quat conjQuat(const Quat& q) {
    return {q.w, -q.x, -q.y, -q.z};
}

static Quat mulQuat(const Quat& a, const Quat& b) {
    return {
        a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z,
        a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
        a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
        a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w
    };
}

static void quatToMatrix4x4(const Quat& q_in, float m[16]) {
    Quat q = normalizeQuat(q_in);
    float xx = q.x * q.x, yy = q.y * q.y, zz = q.z * q.z;
    float xy = q.x * q.y, xz = q.x * q.z, yz = q.y * q.z;
    float wx = q.w * q.x, wy = q.w * q.y, wz = q.w * q.z;

    m[0]  = 1.0f - 2.0f * (yy + zz);
    m[1]  = 2.0f * (xy + wz);
    m[2]  = 2.0f * (xz - wy);
    m[3]  = 0.0f;

    m[4]  = 2.0f * (xy - wz);
    m[5]  = 1.0f - 2.0f * (xx + zz);
    m[6]  = 2.0f * (yz + wx);
    m[7]  = 0.0f;

    m[8]  = 2.0f * (xz + wy);
    m[9]  = 2.0f * (yz - wx);
    m[10] = 1.0f - 2.0f * (xx + yy);
    m[11] = 0.0f;

    m[12] = 0.0f;
    m[13] = 0.0f;
    m[14] = 0.0f;
    m[15] = 1.0f;
}

static void setPerspective(float fovDeg, float aspect, float zNear, float zFar) {
    constexpr float PI = 3.14159265358979323846f;
    float fH = std::tan(fovDeg * 0.5f * PI / 180.0f) * zNear;
    float fW = fH * aspect;
    glFrustum(-fW, fW, -fH, fH, zNear, zFar);
}

// ============================================================================
// Serial Port Enumeration & Reader/Writer Thread
// ============================================================================
static std::vector<std::string> listSerialPorts() {
    std::vector<std::string> ports;
    HKEY hKey;
    if (RegOpenKeyExA(HKEY_LOCAL_MACHINE, "HARDWARE\\DEVICEMAP\\SERIALCOMM", 0, KEY_READ, &hKey) == ERROR_SUCCESS) {
        char valueName[256];
        char data[256];
        DWORD idx = 0;
        while (true) {
            DWORD nameLen = sizeof(valueName);
            DWORD dataLen = sizeof(data);
            DWORD type = 0;
            LONG res = RegEnumValueA(hKey, idx++, valueName, &nameLen, nullptr, &type,
                                     reinterpret_cast<LPBYTE>(data), &dataLen);
            if (res != ERROR_SUCCESS) break;
            if (type == REG_SZ && dataLen > 0) {
                ports.emplace_back(data);
            }
        }
        RegCloseKey(hKey);
    }
    return ports;
}

static HANDLE openSerialPort(const std::string& portName, DWORD baudRate) {
    std::string fullPath = "\\\\.\\" + portName;
    HANDLE hSerial = CreateFileA(fullPath.c_str(), GENERIC_READ | GENERIC_WRITE,
                                 0, nullptr, OPEN_EXISTING, FILE_ATTRIBUTE_NORMAL, nullptr);
    if (hSerial == INVALID_HANDLE_VALUE) {
        return INVALID_HANDLE_VALUE;
    }

    DCB dcb{};
    dcb.DCBlength = sizeof(dcb);
    if (!GetCommState(hSerial, &dcb)) {
        CloseHandle(hSerial);
        return INVALID_HANDLE_VALUE;
    }

    dcb.BaudRate = baudRate;
    dcb.ByteSize = 8;
    dcb.StopBits = ONESTOPBIT;
    dcb.Parity   = NOPARITY;
    dcb.fDtrControl = DTR_CONTROL_ENABLE;
    dcb.fRtsControl = RTS_CONTROL_ENABLE;

    if (!SetCommState(hSerial, &dcb)) {
        CloseHandle(hSerial);
        return INVALID_HANDLE_VALUE;
    }

    COMMTIMEOUTS timeouts{};
    timeouts.ReadIntervalTimeout         = 5;
    timeouts.ReadTotalTimeoutConstant    = 15;
    timeouts.ReadTotalTimeoutMultiplier  = 1;
    timeouts.WriteTotalTimeoutConstant   = 20;
    timeouts.WriteTotalTimeoutMultiplier = 1;
    SetCommTimeouts(hSerial, &timeouts);

    PurgeComm(hSerial, PURGE_RXCLEAR | PURGE_TXCLEAR);
    return hSerial;
}

// ============================================================================
// Shared State
// ============================================================================
enum class VisualizerTransport {
    UART = 0,
    WIFI_UDP = 1
};

static std::mutex g_quatMutex;
static Quat g_latestQuat{1.0f, 0.0f, 0.0f, 0.0f};
static Quat g_tareOffset{1.0f, 0.0f, 0.0f, 0.0f};
static std::atomic<uint64_t> g_packetCount{0};
static std::atomic<bool> g_running{true};
static std::atomic<bool> g_serialConnected{false};
static std::atomic<bool> g_udpListening{false};
static std::atomic<DWORD> g_lastUdpRxTick{0};
static std::atomic<bool> g_showQuatInLog{false};
static std::atomic<VisualizerTransport> g_transport{VisualizerTransport::UART};
static std::string g_portName;
static uint16_t g_udpPort = lightjoy::DEFAULT_UDP_PORT;

static std::mutex g_txMutex;
static std::deque<std::string> g_txQueue;

static std::mutex g_logMutex;
static std::deque<std::string> g_logQueue;

static void pushLogLine(const std::string& line) {
    std::lock_guard<std::mutex> lock(g_logMutex);
    if (g_logQueue.size() < 200) {
        g_logQueue.push_back(line);
    }
}

static void sendSerialCommand(const std::string& cmd, bool echo = true) {
    {
        std::lock_guard<std::mutex> lock(g_txMutex);
        g_txQueue.push_back(cmd + "\n");
    }
    if (echo) {
        pushLogLine("> " + cmd);
    }
}

static void serialThreadFunc(DWORD baudRate) {
    HANDLE hSerial = INVALID_HANDLE_VALUE;
    std::string lineBuf;
    char rxBuf[256];

    while (g_running.load()) {
        if (g_transport.load() != VisualizerTransport::UART) {
            if (hSerial != INVALID_HANDLE_VALUE) {
                CloseHandle(hSerial);
                hSerial = INVALID_HANDLE_VALUE;
                g_serialConnected.store(false);
                lineBuf.clear();
            }
            Sleep(50);
            continue;
        }

        if (hSerial == INVALID_HANDLE_VALUE) {
            if (g_portName.empty()) {
                auto ports = listSerialPorts();
                if (!ports.empty()) {
                    g_portName = ports[0];
                } else {
                    g_serialConnected.store(false);
                    Sleep(500);
                    continue;
                }
            }
            hSerial = openSerialPort(g_portName, baudRate);
            if (hSerial == INVALID_HANDLE_VALUE) {
                g_serialConnected.store(false);
                Sleep(500);
                continue;
            }
            g_serialConnected.store(true);
            pushLogLine("[UART] Connected to " + g_portName + " @ " + std::to_string(baudRate) + " baud");
        }

        // Flush pending TX commands
        {
            std::deque<std::string> toSend;
            {
                std::lock_guard<std::mutex> lock(g_txMutex);
                toSend.swap(g_txQueue);
            }
            for (const auto& msg : toSend) {
                DWORD written = 0;
                WriteFile(hSerial, msg.data(), static_cast<DWORD>(msg.size()), &written, nullptr);
            }
        }

        // Read incoming RX data
        DWORD bytesRead = 0;
        if (!ReadFile(hSerial, rxBuf, sizeof(rxBuf), &bytesRead, nullptr)) {
            pushLogLine("[UART] Read error, reconnecting...");
            CloseHandle(hSerial);
            hSerial = INVALID_HANDLE_VALUE;
            g_serialConnected.store(false);
            lineBuf.clear();
            continue;
        }

        for (DWORD i = 0; i < bytesRead; ++i) {
            char c = rxBuf[i];
            if (c == '\n' || c == '\r') {
                if (!lineBuf.empty()) {
                    float w, x, y, z;
                    if (std::sscanf(lineBuf.c_str(), "Q: %f, %f, %f, %f", &w, &x, &y, &z) == 4) {
                        {
                            std::lock_guard<std::mutex> lock(g_quatMutex);
                            g_latestQuat = normalizeQuat({w, x, y, z});
                        }
                        g_packetCount.fetch_add(1);
                        if (g_showQuatInLog.load()) {
                            pushLogLine(lineBuf);
                        }
                    } else {
                        pushLogLine(lineBuf);
                    }
                    lineBuf.clear();
                }
            } else if (lineBuf.size() < 256) {
                lineBuf.push_back(c);
            }
        }
    }

    if (hSerial != INVALID_HANDLE_VALUE) {
        CloseHandle(hSerial);
    }
}

static void udpThreadFunc() {
    SOCKET sock = INVALID_SOCKET;
    uint32_t lastSeq = 0;
    bool hasSeq = false;
    char rxBuf[512];

    while (g_running.load()) {
        if (g_transport.load() != VisualizerTransport::WIFI_UDP) {
            if (sock != INVALID_SOCKET) {
                closesocket(sock);
                sock = INVALID_SOCKET;
                g_udpListening.store(false);
                hasSeq = false;
            }
            Sleep(50);
            continue;
        }

        if (sock == INVALID_SOCKET) {
            sock = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
            if (sock == INVALID_SOCKET) {
                pushLogLine("[UDP] Failed to create socket.");
                Sleep(500);
                continue;
            }

            BOOL reuse = TRUE;
            setsockopt(sock, SOL_SOCKET, SO_REUSEADDR, reinterpret_cast<const char*>(&reuse), sizeof(reuse));

            DWORD timeoutMs = 100;
            setsockopt(sock, SOL_SOCKET, SO_RCVTIMEO, reinterpret_cast<const char*>(&timeoutMs), sizeof(timeoutMs));

            sockaddr_in addr{};
            addr.sin_family = AF_INET;
            addr.sin_addr.s_addr = htonl(INADDR_ANY);
            addr.sin_port = htons(g_udpPort);

            if (bind(sock, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) == SOCKET_ERROR) {
                pushLogLine("[UDP] Failed to bind port " + std::to_string(g_udpPort) +
                            " (err=" + std::to_string(WSAGetLastError()) + ")");
                closesocket(sock);
                sock = INVALID_SOCKET;
                Sleep(1000);
                continue;
            }

            g_udpListening.store(true);
            hasSeq = false;
            pushLogLine("[UDP] Listening on 0.0.0.0:" + std::to_string(g_udpPort) + " (binary stream)");
        }

        sockaddr_in sender{};
        int senderLen = sizeof(sender);
        int n = recvfrom(sock, rxBuf, sizeof(rxBuf), 0, reinterpret_cast<sockaddr*>(&sender), &senderLen);
        if (n == SOCKET_ERROR) {
            int err = WSAGetLastError();
            if (err != WSAETIMEDOUT && err != WSAEWOULDBLOCK) {
                pushLogLine("[UDP] recvfrom error: " + std::to_string(err));
                closesocket(sock);
                sock = INVALID_SOCKET;
                g_udpListening.store(false);
                Sleep(200);
            }
            continue;
        }

        if (n == static_cast<int>(sizeof(lightjoy::UdpImuPacket))) {
            lightjoy::UdpImuPacket pkt{};
            std::memcpy(&pkt, rxBuf, sizeof(pkt));
            if (pkt.magic[0] == lightjoy::UDP_MAGIC_0 &&
                pkt.magic[1] == lightjoy::UDP_MAGIC_1 &&
                pkt.version == lightjoy::UDP_PROTO_VER) {

                if (pkt.mode != static_cast<uint8_t>(lightjoy::UdpStreamMode::RAW_CAL)) {
                    std::lock_guard<std::mutex> lock(g_quatMutex);
                    g_latestQuat = normalizeQuat({pkt.q[0], pkt.q[1], pkt.q[2], pkt.q[3]});
                }

                g_packetCount.fetch_add(1);
                g_lastUdpRxTick.store(GetTickCount());

                if (hasSeq && pkt.seq > lastSeq + 1) {
                    // Track dropped packets silently or in log if needed
                }
                lastSeq = pkt.seq;
                hasSeq = true;

                if (g_showQuatInLog.load()) {
                    char line[160];
                    if (pkt.mode == static_cast<uint8_t>(lightjoy::UdpStreamMode::RAW_CAL)) {
                        std::snprintf(line, sizeof(line),
                                      "[UDP #%u] A=(%.2f,%.2f,%.2f) G=(%.3f,%.3f,%.3f) M=(%.1f,%.1f,%.1f)",
                                      pkt.seq, pkt.acc[0], pkt.acc[1], pkt.acc[2],
                                      pkt.gyr[0], pkt.gyr[1], pkt.gyr[2],
                                      pkt.mag[0], pkt.mag[1], pkt.mag[2]);
                    } else {
                        std::snprintf(line, sizeof(line),
                                      "[UDP #%u] Q: %.4f, %.4f, %.4f, %.4f",
                                      pkt.seq, pkt.q[0], pkt.q[1], pkt.q[2], pkt.q[3]);
                    }
                    pushLogLine(line);
                }
            }
        }
    }

    if (sock != INVALID_SOCKET) {
        closesocket(sock);
    }
    g_udpListening.store(false);
}

// ============================================================================
// OpenGL Rendering
// ============================================================================
static void drawGrid() {
    glColor3f(0.25f, 0.28f, 0.32f);
    glLineWidth(1.0f);
    glBegin(GL_LINES);
    for (int i = -5; i <= 5; ++i) {
        float f = static_cast<float>(i) * 0.5f;
        glVertex3f(f, -1.6f, -2.5f);
        glVertex3f(f, -1.6f,  2.5f);
        glVertex3f(-2.5f, -1.6f, f);
        glVertex3f( 2.5f, -1.6f, f);
    }
    glEnd();
}

static void drawColoredCube(float s) {
    glBegin(GL_QUADS);
    // +Z (Top): Blue
    glColor3f(0.18f, 0.55f, 0.95f);
    glVertex3f(-s, -s,  s); glVertex3f( s, -s,  s); glVertex3f( s,  s,  s); glVertex3f(-s,  s,  s);
    // -Z (Bottom): Yellow
    glColor3f(0.95f, 0.80f, 0.15f);
    glVertex3f(-s, -s, -s); glVertex3f(-s,  s, -s); glVertex3f( s,  s, -s); glVertex3f( s, -s, -s);
    // +Y (Front/North): Green
    glColor3f(0.20f, 0.80f, 0.35f);
    glVertex3f(-s,  s, -s); glVertex3f(-s,  s,  s); glVertex3f( s,  s,  s); glVertex3f( s,  s, -s);
    // -Y (Back/South): Orange
    glColor3f(0.95f, 0.45f, 0.12f);
    glVertex3f(-s, -s, -s); glVertex3f( s, -s, -s); glVertex3f( s, -s,  s); glVertex3f(-s, -s,  s);
    // +X (Right/East): Red
    glColor3f(0.92f, 0.22f, 0.22f);
    glVertex3f( s, -s, -s); glVertex3f( s,  s, -s); glVertex3f( s,  s,  s); glVertex3f( s, -s,  s);
    // -X (Left/West): Magenta
    glColor3f(0.75f, 0.25f, 0.85f);
    glVertex3f(-s, -s, -s); glVertex3f(-s, -s,  s); glVertex3f(-s,  s,  s); glVertex3f(-s,  s, -s);
    glEnd();

    glColor3f(0.08f, 0.08f, 0.10f);
    glLineWidth(2.0f);
    glBegin(GL_LINE_LOOP);
    glVertex3f(-s, -s,  s); glVertex3f( s, -s,  s); glVertex3f( s,  s,  s); glVertex3f(-s,  s,  s);
    glEnd();
    glBegin(GL_LINE_LOOP);
    glVertex3f(-s, -s, -s); glVertex3f( s, -s, -s); glVertex3f( s,  s, -s); glVertex3f(-s,  s, -s);
    glEnd();
    glBegin(GL_LINES);
    glVertex3f(-s, -s, -s); glVertex3f(-s, -s,  s);
    glVertex3f( s, -s, -s); glVertex3f( s, -s,  s);
    glVertex3f( s,  s, -s); glVertex3f( s,  s,  s);
    glVertex3f(-s,  s, -s); glVertex3f(-s,  s,  s);
    glEnd();

    float ax = s * 1.7f;
    glLineWidth(3.0f);
    glBegin(GL_LINES);
    glColor3f(1.0f, 0.2f, 0.2f); glVertex3f(0, 0, 0); glVertex3f(ax, 0, 0);
    glColor3f(0.2f, 1.0f, 0.2f); glVertex3f(0, 0, 0); glVertex3f(0, ax, 0);
    glColor3f(0.3f, 0.6f, 1.0f); glVertex3f(0, 0, 0); glVertex3f(0, 0, ax);
    glEnd();
}

static void renderScene(int width, int height) {
    if (width <= 0) width = 1;
    if (height <= 0) height = 1;
    glViewport(0, 0, width, height);

    glClearColor(0.10f, 0.12f, 0.15f, 1.0f);
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);

    glMatrixMode(GL_PROJECTION);
    glLoadIdentity();
    setPerspective(45.0f, static_cast<float>(width) / static_cast<float>(height), 0.1f, 100.0f);

    glMatrixMode(GL_MODELVIEW);
    glLoadIdentity();
    glTranslatef(0.0f, 0.0f, -5.0f);

    drawGrid();

    Quat q;
    {
        std::lock_guard<std::mutex> lock(g_quatMutex);
        q = mulQuat(g_tareOffset, g_latestQuat);
    }

    glRotatef(-90.0f, 1.0f, 0.0f, 0.0f);

    float rotMat[16];
    quatToMatrix4x4(q, rotMat);
    glMultMatrixf(rotMat);

    drawColoredCube(0.8f);
}

// ============================================================================
// Win32 GUI Controls & Layout
// ============================================================================
static HWND g_mainHwnd  = nullptr;
static HWND g_glHwnd    = nullptr;
static HWND g_logEdit   = nullptr;
static HWND g_inputEdit = nullptr;
static HWND g_sendBtn   = nullptr;
static HWND g_chkShowQ  = nullptr;
static std::vector<HWND> g_quickBtns;

static WNDPROC g_origInputProc = nullptr;

static int g_glWidth  = 640;
static int g_glHeight = 720;

static void sendFromInputBox() {
    char buf[256] = {};
    GetWindowTextA(g_inputEdit, buf, sizeof(buf));
    std::string cmd(buf);
    if (!cmd.empty()) {
        sendSerialCommand(cmd, true);
        SetWindowTextA(g_inputEdit, "");
    } else {
        sendSerialCommand("", false);
        pushLogLine("> [ENTER]");
    }
}

static LRESULT CALLBACK InputEditSubclassProc(HWND hwnd, UINT msg, WPARAM wParam, LPARAM lParam) {
    if (msg == WM_KEYDOWN && wParam == VK_RETURN) {
        sendFromInputBox();
        return 0;
    }
    return CallWindowProcA(g_origInputProc, hwnd, msg, wParam, lParam);
}

static void appendLogToEdit(const std::string& text) {
    if (!g_logEdit) return;
    int len = GetWindowTextLengthA(g_logEdit);
    if (len > 28000) {
        SendMessageA(g_logEdit, EM_SETSEL, 0, 14000);
        SendMessageA(g_logEdit, EM_REPLACESEL, FALSE, reinterpret_cast<LPARAM>(""));
        len = GetWindowTextLengthA(g_logEdit);
    }
    SendMessageA(g_logEdit, EM_SETSEL, len, len);
    SendMessageA(g_logEdit, EM_REPLACESEL, FALSE, reinterpret_cast<LPARAM>(text.c_str()));
}

static void layoutControls(int totalW, int totalH) {
    const int panelW = 420;
    const int pad = 8;
    int glW = (totalW > panelW + 200) ? (totalW - panelW) : (totalW / 2);
    g_glWidth  = glW;
    g_glHeight = totalH;

    if (g_glHwnd) {
        MoveWindow(g_glHwnd, 0, 0, glW, totalH, TRUE);
    }

    int px = glW + pad;
    int pw = totalW - glW - 2 * pad;
    if (pw < 120) pw = 120;

    // Quick buttons: 2 rows of 4-5 buttons
    int btnH = 26;
    int cols = 4;
    int btnW = (pw - (cols - 1) * 4) / cols;
    for (size_t i = 0; i < g_quickBtns.size(); ++i) {
        int r = static_cast<int>(i) / cols;
        int c = static_cast<int>(i) % cols;
        MoveWindow(g_quickBtns[i], px + c * (btnW + 4), pad + r * (btnH + 4), btnW, btnH, TRUE);
    }

    int rows = (static_cast<int>(g_quickBtns.size()) + cols - 1) / cols;
    int topAfterBtns = pad + rows * (btnH + 4) + 2;

    if (g_chkShowQ) {
        MoveWindow(g_chkShowQ, px, topAfterBtns, pw, 20, TRUE);
    }

    int logTop = topAfterBtns + 24;
    int inputH = 26;
    int sendW  = 70;
    int logH   = totalH - logTop - inputH - 2 * pad;
    if (logH < 60) logH = 60;

    if (g_logEdit) {
        MoveWindow(g_logEdit, px, logTop, pw, logH, TRUE);
    }
    int inputY = logTop + logH + pad;
    if (g_inputEdit) {
        MoveWindow(g_inputEdit, px, inputY, pw - sendW - 4, inputH, TRUE);
    }
    if (g_sendBtn) {
        MoveWindow(g_sendBtn, px + pw - sendW, inputY, sendW, inputH, TRUE);
    }
}

static void handleGlobalHotkey(WPARAM wParam) {
    if (wParam == VK_ESCAPE) {
        g_running.store(false);
        PostQuitMessage(0);
    } else if (wParam == VK_SPACE || wParam == 'R') {
        std::lock_guard<std::mutex> lock(g_quatMutex);
        g_tareOffset = conjQuat(g_latestQuat);
        pushLogLine("[VIEW] Tare zero-reference set.");
    } else if (wParam == 'C') {
        std::lock_guard<std::mutex> lock(g_quatMutex);
        g_tareOffset = {1.0f, 0.0f, 0.0f, 0.0f};
        pushLogLine("[VIEW] Tare cleared.");
    } else if (wParam == '6' || wParam == VK_NUMPAD6) {
        sendSerialCommand("mode_6");
    } else if (wParam == '9' || wParam == VK_NUMPAD9) {
        sendSerialCommand("mode_9");
    }
}

static LRESULT CALLBACK GlWndProc(HWND hwnd, UINT msg, WPARAM wParam, LPARAM lParam) {
    if (msg == WM_LBUTTONDOWN) {
        SetFocus(g_mainHwnd);
        return 0;
    }
    return DefWindowProcA(hwnd, msg, wParam, lParam);
}

static LRESULT CALLBACK MainWndProc(HWND hwnd, UINT msg, WPARAM wParam, LPARAM lParam) {
    switch (msg) {
        case WM_SIZE:
            layoutControls(LOWORD(lParam), HIWORD(lParam));
            return 0;
        case WM_COMMAND: {
            int id = LOWORD(wParam);
            if (id == IDC_SEND_BTN) {
                sendFromInputBox();
                SetFocus(g_inputEdit);
            } else if (id == IDC_BTN_MODE6) {
                sendSerialCommand("mode_6");
            } else if (id == IDC_BTN_MODE9) {
                sendSerialCommand("mode_9");
            } else if (id == IDC_BTN_RAW) {
                sendSerialCommand("raw");
            } else if (id == IDC_BTN_CAL_GYRO) {
                sendSerialCommand("cal_gyro");
            } else if (id == IDC_BTN_CAL_ACC) {
                sendSerialCommand("cal_acc");
            } else if (id == IDC_BTN_CAL_MAG) {
                sendSerialCommand("cal_mag");
            } else if (id == IDC_BTN_CAL_SHOW) {
                sendSerialCommand("cal_show");
            } else if (id == IDC_BTN_TARE) {
                std::lock_guard<std::mutex> lock(g_quatMutex);
                g_tareOffset = conjQuat(g_latestQuat);
                pushLogLine("[VIEW] Tare zero-reference set.");
            } else if (id == IDC_BTN_CLEAR) {
                SetWindowTextA(g_logEdit, "");
            } else if (id == IDC_CHK_SHOW_Q) {
                bool checked = (SendMessageA(g_chkShowQ, BM_GETCHECK, 0, 0) == BST_CHECKED);
                g_showQuatInLog.store(checked);
            } else if (id == IDC_BTN_TX_UART) {
                if (g_transport.load() != VisualizerTransport::UART) {
                    g_transport.store(VisualizerTransport::UART);
                    pushLogLine("[TRANSPORT] Switched receiver to UART.");
                }
            } else if (id == IDC_BTN_TX_WIFI) {
                if (g_transport.load() != VisualizerTransport::WIFI_UDP) {
                    g_transport.store(VisualizerTransport::WIFI_UDP);
                    pushLogLine("[TRANSPORT] Switched receiver to WiFi UDP :" + std::to_string(g_udpPort));
                }
            }
            return 0;
        }
        case WM_KEYDOWN:
            if (GetFocus() != g_inputEdit) {
                handleGlobalHotkey(wParam);
            }
            return 0;
        case WM_CLOSE:
        case WM_DESTROY:
            g_running.store(false);
            PostQuitMessage(0);
            return 0;
        default:
            return DefWindowProcA(hwnd, msg, wParam, lParam);
    }
}

int main(int argc, char* argv[]) {
    DWORD baudRate = 115200;

    if (argc >= 2) {
        std::string arg1 = argv[1];
        if (arg1 == "udp" || arg1 == "UDP" || arg1 == "wifi" || arg1 == "WIFI") {
            g_transport.store(VisualizerTransport::WIFI_UDP);
            if (argc >= 3) {
                unsigned long p = std::strtoul(argv[2], nullptr, 10);
                if (p > 0 && p <= 65535) g_udpPort = static_cast<uint16_t>(p);
            }
        } else {
            g_transport.store(VisualizerTransport::UART);
            g_portName = arg1;
            if (argc >= 3) {
                baudRate = static_cast<DWORD>(std::strtoul(argv[2], nullptr, 10));
            }
        }
    } else {
        auto ports = listSerialPorts();
        if (ports.empty()) {
            g_transport.store(VisualizerTransport::WIFI_UDP);
            std::cout << "No COM ports found. Starting in WiFi UDP mode on port " << g_udpPort << "\n";
        } else {
            std::cout << "Select transport:\n";
            for (size_t i = 0; i < ports.size(); ++i) {
                std::cout << "  [" << i << "] UART " << ports[i] << "\n";
            }
            std::cout << "  [U] WiFi UDP :" << g_udpPort << "\n";
            std::cout << "Choice [0]: ";
            std::string input;
            std::getline(std::cin, input);
            if (!input.empty() && (input[0] == 'u' || input[0] == 'U')) {
                g_transport.store(VisualizerTransport::WIFI_UDP);
            } else if (!input.empty() && std::isdigit(static_cast<unsigned char>(input[0]))) {
                size_t idx = std::stoul(input);
                g_portName = (idx < ports.size()) ? ports[idx] : ports[0];
                g_transport.store(VisualizerTransport::UART);
            } else {
                g_portName = input.empty() ? ports[0] : input;
                g_transport.store(VisualizerTransport::UART);
            }
        }
    }

    WSADATA wsaData{};
    if (WSAStartup(MAKEWORD(2, 2), &wsaData) != 0) {
        std::cerr << "WSAStartup failed.\n";
        return 1;
    }

    HINSTANCE hInst = GetModuleHandleA(nullptr);

    WNDCLASSA wcMain{};
    wcMain.lpfnWndProc   = MainWndProc;
    wcMain.hInstance     = hInst;
    wcMain.hCursor       = LoadCursorA(nullptr, IDC_ARROW);
    wcMain.hbrBackground = reinterpret_cast<HBRUSH>(COLOR_BTNFACE + 1);
    wcMain.lpszClassName = "LightJoyMainClass";
    RegisterClassA(&wcMain);

    WNDCLASSA wcGl{};
    wcGl.style         = CS_OWNDC;
    wcGl.lpfnWndProc   = GlWndProc;
    wcGl.hInstance     = hInst;
    wcGl.hCursor       = LoadCursorA(nullptr, IDC_ARROW);
    wcGl.lpszClassName = "LightJoyGlClass";
    RegisterClassA(&wcGl);

    int initW = 1080, initH = 720;
    g_mainHwnd = CreateWindowExA(
        0, wcMain.lpszClassName, "LightJoy2 9-DoF Visualizer + Serial Monitor",
        WS_OVERLAPPEDWINDOW | WS_VISIBLE,
        CW_USEDEFAULT, CW_USEDEFAULT, initW, initH,
        nullptr, nullptr, hInst, nullptr);

    g_glHwnd = CreateWindowExA(
        0, wcGl.lpszClassName, "",
        WS_CHILD | WS_VISIBLE,
        0, 0, 640, initH,
        g_mainHwnd, nullptr, hInst, nullptr);

    HFONT uiFont = static_cast<HFONT>(GetStockObject(DEFAULT_GUI_FONT));
    HFONT monoFont = CreateFontA(15, 0, 0, 0, FW_NORMAL, FALSE, FALSE, FALSE,
                                 DEFAULT_CHARSET, OUT_DEFAULT_PRECIS, CLIP_DEFAULT_PRECIS,
                                 CLEARTYPE_QUALITY, FIXED_PITCH | FF_MODERN, "Consolas");

    auto addBtn = [&](const char* text, int id) {
        HWND b = CreateWindowA("BUTTON", text, WS_CHILD | WS_VISIBLE | BS_PUSHBUTTON,
                               0, 0, 80, 26, g_mainHwnd, reinterpret_cast<HMENU>(static_cast<INT_PTR>(id)), hInst, nullptr);
        SendMessageA(b, WM_SETFONT, reinterpret_cast<WPARAM>(uiFont), TRUE);
        g_quickBtns.push_back(b);
    };

    addBtn("6-DoF [6]",  IDC_BTN_MODE6);
    addBtn("9-DoF [9]",  IDC_BTN_MODE9);
    addBtn("Raw",        IDC_BTN_RAW);
    addBtn("Tare [SPC]", IDC_BTN_TARE);
    addBtn("Cal Gyro",   IDC_BTN_CAL_GYRO);
    addBtn("Cal Acc",    IDC_BTN_CAL_ACC);
    addBtn("Cal Mag",    IDC_BTN_CAL_MAG);
    addBtn("Cal Show",   IDC_BTN_CAL_SHOW);
    addBtn("UART",       IDC_BTN_TX_UART);
    addBtn("WiFi :392",  IDC_BTN_TX_WIFI);

    g_chkShowQ = CreateWindowA("BUTTON", "Show Q: stream in log",
                               WS_CHILD | WS_VISIBLE | BS_AUTOCHECKBOX,
                               0, 0, 200, 20, g_mainHwnd, reinterpret_cast<HMENU>(IDC_CHK_SHOW_Q), hInst, nullptr);
    SendMessageA(g_chkShowQ, WM_SETFONT, reinterpret_cast<WPARAM>(uiFont), TRUE);

    g_logEdit = CreateWindowExA(
        WS_EX_CLIENTEDGE, "EDIT", "",
        WS_CHILD | WS_VISIBLE | WS_VSCROLL | ES_MULTILINE | ES_READONLY | ES_AUTOVSCROLL,
        0, 0, 300, 400, g_mainHwnd, reinterpret_cast<HMENU>(IDC_LOG_EDIT), hInst, nullptr);
    SendMessageA(g_logEdit, WM_SETFONT, reinterpret_cast<WPARAM>(monoFont), TRUE);

    g_inputEdit = CreateWindowExA(
        WS_EX_CLIENTEDGE, "EDIT", "",
        WS_CHILD | WS_VISIBLE | ES_AUTOHSCROLL,
        0, 0, 220, 26, g_mainHwnd, reinterpret_cast<HMENU>(IDC_INPUT_EDIT), hInst, nullptr);
    SendMessageA(g_inputEdit, WM_SETFONT, reinterpret_cast<WPARAM>(monoFont), TRUE);
    g_origInputProc = reinterpret_cast<WNDPROC>(
        SetWindowLongPtrA(g_inputEdit, GWLP_WNDPROC, reinterpret_cast<LONG_PTR>(InputEditSubclassProc)));

    g_sendBtn = CreateWindowA("BUTTON", "Send", WS_CHILD | WS_VISIBLE | BS_PUSHBUTTON,
                              0, 0, 70, 26, g_mainHwnd, reinterpret_cast<HMENU>(IDC_SEND_BTN), hInst, nullptr);
    SendMessageA(g_sendBtn, WM_SETFONT, reinterpret_cast<WPARAM>(uiFont), TRUE);

    RECT rc{};
    GetClientRect(g_mainHwnd, &rc);
    layoutControls(rc.right - rc.left, rc.bottom - rc.top);

    // Setup OpenGL on g_glHwnd
    HDC hdc = GetDC(g_glHwnd);
    PIXELFORMATDESCRIPTOR pfd{};
    pfd.nSize        = sizeof(pfd);
    pfd.nVersion     = 1;
    pfd.dwFlags      = PFD_DRAW_TO_WINDOW | PFD_SUPPORT_OPENGL | PFD_DOUBLEBUFFER;
    pfd.iPixelType   = PFD_TYPE_RGBA;
    pfd.cColorBits   = 24;
    pfd.cDepthBits   = 24;
    pfd.iLayerType   = PFD_MAIN_PLANE;

    int pf = ChoosePixelFormat(hdc, &pfd);
    SetPixelFormat(hdc, pf, &pfd);
    HGLRC hglrc = wglCreateContext(hdc);
    wglMakeCurrent(hdc, hglrc);

    glEnable(GL_DEPTH_TEST);
    glEnable(GL_CULL_FACE);
    glCullFace(GL_BACK);

    pushLogLine("Hotkeys (click 3D view): [6]=6-DoF | [9]=9-DoF | [SPACE/R]=Tare | [C]=Clear Tare");

    std::thread reader(serialThreadFunc, baudRate);
    std::thread udpReader(udpThreadFunc);

    DWORD lastTitleMs = GetTickCount();
    uint64_t lastPackets = 0;

    MSG msg{};
    while (g_running.load()) {
        while (PeekMessageA(&msg, nullptr, 0, 0, PM_REMOVE)) {
            if (msg.message == WM_QUIT) {
                g_running.store(false);
                break;
            }
            if (msg.message == WM_KEYDOWN && GetFocus() != g_inputEdit) {
                if (msg.wParam == '6' || msg.wParam == '9' ||
                    msg.wParam == VK_NUMPAD6 || msg.wParam == VK_NUMPAD9 ||
                    msg.wParam == VK_SPACE || msg.wParam == 'R' || msg.wParam == 'C' ||
                    msg.wParam == VK_ESCAPE) {
                    handleGlobalHotkey(msg.wParam);
                    continue;
                }
            }
            TranslateMessage(&msg);
            DispatchMessageA(&msg);
        }

        // Drain incoming Serial log lines into GUI EDIT box
        {
            std::deque<std::string> lines;
            {
                std::lock_guard<std::mutex> lock(g_logMutex);
                lines.swap(g_logQueue);
            }
            if (!lines.empty()) {
                std::string batch;
                for (const auto& l : lines) {
                    batch += l;
                    batch += "\r\n";
                }
                appendLogToEdit(batch);
            }
        }

        renderScene(g_glWidth, g_glHeight);
        SwapBuffers(hdc);

        DWORD nowMs = GetTickCount();
        if (nowMs - lastTitleMs >= 250) {
            uint64_t pkts = g_packetCount.load();
            float hz = static_cast<float>(pkts - lastPackets) * 1000.0f / static_cast<float>(nowMs - lastTitleMs);
            lastPackets = pkts;
            lastTitleMs = nowMs;

            Quat q;
            {
                std::lock_guard<std::mutex> lock(g_quatMutex);
                q = g_latestQuat;
            }

            char title[256];
            if (g_transport.load() == VisualizerTransport::WIFI_UDP) {
                bool rxRecent = (nowMs - g_lastUdpRxTick.load()) < 1000 && g_lastUdpRxTick.load() != 0;
                const char* statusStr = !g_udpListening.load() ? "ERR" : (rxRecent ? "OK" : "WAIT");
                std::snprintf(title, sizeof(title),
                              "LightJoy2 Visualizer | WiFi UDP :%u (%s, %.0f Hz) | Q=(%.3f, %.3f, %.3f, %.3f)",
                              g_udpPort, statusStr, hz, q.w, q.x, q.y, q.z);
            } else {
                std::snprintf(title, sizeof(title),
                              "LightJoy2 Visualizer | UART %s (%s, %.0f Hz) | Q=(%.3f, %.3f, %.3f, %.3f)",
                              g_portName.empty() ? "AUTO" : g_portName.c_str(),
                              g_serialConnected.load() ? "OK" : "WAIT",
                              hz, q.w, q.x, q.y, q.z);
            }
            SetWindowTextA(g_mainHwnd, title);
        }

        Sleep(8);
    }

    if (reader.joinable()) {
        reader.join();
    }
    if (udpReader.joinable()) {
        udpReader.join();
    }

    WSACleanup();
    wglMakeCurrent(nullptr, nullptr);
    wglDeleteContext(hglrc);
    ReleaseDC(g_glHwnd, hdc);
    DeleteObject(monoFont);
    DestroyWindow(g_mainHwnd);
    return 0;
}

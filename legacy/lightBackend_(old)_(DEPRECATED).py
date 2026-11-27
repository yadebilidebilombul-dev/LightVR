# =============================================================================
# DEPRECATED: This Python backend is no longer required for LightVR operation.
# 
# The SteamVR driver now communicates directly with the LightVRBridge (C++)
# component, eliminating the need for this Python middleware.
# 
# The following functionality has been moved to the C++ driver:
# - TCP server (port 6001) → Removed (direct in-process communication)
# - Frame processing → Now handled by LightVRBridge
# - IMU data relay → Direct UDP communication
# 
# This file is kept for reference and potential debugging purposes only.
# The optimized driver provides:
# - 17-35ms latency reduction
# - 20-40 FPS improvement  
# - Lower CPU and memory usage
# - Simplified deployment (no Python dependency)
# =============================================================================

import socket
import json
import base64
import numpy as np
import threading
import time
import struct
import cv2
import math
from socket import timeout as socket_timeout
from PyQt5.QtCore import Qt, QTimer
from PyQt5.QtGui import QImage, QPixmap
from PyQt5.QtWidgets import (
    QApplication,
    QFormLayout,
    QGroupBox,
    QHBoxLayout,
    QLabel,
    QLineEdit,
    QMainWindow,
    QPushButton,
    QVBoxLayout,
    QWidget,
)


# ============================================================
# PROTOCOL
# ============================================================

IMU_PORT = 5055
VIDEO_PORT = 4047
DRIVER_TCP_PORT = 6001

FPS = 30

EYE_WIDTH = 160
EYE_HEIGHT = 120

JPEG_QUALITY = 20

# UDP buffer size for frame transmission
UDP_BUFFER_SIZE = 65535

# Fragmentation settings
FRAGMENT_SIZE = 1400  # Large enough but below MTU


# ============================================================
# DEVICE CONFIGURATION & IMU COORDINATE FRAMES
# ============================================================

PHONE_DEVICE_ORIENTATION = "LANDSCAPE_LEFT"


# ============================================================
# STATE
# ============================================================

phone_ip = None

latest_imu = {
    "t": 0,
    "acc": [0.0, 0.0, 0.0],
    "gyro": [0.0, 0.0, 0.0],
    "mag": [0.0, 0.0, 0.0],
    "rot": [0.0, 0.0, 0.0, 1.0],
}

# Значения протокола
scale_left = 1.0
scale_right = 1.0
ipd = 0

imu_lock = threading.Lock()
settings_lock = threading.Lock()

# Флаги для управления
send_video_to_phone = True

# Флаг центровки
centering_requested = False
centering_lock = threading.Lock()

# Хранилище последних кадров от драйвера для отладки
latest_driver_frames = {
    "left_raw": None,
    "right_raw": None,
    "timestamp": 0
}
driver_frames_lock = threading.Lock()
http_server = None


def normalize_quaternion(rot):
    """Normalize quaternion to unit length. Format: [x, y, z, w] (Android native)."""
    if not isinstance(rot, (list, tuple)):
        return [0.0, 0.0, 0.0, 1.0]

    if len(rot) >= 4:
        x, y, z, w = float(rot[0]), float(rot[1]), float(rot[2]), float(rot[3])
    elif len(rot) == 3:
        x, y, z = float(rot[0]), float(rot[1]), float(rot[2])
        w_sq = max(0.0, 1.0 - (x * x + y * y + z * z))
        w = math.sqrt(w_sq)
    else:
        return [0.0, 0.0, 0.0, 1.0]

    length = math.sqrt(x * x + y * y + z * z + w * w)
    if length <= 0.0:
        return [0.0, 0.0, 0.0, 1.0]

    return [x / length, y / length, z / length, w / length]


def draw_coordinate_overlay(img):
    if img is None or img.size == 0:
        return img

    out = img.copy()
    h, w = out.shape[:2]
    pad = max(6, min(w, h) // 20)
    bar_len = max(18, min(w, h) // 4)
    thickness = 4
    green = (0, 255, 0)
    amber = (0, 180, 255)

    def vbar(x, y, color):
        cv2.line(out, (x, y), (x, y + bar_len), color, thickness)

    def hbar(x, y, color):
        cv2.line(out, (x, y), (x + bar_len, y), color, thickness)

    # Top-left corner marker for the left eye
    vbar(pad, pad, green)
    hbar(pad, pad, green)
    vbar(pad + 8, pad, amber)

    # Top-right corner marker for the left eye
    vbar(w - pad, pad, green)
    hbar(w - pad - bar_len, pad, green)
    vbar(w - pad - 8, pad, amber)

    return out


def build_preview_frame():
    with settings_lock:
        current_ls = scale_left
        current_rs = scale_right
        current_ipd = ipd

    imu = get_imu()
    acc = imu.get("acc", [0, 0, 0])
    gyro = imu.get("gyro", [0, 0, 0])
    mag = imu.get("mag", [0, 0, 0])
    rot = normalize_quaternion(imu.get("rot", [0, 0, 0, 1]))

    with driver_frames_lock:
        left_raw = latest_driver_frames["left_raw"]
        right_raw = latest_driver_frames["right_raw"]
        frame_time = latest_driver_frames["timestamp"]

    left_img = None
    right_img = None
    if left_raw is not None:
        left_img = cv2.imdecode(np.frombuffer(left_raw, dtype=np.uint8), cv2.IMREAD_COLOR)
    if right_raw is not None:
        right_img = cv2.imdecode(np.frombuffer(right_raw, dtype=np.uint8), cv2.IMREAD_COLOR)

    if left_img is None:
        left_img = np.zeros((EYE_HEIGHT, EYE_WIDTH, 3), dtype=np.uint8)
    if right_img is None:
        right_img = np.zeros((EYE_HEIGHT, EYE_WIDTH, 3), dtype=np.uint8)

    left_img = draw_coordinate_overlay(left_img)

    if left_img.shape[0] != right_img.shape[0] or left_img.shape[1] != right_img.shape[1]:
        right_img = cv2.resize(right_img, (left_img.shape[1], left_img.shape[0]))

    stereo = np.hstack([left_img, right_img])
    target_width = 1200
    target_height = max(1, int(stereo.shape[0] * target_width / stereo.shape[1]))
    stereo = cv2.resize(stereo, (target_width, target_height))

    header = np.zeros((160, target_width, 3), dtype=np.uint8)
    cv2.putText(header, "LightVR Backend (DEPRECATED)", (20, 36), cv2.FONT_HERSHEY_SIMPLEX, 1.0, (255, 255, 255), 2)
    cv2.putText(header, f"Phone: {phone_ip if phone_ip else 'Not connected'}", (20, 68), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (180, 220, 255), 1)
    cv2.putText(header, f"IMU rot: {rot[0]:.3f} {rot[1]:.3f} {rot[2]:.3f} {rot[3]:.3f}", (20, 94), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (120, 255, 120), 1)
    cv2.putText(header, f"ls={current_ls:.2f} rs={current_rs:.2f} ipd={current_ipd}", (20, 120), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (200, 200, 200), 1)

    timeline = np.zeros((72, target_width, 3), dtype=np.uint8)
    cv2.putText(timeline, f"ACC {acc[0]:7.2f} {acc[1]:7.2f} {acc[2]:7.2f}", (20, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 255, 255), 1)
    cv2.putText(timeline, f"GYRO {gyro[0]:7.2f} {gyro[1]:7.2f} {gyro[2]:7.2f}", (20, 48), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 255, 0), 1)
    cv2.putText(timeline, f"MAG {mag[0]:7.2f} {mag[1]:7.2f} {mag[2]:7.2f}", (620, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 180, 0), 1)
    cv2.putText(timeline, f"Frame age {max(0.0, time.time() - frame_time):.2f}s", (620, 48), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (180, 180, 180), 1)

    return np.vstack([header, stereo, timeline])


# ============================================================
# SOCKET 4047
# ============================================================

video_sock = socket.socket(
    socket.AF_INET,
    socket.SOCK_DGRAM
)

video_sock.bind(
    ("0.0.0.0", VIDEO_PORT)
)

video_sock.setsockopt(
    socket.SOL_SOCKET,
    socket.SO_RCVBUF,
    1024 * 1024
)

print(f"[VIDEO] UDP {VIDEO_PORT}")


# ============================================================
# BINARY PROTOCOL
# ============================================================

next_frame_id = 0

def send_binary_frame(sock, left_jpeg, right_jpeg, ls, rs, ipd_val, target_ip):
    global next_frame_id
    fid = next_frame_id
    next_frame_id = (next_frame_id + 1) % 1000000

    # 1. Send Settings first (Type 2)
    settings_pkt = struct.pack(">4sBffi", b"VRLI", 2, float(ls), float(rs), int(ipd_val))
    try:
        sock.sendto(settings_pkt, (target_ip, VIDEO_PORT))
    except:
        pass

    # 2. Send Left Eye (Type 1, Eye 0)
    _send_data_fragments(sock, left_jpeg, 0, fid, target_ip)

    # 3. Send Right Eye (Type 1, Eye 1)
    _send_data_fragments(sock, right_jpeg, 1, fid, target_ip)


def _send_data_fragments(sock, data, eye_type, fid, target_ip):
    total = (len(data) + FRAGMENT_SIZE - 1) // FRAGMENT_SIZE
    for i in range(total):
        start = i * FRAGMENT_SIZE
        end = min(start + FRAGMENT_SIZE, len(data))
        chunk = data[start:end]

        header = struct.pack(">4sBIBHH", b"VRLI", 1, fid, eye_type, total, i)
        try:
            sock.sendto(header + chunk, (target_ip, VIDEO_PORT))
            if i % 20 == 0:
                time.sleep(0.0001)
        except:
            pass


# ============================================================
# JPEG -> BINARY
# ============================================================

def encode_jpeg_binary(frame):
    ok, encoded = cv2.imencode(
        ".jpg",
        frame,
        [int(cv2.IMWRITE_JPEG_QUALITY), JPEG_QUALITY]
    )
    return encoded.tobytes() if ok else None


# ============================================================
# IMU RECEIVER
# ============================================================

def imu_receiver():
    global phone_ip
    global latest_imu

    sock = socket.socket(
        socket.AF_INET,
        socket.SOCK_DGRAM
    )

    sock.setsockopt(
        socket.SOL_SOCKET,
        socket.SO_RCVBUF,
        1024 * 1024
    )

    sock.bind(
        ("0.0.0.0", IMU_PORT)
    )

    print(f"[IMU] UDP {IMU_PORT}")

    while True:
        try:
            data, addr = sock.recvfrom(4096)
            try:
                packet = json.loads(data.decode("utf-8"))
            except Exception:
                continue

            phone_ip = addr[0]

            with imu_lock:
                if "rot" in packet:
                    packet["rot"] = normalize_quaternion(packet["rot"])
                latest_imu = packet
        except Exception as e:
            print(f"[IMU] error: {e}")
            time.sleep(0.1)


# ============================================================
# SETTINGS RECEIVER
# ============================================================

def settings_receiver():
    global scale_left
    global scale_right
    global ipd
    global phone_ip

    print(f"[SETTINGS] Listening on UDP {VIDEO_PORT}")

    while True:
        try:
            data, addr = video_sock.recvfrom(65535)
            phone_ip = addr[0]

            try:
                packet = json.loads(data.decode("utf-8"))
            except Exception:
                continue

            if "ls" in packet:
                try:
                    value = float(packet["ls"])
                    if value > 0:
                        with settings_lock:
                            scale_left = value
                except Exception:
                    pass

            if "rs" in packet:
                try:
                    value = float(packet["rs"])
                    if value > 0:
                        with settings_lock:
                            scale_right = value
                except Exception:
                    pass

            if "ipd" in packet:
                try:
                    value = int(packet["ipd"])
                    with settings_lock:
                        ipd = value
                except Exception:
                    pass

            if "center" in packet and packet["center"] == True:
                print(f"[CENTERING] Ignored: raw IMU passthrough does not apply user centering in the driver.")

            print(
                f"[SETTINGS] "
                f"from {phone_ip}: "
                f"ls={scale_left:.2f} "
                f"rs={scale_right:.2f} "
                f"ipd={ipd}"
            )
        except Exception as e:
            print(f"[SETTINGS] error: {e}")
            time.sleep(0.1)


# ============================================================
# GET IMU COPY
# ============================================================

def get_imu():
    with imu_lock:
        return dict(latest_imu)


# ============================================================
# CREATE TEST IMAGE WITH OPENCV
# ============================================================

def create_test_eye(
    name,
    scale,
    eye_offset,
    imu,
    left_eye_overlay=False
):
    canvas = np.zeros((EYE_HEIGHT, EYE_WIDTH, 3), dtype=np.uint8)

    cv2.putText(canvas, name, (10, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.65, (255, 255, 255), 2)
    cv2.putText(canvas, f"scale={scale:.2f}", (10, 50), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1)
    cv2.putText(canvas, f"ipd={eye_offset}", (10, 70), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1)

    acc = imu.get("acc", [0, 0, 0])
    gyro = imu.get("gyro", [0, 0, 0])
    mag = imu.get("mag", [0, 0, 0])
    rot = imu.get("rot", [0, 0, 0, 1])

    y = 95
    cv2.putText(canvas, f"ACC  {acc[0]:7.2f} {acc[1]:7.2f} {acc[2]:7.2f}", (10, y), cv2.FONT_HERSHEY_SIMPLEX, 0.38, (0, 255, 255), 1)
    y += 18
    cv2.putText(canvas, f"GYRO {gyro[0]:7.2f} {gyro[1]:7.2f} {gyro[2]:7.2f}", (10, y), cv2.FONT_HERSHEY_SIMPLEX, 0.38, (255, 255, 0), 1)
    y += 18
    cv2.putText(canvas, f"MAG  {mag[0]:7.2f} {mag[1]:7.2f} {mag[2]:7.2f}", (10, y), cv2.FONT_HERSHEY_SIMPLEX, 0.38, (255, 150, 0), 1)
    y += 18
    cv2.putText(canvas, f"ROT  {rot[0]:.3f} {rot[1]:.3f} {rot[2]:.3f} {rot[3]:.3f}", (10, y), cv2.FONT_HERSHEY_SIMPLEX, 0.34, (0, 255, 0), 1)

    if left_eye_overlay:
        bar_color = (0, 255, 0)
        bar_w = 4
        bar_h = 20
        pad = 6
        for idx in range(3):
            x = pad + idx * 8
            cv2.rectangle(canvas, (x, pad), (x + bar_w, pad + bar_h), bar_color, -1)
            xr = canvas.shape[1] - pad - (idx * 8) - bar_w
            cv2.rectangle(canvas, (xr, pad), (xr + bar_w, pad + bar_h), bar_color, -1)

    return canvas


# ============================================================
# CREATE STEREO
# ============================================================

def create_stereo():
    with settings_lock:
        ls = scale_left
        rs = scale_right
        current_ipd = ipd

    imu = get_imu()

    left = create_test_eye("LEFT", ls, -current_ipd, imu, left_eye_overlay=True)
    right = create_test_eye("RIGHT", rs, current_ipd, imu)

    ipd_abs = abs(current_ipd)
    total_width = (EYE_WIDTH * 2 - ipd_abs)
    if total_width < EYE_WIDTH:
        total_width = EYE_WIDTH

    stereo = np.zeros((EYE_HEIGHT, total_width, 3), dtype=np.uint8)

    if current_ipd >= 0:
        left_x = 0
        right_x = EYE_WIDTH - ipd_abs
    else:
        right_x = 0
        left_x = EYE_WIDTH - ipd_abs

    left_x = max(0, min(left_x, total_width - EYE_WIDTH))
    right_x = max(0, min(right_x, total_width - EYE_WIDTH))

    stereo[:, left_x:left_x + EYE_WIDTH] = left
    stereo[:, right_x:right_x + EYE_WIDTH] = right

    return stereo


# ============================================================
# TCP SERVER FOR C++ DRIVER
# ============================================================

def driver_tcp_server():
    server_sock = socket.socket(
        socket.AF_INET,
        socket.SOCK_STREAM
    )
    
    server_sock.setsockopt(
        socket.SOL_SOCKET,
        socket.SO_REUSEADDR,
        1
    )
    
    server_sock.bind(
        ("127.0.0.1", DRIVER_TCP_PORT)
    )
    
    server_sock.listen(5)
    
    print(f"[DRIVER TCP] Server listening on 127.0.0.1:{DRIVER_TCP_PORT}")
    
    while True:
        try:
            client_sock, addr = server_sock.accept()
            client_sock.settimeout(2.0)
            
            imu_data = get_imu()
            
            with settings_lock:
                ls = scale_left
                rs = scale_right
                current_ipd = ipd
            
            with centering_lock:
                global centering_requested
                center_flag = centering_requested
                centering_requested = False

            packet = {
                "ts": imu_data.get("t", 0),
                "acc": imu_data.get("acc", [0, 0, 0]),
                "gyro": imu_data.get("gyro", [0, 0, 0]),
                "mag": imu_data.get("mag", [0, 0, 0]),
                "rot": imu_data.get("rot", [0, 0, 0, 1]),
                "ls": float(ls),
                "rs": float(rs),
                "ipd": int(current_ipd),
                "phone_ip": phone_ip if phone_ip else "",
                "imu": True,
                "center": center_flag
            }
            
            json_str = json.dumps(packet, separators=(",", ":"))
            client_sock.send(json_str.encode("utf-8"))
            
            response_parts = []
            try:
                while True:
                    chunk = client_sock.recv(65535)
                    if not chunk:
                        break
                    response_parts.append(chunk)
                    if len(chunk) < 65535:
                        break
            except socket_timeout:
                print("[DRIVER TCP] Timeout waiting for response from driver")
                client_sock.close()
                continue
            
            if response_parts:
                response = b''.join(response_parts)
                try:
                    response_data = json.loads(response.decode("utf-8"))
                    
                    left_b64 = response_data.get("l", "")
                    right_b64 = response_data.get("r", "")
                    
                    if left_b64 and right_b64:
                        try:
                            left_raw = base64.b64decode(left_b64)
                            right_raw = base64.b64decode(right_b64)

                            left_img = cv2.imdecode(np.frombuffer(left_raw, dtype=np.uint8), cv2.IMREAD_COLOR)
                            right_img = cv2.imdecode(np.frombuffer(right_raw, dtype=np.uint8), cv2.IMREAD_COLOR)

                            if left_img is not None:
                                left_img = cv2.flip(left_img, 0)
                            if right_img is not None:
                                right_img = cv2.flip(right_img, 0)

                            left_raw = encode_jpeg_binary(left_img) if left_img is not None else left_raw
                            right_raw = encode_jpeg_binary(right_img) if right_img is not None else right_raw

                            with driver_frames_lock:
                                latest_driver_frames["left_raw"] = left_raw
                                latest_driver_frames["right_raw"] = right_raw
                                latest_driver_frames["timestamp"] = time.time()

                            if phone_ip:
                                send_binary_frame(
                                    video_sock,
                                    left_raw,
                                    right_raw,
                                    ls, rs, current_ipd,
                                    phone_ip
                                )
                        except Exception as e:
                            print(f"[BACKEND] Error sending binary frames: {e}")

                except Exception as e:
                    print(f"[DRIVER TCP] Error processing response: {e}")
            
            client_sock.close()
            
        except Exception as e:
            print(f"[DRIVER TCP] error: {e}")
            time.sleep(0.1)


# ============================================================
# VIDEO SENDER
# ============================================================

def video_sender():
    global phone_ip

    print(f"[VIDEO] Persistent sender started ({FPS} FPS)")
    frame_delay = 1.0 / FPS

    while True:
        start = time.perf_counter()
        target_ip = phone_ip

        if target_ip:
            try:
                with driver_frames_lock:
                    l_raw = latest_driver_frames["left_raw"]
                    r_raw = latest_driver_frames["right_raw"]

                with settings_lock:
                    ls, rs, cur_ipd = scale_left, scale_right, ipd

                if l_raw is not None and r_raw is not None:
                    send_binary_frame(
                        video_sock,
                        l_raw, r_raw,
                        ls, rs, cur_ipd,
                        target_ip
                    )
            except Exception as e:
                print(f"[VIDEO] Error: {e}")

        elapsed = time.perf_counter() - start
        time.sleep(max(0, frame_delay - elapsed))


# ============================================================
# BACKEND WINDOW
# ============================================================

class BackendWindow(QMainWindow):
    def __init__(self):
        super().__init__()
        self.setWindowTitle('LightVR Backend (DEPRECATED)')
        self.resize(1400, 1100)
        self.setMinimumSize(1200, 800)
        self.setMaximumSize(1920, 1200)

        root = QWidget()
        self.setCentralWidget(root)
        main_layout = QVBoxLayout(root)

        self.preview_label = QLabel()
        self.preview_label.setAlignment(Qt.AlignCenter)
        self.preview_label.setMinimumHeight(700)
        self.preview_label.setStyleSheet('background:#05070a; border:1px solid #263245;')
        main_layout.addWidget(self.preview_label, stretch=1)

        controls_box = QGroupBox('Settings')
        controls_layout = QFormLayout(controls_box)
        
        self.ipd_edit = QLineEdit()
        self.ipd_edit.setPlaceholderText('0')
        controls_layout.addRow('IPD px', self.ipd_edit)

        buttons = QHBoxLayout()
        self.apply_ipd_button = QPushButton('Apply IPD')
        buttons.addWidget(self.apply_ipd_button)
        controls_layout.addRow(buttons)

        self.state_label = QLabel()
        self.state_label.setStyleSheet('color:#bcd3e7;')
        controls_layout.addRow(self.state_label)
        main_layout.addWidget(controls_box)

        self.apply_ipd_button.clicked.connect(self.apply_ipd)

        with settings_lock:
            self.ipd_edit.setText(str(ipd))

        self.timer = QTimer(self)
        self.timer.timeout.connect(self.refresh)
        self.timer.start(33)
        self.refresh()

    def apply_ipd(self):
        global ipd
        text = self.ipd_edit.text().strip()
        if not text:
            value = 0
        else:
            value = int(float(text))
        with settings_lock:
            ipd = value
        self.refresh()

    def refresh(self):
        frame = build_preview_frame()
        if frame is not None and frame.size:
            rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
            h, w, ch = rgb.shape
            bytes_per_line = ch * w
            image = QImage(rgb.data, w, h, bytes_per_line, QImage.Format_RGB888).copy()
            pixmap = QPixmap.fromImage(image)
            self.preview_label.setPixmap(
                pixmap.scaled(
                    self.preview_label.size(),
                    Qt.KeepAspectRatio,
                    Qt.SmoothTransformation,
                )
            )

        with settings_lock:
            current_ipd = ipd
            current_ls = scale_left
            current_rs = scale_right

        imu = get_imu()
        rot = normalize_quaternion(imu.get('rot', [0, 0, 0, 1]))
        self.state_label.setText(
            f'phone={phone_ip if phone_ip else "not connected"} | '
            f'rot={rot[0]:.3f} {rot[1]:.3f} {rot[2]:.3f} {rot[3]:.3f} | '
            f'ls={current_ls:.2f} rs={current_rs:.2f} ipd={current_ipd}'
        )

    def resizeEvent(self, event):
        super().resizeEvent(event)
        if self.preview_label.pixmap() is not None:
            self.refresh()


# ============================================================
# MAIN
# ============================================================

def main():
    global send_video_to_phone

    print()
    print('==============================================')
    print('  DEPRECATED - LIGHTVR BACKEND (PYTHON)')
    print('==============================================')
    print()
    print('⚠️  WARNING: This Python backend is DEPRECATED!')
    print('   The optimized C++ driver no longer requires this backend.')
    print('   The driver now communicates directly with LightVRBridge.')
    print()
    print('   Expected improvements with new driver:')
    print('   - 17-35ms latency reduction')
    print('   - 20-40 FPS improvement')
    print('   - Lower CPU and memory usage')
    print('   - No Python dependency required')
    print()
    print('   This script is kept for reference/debugging only.')
    print('   For normal operation, use the optimized C++ driver.')
    print()
    print('==============================================')
    print()
    print('PHONE CONNECTION:')
    print(f'  IMU UDP: {IMU_PORT}')
    print(f'  Video/Settings UDP: {VIDEO_PORT}')
    print()
    print('DRIVER CONNECTION:')
    print(f'  TCP Server: 127.0.0.1:{DRIVER_TCP_PORT} (DEPRECATED)')
    print(f'  Protocol: JSON with IMU + Video frames (DEPRECATED)')
    print()
    print('VIDEO TO PHONE:')
    print(f'  Enabled: {send_video_to_phone}')
    print(f'  FPS: {FPS}')
    print(f'  Resolution: {EYE_WIDTH}x{EYE_HEIGHT}')
    print()

    threading.Thread(target=imu_receiver, daemon=True).start()
    threading.Thread(target=settings_receiver, daemon=True).start()
    threading.Thread(target=driver_tcp_server, daemon=True).start()
    threading.Thread(target=video_sender, daemon=True).start()

    print('[BACKEND] Ready for SteamVR driver connection (DEPRECATED)')
    print('[BACKEND] Qt control window started')
    print()

    app = QApplication([])
    window = BackendWindow()
    window.show()
    app.exec_()


if __name__ == '__main__':
    main()
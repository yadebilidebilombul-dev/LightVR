import sys
import time
import cv2
import numpy as np
import socket
import json
import os
from PyQt5.QtWidgets import (QApplication, QMainWindow, QWidget, QVBoxLayout, 
                             QHBoxLayout, QLabel, QSlider, QComboBox, QPushButton, 
                             QGroupBox, QSpinBox, QDoubleSpinBox, QFormLayout, QLineEdit, QSizePolicy)
from PyQt5.QtCore import Qt, QThread, pyqtSignal
from PyQt5.QtGui import QImage, QPixmap

class VideoThread(QThread):
    # Сигнал: кадр, маска хедсета, маска джойстика, смещение X/Y хедсета, смещение X/Y джойстика, FPS, расстояние хедсета, расстояние джойстика, IMU данные
    change_pixmap_signal = pyqtSignal(np.ndarray, np.ndarray, np.ndarray, int, int, int, int, float, float, float, dict)

    def __init__(self):
        super().__init__()
        self._run_flag = True
        self.cam_index = 0
        self.target_res = (640, 480)
        self.force_resize = False
        
        self.downscale_factor = 2

        # UDP socket SteamVR
        self.udp_socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.udp_target = ('127.0.0.1', 8888)

        # UDP socket для приема IMU от джойстика
        self.imu_socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.imu_socket.bind(('0.0.0.0', 4210))
        self.imu_socket.settimeout(0.01)
        self.imu_data = None

        # UDP socket для отправки данных контроллера в драйвер
        self.controller_socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.controller_target = ('127.0.0.1', 8889)

        # IMU quaternion fusion (Madgwick filter simplified)
        self.q = np.array([1.0, 0.0, 0.0, 0.0])  # [w, x, y, z]
        self.imu_seq = 0

        # Начальная позиция контроллера для теста (рядом с шлемом)
        self.controller_x = 0.3  # 30см справа от шлема
        self.controller_y = 1.5  # 1.5м высота
        self.controller_z = -0.5  # 50см вперед
        self.controller_position_valid = False

        # === ФИЗИЧЕСКИЕ ПАРАМЕТРЫ ПОСЛЕ КАЛИБРОВКИ ===
        self.camera_height = 2.74  # Высота в метрах
        self.camera_pitch = 38.7   # Угол наклона вниз в градусах

        self.wb_value = 50
        # Параметры хедсета
        self.h_min, self.h_max = 40, 130
        self.s_min, self.s_max = 100, 255
        self.v_min, self.v_max = 100, 255
        self.min_r, self.max_r = 10, 100
        # Параметры джойстика
        self.joy_h_min, self.joy_h_max = 10, 30
        self.joy_s_min, self.joy_s_max = 100, 255
        self.joy_v_min, self.joy_v_max = 100, 255
        self.joy_min_r, self.joy_max_r = 10, 100

        self.prev_time = 0
        self.fps = 0.0

        try:
            calib = np.load('camera_params_FHD.npz')
            self.camera_matrix = calib['camera_matrix']
            self.dist_coeffs = calib['dist_coeffs']
            self.focal_length = (self.camera_matrix[0, 0] + self.camera_matrix[1, 1]) / 2
            self.ball_diameter_mm = 40.0
            self.calib_loaded = True
        except:
            self.calib_loaded = False
            self.focal_length = 800.0 
            self.ball_diameter_mm = 40.0
            print("Калибровка не загружена. Фокусное расстояние задано примерно.")

        self.map1 = None
        self.map2 = None

    def run(self):
        cap = cv2.VideoCapture(self.cam_index, cv2.CAP_DSHOW)
        
        cap.set(cv2.CAP_PROP_AUTO_EXPOSURE, -1)
        cap.set(cv2.CAP_PROP_EXPOSURE, -13)
        cap.set(cv2.CAP_PROP_GAIN, 0)
        cap.set(cv2.CAP_PROP_BRIGHTNESS, 0)
        cap.set(cv2.CAP_PROP_FPS, 60)
        
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, self.target_res[0])
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self.target_res[1]) 
        
        self.prev_time = time.time()

        if self.calib_loaded:
            h, w = self.target_res[1], self.target_res[0]
            self.map1, self.map2 = cv2.initUndistortRectifyMap(
                self.camera_matrix, self.dist_coeffs, None, None, (w, h), cv2.CV_16SC2
            )

        while self._run_flag:
            ret, frame = cap.read()
            if not ret:
                self.msleep(10)
                continue

            curr_time = time.time()
            dt = curr_time - self.prev_time
            self.prev_time = curr_time
            if dt > 0:
                self.fps = 0.9 * self.fps + 0.1 * (1.0 / dt)

            if self.force_resize or frame.shape[1] != self.target_res[0] or frame.shape[0] != self.target_res[1]:
                frame = cv2.resize(frame, self.target_res)

            h, w = frame.shape[:2]

            if self.calib_loaded and self.map1 is not None:
                frame = cv2.remap(frame, self.map1, self.map2, cv2.INTER_LINEAR)

            wb_factor = (self.wb_value - 50) / 50.0
            if wb_factor != 0:
                b, g, r = cv2.split(frame)
                r = np.clip(r * (1.0 + wb_factor * 0.5), 0, 255).astype(np.uint8)
                b = np.clip(b * (1.0 - wb_factor * 0.5), 0, 255).astype(np.uint8)
                frame = cv2.merge([b, g, r])

            factor = max(1, self.downscale_factor)
            if factor > 1:
                proc_w, proc_h = w // factor, h // factor
                proc_frame = cv2.resize(frame, (proc_w, proc_h), interpolation=cv2.INTER_NEAREST)
            else:
                proc_frame = frame.copy()
                proc_w, proc_h = w, h

            cx, cy = proc_w // 2, proc_h // 2

            hsv = cv2.cvtColor(proc_frame, cv2.COLOR_BGR2HSV)
            lower_bound = np.array([self.h_min, self.s_min, self.v_min])
            upper_bound = np.array([self.h_max, self.s_max, self.v_max])
            
            if self.h_min > self.h_max:
                mask1 = cv2.inRange(hsv, np.array([self.h_min, self.s_min, self.v_min]), np.array([179, self.s_max, self.v_max]))
                mask2 = cv2.inRange(hsv, np.array([0, self.s_min, self.v_min]), np.array([self.h_max, self.s_max, self.v_max]))
                mask = cv2.bitwise_or(mask1, mask2)
            else:
                mask = cv2.inRange(hsv, lower_bound, upper_bound)

            blurred_mask = cv2.GaussianBlur(mask, (5, 5), 0)
            contours, _ = cv2.findContours(blurred_mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

            offset_x, offset_y = 0, 0
            distance_mm = 0.0

            cv2.line(proc_frame, (cx - 15, cy), (cx + 15, cy), (0, 255, 255), 2)
            cv2.line(proc_frame, (cx, cy - 15), (cx, cy + 15), (0, 255, 255), 2)

            if contours:
                scaled_min_area = np.pi * (max(1, self.min_r / factor))**2
                scaled_max_area = np.pi * (max(1, self.max_r / factor))**2

                valid_contours = [cnt for cnt in contours if scaled_min_area <= cv2.contourArea(cnt) <= scaled_max_area]

                if valid_contours:
                    best_contour = max(valid_contours, key=cv2.contourArea)
                    M = cv2.moments(best_contour)
                    
                    if M['m00'] > 0:
                        circle_x = M['m10'] / M['m00']
                        circle_y = M['m01'] / M['m00']

                        area_px = M['m00']
                        equivalent_diameter_px = 2 * np.sqrt(area_px / np.pi)

                        offset_x = int((circle_x - cx) * factor)
                        offset_y = int((circle_y - cy) * factor)

                        apparent_diameter_px = equivalent_diameter_px * factor

                        if apparent_diameter_px > 0:
                            distance_mm = (self.focal_length * self.ball_diameter_mm) / apparent_diameter_px

                        cv2.circle(proc_frame, (int(circle_x), int(circle_y)), int(equivalent_diameter_px / 2), (0, 255, 0), 2)
                        cv2.circle(proc_frame, (int(circle_x), int(circle_y)), 3, (0, 0, 255), -1)
                        cv2.line(proc_frame, (cx, cy), (int(circle_x), int(circle_y)), (255, 0, 0), 2)

                        # === ФИЗИЧЕСКАЯ ПРОЕКЦИЯ КООРДИНАТ ===
                        # 1. Считаем локальные метры по пинхол-модели (без инверсий!)
                        # OpenCV оси: X вправо, Y вниз, Z от камеры (вперед)
                        x_c = (offset_x * distance_mm) / self.focal_length / 1000.0
                        y_c = (offset_y * distance_mm) / self.focal_length / 1000.0
                        z_c = distance_mm / 1000.0

                        # 2. Тригонометрический поворот камеры (Pitch)
                        theta = np.radians(self.camera_pitch)

                        # Z смотрит вниз-вперед, Y смотрит вниз-назад к стене
                        forward_m = z_c * np.cos(theta) - y_c * np.sin(theta)
                        up_m      = -z_c * np.sin(theta) - y_c * np.cos(theta)
                        right_m   = x_c

                        # 3. Добавляем физическую высоту (считаем пол за 0)
                        up_m += self.camera_height

                        # 4. Маппинг в оси вашего SteamVR драйвера
                        steamvr_x = forward_m
                        steamvr_y = up_m
                        steamvr_z = right_m

                        message = f"{steamvr_x:.6f},{steamvr_y:.6f},{steamvr_z:.6f}"
                        try:
                            self.udp_socket.sendto(message.encode('utf-8'), self.udp_target)
                        except Exception:
                            pass

            # === ПРИЕМ IMU ОТ ДЖОЙСТИКА ===
            try:
                data, _ = self.imu_socket.recvfrom(512)
                self.imu_data = json.loads(data.decode('utf-8'))
                
                # Обновляем кватернион ориентации из IMU данных
                if self.imu_data and 'gyro' in self.imu_data:
                    gyro = np.array(self.imu_data['gyro'])  # [x, y, z] rad/s
                    accel = np.array(self.imu_data['accel'])  # [x, y, z] m/s^2
                    
                    # Упрощенная фильтрация Madgwick
                    # Используем только gyro для ориентации (accel можно добавить для коррекции дрейфа)
                    dt = 0.01  # Предполагаем 100Hz
                    
                    # Интеграция угловой скорости
                    omega = gyro
                    omega_norm = np.linalg.norm(omega)
                    if omega_norm > 0.001:
                        # Кватернион вращения из угловой скорости
                        half_angle = omega_norm * dt / 2
                        sin_half = np.sin(half_angle)
                        cos_half = np.cos(half_angle)
                        dq = np.array([cos_half, 
                                      (omega[0] / omega_norm) * sin_half,
                                      (omega[1] / omega_norm) * sin_half,
                                      (omega[2] / omega_norm) * sin_half])
                        
                        # Умножаем кватернионы
                        self.q = self.quaternion_multiply(self.q, dq)
                        self.q = self.q / np.linalg.norm(self.q)  # Нормализация
            except:
                pass

            # === ТРЕКИНГ ДЖОЙСТИКА ===
            joy_lower_bound = np.array([self.joy_h_min, self.joy_s_min, self.joy_v_min])
            joy_upper_bound = np.array([self.joy_h_max, self.joy_s_max, self.joy_v_max])
            
            if self.joy_h_min > self.joy_h_max:
                joy_mask1 = cv2.inRange(hsv, np.array([self.joy_h_min, self.joy_s_min, self.joy_v_min]), np.array([179, self.joy_s_max, self.joy_v_max]))
                joy_mask2 = cv2.inRange(hsv, np.array([0, self.joy_s_min, self.joy_v_min]), np.array([self.joy_h_max, self.joy_s_max, self.joy_v_max]))
                joy_mask = cv2.bitwise_or(joy_mask1, joy_mask2)
            else:
                joy_mask = cv2.inRange(hsv, joy_lower_bound, joy_upper_bound)

            joy_blurred_mask = cv2.GaussianBlur(joy_mask, (5, 5), 0)
            joy_contours, _ = cv2.findContours(joy_blurred_mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

            joy_offset_x, joy_offset_y = 0, 0
            joy_distance_mm = 0.0

            if joy_contours:
                joy_scaled_min_area = np.pi * (max(1, self.joy_min_r / factor))**2
                joy_scaled_max_area = np.pi * (max(1, self.joy_max_r / factor))**2

                joy_valid_contours = [cnt for cnt in joy_contours if joy_scaled_min_area <= cv2.contourArea(cnt) <= joy_scaled_max_area]

                if joy_valid_contours:
                    joy_best_contour = max(joy_valid_contours, key=cv2.contourArea)
                    joy_M = cv2.moments(joy_best_contour)
                    
                    if joy_M['m00'] > 0:
                        joy_circle_x = joy_M['m10'] / joy_M['m00']
                        joy_circle_y = joy_M['m01'] / joy_M['m00']

                        joy_area_px = joy_M['m00']
                        joy_equivalent_diameter_px = 2 * np.sqrt(joy_area_px / np.pi)

                        joy_offset_x = int((joy_circle_x - cx) * factor)
                        joy_offset_y = int((joy_circle_y - cy) * factor)

                        joy_apparent_diameter_px = joy_equivalent_diameter_px * factor

                        if joy_apparent_diameter_px > 0:
                            joy_distance_mm = (self.focal_length * self.ball_diameter_mm) / joy_apparent_diameter_px

                        cv2.circle(proc_frame, (int(joy_circle_x), int(joy_circle_y)), int(joy_equivalent_diameter_px / 2), (255, 165, 0), 2)
                        cv2.circle(proc_frame, (int(joy_circle_x), int(joy_circle_y)), 3, (255, 0, 255), -1)
                        cv2.line(proc_frame, (cx, cy), (int(joy_circle_x), int(joy_circle_y)), (255, 255, 0), 2)

                        # === ОТПРАВКА ДАННЫХ КОНТРОЛЛЕРА В ДРАЙВЕР ===
                        # Используем те же расчеты позиции, что и для хедсета
                        joy_distance_m = joy_distance_mm / 1000.0
                        
                        # Нормализация координат
                        joy_x_norm = (joy_circle_x - w / 2) / (w / 2)
                        joy_y_norm = (joy_circle_y - h / 2) / (h / 2)
                        
                        # Применяем физическую модель (как для хедсета)
                        joy_forward_m = joy_x_norm * joy_distance_m * 0.8
                        joy_right_m = joy_y_norm * joy_distance_m * 0.8
                        joy_up_m = joy_distance_m
                        
                        # Добавляем высоту камеры
                        joy_up_m += self.camera_height
                        
                        # Маппинг в оси SteamVR
                        joy_steamvr_x = joy_forward_m
                        joy_steamvr_y = joy_up_m
                        joy_steamvr_z = joy_right_m
                        
                        # Обновляем сохраненную позицию контроллера
                        self.controller_x = joy_steamvr_x
                        self.controller_y = joy_steamvr_y
                        self.controller_z = joy_steamvr_z
                        self.controller_position_valid = True

            # === ОТПРАВКА ДАННЫХ КОНТРОЛЛЕРА В ДРАЙВЕР (всегда) ===
            # Кнопка из IMU данных
            joy_button = self.imu_data.get('button', False) if self.imu_data else False
            
            # Формируем JSON для контроллера
            self.imu_seq += 1
            controller_data = {
                "x": self.controller_x,
                "y": self.controller_y,
                "z": self.controller_z,
                "qw": float(self.q[0]),
                "qx": float(self.q[1]),
                "qy": float(self.q[2]),
                "qz": float(self.q[3]),
                "button": joy_button,
                "seq": self.imu_seq
            }
            
            # Логирование для отладки
            if self.imu_seq % 10 == 0:
                print(f"Controller: x={self.controller_x:.3f}, y={self.controller_y:.3f}, z={self.controller_z:.3f}, q=[{self.q[0]:.3f},{self.q[1]:.3f},{self.q[2]:.3f},{self.q[3]:.3f}]")
            
            try:
                self.controller_socket.sendto(
                    json.dumps(controller_data).encode('utf-8'),
                    self.controller_target
                )
            except Exception:
                pass

            self.change_pixmap_signal.emit(proc_frame, mask, joy_mask, offset_x, offset_y, joy_offset_x, joy_offset_y, self.fps, distance_mm, joy_distance_mm, self.imu_data or {})

    def quaternion_multiply(self, q1, q2):
        """Умножение кватернионов q1 * q2"""
        w1, x1, y1, z1 = q1
        w2, x2, y2, z2 = q2
        return np.array([
            w1*w2 - x1*x2 - y1*y2 - z1*z2,
            w1*x2 + x1*w2 + y1*z2 - z1*y2,
            w1*y2 - x1*z2 + y1*w2 + z1*x2,
            w1*z2 + x1*y2 - y1*x2 + z1*w2
        ])

    def stop(self):
        self._run_flag = False
        self.udp_socket.close()
        self.imu_socket.close()
        self.controller_socket.close()
        self.wait()

class MainWindow(QMainWindow):
    def __init__(self):
        super().__init__()
        self.setWindowTitle("OpenCV Tracker (Физическая модель комнаты)")
        self.setGeometry(100, 100, 1400, 900)

        self.thread = None
        self.settings_file = "tracker_settings.json"
        self.initUI()
        self.load_settings()

    def initUI(self):
        main_widget = QWidget()
        self.setCentralWidget(main_widget)
        main_layout = QHBoxLayout(main_widget)

        # === ЛЕВАЯ ПАНЕЛЬ ===
        left_panel = QVBoxLayout()
        main_layout.addLayout(left_panel, 1)

        # 1. Камера и оптимизация
        cam_group = QGroupBox("1. Камера и Расположение")
        cam_layout = QFormLayout()
        
        self.combo_cam = QComboBox()
        for i in range(5):
            self.combo_cam.addItem(f"Камера {i}", i)
            
        self.combo_res = QComboBox()
        self.combo_res.addItems(["640x480", "1920x1080", "Свое"])
        self.combo_res.currentIndexChanged.connect(self.toggle_custom_res)

        self.custom_w = QLineEdit("1280")
        self.custom_h = QLineEdit("720")
        self.custom_w.setEnabled(False)
        self.custom_h.setEnabled(False)

        self.spin_downscale = QSpinBox()
        self.spin_downscale.setRange(1, 10)
        self.spin_downscale.setValue(2)
        self.spin_downscale.valueChanged.connect(self.update_downscale_settings)

        # Новые поля для точной физики
        self.spin_camera_height = QSpinBox()
        self.spin_camera_height.setRange(50, 400)
        self.spin_camera_height.setValue(274)
        self.spin_camera_height.setSuffix(" см")
        self.spin_camera_height.valueChanged.connect(self.update_extrinsic_settings)

        self.spin_camera_pitch = QDoubleSpinBox()
        self.spin_camera_pitch.setRange(0.0, 90.0)
        self.spin_camera_pitch.setSingleStep(0.1)
        self.spin_camera_pitch.setValue(38.7)
        self.spin_camera_pitch.setSuffix(" °")
        self.spin_camera_pitch.valueChanged.connect(self.update_extrinsic_settings)

        self.slider_wb = QSlider(Qt.Horizontal)
        self.slider_wb.setRange(0, 100)
        self.slider_wb.setValue(50)
        self.slider_wb.valueChanged.connect(self.update_wb_settings)

        self.btn_start = QPushButton("Запуск")
        self.btn_start.clicked.connect(self.toggle_camera)

        cam_layout.addRow("Индекс камеры:", self.combo_cam)
        cam_layout.addRow("Разрешение:", self.combo_res)
        cam_layout.addRow("Даунскейлинг:", self.spin_downscale)
        cam_layout.addRow("Высота (Y):", self.spin_camera_height)
        cam_layout.addRow("Наклон (Pitch):", self.spin_camera_pitch)
        cam_layout.addRow("White Balance:", self.slider_wb)
        cam_layout.addRow(self.btn_start)
        cam_group.setLayout(cam_layout)
        left_panel.addWidget(cam_group)

        # 2. Выбор цвета (Hue)
        color_group = QGroupBox("2. Выбор цвета (Hue)")
        color_layout = QHBoxLayout()
        
        slider_container = QWidget()
        slider_container.setFixedSize(60, 150)
        slider_container.setStyleSheet("""
            QWidget {
                background: qlineargradient(x1:0, y1:1, x2:0, y2:0, 
                stop:0 red, stop:0.16 yellow, stop:0.33 green, 
                stop:0.5 cyan, stop:0.66 blue, stop:0.83 magenta, stop:1 red);
                border-radius: 5px;
            }
        """)
        slider_layout = QHBoxLayout(slider_container)
        slider_layout.setContentsMargins(5, 5, 5, 5)

        self.slider_h_min = QSlider(Qt.Vertical)
        self.slider_h_max = QSlider(Qt.Vertical)
        for sl in (self.slider_h_min, self.slider_h_max):
            sl.setRange(0, 179)
            sl.setStyleSheet("QSlider::handle:vertical { background: white; border: 1px solid black; height: 10px; margin: 0 -4px;}")
            sl.valueChanged.connect(self.update_hsv_settings)
            slider_layout.addWidget(sl)
            
        self.slider_h_min.setValue(40)
        self.slider_h_max.setValue(130)

        color_layout.addWidget(QLabel("Min\nHue"))
        color_layout.addWidget(slider_container)
        color_layout.addWidget(QLabel("Max\nHue"))
        color_group.setLayout(color_layout)
        left_panel.addWidget(color_group)

        # 3. Насыщенность (Saturation)
        sat_group = QGroupBox("3. Насыщенность (Saturation)")
        sat_layout = QHBoxLayout()
        
        self.slider_s_min = QSlider(Qt.Horizontal)
        self.slider_s_max = QSlider(Qt.Horizontal)
        for sl in (self.slider_s_min, self.slider_s_max):
            sl.setRange(0, 255)
            sl.valueChanged.connect(self.update_sv_settings)
            
        self.slider_s_min.setValue(100)
        self.slider_s_max.setValue(255)

        sat_layout.addWidget(QLabel("Min S"))
        sat_layout.addWidget(self.slider_s_min)
        sat_layout.addWidget(QLabel("Max S"))
        sat_layout.addWidget(self.slider_s_max)
        sat_group.setLayout(sat_layout)
        left_panel.addWidget(sat_group)

        # 4. Яркость (Value/Brightness)
        val_group = QGroupBox("4. Яркость (Value)")
        val_layout = QHBoxLayout()
        
        self.slider_v_min = QSlider(Qt.Horizontal)
        self.slider_v_max = QSlider(Qt.Horizontal)
        for sl in (self.slider_v_min, self.slider_v_max):
            sl.setRange(0, 255)
            sl.valueChanged.connect(self.update_sv_settings)
            
        self.slider_v_min.setValue(100)
        self.slider_v_max.setValue(255)

        val_layout.addWidget(QLabel("Min V"))
        val_layout.addWidget(self.slider_v_min)
        val_layout.addWidget(QLabel("Max V"))
        val_layout.addWidget(self.slider_v_max)
        val_group.setLayout(val_layout)
        left_panel.addWidget(val_group)

        # 2b. Выбор цвета джойстика (Hue)
        joy_color_group = QGroupBox("2b. Цвет джойстика (Hue)")
        joy_color_layout = QHBoxLayout()
        
        joy_slider_container = QWidget()
        joy_slider_container.setFixedSize(60, 150)
        joy_slider_container.setStyleSheet("""
            QWidget {
                background: qlineargradient(x1:0, y1:1, x2:0, y2:0, 
                stop:0 red, stop:0.16 yellow, stop:0.33 green, 
                stop:0.5 cyan, stop:0.66 blue, stop:0.83 magenta, stop:1 red);
                border-radius: 5px;
            }
        """)
        joy_slider_layout = QHBoxLayout(joy_slider_container)
        joy_slider_layout.setContentsMargins(5, 5, 5, 5)

        self.slider_joy_h_min = QSlider(Qt.Vertical)
        self.slider_joy_h_max = QSlider(Qt.Vertical)
        for sl in (self.slider_joy_h_min, self.slider_joy_h_max):
            sl.setRange(0, 179)
            sl.setStyleSheet("QSlider::handle:vertical { background: white; border: 1px solid black; height: 10px; margin: 0 -4px;}")
            sl.valueChanged.connect(self.update_joy_hsv_settings)
            joy_slider_layout.addWidget(sl)
            
        self.slider_joy_h_min.setValue(10)
        self.slider_joy_h_max.setValue(30)

        joy_color_layout.addWidget(QLabel("Min\nJoy"))
        joy_color_layout.addWidget(joy_slider_container)
        joy_color_layout.addWidget(QLabel("Max\nJoy"))
        joy_color_group.setLayout(joy_color_layout)
        left_panel.addWidget(joy_color_group)

        # 3b. Насыщенность джойстика (Saturation)
        joy_sat_group = QGroupBox("3b. Насыщенность джойстика (Saturation)")
        joy_sat_layout = QHBoxLayout()
        
        self.slider_joy_s_min = QSlider(Qt.Horizontal)
        self.slider_joy_s_max = QSlider(Qt.Horizontal)
        for sl in (self.slider_joy_s_min, self.slider_joy_s_max):
            sl.setRange(0, 255)
            sl.valueChanged.connect(self.update_joy_sv_settings)
            
        self.slider_joy_s_min.setValue(100)
        self.slider_joy_s_max.setValue(255)

        joy_sat_layout.addWidget(QLabel("Min S"))
        joy_sat_layout.addWidget(self.slider_joy_s_min)
        joy_sat_layout.addWidget(QLabel("Max S"))
        joy_sat_layout.addWidget(self.slider_joy_s_max)
        joy_sat_group.setLayout(joy_sat_layout)
        left_panel.addWidget(joy_sat_group)

        # 4b. Яркость джойстика (Value/Brightness)
        joy_val_group = QGroupBox("4b. Яркость джойстика (Value)")
        joy_val_layout = QHBoxLayout()
        
        self.slider_joy_v_min = QSlider(Qt.Horizontal)
        self.slider_joy_v_max = QSlider(Qt.Horizontal)
        for sl in (self.slider_joy_v_min, self.slider_joy_v_max):
            sl.setRange(0, 255)
            sl.valueChanged.connect(self.update_joy_sv_settings)
            
        self.slider_joy_v_min.setValue(100)
        self.slider_joy_v_max.setValue(255)

        joy_val_layout.addWidget(QLabel("Min V"))
        joy_val_layout.addWidget(self.slider_joy_v_min)
        joy_val_layout.addWidget(QLabel("Max V"))
        joy_val_layout.addWidget(self.slider_joy_v_max)
        joy_val_group.setLayout(joy_val_layout)
        left_panel.addWidget(joy_val_group)

        # 5. Поиск шарика (Площадь)
        circle_group = QGroupBox("5. Поиск шарика (Лимиты размера)")
        circle_layout = QFormLayout()

        self.spin_min_r = QSpinBox()
        self.spin_min_r.setRange(1, 500)
        self.spin_min_r.setValue(10)
        
        self.spin_max_r = QSpinBox()
        self.spin_max_r.setRange(1, 1000)
        self.spin_max_r.setValue(100)

        for spin in (self.spin_min_r, self.spin_max_r):
            spin.valueChanged.connect(self.update_contour_settings)

        circle_layout.addRow("Мин. Радиус:", self.spin_min_r)
        circle_layout.addRow("Макс. Радиус:", self.spin_max_r)
        circle_group.setLayout(circle_layout)
        left_panel.addWidget(circle_group)

        # 5b. Поиск шарика джойстика (Площадь)
        joy_circle_group = QGroupBox("5b. Размер джойстика (Лимиты)")
        joy_circle_layout = QFormLayout()

        self.spin_joy_min_r = QSpinBox()
        self.spin_joy_min_r.setRange(1, 500)
        self.spin_joy_min_r.setValue(10)
        
        self.spin_joy_max_r = QSpinBox()
        self.spin_joy_max_r.setRange(1, 1000)
        self.spin_joy_max_r.setValue(100)

        for spin in (self.spin_joy_min_r, self.spin_joy_max_r):
            spin.valueChanged.connect(self.update_joy_contour_settings)

        joy_circle_layout.addRow("Мин. Радиус Joy:", self.spin_joy_min_r)
        joy_circle_layout.addRow("Макс. Радиус Joy:", self.spin_joy_max_r)
        joy_circle_group.setLayout(joy_circle_layout)
        left_panel.addWidget(joy_circle_group)

        # 6. Телеметрия + FPS
        data_group = QGroupBox("6. Данные телеметрии")
        data_layout = QVBoxLayout()
        self.lbl_fps = QLabel("FPS: 0.0")
        self.lbl_offset_x = QLabel("Смещение X: 0 px")
        self.lbl_offset_y = QLabel("Смещение Y: 0 px")
        self.lbl_distance = QLabel("Расстояние: 0.0 mm")
        self.lbl_joy_offset_x = QLabel("Joy X: 0 px")
        self.lbl_joy_offset_y = QLabel("Joy Y: 0 px")
        self.lbl_joy_distance = QLabel("Joy Dist: 0.0 mm")
        self.lbl_imu_status = QLabel("IMU: Нет")
        
        self.lbl_fps.setStyleSheet("font-size: 15px; font-weight: bold; color: green;")
        self.lbl_offset_x.setStyleSheet("font-size: 14px; font-weight: bold;")
        self.lbl_offset_y.setStyleSheet("font-size: 14px; font-weight: bold;")
        self.lbl_distance.setStyleSheet("font-size: 14px; font-weight: bold; color: blue;")
        self.lbl_joy_offset_x.setStyleSheet("font-size: 14px; font-weight: bold; color: orange;")
        self.lbl_joy_offset_y.setStyleSheet("font-size: 14px; font-weight: bold; color: orange;")
        self.lbl_joy_distance.setStyleSheet("font-size: 14px; font-weight: bold; color: orange;")
        self.lbl_imu_status.setStyleSheet("font-size: 14px; font-weight: bold; color: purple;")
        
        data_layout.addWidget(self.lbl_fps)
        data_layout.addWidget(QLabel("--- Хедсет ---"))
        data_layout.addWidget(self.lbl_offset_x)
        data_layout.addWidget(self.lbl_offset_y)
        data_layout.addWidget(self.lbl_distance)
        data_layout.addWidget(QLabel("--- Джойстик ---"))
        data_layout.addWidget(self.lbl_joy_offset_x)
        data_layout.addWidget(self.lbl_joy_offset_y)
        data_layout.addWidget(self.lbl_joy_distance)
        data_layout.addWidget(self.lbl_imu_status)
        data_group.setLayout(data_layout)
        left_panel.addWidget(data_group)
        left_panel.addStretch()

        # === ПРАВАЯ ПАНЕЛЬ: ВИДЕО ===
        right_panel = QVBoxLayout()
        main_layout.addLayout(right_panel, 3)

        self.lbl_video_orig = QLabel("Превью (Даунскейл)")
        self.lbl_video_orig.setAlignment(Qt.AlignCenter)
        self.lbl_video_orig.setStyleSheet("border: 2px solid gray; background-color: black;")
        self.lbl_video_orig.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Ignored)

        self.lbl_video_bin = QLabel("Маска (Даунскейл)")
        self.lbl_video_bin.setAlignment(Qt.AlignCenter)
        self.lbl_video_bin.setStyleSheet("border: 2px solid gray; background-color: black;")
        self.lbl_video_bin.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Ignored)

        right_panel.addWidget(QLabel("<b>Пайплайн: Сжатое видео с трекингом</b>"))
        right_panel.addWidget(self.lbl_video_orig, 1)
        right_panel.addWidget(QLabel("<b>Пайплайн: Сжатая маска</b>"))
        right_panel.addWidget(self.lbl_video_bin, 1)

    def toggle_custom_res(self):
        is_custom = self.combo_res.currentText() == "Свое"
        self.custom_w.setEnabled(is_custom)
        self.custom_h.setEnabled(is_custom)

    def toggle_camera(self):
        if self.thread is None or not self.thread.isRunning():
            self.thread = VideoThread()
            self.thread.cam_index = self.combo_cam.currentData()
            
            res_text = self.combo_res.currentText()
            if res_text == "640x480":
                self.thread.target_res = (640, 480)
            elif res_text == "1920x1080":
                self.thread.target_res = (1920, 1080)
            else:
                self.thread.target_res = (int(self.custom_w.text()), int(self.custom_h.text()))
                self.thread.force_resize = True

            self.update_downscale_settings()
            self.update_extrinsic_settings()
            self.update_hsv_settings()
            self.update_sv_settings()
            self.update_wb_settings()
            self.update_contour_settings()
            self.update_joy_hsv_settings()
            self.update_joy_sv_settings()
            self.update_joy_contour_settings()

            self.thread.change_pixmap_signal.connect(self.update_image)
            self.thread.start()
            self.btn_start.setText("Остановить")
        else:
            self.thread.stop()
            self.thread = None
            self.btn_start.setText("Запуск")

    def update_downscale_settings(self):
        if self.thread:
            self.thread.downscale_factor = self.spin_downscale.value()

    def update_extrinsic_settings(self):
        if self.thread:
            self.thread.camera_height = self.spin_camera_height.value() / 100.0
            self.thread.camera_pitch = self.spin_camera_pitch.value()

    def update_hsv_settings(self):
        if self.thread:
            self.thread.h_min = self.slider_h_min.value()
            self.thread.h_max = self.slider_h_max.value()

    def update_sv_settings(self):
        if self.thread:
            self.thread.s_min = self.slider_s_min.value()
            self.thread.s_max = self.slider_s_max.value()
            self.thread.v_min = self.slider_v_min.value()
            self.thread.v_max = self.slider_v_max.value()

    def update_wb_settings(self):
        if self.thread:
            self.thread.wb_value = self.slider_wb.value()

    def update_contour_settings(self):
        if self.thread:
            self.thread.min_r = self.spin_min_r.value()
            self.thread.max_r = self.spin_max_r.value()

    def update_joy_hsv_settings(self):
        if self.thread:
            self.thread.joy_h_min = self.slider_joy_h_min.value()
            self.thread.joy_h_max = self.slider_joy_h_max.value()

    def update_joy_sv_settings(self):
        if self.thread:
            self.thread.joy_s_min = self.slider_joy_s_min.value()
            self.thread.joy_s_max = self.slider_joy_s_max.value()
            self.thread.joy_v_min = self.slider_joy_v_min.value()
            self.thread.joy_v_max = self.slider_joy_v_max.value()

    def update_joy_contour_settings(self):
        if self.thread:
            self.thread.joy_min_r = self.spin_joy_min_r.value()
            self.thread.joy_max_r = self.spin_joy_max_r.value()

    def update_image(self, proc_frame, mask, joy_mask, off_x, off_y, joy_off_x, joy_off_y, fps, distance_mm, joy_distance_mm, imu_data):
        w_orig = self.lbl_video_orig.width()
        h_orig = self.lbl_video_orig.height()
        if w_orig > 0 and h_orig > 0:
            h, w, ch = proc_frame.shape
            q_img = QImage(proc_frame.data, w, h, ch * w, QImage.Format_BGR888)
            pix_orig = QPixmap.fromImage(q_img).scaled(w_orig, h_orig, Qt.KeepAspectRatio, Qt.FastTransformation)
            self.lbl_video_orig.setPixmap(pix_orig)

        w_bin = self.lbl_video_bin.width()
        h_bin = self.lbl_video_bin.height()
        if w_bin > 0 and h_bin > 0:
            h, w = mask.shape
            # Создаем цветную маску: оранжевый для хедсета, голубой для джойстика
            color_mask = np.zeros((h, w, 3), dtype=np.uint8)
            # Оранжевый (BGR: 0, 165, 255) для хедсета
            color_mask[mask > 0] = [0, 165, 255]
            # Голубой (BGR: 255, 191, 0) для джойстика
            color_mask[joy_mask > 0] = [255, 191, 0]
            
            q_img_mask = QImage(color_mask.data, w, h, ch * w, QImage.Format_BGR888)
            pix_mask = QPixmap.fromImage(q_img_mask).scaled(w_bin, h_bin, Qt.KeepAspectRatio, Qt.FastTransformation)
            self.lbl_video_bin.setPixmap(pix_mask)

        self.lbl_fps.setText(f"FPS: {fps:.1f}")
        self.lbl_offset_x.setText(f"Смещение X: {off_x} px")
        self.lbl_offset_y.setText(f"Смещение Y: {off_y} px")
        self.lbl_distance.setText(f"Расстояние: {distance_mm:.1f} mm")
        self.lbl_joy_offset_x.setText(f"Joy X: {joy_off_x} px")
        self.lbl_joy_offset_y.setText(f"Joy Y: {joy_off_y} px")
        self.lbl_joy_distance.setText(f"Joy Dist: {joy_distance_mm:.1f} mm")
        
        if imu_data:
            self.lbl_imu_status.setText(f"IMU: OK (seq={imu_data.get('seq', 'N/A')})")
        else:
            self.lbl_imu_status.setText("IMU: Нет")

    def closeEvent(self, event):
        if self.thread:
            self.thread.stop()
        self.save_settings()
        event.accept()

    def save_settings(self):
        settings = {
            "cam_index": self.combo_cam.currentData(),
            "resolution": self.combo_res.currentText(),
            "custom_width": self.custom_w.text(),
            "custom_height": self.custom_h.text(),
            "downscale_factor": self.spin_downscale.value(),
            "camera_height": self.spin_camera_height.value(),
            "camera_pitch": self.spin_camera_pitch.value(),
            "wb_value": self.slider_wb.value(),
            "h_min": self.slider_h_min.value(),
            "h_max": self.slider_h_max.value(),
            "s_min": self.slider_s_min.value(),
            "s_max": self.slider_s_max.value(),
            "v_min": self.slider_v_min.value(),
            "v_max": self.slider_v_max.value(),
            "min_r": self.spin_min_r.value(),
            "max_r": self.spin_max_r.value(),
            "joy_h_min": self.slider_joy_h_min.value(),
            "joy_h_max": self.slider_joy_h_max.value(),
            "joy_s_min": self.slider_joy_s_min.value(),
            "joy_s_max": self.slider_joy_s_max.value(),
            "joy_v_min": self.slider_joy_v_min.value(),
            "joy_v_max": self.slider_joy_v_max.value(),
            "joy_min_r": self.spin_joy_min_r.value(),
            "joy_max_r": self.spin_joy_max_r.value()
        }
        
        try:
            with open(self.settings_file, 'w', encoding='utf-8') as f:
                json.dump(settings, f, indent=4, ensure_ascii=False)
        except Exception as e:
            pass

    def load_settings(self):
        if not os.path.exists(self.settings_file):
            return
        
        try:
            with open(self.settings_file, 'r', encoding='utf-8') as f:
                settings = json.load(f)
            
            if "cam_index" in settings:
                index = self.combo_cam.findData(settings["cam_index"])
                if index >= 0:
                    self.combo_cam.setCurrentIndex(index)
            if "resolution" in settings:
                index = self.combo_res.findText(settings["resolution"])
                if index >= 0:
                    self.combo_res.setCurrentIndex(index)
            if "custom_width" in settings: self.custom_w.setText(settings["custom_width"])
            if "custom_height" in settings: self.custom_h.setText(settings["custom_height"])
            if "downscale_factor" in settings: self.spin_downscale.setValue(settings["downscale_factor"])
            if "camera_height" in settings: self.spin_camera_height.setValue(settings["camera_height"])
            if "camera_pitch" in settings: self.spin_camera_pitch.setValue(settings["camera_pitch"])
            if "wb_value" in settings: self.slider_wb.setValue(settings["wb_value"])
            if "h_min" in settings: self.slider_h_min.setValue(settings["h_min"])
            if "h_max" in settings: self.slider_h_max.setValue(settings["h_max"])
            if "s_min" in settings: self.slider_s_min.setValue(settings["s_min"])
            if "s_max" in settings: self.slider_s_max.setValue(settings["s_max"])
            if "v_min" in settings: self.slider_v_min.setValue(settings["v_min"])
            if "v_max" in settings: self.slider_v_max.setValue(settings["v_max"])
            if "min_r" in settings: self.spin_min_r.setValue(settings["min_r"])
            if "max_r" in settings: self.spin_max_r.setValue(settings["max_r"])
            if "joy_h_min" in settings: self.slider_joy_h_min.setValue(settings["joy_h_min"])
            if "joy_h_max" in settings: self.slider_joy_h_max.setValue(settings["joy_h_max"])
            if "joy_s_min" in settings: self.slider_joy_s_min.setValue(settings["joy_s_min"])
            if "joy_s_max" in settings: self.slider_joy_s_max.setValue(settings["joy_s_max"])
            if "joy_v_min" in settings: self.slider_joy_v_min.setValue(settings["joy_v_min"])
            if "joy_v_max" in settings: self.slider_joy_v_max.setValue(settings["joy_v_max"])
            if "joy_min_r" in settings: self.spin_joy_min_r.setValue(settings["joy_min_r"])
            if "joy_max_r" in settings: self.spin_joy_max_r.setValue(settings["joy_max_r"])
            
        except Exception as e:
            pass

if __name__ == '__main__':
    app = QApplication(sys.argv)
    window = MainWindow()
    window.show()
    sys.exit(app.exec_())
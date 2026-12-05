import cv2
import socket
import struct
import numpy as np
import threading
import time
import json
import math


# ============================================================
# 1. UDP КАМЕРА
# ============================================================

UDP_IP = "0.0.0.0"
UDP_PORT = 8080

FRAME_WIDTH = 160
FRAME_HEIGHT = 120

# Размеры после поворота на 90 градусов
ROTATED_WIDTH = 120
ROTATED_HEIGHT = 160

EXPECTED_FRAME_SIZE = FRAME_WIDTH * FRAME_HEIGHT

HEADER_FORMAT = "<IHH"
HEADER_SIZE = struct.calcsize(HEADER_FORMAT)


# ============================================================
# 2. UDP IMU
# ============================================================

IMU_IP = "0.0.0.0"
IMU_PORT = 5055


# ============================================================
# 3. 3D КООРДИНАТЫ LED
# ============================================================

object_points = np.array([
    [25.0, 0.0, -70.0],    # LED 1
    [-25.0, 0.0, 50.0],    # LED 2
    [25.0, 0.0, 50.0],     # LED 3
    [-25.0, 0.0, -70.0],   # LED 4
    [0.0, 50.0, 0.0],      # LED 5
    [0.0, -50.0, 0.0],     # LED 6
], dtype=np.float32)


# ============================================================
# 4. КАМЕРА
# ============================================================

focal_length = 130.0

center_x = ROTATED_WIDTH / 2.0
center_y = ROTATED_HEIGHT / 2.0

camera_matrix = np.array([
    [focal_length, 0, center_x],
    [0, focal_length, center_y],
    [0, 0, 1]
], dtype=np.float32)

dist_coeffs = np.zeros((4, 1), dtype=np.float32)


# ============================================================
# 5. НАСТРОЙКИ IMU
# ============================================================

# Gyroscope Android обычно:
#
# X = rad/s
# Y = rad/s
# Z = rad/s
#
# Здесь предполагается, что оси телефона совпадают
# с осями камеры.
#
# Если камера физически повернута относительно телефона,
# эти параметры потом нужно будет изменить.

GYRO_AXIS_MAP = np.array([
    [1.0, 0.0, 0.0],
    [0.0, 1.0, 0.0],
    [0.0, 0.0, 1.0]
], dtype=np.float64)

# Знак вращения.
#
# Для Android gyro -> camera pose обычно требуется
# отрицательное вращение при обновлении object->camera.
#
# Если движение окажется полностью инвертированным,
# поменять на +1.0.

GYRO_SIGN = -1.0


# Ограничение dt, чтобы после потери пакетов
# IMU не сделала огромный скачок.

MAX_IMU_DT = 0.05


# Насколько доверять IMU prediction при передаче
# начального guess в solvePnP.
#
# solvePnP всё равно будет корректировать результат
# по LED.

USE_IMU_PREDICTION = True


# ============================================================
# 6. UDP RECEIVER КАМЕРЫ
# ============================================================

class FrameReceiver:

    def __init__(self, ip, port):

        self.sock = socket.socket(
            socket.AF_INET,
            socket.SOCK_DGRAM
        )

        self.sock.setsockopt(
            socket.SOL_SOCKET,
            socket.SO_RCVBUF,
            65536
        )

        self.sock.bind((ip, port))

        self.sock.settimeout(0.1)

        self.latest_frame = None

        self.lock = threading.Lock()

        self.running = True

        self.thread = threading.Thread(
            target=self._receive_loop,
            daemon=True
        )

        self.thread.start()


    def _receive_loop(self):

        current_frame_id = -1

        frame_chunks = {}

        total_chunks_expected = 0

        last_chunk_time = time.time()

        while self.running:

            try:

                data, _ = self.sock.recvfrom(2048)

            except socket.timeout:

                continue

            except Exception:

                break


            if len(data) < HEADER_SIZE:

                continue


            frame_id, chunk_index, total_chunks = struct.unpack(
                HEADER_FORMAT,
                data[:HEADER_SIZE]
            )

            chunk_data = data[HEADER_SIZE:]

            now = time.time()


            if now - last_chunk_time > 0.05:

                frame_chunks.clear()


            last_chunk_time = now


            if frame_id > current_frame_id:

                current_frame_id = frame_id

                frame_chunks.clear()

                total_chunks_expected = total_chunks


            elif frame_id < current_frame_id:

                continue


            frame_chunks[chunk_index] = chunk_data


            if len(frame_chunks) == total_chunks_expected:

                full_raw_data = b"".join(
                    frame_chunks[i]
                    for i in range(total_chunks_expected)
                    if i in frame_chunks
                )


                if len(full_raw_data) == EXPECTED_FRAME_SIZE:

                    img = np.frombuffer(
                        full_raw_data,
                        dtype=np.uint8
                    ).reshape(
                        (FRAME_HEIGHT, FRAME_WIDTH)
                    )


                    with self.lock:

                        self.latest_frame = img


                frame_chunks.clear()


    def get_frame(self):

        with self.lock:

            frame = self.latest_frame

            self.latest_frame = None

            return frame


    def stop(self):

        self.running = False

        try:

            self.sock.close()

        except:

            pass


# ============================================================
# 7. UDP RECEIVER IMU
# ============================================================

class IMUReceiver:

    def __init__(self, ip="0.0.0.0", port=5055):

        self.sock = socket.socket(
            socket.AF_INET,
            socket.SOCK_DGRAM
        )

        self.sock.setsockopt(
            socket.SOL_SOCKET,
            socket.SO_RCVBUF,
            262144
        )

        self.sock.bind((ip, port))

        self.sock.settimeout(0.1)

        self.latest_data = None

        self.lock = threading.Lock()

        self.running = True

        self.packet_count = 0

        self.last_packet_time = 0

        self.thread = threading.Thread(
            target=self._receive_loop,
            daemon=True
        )

        self.thread.start()

        print(
            f"IMU UDP сервер запущен на "
            f"{ip}:{port}"
        )


    def _receive_loop(self):

        while self.running:

            try:

                data, addr = self.sock.recvfrom(4096)

            except socket.timeout:

                continue

            except OSError:

                break

            except Exception as e:

                print(
                    f"[IMU] Ошибка приема: {e}"
                )

                continue


            try:

                packet = json.loads(
                    data.decode("utf-8")
                )


                if "t" not in packet:

                    continue


                timestamp = int(
                    packet.get("t", 0)
                )


                acc = packet.get(
                    "acc",
                    [0.0, 0.0, 0.0]
                )

                gyro = packet.get(
                    "gyro",
                    [0.0, 0.0, 0.0]
                )

                mag = packet.get(
                    "mag",
                    [0.0, 0.0, 0.0]
                )

                rot = packet.get(
                    "rot",
                    [0.0, 0.0, 0.0, 1.0]
                )


                imu_data = {

                    "t": timestamp,

                    "acc": acc,

                    "gyro": gyro,

                    "mag": mag,

                    "rot": rot,

                    "address": addr
                }


                with self.lock:

                    self.latest_data = imu_data

                    self.packet_count += 1

                    self.last_packet_time = time.time()


            except json.JSONDecodeError:

                continue

            except Exception as e:

                print(
                    f"[IMU] Ошибка обработки: {e}"
                )


    def get_latest(self):

        with self.lock:

            if self.latest_data is None:

                return None

            return self.latest_data.copy()


    def get_status(self):

        with self.lock:

            packets = self.packet_count

            last_time = self.last_packet_time


        if last_time == 0:

            return packets, None


        age = time.time() - last_time

        return packets, age


    def stop(self):

        self.running = False

        try:

            self.sock.close()

        except:

            pass


# ============================================================
# 8. ROTATION VECTOR / MATRIX
# ============================================================

def rodrigues_to_matrix(rvec):

    R, _ = cv2.Rodrigues(
        rvec
    )

    return R


def matrix_to_rodrigues(R):

    rvec, _ = cv2.Rodrigues(
        R
    )

    return rvec


# ============================================================
# 9. GYRO PREDICTION
# ============================================================

def predict_rotation_from_gyro(
    previous_rvec,
    gyro,
    dt
):

    if previous_rvec is None:

        return None


    if dt <= 0:

        return previous_rvec.copy()


    dt = min(
        dt,
        MAX_IMU_DT
    )


    gyro = np.asarray(
        gyro,
        dtype=np.float64
    )


    if gyro.shape[0] < 3:

        return previous_rvec.copy()


    # Android gyro -> camera gyro

    gyro_camera = (
        GYRO_AXIS_MAP @ gyro[:3]
    )


    # Угол за dt

    delta = (
        GYRO_SIGN *
        gyro_camera *
        dt
    )


    delta = delta.reshape(
        (3, 1)
    )


    # Малое вращение

    delta_R, _ = cv2.Rodrigues(
        delta
    )


    # Предыдущая object->camera rotation

    previous_R = rodrigues_to_matrix(
        previous_rvec
    )


    # Предсказанная rotation

    predicted_R = (
        delta_R @ previous_R
    )


    predicted_rvec = matrix_to_rodrigues(
        predicted_R
    )


    return predicted_rvec


# ============================================================
# 10. ПРОВЕРКА REPROJECTION ERROR
# ============================================================

def calculate_reprojection_error(
    object_pts,
    image_pts,
    rvec,
    tvec
):

    projected, _ = cv2.projectPoints(
        object_pts,
        rvec,
        tvec,
        camera_matrix,
        dist_coeffs
    )

    projected = projected.reshape(-1, 2)

    image_pts = np.asarray(
        image_pts,
        dtype=np.float32
    ).reshape(-1, 2)


    errors = np.linalg.norm(
        projected - image_pts,
        axis=1
    )


    return float(
        np.mean(errors)
    )


# ============================================================
# 11. СОПРОВОЖДЕНИЕ ТОЧЕК
# ============================================================

def sort_led_points(pts):

    if len(pts) < 3 or len(pts) > 6:

        return None


    pts_sorted_y = sorted(
        pts,
        key=lambda p: p[1]
    )

    count = len(pts)
    
    if count == 6:
        top_two = sorted(
            pts_sorted_y[:2],
            key=lambda p: p[0]
        )

        mid_two = sorted(
            pts_sorted_y[2:4],
            key=lambda p: p[0]
        )

        bot_two = sorted(
            pts_sorted_y[4:],
            key=lambda p: p[0]
        )


        return np.array([

            bot_two[1],  # LED1

            top_two[0], # LED2

            top_two[1], # LED3

            bot_two[0], # LED4

            mid_two[1], # LED5

            mid_two[0]  # LED6

        ], dtype=np.float32)
    else:
        # Для 3-5 точек просто возвращаем отсортированные по Y
        return np.array(pts_sorted_y, dtype=np.float32)


def match_led_points_position_only(
    detected_points
):
    """
    Сопоставление точек для определения только позиции.
    Использует геометрическую сортировку без учета вращения.
    """
    
    if len(detected_points) < 3 or len(detected_points) > 6:
        print(f"Match rejected: {len(detected_points)} points (need 3-6)")
        return None
    
    print(f"Attempting match with {len(detected_points)} points")
    
    # Используем обычную сортировку по координатам
    result = sort_led_points(detected_points)
    
    if result is not None:
        print(f"Match successful: {len(result)} points sorted")
    else:
        print(f"Match failed: sort_led_points returned None")
    
    return result


def match_partial_led_points_position_only(
    detected_points
):
    """
    Сопоставление частичного набора точек (3-5) для определения позиции.
    Использует простую геометрическую эвристику.
    """
    
    count = len(detected_points)
    if count < 3 or count > 5:
        print(f"Partial match rejected: {count} points (need 3-5)")
        return None, None
    
    print(f"Partial match with {count} points")
    
    detected_points = np.asarray(detected_points, dtype=np.float32)
    
    # Сортируем 2D точки по их координатам для предсказуемого сопоставления
    sorted_by_y = sorted(detected_points, key=lambda p: (p[1], p[0]))
    sorted_points = np.array(sorted_by_y, dtype=np.float32)
    
    # Используем первые N 3D точек, отсортированных по Y координате
    sorted_obj_by_y = sorted(object_points, key=lambda p: (p[1], p[0]))
    obj_subset = np.array(sorted_obj_by_y[:count], dtype=np.float32)
    obj_indices = list(range(count))
    
    print(f"Partial match: using first {count} object points")
    
    return sorted_points, obj_indices


# ============================================================
# 12. PNP
# ============================================================

def solve_pnp_position_only(
    image_points,
    previous_tvec=None,
    object_indices=None
):

    count = len(image_points)


    if count < 3:

        return None


    # --------------------------------------------------------
    # Используем соответствующие 3D точки.
    # Если object_indices не предоставлен, используем первые N точек.
    # --------------------------------------------------------

    if object_indices is not None:
        obj = object_points[object_indices]
    else:
        obj = object_points[:count]

    img = np.asarray(
        image_points,
        dtype=np.float32
    )


    # --------------------------------------------------------
    # Выбор алгоритма
    # --------------------------------------------------------

    if count == 3:

        flags = cv2.SOLVEPNP_SQPNP

    else:

        flags = cv2.SOLVEPNP_ITERATIVE


    # --------------------------------------------------------
    # Position guess
    # --------------------------------------------------------

    use_guess = False
    tvec_guess = None

    if previous_tvec is not None:
        tvec_guess = previous_tvec.copy()
        use_guess = True


    # --------------------------------------------------------
    # solvePnP
    # --------------------------------------------------------

    try:

        if use_guess and flags == cv2.SOLVEPNP_ITERATIVE:

            # Используем нулевое вращение как начальное приближение
            rvec_guess = np.zeros((3, 1), dtype=np.float32)
            
            success, rvec, tvec = cv2.solvePnP(

                obj,

                img,

                camera_matrix,

                dist_coeffs,

                rvec=rvec_guess,

                tvec=tvec_guess,

                useExtrinsicGuess=True,

                flags=flags
            )

        else:

            success, rvec, tvec = cv2.solvePnP(

                obj,

                img,

                camera_matrix,

                dist_coeffs,

                flags=flags
            )


    except cv2.error as e:
        print(f"PnP error: {e}")
        return None


    if not success:
        print(f"PnP failed with {count} points")
        return None


    # --------------------------------------------------------
    # Reprojection error
    # --------------------------------------------------------

    error = calculate_reprojection_error(
        obj,
        img,
        rvec,
        tvec
    )
    
    print(f"PnP success: {count} points, error: {error:.2f}px")


    return {

        "rvec": rvec,

        "tvec": tvec,

        "error": error,

        "count": count

    }


# ============================================================
# 13. MAIN
# ============================================================

def main():

    receiver = FrameReceiver(
        UDP_IP,
        UDP_PORT
    )


    imu_receiver = IMUReceiver(
        IMU_IP,
        IMU_PORT
    )


    print(
        f"Camera UDP: {UDP_PORT}"
    )

    print(
        f"IMU UDP: {IMU_PORT}"
    )

    print(
        "Ожидание камеры и IMU (позиция только)..."
    )


    # ========================================================
    # Состояние трекера
    # ========================================================

    previous_tvec = None

    last_imu_timestamp = None

    last_imu_data = None


    # Последняя валидная позиция

    tracking = False

    last_pnp_error = 0.0

    last_point_count = 0


    # ========================================================
    # LOOP
    # ========================================================

    while True:

        # ====================================================
        # КАДР
        # ====================================================

        img = receiver.get_frame()


        # ====================================================
        # IMU (только для статуса, не используется для позиции)
        # ====================================================

        imu = imu_receiver.get_latest()


        if imu is not None:

            imu_timestamp = imu["t"]

            # -----------------------------------------------
            # Первое IMU значение
            # -----------------------------------------------

            if last_imu_timestamp is None:

                last_imu_timestamp = imu_timestamp

                last_imu_data = imu


            else:

                dt = (
                    imu_timestamp -
                    last_imu_timestamp
                ) / 1000.0


                # Защита от старых / одинаковых пакетов

                if dt > 0:

                    last_imu_timestamp = (
                        imu_timestamp
                    )

                    last_imu_data = imu


        # ====================================================
        # НЕТ КАДРА
        # ====================================================

        if img is None:

            time.sleep(0.002)

            if cv2.waitKey(1) & 0xFF == 27:

                break

            continue


        # ====================================================
        # ПРЕОБРАЗОВАНИЯ ИЗОБРАЖЕНИЯ
        # ====================================================
        
        # Поворот изображения на 90 градусов налево
        img = cv2.rotate(img, cv2.ROTATE_90_COUNTERCLOCKWISE)
        
        # Гауссово размытие для снижения шума
        blurred = cv2.GaussianBlur(img, (3, 3), 0)
        
        # Обычная бинаризация с пониженным порогом
        _, thresh = cv2.threshold(
            img,
            90,  # Снижено с 220 до 180
            255,
            cv2.THRESH_BINARY
        )



        # АДАПТИВНАЯ БИНАРИЗАЦИЯ (альтернативный вариант)
        # Если обычный порог не работает хорошо, можно использовать адаптивный
        # thresh = cv2.adaptiveThreshold(
        #     blurred,
        #     255,
        #     cv2.ADAPTIVE_THRESH_GAUSSIAN_C,
        #     cv2.THRESH_BINARY,
        #     11,  # Размер блока
        #     2    # Константа вычитания
        # )
        # 
        # # Инвертируем изображение (LED - яркие точки на темном фоне)
        # thresh = cv2.bitwise_not(thresh)


        # Добавляем морфологическую операцию для устранения шума
        kernel = np.ones((2, 2), np.uint8)
        thresh = cv2.morphologyEx(thresh, cv2.MORPH_OPEN, kernel)


        contours, _ = cv2.findContours(
            thresh,
            cv2.RETR_EXTERNAL,
            cv2.CHAIN_APPROX_SIMPLE
        )


        detected_points = []


        # ====================================================
        # ПОИСК LED
        # ====================================================

        for cnt in contours:

            area = cv2.contourArea(cnt)


            # Отсев слишком маленьких объектов

            if area < 0.1:

                continue


            # Увеличили верхний предел для захвата более крупных отражений
            if area > 100.0:  # Увеличено с 100.0 до 200.0

                continue


            M = cv2.moments(cnt)


            if M["m00"] <= 0:

                continue


            cx = float(
                M["m10"] /
                M["m00"]
            )

            cy = float(
                M["m01"] /
                M["m00"]
            )


            detected_points.append(
                [cx, cy]
            )
        
        print(f"Detected {len(detected_points)} LED points")


        # ====================================================
        # DISPLAY
        # ====================================================

        display_img = cv2.cvtColor(
            img,
            cv2.COLOR_GRAY2BGR
        )


        # ====================================================
        # РИСУЕМ ВСЕ КАНДИДАТЫ
        # ====================================================

        for idx, pt in enumerate(
            detected_points
        ):

            px = int(pt[0])
            py = int(pt[1])


            cv2.circle(
                display_img,
                (px, py),
                2,
                (0, 255, 0),
                -1
            )


            cv2.drawMarker(
                display_img,
                (px, py),
                (0, 255, 0),
                cv2.MARKER_CROSS,
                4,
                1
            )


            cv2.putText(
                display_img,
                f"#{idx}",
                (px + 3, py - 3),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.25,
                (0, 255, 0),
                1
            )


        # ====================================================
        # PNP
        # ====================================================

        pnp_result = None


        # ----------------------------------------------------
        # Сопоставление точек для определения позиции
        # ----------------------------------------------------

        # Обрабатываем как полные (6 точек), так и частичные (3-5 точек) детекции
        if len(detected_points) >= 3 and len(detected_points) <= 6:

            if len(detected_points) == 6:
                # Полное сопоставление для 6 точек
                sorted_points = match_led_points_position_only(
                    detected_points
                )
                object_indices = None
                match_status = "FULL"
            else:
                # Частичное сопоставление для 3-5 точек
                sorted_points, object_indices = match_partial_led_points_position_only(
                    detected_points
                )
                match_status = "PARTIAL"


            if sorted_points is not None:

                pnp_result = solve_pnp_position_only(

                    sorted_points,

                    previous_tvec,

                    object_indices
                )
                
                if pnp_result:
                    pts_count = pnp_result['count']
                    debug_info = f"Match: {match_status} ({pts_count} pts) PnP: OK"
                else:
                    debug_info = f"Match: {match_status} PnP: FAIL"
            else:
                debug_info = f"Match: {match_status} FAIL"
        else:
            debug_info = f"Points: {len(detected_points)} (need 3-6)"
        
        # Отображаем отладочную информацию
        cv2.putText(
            display_img,
            debug_info,
            (10, 45),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.3,
            (255, 255, 0),
            1
        )


        # ====================================================
        # PNP SUCCESS
        # ====================================================

        if pnp_result is not None:

            rvec = pnp_result["rvec"]

            tvec = pnp_result["tvec"]

            error = pnp_result["error"]


            # ------------------------------------------------
            # Отбрасываем совершенно плохие решения
            # Для PARTIAL используем более строгий порог
            # ------------------------------------------------

            error_threshold = 15.0 if pnp_result["count"] == 6 else 20.0
            
            if error < error_threshold:

                previous_tvec = tvec.copy()

                tracking = True

                last_pnp_error = error

                last_point_count = len(
                    detected_points
                )


                x, y, z = tvec.flatten()


                # --------------------------------------------
                # POSITION
                # --------------------------------------------

                cv2.putText(

                    display_img,

                    f"X:{x:.1f} "
                    f"Y:{y:.1f} "
                    f"Z:{z:.1f} cm",

                    (10, 15),

                    cv2.FONT_HERSHEY_SIMPLEX,

                    0.4,

                    (0, 255, 0),

                    1
                )


                # --------------------------------------------
                # PNP ERROR
                # --------------------------------------------

                pnp_text = f"PnP error: {error:.2f}px ({pnp_result['count']} pts)"
                pnp_color = (0, 255, 0) if pnp_result["count"] == 6 else (0, 200, 255)
                
                cv2.putText(

                    display_img,

                    pnp_text,

                    (10, 30),

                    cv2.FONT_HERSHEY_SIMPLEX,

                    0.35,

                    pnp_color,

                    1
                )


                # --------------------------------------------
                # Точки
                # --------------------------------------------

                for idx, pt in enumerate(
                    sorted_points
                ):

                    px = int(pt[0])

                    py = int(pt[1])


                    cv2.circle(

                        display_img,

                        (px, py),

                        3,

                        (0, 0, 255),

                        1
                    )


                    cv2.putText(

                        display_img,

                        f"L{idx + 1}",

                        (px + 4, py + 4),

                        cv2.FONT_HERSHEY_SIMPLEX,

                        0.3,

                        (0, 0, 255),

                        1
                    )


            else:

                pnp_result = None
                
                # Показываем количество LED когда PnP неуспешен
                cv2.putText(
                    display_img,
                    f"LEDs: {len(detected_points)}/6",
                    (10, 15),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.4,
                    (0, 165, 255),
                    1
                )


        # ====================================================
        # IMU STATUS (мониторинг только)
        # ====================================================

        imu_packets, imu_age = (
            imu_receiver.get_status()
        )


        if imu_age is None:

            imu_text = "IMU: WAITING"

            imu_color = (0, 165, 255)

        elif imu_age < 0.2:

            imu_text = (
                f"IMU: OK "
                f"{imu_packets}"
            )

            imu_color = (0, 255, 0)

        else:

            imu_text = (
                f"IMU: TIMEOUT "
                f"{imu_age:.1f}s"
            )

            imu_color = (0, 0, 255)


        cv2.putText(

            display_img,

            imu_text,

            (10, 30),

            cv2.FONT_HERSHEY_SIMPLEX,

            0.35,

            imu_color,

            1
        )
        # ====================================================
        # SCALE
        # ====================================================

        scaled_view = cv2.resize(

            display_img,

            (480, 640),

            interpolation=cv2.INTER_NEAREST
        )


        cv2.imshow(

            "ESP32-S3 LED Tracking",

            scaled_view
        )


        # ====================================================
        # EXIT
        # ====================================================

        if cv2.waitKey(1) & 0xFF == 27:

            break


    # ========================================================
    # CLEANUP
    # ========================================================

    receiver.stop()

    imu_receiver.stop()

    cv2.destroyAllWindows()


# ============================================================
# ENTRY POINT
# ============================================================

if __name__ == "__main__":

    main()
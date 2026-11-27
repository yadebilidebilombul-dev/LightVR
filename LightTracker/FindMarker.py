import numpy as np
import cv2

# Загрузка параметров вашей PS3 Eye
try:
    calib = np.load('camera_params_FHD.npz')  # Укажите актуальный npz калибровки
    camera_matrix = calib['camera_matrix']
    dist_coeffs = calib['dist_coeffs']
except Exception:
    print("Внимание: калибровочный файл не найден, используются приближенные значения!")
    camera_matrix = np.array([[420.0, 0, 320.0], [0, 420.0, 240.0], [0, 0, 1.0]], dtype=np.float32)
    dist_coeffs = np.zeros((5, 1), dtype=np.float32)

MARKER_SIZE_M = 0.20  # Размер стороны квадрата в метрах (200 мм)
TARGET_ID = 19

# Загрузка словаря Original ArUco
aruco_dict = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_ARUCO_ORIGINAL)

cap = cv2.VideoCapture(0, cv2.CAP_DSHOW)
cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)

# Трехмерные точки углов маркера в его локальной системе (Z=0)
half_s = MARKER_SIZE_M / 2.0
obj_points = np.array([
    [-half_s,  half_s, 0],
    [ half_s,  half_s, 0],
    [ half_s, -half_s, 0],
    [-half_s, -half_s, 0]
], dtype=np.float32)

print("Положите маркер ID 19 на пол липом вверх. Нажмите ESC для выхода.")

while True:
    ret, frame = cap.read()
    if not ret:
        break

    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)

    # Детекция маркеров (совместимость с OpenCV 4.x)
    if hasattr(cv2.aruco, 'ArucoDetector'):
        detector_params = cv2.aruco.DetectorParameters()
        detector = cv2.aruco.ArucoDetector(aruco_dict, detector_params)
        corners, ids, _ = detector.detectMarkers(gray)
    else:
        parameters = cv2.aruco.DetectorParameters_create()
        corners, ids, _ = cv2.aruco.detectMarkers(gray, aruco_dict, parameters=parameters)

    if ids is not None and TARGET_ID in ids:
        idx = np.where(ids == TARGET_ID)[0][0]
        img_points = corners[idx].reshape((4, 2)).astype(np.float32)

        # Отрисовка найденного рамки
        cv2.aruco.drawDetectedMarkers(frame, [corners[idx]], np.array([[TARGET_ID]]))

        # Оценка позы через PnP
        success, rvec, tvec = cv2.solvePnP(
            obj_points, img_points, camera_matrix, dist_coeffs, flags=cv2.SOLVEPNP_IPPE_SQUARE
        )

        if success:
            # 1. Прямая дистанция от линзы до центра маркера
            distance_m = float(np.linalg.norm(tvec))

            # 2. Матрица поворота из системы маркера в систему камеры
            R_m2c, _ = cv2.Rodrigues(rvec)

            # 3. Положение камеры в мировой системе координат маркера: P_cam = -R^T * tvec
            P_cam_world = -R_m2c.T @ tvec
            camera_height_m = abs(float(P_cam_world[2]))  # Z оси маркера направлена вверх

            # 4. Угол наклона оптической оси камеры вниз относительно горизонта (Pitch)
            optical_axis_z = R_m2c[2, 2]
            pitch_deg = float(np.degrees(np.arcsin(-optical_axis_z)))

            # Отображение информации
            text_dist = f"Distance: {distance_m:.2f} m"
            text_height = f"Cam Height: {camera_height_m:.2f} m"
            text_pitch = f"Pitch Angle: {pitch_deg:.1f} deg"

            cv2.putText(frame, text_dist, (20, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)
            cv2.putText(frame, text_height, (20, 60), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)
            cv2.putText(frame, text_pitch, (20, 90), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)

            # Отрисовка осей координат (X-красный, Y-зеленый, Z-синий смотрит вверх)
            cv2.drawFrameAxes(frame, camera_matrix, dist_coeffs, rvec, tvec, 0.15)

    cv2.imshow("Floor ArUco Calibration", frame)
    if cv2.waitKey(1) & 0xFF == 27:
        break

cap.release()
cv2.destroyAllWindows()
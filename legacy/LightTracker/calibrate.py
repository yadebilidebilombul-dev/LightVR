import cv2
import numpy as np
import time

# ==========================================
# КОНФИГУРАЦИЯ (Исправлено под твою доску)
# ==========================================
SQUARE_SIZE_MM = 20.0  # Размер стороны одной клетки в мм

# Указываем КОЛИЧЕСТВО ВНУТРЕННИХ УГЛОВ (пересечений)
# Твоя доска 10х7 клеток, значит углов 9х6
PATTERN_SIZE = (9, 7)   

SAMPLES_NEEDED = 20     # Сколько успешных кадров собрать для калибровки
CAPTURE_INTERVAL_SEC = 2.0 # Интервал между автоматическими снимками

# Файлы для сохранения/загрузки
CALIB_FILENAME = "camera_params_FHD.npz"

# ==========================================
# ПОДГОТОВКА ДАННЫХ
# ==========================================
# Подготавливаем эталонные 3D точки (World Space coordinates: (0,0,0), (20,0,0), ...)
objp = np.zeros((PATTERN_SIZE[0] * PATTERN_SIZE[1], 3), np.float32)
objp[:, :2] = np.mgrid[0:PATTERN_SIZE[0], 0:PATTERN_SIZE[1]].T.reshape(-1, 2)
objp *= SQUARE_SIZE_MM

objpoints = []  # 3D точки из реального мира
imgpoints = []  # 2D точки на изображении

# Расширенные флаги поиска для сложного освещения
flags = (cv2.CALIB_CB_ADAPTIVE_THRESH + 
         cv2.CALIB_CB_NORMALIZE_IMAGE + 
         cv2.CALIB_CB_FAST_CHECK)

# Инициализация камеры
# Попробуй поменять index=0 на index=1 или 2, если камер несколько
cap = cv2.VideoCapture(0, cv2.CAP_DSHOW) # CAP_DSHOW быстрее работает на Windows

# PS3 Eye настройки
cap.set(cv2.CAP_PROP_AUTO_EXPOSURE, -1)  # Отключаем автоэкспозицию
cap.set(cv2.CAP_PROP_EXPOSURE, -13)      # Ручная экспозиция
cap.set(cv2.CAP_PROP_GAIN, 0)            # Усиление
cap.set(cv2.CAP_PROP_BRIGHTNESS, 0)      # Яркость
cap.set(cv2.CAP_PROP_FPS, 60)            # FPS

# Принудительно задаем Full HD (устраняет баг с дефолтным 640x480)
# Убедись, что твоя камера держит это разрешение
desired_width = 1920
desired_height = 1080
cap.set(cv2.CAP_PROP_FRAME_WIDTH, desired_width)
cap.set(cv2.CAP_PROP_FRAME_HEIGHT, desired_height)

# Проверяем, применилось ли разрешение
actual_w = cap.get(cv2.CAP_PROP_FRAME_WIDTH)
actual_h = cap.get(cv2.CAP_PROP_FRAME_HEIGHT)
print(f"Target resolution: {desired_width}x{desired_height}")
print(f"Actual resolution: {actual_w}x{actual_h}")

# Критерии для субпиксельного уточнения координат углов
subpix_criteria = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.001)

last_capture_time = time.time()
captured_count = 0

print("-" * 50)
print("STARTING CALIBRATION PROCESS.")
print(f"Show the chessboard {PATTERN_SIZE[0]}x{PATTERN_SIZE[1]} to the camera.")
print(f"Move and rotate the board to cover different parts of the image.")
print(f"Auto-capture every {CAPTURE_INTERVAL_SEC} seconds.")
print("Press 'Q' to quit anytime.")
print("-" * 50)

while cap.isOpened():
    ret, frame = cap.read()
    if not ret:
        print("Error: Could not read frame from camera.")
        break

    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    
    # Пытаемся найти шахматную доску
    found, corners = cv2.findChessboardCorners(gray, PATTERN_SIZE, flags)
    
    # Создаем копию кадра для рисования
    display_frame = frame.copy()
    status_color = (0, 0, 255) # Красный (по умолчанию не нашли)

    if found:
        status_color = (0, 255, 0) # Зеленый (нашли)
        
        # Рисуем найденные углы
        cv2.drawChessboardCorners(display_frame, PATTERN_SIZE, corners, found)
        
        current_time = time.time()
        # Автоматический захват по таймеру
        if current_time - last_capture_time >= CAPTURE_INTERVAL_SEC and captured_count < SAMPLES_NEEDED:
            
            # Уточняем координаты углов до субпиксельной точности
            corners2 = cv2.cornerSubPix(gray, corners, (11, 11), (-1, -1), subpix_criteria)
            
            # Сохраняем точки
            objpoints.append(objp)
            imgpoints.append(corners2)
            
            captured_count += 1
            last_capture_time = current_time
            print(f"Sample captured: {captured_count}/{SAMPLES_NEEDED}")
            
            # Визуальный отклик на захват
            cv2.putText(display_frame, "SNAPSHOT!", (int(actual_w) // 2 - 100, int(actual_h) // 2), 
                    cv2.FONT_HERSHEY_SIMPLEX, 2, (255, 255, 0), 4)

    # Вывод информации на экран (латиницей)
    cv2.putText(display_frame, f"Captured: {captured_count}/{SAMPLES_NEEDED}", (30, 50),
                cv2.FONT_HERSHEY_SIMPLEX, 1, status_color, 2)
    
    if not found:
        cv2.putText(display_frame, "Searching board...", (30, 90),
                    cv2.FONT_HERSHEY_SIMPLEX, 1, (0, 0, 255), 2)
    else:
        cv2.putText(display_frame, "Board FOUND", (30, 90),
                    cv2.FONT_HERSHEY_SIMPLEX, 1, (0, 255, 0), 2)

    # Уменьшаем картинку для предпросмотра (чтобы Full HD влез в экран)
    preview_scale = 0.5 # Коэффициент сжатия (0.5 = 960x540)
    preview = cv2.resize(display_frame, None, fx=preview_scale, fy=preview_scale)
    cv2.imshow('Calibration Window (960x540 preview)', preview)

    # Обработка клавиш
    key = cv2.waitKey(1) & 0xFF
    if key == ord('q') or captured_count >= SAMPLES_NEEDED:
        break

cap.release()
cv2.destroyAllWindows()

# ==========================================
# ВЫЧИСЛЕНИЕ ПАРАМЕТРОВ
# ==========================================
if len(objpoints) >= 10: # Нужно хотя бы 10 хороших кадров
    print("\n" + "="*40)
    print("CALCULATING CAMERA PARAMETERS...")
    print("Please wait, this may take a few seconds...")
    
    # gray.shape[::-1] это (ширина, высота) изображения для калибровки
    ret, mtx, dist, rvecs, tvecs = cv2.calibrateCamera(objpoints, imgpoints, gray.shape[::-1], None, None)

    if ret:
        print("\n" + "="*40)
        print("CALIBRATION SUCCESSFUL!")
        print("="*40)
        
        # Извлекаем ключевые параметры
        fx = mtx[0, 0]
        fy = mtx[1, 1]
        cx = mtx[0, 2]
        cy = mtx[1, 2]

        print(f"\nCamera Matrix (Intrinsics):\n{mtx}")
        print(f"\nFocal length (px): fx={fx:.2f}, fy={fy:.2f}")
        print(f"Principal point (px): cx={cx:.2f}, cy={cy:.2f}")
        print(f"\nDistortion Coefficients:\n{dist.ravel()}")
        
        # Сохраняем в файл .npz (сохраняет numpy массивы)
        np.savez(CALIB_FILENAME, camera_matrix=mtx, dist_coeffs=dist)
        print(f"\nParameters saved to '{CALIB_FILENAME}'")
        
        # Дополнительная проверка качества
        total_error = 0
        for i in range(len(objpoints)):
            imgpoints2, _ = cv2.projectPoints(objpoints[i], rvecs[i], tvecs[i], mtx, dist)
            error = cv2.norm(imgpoints[i], imgpoints2, cv2.NORM_L2) / len(imgpoints2)
            total_error += error
        print(f"Total re-projection error: {total_error/len(objpoints):.4f} (The lower, the better)")

    else:
        print("\nCalibration failed.")
else:
    print(f"\nNot enough samples collected ({len(objpoints)}/10). Calibration aborted.")
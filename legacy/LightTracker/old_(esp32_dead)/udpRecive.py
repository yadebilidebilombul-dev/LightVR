import socket
import struct
import cv2
import numpy as np

# --- 1. НАСТРОЙКИ СЕТИ И КАМЕРЫ ---
UDP_IP = "0.0.0.0"       # Слушаем на всех сетевых интерфейсах ПК
UDP_PORT = 8080
FRAME_WIDTH = 160
FRAME_HEIGHT = 120
EXPECTED_FRAME_SIZE = FRAME_WIDTH * FRAME_HEIGHT

HEADER_SIZE = 8          # uint32_t frameId (4B) + uint16_t chunkIndex (2B) + uint16_t totalChunks (2B)
HEADER_FORMAT = "<IHH"

# --- 2. 3D-МОДЕЛЬ И ВНУТРЕННИЕ ПАРАМЕТРЫ КАМЕРЫ ---
MODEL_POINTS_3D = np.array([
    [25.0, 0.0, -70.0],
    [-25.0, 0.0, 50.0],
    [25.0, 0.0, 50.0],
    [-25.0, 0.0, -70.0],
    [0.0, 50.0, 0.0],
    [0.0, -50.0, 0.0],
], dtype=np.float32)

# Примерные ребра для отрисовки каркаса 3D-модели (Wireframe)
EDGES = [
    (0, 1), (0, 2), (0, 3), (0, 5),
    (1, 2), (1, 3), (1, 4),
    (2, 3), (2, 4), (3, 4), (4, 5)
]

# Приблизительная матрица камеры для OV2640/QQVGA (при необходимости откалибруйте)
focal_length = 130.0
center_x = FRAME_WIDTH / 2.0
center_y = FRAME_HEIGHT / 2.0
CAMERA_MATRIX = np.array([
    [focal_length, 0, center_x],
    [0, focal_length, center_y],
    [0, 0, 1]
], dtype=np.float32)

DIST_COEFFS = np.zeros((4, 1), dtype=np.float32)  # Предполагаем отсутствие сильных дисторсий

# --- 3. ФУНКЦИЯ РЕНДЕРИНГА 3D-ОКНА ---
def draw_3d_wireframe(points_3d, edges, size=400):
    """Визуализация каркаса 3D-модели под углом в отдельном окне."""
    img = np.zeros((size, size, 3), dtype=np.uint8)
    
    # Углы обзора (изометрия)
    angle_x = np.radians(25)
    angle_y = np.radians(-35)
    
    Rx = np.array([
        [1, 0, 0],
        [0, np.cos(angle_x), -np.sin(angle_x)],
        [0, np.sin(angle_x), np.cos(angle_x)]
    ])
    Ry = np.array([
        [np.cos(angle_y), 0, np.sin(angle_y)],
        [0, 1, 0],
        [-np.sin(angle_y), 0, np.cos(angle_y)]
    ])
    
    R = Rx @ Ry
    rotated = (R @ points_3d.T).T
    
    # Проекция на 2D-плоскость окна
    scale = 1.8
    center = size // 2
    pts_2d = []
    for pt in rotated:
        x = int(center + pt[0] * scale)
        y = int(center - pt[1] * scale)  # Инвертируем Y для экрана
        pts_2d.append((x, y))
        
    # Рисуем связи (ребра)
    for p1_idx, p2_idx in edges:
        cv2.line(img, pts_2d[p1_idx], pts_2d[p2_idx], (0, 255, 0), 1, cv2.LINE_AA)
        
    # Рисуем вершины
    for p in pts_2d:
        cv2.circle(img, p, 3, (0, 0, 255), -1)

    return img

# --- 4. ОСНОВНОЙ ЦИКЛ ПРИЕМА И ОБРАБОТКИ ---
def main():
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind((UDP_IP, UDP_PORT))
    sock.settimeout(0.5)
    
    print(f"Слушаем UDP-порт {UDP_PORT}...")

    current_frame_id = -1
    chunks = {}
    total_chunks_expected = 0

    # Создаем холст для первого окна (3D Model Wireframe)
    wireframe_img = draw_3d_wireframe(MODEL_POINTS_3D, EDGES)

    while True:
        # Отображаем первое окно с моделью
        cv2.imshow("1. 3D Model Wireframe", wireframe_img)

        try:
            data, addr = sock.recvfrom(2048)
        except socket.timeout:
            if cv2.waitKey(1) & 0xFF == 27:  # ESC для выхода
                break
            continue

        if len(data) < HEADER_SIZE:
            continue

        # Распаковка заголовка
        frame_id, chunk_index, total_chunks = struct.unpack(HEADER_FORMAT, data[:HEADER_SIZE])
        payload = data[HEADER_SIZE:]

        # Сброс буфера при получении нового кадра
        if frame_id != current_frame_id:
            current_frame_id = frame_id
            chunks.clear()
            total_chunks_expected = total_chunks

        chunks[chunk_index] = payload

        # Когда собраны все чанки кадра
        if len(chunks) == total_chunks_expected:
            # Склеиваем байты
            frame_bytes = bytearray()
            for i in range(total_chunks_expected):
                if i in chunks:
                    frame_bytes.extend(chunks[i])

            if len(frame_bytes) == EXPECTED_FRAME_SIZE:
                # Преобразуем в OpenCV-изображение (Grayscale)
                frame = np.frombuffer(frame_bytes, dtype=np.uint8).reshape((FRAME_HEIGHT, FRAME_WIDTH))
                display_frame = cv2.cvtColor(frame, cv2.COLOR_GRAY2BGR)

                # --- Поиск ярких точек (светодиодов) ---
                _, thresh = cv2.threshold(frame, 220, 255, cv2.THRESH_BINARY)
                contours, _ = cv2.findContours(thresh, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

                detected_points = []
                for cnt in contours:
                    if cv2.contourArea(cnt) >= 1: # Отсеиваем шумы
                        M = cv2.moments(cnt)
                        if M["m00"] != 0:
                            cX = float(M["m10"] / M["m00"])
                            cY = float(M["m01"] / M["m00"])
                            detected_points.append([cX, cY])

                # Для корректной работы solvePnP количество найденных 2D-точек 
                # должно совпадать с количеством точек 3D-модели (6 точек)
                if len(detected_points) == len(MODEL_POINTS_3D):
                    # Сортируем точки по Y (сверху вниз), чтобы упорядочить сопоставление
                    detected_points.sort(key=lambda p: p[1])
                    image_points = np.array(detected_points, dtype=np.float32)

                    # Вычисляем SolvePnP
                    success, rvec, tvec = cv2.solvePnP(
                        MODEL_POINTS_3D,
                        image_points,
                        CAMERA_MATRIX,
                        DIST_COEFFS,
                        flags=cv2.SOLVEPNP_ITERATIVE
                    )

                    if success:
                        # Проецируем 3D-точки обратно на 2D-кадр для отрисовки поверх видео
                        projected_points, _ = cv2.projectPoints(
                            MODEL_POINTS_3D, rvec, tvec, CAMERA_MATRIX, DIST_COEFFS
                        )

                        # Отрисовка связей проекции
                        pts_proj = [tuple(p.ravel().astype(int)) for p in projected_points]
                        for p1_i, p2_i in EDGES:
                            cv2.line(display_frame, pts_proj[p1_i], pts_proj[p2_i], (0, 255, 0), 1, cv2.LINE_AA)

                        # Выводим векторы позиции на экран
                        text_tvec = f"tvec: [{tvec[0][0]:.1f}, {tvec[1][0]:.1f}, {tvec[2][0]:.1f}] mm"
                        cv2.putText(display_frame, text_tvec, (5, 15), 
                                    cv2.FONT_HERSHEY_SIMPLEX, 0.35, (0, 255, 255), 1)

                # Показываем точки на кадре
                for pt in detected_points:
                    cv2.circle(display_frame, (int(pt[0]), int(pt[1])), 2, (0, 0, 255), -1)

                # Второе окно: Видеопоток с камеры
                cv2.imshow("2. ESP32-S3 Camera Stream + SolvePnP", display_frame)

            chunks.clear()

        if cv2.waitKey(1) & 0xFF == 27:
            break

    sock.close()
    cv2.destroyAllWindows()

if __name__ == "__main__":
    main()
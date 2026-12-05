import cv2
import numpy as np
import time

# Загрузка калибровки
calib = np.load('camera_params_FHD.npz')
camera_matrix = calib['camera_matrix']
dist_coeffs = calib['dist_coeffs']

print("=== Undistortion Performance Test ===")

# Тест с 1920x1080
w, h = 1920, 1080

# Предвычисление карт
t = time.time()
map1, map2 = cv2.initUndistortRectifyMap(camera_matrix, dist_coeffs, None, None, (w, h), cv2.CV_16SC2)
init_time = (time.time() - t) * 1000
print(f"initUndistortRectifyMap: {init_time:.2f}ms (one-time)")

# Тест cv2.undistort
cap = cv2.VideoCapture(0, cv2.CAP_MSMF)
cap.set(cv2.CAP_PROP_FRAME_WIDTH, w)
cap.set(cv2.CAP_PROP_FRAME_HEIGHT, h)

ret, frame = cap.read()
if not ret:
    print("Failed to read frame")
    cap.release()
    exit()

# Тест cv2.undistort (медленный метод)
t = time.time()
for _ in range(30):
    undistorted = cv2.undistort(frame, camera_matrix, dist_coeffs)
undistort_time = (time.time() - t) * 1000
print(f"cv2.undistort 30 frames: {undistort_time:.2f}ms ({undistort_time/30:.2f}ms per frame)")

# Тест cv2.remap (быстрый метод с предвычисленными картами)
t = time.time()
for _ in range(30):
    undistorted = cv2.remap(frame, map1, map2, cv2.INTER_LINEAR)
remap_time = (time.time() - t) * 1000
print(f"cv2.remap 30 frames: {remap_time:.2f}ms ({remap_time/30:.2f}ms per frame)")

print(f"\nSpeedup: {undistort_time/remap_time:.1f}x")

cap.release()

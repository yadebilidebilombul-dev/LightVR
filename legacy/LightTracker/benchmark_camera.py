import cv2
import time
import numpy as np

def benchmark_camera():
    print("=== Camera Benchmark ===")
    
    # Тест 1: Проверка возможностей камеры
    cap = cv2.VideoCapture(0, cv2.CAP_DSHOW)
    
    # Получаем текущее разрешение
    w = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))
    h = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
    fps = cap.get(cv2.CAP_PROP_FPS)
    print(f"Camera native resolution: {w}x{h}")
    print(f"Camera reported FPS: {fps}")
    
    # Тест 2: Установка 1920x1080
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, 1920)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 1080)
    w = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))
    h = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
    print(f"After setting 1920x1080: {w}x{h}")
    
    # Тест 3: Замер чистого чтения кадров
    print("\n=== Pure frame read test ===")
    frames = 0
    start = time.time()
    for _ in range(100):
        ret, frame = cap.read()
        if ret:
            frames += 1
    elapsed = time.time() - start
    print(f"100 frames in {elapsed:.3f}s = {frames/elapsed:.1f} FPS (raw read)")
    
    # Тест 4: Зам каждого этапа пайплайна
    print("\n=== Pipeline stage timing ===")
    ret, frame = cap.read()
    if not ret:
        print("Failed to read frame")
        return
    
    h_orig, w_orig = frame.shape[:2]
    print(f"Frame size: {w_orig}x{h_orig}")
    
    # Downscale
    factor = 2
    proc_w, proc_h = w_orig // factor, h_orig // factor
    t = time.time()
    proc_frame = cv2.resize(frame, (proc_w, proc_h), interpolation=cv2.INTER_NEAREST)
    print(f"Resize (factor={factor}): {(time.time()-t)*1000:.2f}ms")
    
    # HSV conversion
    t = time.time()
    hsv = cv2.cvtColor(proc_frame, cv2.COLOR_BGR2HSV)
    print(f"BGR->HSV: {(time.time()-t)*1000:.2f}ms")
    
    # Mask creation
    h_min, h_max = 40, 130
    s_min, s_max = 100, 255
    v_min, v_max = 100, 255
    lower_bound = np.array([h_min, s_min, v_min])
    upper_bound = np.array([h_max, s_max, v_max])
    
    t = time.time()
    mask = cv2.inRange(hsv, lower_bound, upper_bound)
    print(f"inRange mask: {(time.time()-t)*1000:.2f}ms")
    
    # GaussianBlur
    t = time.time()
    blurred_mask = cv2.GaussianBlur(mask, (9, 9), 2)
    print(f"GaussianBlur 9x9: {(time.time()-t)*1000:.2f}ms")
    
    # HoughCircles
    scaled_min_r = max(1, int(10 / factor))
    scaled_max_r = max(1, int(100 / factor))
    scaled_min_dist = max(1, int(50 / factor))
    
    t = time.time()
    circles = cv2.HoughCircles(
        blurred_mask, 
        cv2.HOUGH_GRADIENT, 
        dp=1, 
        minDist=scaled_min_dist,
        param1=50, 
        param2=15,
        minRadius=scaled_min_r, 
        maxRadius=scaled_max_r
    )
    hough_time = (time.time() - t) * 1000
    print(f"HoughCircles: {hough_time:.2f}ms")
    
    # Полный пайплайн
    print("\n=== Full pipeline FPS ===")
    frames = 0
    start = time.time()
    iterations = 50
    
    for _ in range(iterations):
        ret, frame = cap.read()
        if not ret:
            continue
        
        proc_frame = cv2.resize(frame, (proc_w, proc_h), interpolation=cv2.INTER_NEAREST)
        hsv = cv2.cvtColor(proc_frame, cv2.COLOR_BGR2HSV)
        mask = cv2.inRange(hsv, lower_bound, upper_bound)
        blurred_mask = cv2.GaussianBlur(mask, (9, 9), 2)
        circles = cv2.HoughCircles(
            blurred_mask, cv2.HOUGH_GRADIENT, dp=1, 
            minDist=scaled_min_dist, param1=50, param2=15,
            minRadius=scaled_min_r, maxRadius=scaled_max_r
        )
        frames += 1
    
    elapsed = time.time() - start
    print(f"{iterations} frames in {elapsed:.3f}s = {frames/elapsed:.1f} FPS (full pipeline)")
    
    cap.release()
    
    print("\n=== Bottleneck Analysis ===")
    print("HoughCircles is typically the slowest operation.")
    print("Try reducing param2 (threshold) or using a simpler detection method.")

if __name__ == "__main__":
    benchmark_camera()

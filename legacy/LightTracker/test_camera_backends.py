import cv2
import time

def test_backend(backend_name, backend_code):
    print(f"\n=== Testing {backend_name} ===")
    cap = cv2.VideoCapture(0, backend_code)
    
    if not cap.isOpened():
        print(f"Failed to open with {backend_name}")
        return
    
    # Попробовать установить MJPG (обычно быстрее)
    cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
    
    # Установить FPS
    cap.set(cv2.CAP_PROP_FPS, 30)
    
    # Установить разрешение
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, 1920)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 1080)
    
    # Проверить реальные настройки
    w = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))
    h = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
    fps = cap.get(cv2.CAP_PROP_FPS)
    fourcc = int(cap.get(cv2.CAP_PROP_FOURCC))
    fourcc_str = "".join([chr((fourcc >> 8 * i) & 0xFF) for i in range(4)])
    
    print(f"Resolution: {w}x{h}")
    print(f"FPS setting: {fps}")
    print(f"FourCC: {fourcc_str}")
    
    # Замер FPS чтения
    frames = 0
    start = time.time()
    for _ in range(100):
        ret, frame = cap.read()
        if ret:
            frames += 1
    elapsed = time.time() - start
    
    actual_fps = frames / elapsed if elapsed > 0 else 0
    print(f"Actual read FPS: {actual_fps:.1f}")
    
    cap.release()
    return actual_fps

def test_resolution_combinations():
    print("\n=== Testing different resolutions with DSHOW ===")
    
    resolutions = [
        (640, 480),
        (1280, 720),
        (1920, 1080)
    ]
    
    for w, h in resolutions:
        print(f"\n--- Resolution {w}x{h} ---")
        cap = cv2.VideoCapture(0, cv2.CAP_DSHOW)
        cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
        cap.set(cv2.CAP_PROP_FPS, 30)
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, w)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, h)
        
        actual_w = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))
        actual_h = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
        
        frames = 0
        start = time.time()
        for _ in range(50):
            ret, frame = cap.read()
            if ret:
                frames += 1
        elapsed = time.time() - start
        
        actual_fps = frames / elapsed if elapsed > 0 else 0
        print(f"Actual resolution: {actual_w}x{actual_h}")
        print(f"Actual FPS: {actual_fps:.1f}")
        
        cap.release()

if __name__ == "__main__":
    print("=== Camera Backend and Configuration Test ===")
    
    # Тестируем разные backend'ы
    test_backend("CAP_DSHOW", cv2.CAP_DSHOW)
    test_backend("CAP_MSMF", cv2.CAP_MSMF)
    test_backend("Default (no backend)", 0)
    
    # Тестируем разные разрешения
    test_resolution_combinations()
    
    print("\n=== Recommendations ===")
    print("1. If MJPG not working, try YUY2 or other formats")
    print("2. Lower camera resolution may improve FPS significantly")
    print("3. USB 2.0 may limit 1080p@30fps - need USB 3.0")

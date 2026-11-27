import cv2

# Принудительно открываем через бэкенд DirectShow (CAP_DSHOW)
cap = cv2.VideoCapture(0, cv2.CAP_DSHOW)

# 1. ОТКЛЮЧАЕМ Авто-экспозицию (0 или -1 в зависимости от реализации, обычно 0.25/0 = OFF)
cap.set(cv2.CAP_PROP_AUTO_EXPOSURE, -1)  # или 0 для полного отключения

# 2. Устанавливаем ручную экспозицию (значение от -13 до 0 или в абсолютных единицах)
cap.set(cv2.CAP_PROP_EXPOSURE, -13)

# 3. Настраиваем усиление (Gain) и яркость (Brightness)
cap.set(cv2.CAP_PROP_GAIN, 0)
cap.set(cv2.CAP_PROP_BRIGHTNESS, 0)

# 4. Выставляем FPS и разрешение
cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
cap.set(cv2.CAP_PROP_FPS, 60)

while True:
    ret, frame = cap.read()
    if not ret:
        break
    
    cv2.imshow("PS3 Eye Feed", frame)
    if cv2.waitKey(1) & 0xFF == ord('q'):
        break

cap.release()
cv2.destroyAllWindows()
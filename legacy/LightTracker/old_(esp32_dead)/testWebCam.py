import cv2

cap = cv2.VideoCapture(0)

if not cap.isOpened():
    print("Не удалось открыть камеру")
    exit()

while True:
    ret, frame = cap.read()

    if not ret:
        print("Не удалось получить кадр")
        break

    cv2.imshow("Web Camera", frame)

    # ESC — выход
    if cv2.waitKey(1) & 0xFF == 27:
        break

cap.release()
cv2.destroyAllWindows()
import subprocess
import cv2

cap = cv2.VideoCapture(2, cv2.CAP_V4L2)   # your C920 index, with the Linux backend
cap.set(cv2.CAP_PROP_FRAME_WIDTH, 1920)
cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 1080)
cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
cap.set(cv2.CAP_PROP_FPS, 30)



# OpenCV resets gain/exposure when it opens the device, so apply the
# manual settings only after the stream is up.
for _ in range(5):
    cap.read()
subprocess.run(["bash", "set_camera.sh"], check=False)

print("Resolution:", cap.get(3), "x", cap.get(4), " FPS:", cap.get(5))

while True:
    ok, frame = cap.read()
    if not ok:
        print("No frame")
        break
    cv2.imshow("C920", cv2.resize(frame, (960, 540)))
    if cv2.waitKey(1) & 0xFF == ord('q'):
        break

cap.release()
cv2.destroyAllWindows()

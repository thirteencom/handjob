# camera_check.py — 检查摄像头在第几号，顺便看画面正不正常
# 运行：py -3.12 camera_check.py
# 会依次尝试 0、1、2 号，弹出画面的那个编号就是 CAMERA_INDEX 应该填的数字。按 q 退出

import cv2

for idx in range(5):   # 0..4，包括 Gemini 的三个端点
    cam = cv2.VideoCapture(idx, cv2.CAP_DSHOW)
    ok, frame = cam.read()
    if ok:
        print(f"camera {idx} works, showing... press q to move to next")
        while True:
            ok, frame = cam.read()
            if not ok:
                break
            cv2.imshow(f"camera {idx}", frame)
            if cv2.waitKey(1) & 0xFF == ord('q'):
                break
    cam.release()
cv2.destroyAllWindows()

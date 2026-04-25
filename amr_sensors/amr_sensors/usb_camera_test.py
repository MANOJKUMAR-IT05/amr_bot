#!/usr/bin/env python3
import cv2
import glob

def list_cameras():
    """List available /dev/video* devices."""
    return glob.glob("/dev/video*")

def main():
    cams = list_cameras()
    if not cams:
        print("❌ No cameras found. Plug in your device and try again.")
        return

    print("Available cameras:", cams)

    # Try opening the first camera (index 0 -> /dev/video0)
    cap = cv2.VideoCapture(0, cv2.CAP_V4L2)
    if not cap.isOpened():
        print("❌ Could not open camera at index 0")
        return

    print("✅ Camera opened successfully. Press 'q' to exit.")

    while True:
        ret, frame = cap.read()
        if not ret:
            print("⚠️ Failed to grab frame")
            break

        cv2.imshow("USB Camera Feed", frame)
        if cv2.waitKey(1) & 0xFF == ord('q'):
            break

    cap.release()
    cv2.destroyAllWindows()

if __name__ == '__main__':
    main()

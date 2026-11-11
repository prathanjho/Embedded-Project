import cv2
import config
from camera_source import CameraSource
from vision_processor import VisionProcessor
from tracking_controller import TrackingController
from network_client import NetworkClient

def main():
    # 1. Initialize Subsystems
    cam = CameraSource(use_wireless=config.USE_WIRELESS_STREAM)
    vision = VisionProcessor()
    controller = TrackingController()
    net = NetworkClient(enabled=config.ENABLE_NETWORK_SEND)

    if not cam.start():
        print("[Error] Failed to initialize camera source.")
        return

    net.start()
    print("[Host] Running. Press 'q' to exit.")

    while True:
        success, frame = cam.get_frame()
        if not success or frame is None:
            continue

        # 2. Vision Inference
        detected, dx, dy, debug_frame = vision.process_frame(frame)

        # 3. Kinematic Setpoint Calculation
        target_angle, is_locked = controller.compute(detected, dx, dy)

        # 4. Dispatch Commands & Ingest Board Telemetry
        net.send_command(dx, dy, target_angle, detected, is_locked)
        telemetry = net.poll_telemetry()

        # 5. Visual HUD (OpenCV window)
        cv2.imshow("Tracking Debug Console", debug_frame)
        if cv2.waitKey(1) & 0xFF == ord('q'):
            break

    # Cleanup
    cam.release()
    net.close()
    cv2.destroyAllWindows()

if __name__ == "__main__":
    main()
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
    print("[Host] Running. Press 'q' on video window or Ctrl+C in terminal to exit.")

    try:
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

            # 5. Display system state and servo pan angle on the HUD
            state_str = "LOCKED" if is_locked else ("TRACKING" if detected else "SEARCHING")
            state_color = (0, 255, 0) if is_locked else ((0, 165, 255) if detected else (0, 0, 255))
            hud_status = f"State: {state_str} | Servo Pan: {target_angle:.1f} deg"
            cv2.putText(debug_frame, hud_status, (15, 60),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.6, state_color, 2)

            if telemetry:
                telem_str = f"ToF: {telemetry['tx_tof_mm']:.0f}mm | Bat: {telemetry['rx_battery']:.1f}V"
                cv2.putText(debug_frame, telem_str, (15, 90),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1)

            # 6. Visual HUD (OpenCV window)
            cv2.imshow("Tracking Debug Console", debug_frame)
            if cv2.waitKey(1) & 0xFF == ord('q'):
                break
    except KeyboardInterrupt:
        print("\n[Host] Stopping tracker...")
    finally:
        cam.release()
        net.close()
        cv2.destroyAllWindows()

if __name__ == "__main__":
    main()
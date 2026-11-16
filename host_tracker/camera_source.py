import cv2
import config
from stream_receiver import VideoStreamReceiver

class CameraSource:
    def __init__(self, use_wireless: bool = config.USE_WIRELESS_STREAM):
        self.use_wireless = use_wireless
        self.cap = None
        self.wireless_receiver = None

    def start(self) -> bool:
        if self.use_wireless:
            self.wireless_receiver = VideoStreamReceiver(config.ESP32_STREAM_URL)
            return self.wireless_receiver.start()
        else:
            self.cap = cv2.VideoCapture(config.LOCAL_CAMERA_INDEX)
            if not self.cap.isOpened():
                return False
            self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, config.FRAME_WIDTH)
            self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, config.FRAME_HEIGHT)
            return True

    def get_frame(self):
        if self.use_wireless:
            if self.wireless_receiver is None:
                return False, None
            frame = self.wireless_receiver.get_latest_frame()
            ok = (frame is not None)
        else:
            if self.cap is None or not self.cap.isOpened():
                return False, None
            ok, frame = self.cap.read()

        # Enforce configured resolution for consistent optical center and FOV math
        if ok and frame is not None:
            h, w = frame.shape[:2]
            if w != config.FRAME_WIDTH or h != config.FRAME_HEIGHT:
                frame = cv2.resize(frame, (config.FRAME_WIDTH, config.FRAME_HEIGHT))
            return True, frame

        return False, None

    def release(self):
        if self.use_wireless and self.wireless_receiver:
            self.wireless_receiver.stop()
        elif self.cap:
            self.cap.release()
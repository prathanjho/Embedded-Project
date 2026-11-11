import cv2
import config

class CameraSource:
    def __init__(self, use_wireless: bool = config.USE_WIRELESS_STREAM):
        self.use_wireless = use_wireless
        self.cap = None

    def start(self) -> bool:
        # TODO: If use_wireless is True, connect to config.ESP32_STREAM_URL
        # TODO: If False, connect to cv2.VideoCapture(config.LOCAL_CAMERA_INDEX)
        return True

    def get_frame(self):
        # TODO: Return tuple (success: bool, frame: np.ndarray)
        return False, None

    def release(self):
        # TODO: Release capture device and close connections
        pass
# ==========================================
# TEST MODE SELECTOR
# Set USE_WIRELESS_STREAM to False to test with a local laptop webcam.
# Set ENABLE_NETWORK_SEND to False to test vision math without hardware.
# ==========================================
USE_WIRELESS_STREAM = False       # True: HTTP stream | False: USB Webcam
ENABLE_NETWORK_SEND = False       # True: Fire UDP to board | False: Print/Log only

# Wireless Stream Settings (When USE_WIRELESS_STREAM = True)
ESP32_STREAM_URL = "http://192.168.4.1:81/stream"

# Local Webcam Settings (When USE_WIRELESS_STREAM = False)
LOCAL_CAMERA_INDEX = 0

# Network Telemetry Link
TARGET_IP = "192.168.4.1"
CMD_PORT = 8888
TELEM_PORT = 8889

# Optical & Resolution Parameters
FRAME_WIDTH = 640
FRAME_HEIGHT = 480
CAMERA_H_FOV = 60.0               # Degrees

# Lock & Tracking Parameters
DEADZONE_PIXELS = 8
LOCK_TOLERANCE_PX = 15
LOCK_HOLD_FRAMES = 10

# Real-World Target Dimensions (Used for monocular distance estimation)
TARGET_CIRCLE_SPACING_CM = 8.0    # Center-to-center distance between adjacent circles (cm)
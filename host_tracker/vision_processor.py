class VisionProcessor:
    def __init__(self, frame_width: int = config.FRAME_WIDTH, frame_height: int = config.FRAME_HEIGHT):
        self.width = frame_width
        self.height = frame_height
        self.center_x = frame_width // 2
        self.center_y = frame_height // 2

    def process_frame(self, frame):
        """
        TODO: Detect ArUco marker, target dots, or colored retroreflector.
        Returns:
            detected (bool): Whether the target was found
            offset_x (float): Pixel distance from optical center (+ right, - left)
            offset_y (float): Pixel distance from optical center (+ down, - up)
            annotated_frame: Frame with bounding boxes/crosshairs for visual debugging
        """
        detected = False
        offset_x = 0.0
        offset_y = 0.0
        annotated_frame = frame
        return detected, offset_x, offset_y, annotated_frame
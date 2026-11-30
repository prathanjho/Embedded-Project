import math
import config

class TrackingController:
    def __init__(self):
        self.current_pan_angle = 90.0
        self.lock_counter = 0
        self.deg_per_pixel = config.CAMERA_H_FOV / float(config.FRAME_WIDTH)
        self.kp = 0.25  # Proportional damping gain to prevent servo overshoot

    def compute(self, detected: bool, offset_x: float, offset_y: float):
        """
        Convert pixel displacement into angular servo adjustments, apply deadzone filtering,
        and evaluate target lock stability across consecutive frames.
        Returns:
            target_pan (float): Commanded servo pan angle (0.0 to 180.0 degrees)
            is_locked (bool): True when target remains within lock tolerance for LOCK_HOLD_FRAMES
        """
        if not detected:
            self.lock_counter = max(0, self.lock_counter - 1)
            return self.current_pan_angle, False

        # 1. Deadzone filter: Update pan angle only if pixel error exceeds deadzone threshold
        if abs(offset_x) > config.DEADZONE_PIXELS:
            delta_deg = offset_x * self.deg_per_pixel * self.kp
            # Note: Invert sign (-=) if servo physical mounting rotates in the opposite direction
            self.current_pan_angle += delta_deg
            self.current_pan_angle = max(0.0, min(180.0, self.current_pan_angle))

        # 2. Evaluate target lock stability based on radial pixel error
        radial_error = math.hypot(offset_x, offset_y)
        if radial_error <= config.LOCK_TOLERANCE_PX:
            self.lock_counter = min(config.LOCK_HOLD_FRAMES, self.lock_counter + 1)
        else:
            self.lock_counter = max(0, self.lock_counter - 1)

        is_locked = (self.lock_counter >= config.LOCK_HOLD_FRAMES)
        return self.current_pan_angle, is_locked
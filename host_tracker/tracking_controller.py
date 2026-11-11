class TrackingController:
    def __init__(self):
        self.current_pan_angle = 90.0
        self.lock_counter = 0

    def compute(self, detected: bool, offset_x: float, offset_y: float):
        """
        TODO: Convert pixel displacement into angular servo adjustments.
        TODO: Apply deadzone filter to prevent jitter.
        TODO: Increment/decrement lock_counter to determine if target is stable.
        Returns:
            target_pan (float): Commanded angle
            is_locked (bool): Confirmed stable alignment
        """
        target_pan = 90.0
        is_locked = False
        return target_pan, is_locked
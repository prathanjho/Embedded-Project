import math
import config

class TrackingController:
    def __init__(self):
        self.current_pan_angle = 90.0
        self.lock_counter = 0
        self.deg_per_pixel = config.CAMERA_H_FOV / float(config.FRAME_WIDTH)
        self.kp = 0.25  # Damping gain ป้องกันเซอร์โวแกว่งเลยเป้า (Overshoot)

    def compute(self, detected: bool, offset_x: float, offset_y: float):
        if not detected:
            self.lock_counter = max(0, self.lock_counter - 1)
            return self.current_pan_angle, False

        # 1. Deadzone filter: ขยับมุมเฉพาะเมื่อระยะห่างเกินค่า Deadzone
        if abs(offset_x) > config.DEADZONE_PIXELS:
            delta_deg = offset_x * self.deg_per_pixel * self.kp
            # หมายเหตุ: หากเซอร์โวหมุนกลับด้าน ให้เปลี่ยนจาก + เป็น -
            self.current_pan_angle += delta_deg
            self.current_pan_angle = max(0.0, min(180.0, self.current_pan_angle))

        # 2. ตรวจสอบเงื่อนไขการ Lock เป้าหมาย (ระยะกระจัดรวมอยู่ในเกณฑ์ต่อเนื่อง)
        radial_error = math.hypot(offset_x, offset_y)
        if radial_error <= config.LOCK_TOLERANCE_PX:
            self.lock_counter = min(config.LOCK_HOLD_FRAMES, self.lock_counter + 1)
        else:
            self.lock_counter = max(0, self.lock_counter - 1)

        is_locked = (self.lock_counter >= config.LOCK_HOLD_FRAMES)
        return self.current_pan_angle, is_locked
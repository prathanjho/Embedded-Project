import cv2
import numpy as np
import config

class VisionProcessor:
    def __init__(self, frame_width: int = config.FRAME_WIDTH, frame_height: int = config.FRAME_HEIGHT):
        self.width = frame_width
        self.height = frame_height
        self.center_x = frame_width // 2
        self.center_y = frame_height // 2

        # พารามิเตอร์คัดกรองขนาดและความกลม (ปรับจูนตามระยะห่างจริงได้)
        self.min_area = 80
        self.max_area = 30000
        self.min_circularity = 0.72

    def _get_corner_label(self, lx: float, ly: float, cx: float, cy: float) -> str:
        vert = "TOP" if ly < cy else "BOTTOM"
        horiz = "LEFT" if lx < cx else "RIGHT"
        return f"{vert}-{horiz}"

    def process_frame(self, frame):
        annotated_frame = frame.copy()
        detected = False
        offset_x = 0.0
        offset_y = 0.0

        # 1. Pre-processing: แปลงเป็น Grayscale และลด Noise
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        blurred = cv2.GaussianBlur(gray, (5, 5), 0)

        # 2. Adaptive Thresholding เพื่อแยกวงกลมสีดำออกจากพื้นหลัง
        thresh = cv2.adaptiveThreshold(
            blurred, 255,
            cv2.ADAPTIVE_THRESH_GAUSSIAN_C,
            cv2.THRESH_BINARY_INV, 21, 5
        )

        # 3. ค้นหา Contours และกรองเฉพาะวงกลมทึบ
        contours, _ = cv2.findContours(thresh, cv2.RETR_LIST, cv2.CHAIN_APPROX_SIMPLE)
        circles = []

        for cnt in contours:
            area = cv2.contourArea(cnt)
            if not (self.min_area < area < self.max_area):
                continue

            perimeter = cv2.arcLength(cnt, True)
            if perimeter == 0:
                continue

            circularity = 4 * np.pi * (area / (perimeter * perimeter))
            if circularity < self.min_circularity:
                continue

            hull = cv2.convexHull(cnt)
            hull_area = cv2.contourArea(hull)
            if hull_area == 0 or (area / hull_area) < 0.85:
                continue

            # ใช้ Moments หาจุดกึ่งกลางที่แท้จริงของวงกลม
            M = cv2.moments(cnt)
            if M["m00"] == 0:
                continue
            cx = float(M["m10"] / M["m00"])
            cy = float(M["m01"] / M["m00"])
            _, radius = cv2.minEnclosingCircle(cnt)

            circles.append({
                "x": cx,
                "y": cy,
                "r": float(radius),
                "area": float(area)
            })

        # 4. คัดเลือกกลุ่มเป้าหมาย 4 วง และหาวงที่ใหญ่ที่สุด
        if len(circles) >= 4:
            circles.sort(key=lambda c: c["area"], reverse=True)
            target_group = circles[:4]

            largest = target_group[0]
            small_ones = target_group[1:]
            small_areas = [c["area"] for c in small_ones]
            avg_small_area = np.mean(small_areas)

            # ตรวจสอบว่าวงใหญ่สุดมีขนาดใหญ่กว่าวงเล็กชัดเจน (> 1.25 เท่า)
            # และวงเล็กทั้ง 3 มีขนาดใกล้เคียงกัน (กัน Noise แปลกปลอม)
            if largest["area"] > avg_small_area * 1.25 and (max(small_areas) / min(small_areas)) < 2.2:
                detected = True

                # พิกัดเป้าหมายคือจุดกึ่งกลางของวงกลมใหญ่สุด
                target_x, target_y = largest["x"], largest["y"]
                offset_x = target_x - self.center_x
                offset_y = target_y - self.center_y

                # คำนวณจุดศูนย์กลางกลุ่มเพื่อระบุมุมของวงใหญ่บน HUD
                group_cx = np.mean([c["x"] for c in target_group])
                group_cy = np.mean([c["y"] for c in target_group])
                corner_pos = self._get_corner_label(target_x, target_y, group_cx, group_cy)

                # --- วาด HUD แสดงผล ---
                for c in small_ones:
                    cv2.circle(annotated_frame, (int(c["x"]), int(c["y"])), int(c["r"]), (0, 255, 0), 2)
                    cv2.circle(annotated_frame, (int(c["x"]), int(c["y"])), 3, (0, 255, 0), -1)

                lx, ly, lr = int(target_x), int(target_y), int(largest["r"])
                cv2.circle(annotated_frame, (lx, ly), lr, (0, 0, 255), 3)
                cv2.circle(annotated_frame, (lx, ly), 4, (0, 255, 255), -1)
                cv2.putText(annotated_frame, f"TARGET ({corner_pos})", (lx - 45, ly - lr - 10),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 255), 2)

                # เส้นนำสายตาจากกึ่งกลางกล้องไปยังกึ่งกลางวงกลมใหญ่สุด
                cv2.line(annotated_frame, (self.center_x, self.center_y), (lx, ly), (0, 255, 255), 2)
                cv2.putText(annotated_frame, f"dx:{offset_x:+.1f} dy:{offset_y:+.1f}", (15, 30),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 2)

        # วาด Crosshair ตรงกลางเฟรมและวงรัศมี Lock Tolerance
        cv2.drawMarker(annotated_frame, (self.center_x, self.center_y), (255, 0, 0), cv2.MARKER_CROSS, 20, 1)
        cv2.circle(annotated_frame, (self.center_x, self.center_y), config.LOCK_TOLERANCE_PX, (255, 100, 0), 1)

        return detected, offset_x, offset_y, annotated_frame
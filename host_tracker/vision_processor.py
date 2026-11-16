import cv2
import math
import numpy as np
import config

class VisionProcessor:
    def __init__(self, frame_width: int = config.FRAME_WIDTH, frame_height: int = config.FRAME_HEIGHT):
        self.width = frame_width
        self.height = frame_height
        self.center_x = frame_width // 2
        self.center_y = frame_height // 2

        fov_rad = math.radians(config.CAMERA_H_FOV)
        self.focal_length_px = (self.width / 2.0) / math.tan(fov_rad / 2.0)

        self.min_area = 60
        self.max_area = 25000
        self.min_circularity = 0.78       # Strict circularity threshold to filter out non-circular shapes
        self.min_enclosing_fill = 0.78    # Ratio of Area / (pi * r^2) to reject rounded rectangles
        self.last_distance_cm = 0.0

    def _update_dimensions(self, frame_w: int, frame_h: int):
        """Update optical center and focal length if camera resolution differs from config."""
        if frame_w != self.width or frame_h != self.height:
            self.width = frame_w
            self.height = frame_h
            self.center_x = frame_w // 2
            self.center_y = frame_h // 2
            fov_rad = math.radians(config.CAMERA_H_FOV)
            self.focal_length_px = (self.width / 2.0) / math.tan(fov_rad / 2.0)

    def _get_corner_label(self, lx: float, ly: float, cx: float, cy: float) -> str:
        """Determine the quadrant position of the largest circle relative to the group centroid."""
        vert = "TOP" if ly < cy else "BOTTOM"
        horiz = "LEFT" if lx < cx else "RIGHT"
        return f"{vert}-{horiz}"

    def _estimate_distance_cm(self, target_group: list) -> float:
        """Estimate target distance (cm) using the average pixel spacing between the 4 corner circles."""
        pairwise_dists = []
        for i in range(4):
            for j in range(i + 1, 4):
                d = math.hypot(target_group[i]["x"] - target_group[j]["x"],
                               target_group[i]["y"] - target_group[j]["y"])
                pairwise_dists.append(d)

        # Sort all 6 pairwise distances; the 4 shortest represent the 4 sides of the square pattern
        pairwise_dists.sort()
        avg_side_px = float(np.mean(pairwise_dists[:4]))

        if avg_side_px <= 1.0:
            return 0.0

        spacing_cm = getattr(config, "TARGET_CIRCLE_SPACING_CM", 8.0)
        return (spacing_cm * self.focal_length_px) / avg_side_px

    def process_frame(self, frame):
        """
        Detect the 4-circle target pattern, identify the largest circle, and compute pixel offsets.
        Returns:
            detected (bool): Whether the valid 4-circle target was found
            offset_x (float): Pixel distance from optical center (+ right, - left)
            offset_y (float): Pixel distance from optical center (+ down, - up)
            annotated_frame: Frame with bounding circles, crosshairs, and telemetry HUD
        """
        h, w = frame.shape[:2]
        self._update_dimensions(w, h)

        annotated_frame = frame.copy()
        detected = False
        offset_x = 0.0
        offset_y = 0.0
        self.last_distance_cm = 0.0

        # 1. Pre-processing: Convert to grayscale and apply Gaussian blur to reduce high-frequency noise
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        blurred = cv2.GaussianBlur(gray, (5, 5), 0)
        mean_frame_brightness = float(np.mean(blurred))

        # 2. Adaptive Thresholding (blockSize = 31 handles larger circles at close range)
        thresh = cv2.adaptiveThreshold(
            blurred, 255,
            cv2.ADAPTIVE_THRESH_GAUSSIAN_C,
            cv2.THRESH_BINARY_INV, 31, 6
        )

        # 3. Find contours and filter exclusively for solid dark circles
        contours, _ = cv2.findContours(thresh, cv2.RETR_LIST, cv2.CHAIN_APPROX_SIMPLE)
        candidates = []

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

            (x, y), radius = cv2.minEnclosingCircle(cnt)
            if radius <= 2.0:
                continue

            # Guard 1: Compare contour area to minimum enclosing circle area
            # (Rounded rectangles score ~0.65, whereas true circles score > 0.78)
            enclosing_area = np.pi * (radius ** 2)
            if (area / enclosing_area) < self.min_enclosing_fill:
                continue

            M = cv2.moments(cnt)
            if M["m00"] == 0:
                continue
            cx = float(M["m10"] / M["m00"])
            cy = float(M["m01"] / M["m00"])

            # Guard 2: Verify the centroid pixel is genuinely dark
            # (Rejects hollow outer frames whose center lies on white background)
            ix, iy = int(np.clip(cx, 0, self.width - 1)), int(np.clip(cy, 0, self.height - 1))
            if blurred[iy, ix] > mean_frame_brightness * 0.85:
                continue

            candidates.append({
                "x": cx,
                "y": cy,
                "r": float(radius),
                "area": float(area)
            })

        # Guard 3: Remove outer bounding contours that enclose other circle centroids
        circles = []
        for i, c1 in enumerate(candidates):
            contains_other = False
            for j, c2 in enumerate(candidates):
                if i == j:
                    continue
                dist = math.hypot(c1["x"] - c2["x"], c1["y"] - c2["y"])
                if dist < c1["r"] * 0.9 and c1["area"] > c2["area"]:
                    contains_other = True
                    break
            if not contains_other:
                circles.append(c1)

        # 4. Select the 4-circle target group, isolate the largest circle, and estimate distance
        if len(circles) >= 4:
            circles.sort(key=lambda c: c["area"], reverse=True)
            target_group = circles[:4]

            largest = target_group[0]
            small_ones = target_group[1:]
            small_areas = [c["area"] for c in small_ones]
            avg_small_area = float(np.mean(small_areas))

            # Guard 4: Ensure the largest circle is 1.2x to 4.5x the average small circle area,
            # and verify the 3 smaller circles have consistent sizes
            area_ratio = largest["area"] / avg_small_area
            if 1.20 <= area_ratio <= 4.50 and (max(small_areas) / min(small_areas)) < 2.2:
                detected = True

                target_x, target_y = largest["x"], largest["y"]
                offset_x = target_x - self.center_x
                offset_y = target_y - self.center_y

                self.last_distance_cm = self._estimate_distance_cm(target_group)

                group_cx = np.mean([c["x"] for c in target_group])
                group_cy = np.mean([c["y"] for c in target_group])
                corner_pos = self._get_corner_label(target_x, target_y, group_cx, group_cy)

                # --- Render Debug HUD ---
                for c in small_ones:
                    cv2.circle(annotated_frame, (int(c["x"]), int(c["y"])), int(c["r"]), (0, 255, 0), 2)
                    cv2.circle(annotated_frame, (int(c["x"]), int(c["y"])), 3, (0, 255, 0), -1)

                lx, ly, lr = int(target_x), int(target_y), int(largest["r"])
                cv2.circle(annotated_frame, (lx, ly), lr, (0, 0, 255), 3)
                cv2.circle(annotated_frame, (lx, ly), 4, (0, 255, 255), -1)
                cv2.putText(annotated_frame, f"TARGET ({corner_pos})", (lx - 45, ly - lr - 10),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 255), 2)

                cv2.line(annotated_frame, (self.center_x, self.center_y), (lx, ly), (0, 255, 255), 2)

                hud_info = f"dx:{offset_x:+.1f} dy:{offset_y:+.1f} | Dist: {self.last_distance_cm:.1f} cm"
                cv2.putText(annotated_frame, hud_info, (15, 30),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 2)

        # Draw optical center crosshair and lock tolerance radius
        cv2.drawMarker(annotated_frame, (self.center_x, self.center_y), (255, 0, 0), cv2.MARKER_CROSS, 20, 1)
        cv2.circle(annotated_frame, (self.center_x, self.center_y), config.LOCK_TOLERANCE_PX, (255, 100, 0), 1)

        return detected, offset_x, offset_y, annotated_frame
import os
import socket
import math
import csv
import time
from itertools import combinations
import cv2
import numpy as np
import struct

UDP_IP = "0.0.0.0"
UDP_PORT = 5005
LOG_FILE = os.path.join(os.path.dirname(os.path.abspath(__file__)), "tracker_log.csv")

CAMERA_H_FOV = 62.2
CAMERA_V_FOV = 48.8
YAW_SKEW_TOLERANCE = 0.06
CAMERA_UPSIDE_DOWN = True  # Set False once vflip + hmirror are enabled on ESP32-CAM


class MinimalTracker:
    def __init__(self):
        self.confirm_frames = 0
        self.miss_frames = 99
        self.last_valid_group = None
        self.last_metrics = {}
        self.prev_big_area = 0.0
        self.prev_quad_center = None
        self.prev_big_pos = None
        self.smooth_yaw_skew = 0.0
        self.show_thresh_view = False
        self.clahe = cv2.createCLAHE(clipLimit=2.5, tileGridSize=(8, 8))
        self.morph_kernel = np.ones((3, 3), np.uint8)

    def _order_quad_anchored(self, pts: list) -> list:
        """Orders 4 dots clockwise starting with the largest dot (pts[0] = Bottom-Left)."""
        cx = sum(p["x"] for p in pts) / 4.0
        cy = sum(p["y"] for p in pts) / 4.0
        ordered = sorted(pts, key=lambda p: math.atan2(p["y"] - cy, p["x"] - cx))

        anchor = pts[0]
        anchor_idx = min(
            range(4),
            key=lambda i: math.hypot(ordered[i]["x"] - anchor["x"], ordered[i]["y"] - anchor["y"])
        )
        return ordered[anchor_idx:] + ordered[:anchor_idx]

    def _is_valid_quad(self, pts: list, enhanced_gray) -> tuple[bool, float, dict, str]:
        p0, p1, p2, p3 = self._order_quad_anchored(pts)
        ordered = [p0, p1, p2, p3]

        # 1. Strict convexity check (cross products of consecutive edges must have same sign)
        cross_signs = []
        for i in range(4):
            a = ordered[i]
            b = ordered[(i + 1) % 4]
            c = ordered[(i + 2) % 4]
            cross = (b["x"] - a["x"]) * (c["y"] - b["y"]) - (b["y"] - a["y"]) * (c["x"] - b["x"])
            cross_signs.append(cross)
        if not (all(z > 0 for z in cross_signs) or all(z < 0 for z in cross_signs)):
            return False, float("inf"), {}, "non_convex"

        # 2. Edge & diagonal lengths
        sides = [
            math.hypot(p1["x"] - p0["x"], p1["y"] - p0["y"]),
            math.hypot(p2["x"] - p1["x"], p2["y"] - p1["y"]),
            math.hypot(p3["x"] - p2["x"], p3["y"] - p2["y"]),
            math.hypot(p0["x"] - p3["x"], p0["y"] - p3["y"]),
        ]
        d1 = math.hypot(p2["x"] - p0["x"], p2["y"] - p0["y"])
        d2 = math.hypot(p3["x"] - p1["x"], p3["y"] - p1["y"])
        mean_side = sum(sides) / 4.0
        mean_diag = (d1 + d2) / 2.0

        min_s, max_s = min(sides), max(sides)
        aspect = max_s / max(min_s, 1e-5)
        r_over_s = max(p["r"] for p in pts) / max(min_s, 1e-5)

        if not (5.0 <= min_s <= 320.0) or min(d1, d2) < 8.0:
            return False, float("inf"), {}, f"min_s={min_s:.1f}"

        # 3. Tighter opposite-side percentage difference (max ~35% perspective taper)
        opp_02 = sides[0] / max(sides[2], 1e-5)
        opp_13 = sides[1] / max(sides[3], 1e-5)
        if not (0.70 <= opp_02 <= 1.42):
            return False, float("inf"), {}, f"opp02={opp_02:.2f}"
        if not (0.70 <= opp_13 <= 1.42):
            return False, float("inf"), {}, f"opp13={opp_13:.2f}"

        # 4. Adjacent side ratio & diagonal ratio (true square stays near sqrt(2) * side)
        diag_ratio = d1 / max(d2, 1e-5)
        if aspect > 1.45 or not (0.74 <= diag_ratio <= 1.35):
            return False, float("inf"), {}, f"aspect={aspect:.2f}"
        if not (0.045 <= r_over_s <= 0.45):
            return False, float("inf"), {}, f"r/s={r_over_s:.3f}"

        # 5. Diagonal midpoint shift invariant (diagonals must nearly bisect each other)
        mid1_x, mid1_y = (p0["x"] + p2["x"]) * 0.5, (p0["y"] + p2["y"]) * 0.5
        mid2_x, mid2_y = (p1["x"] + p3["x"]) * 0.5, (p1["y"] + p3["y"]) * 0.5
        mid_shift_pct = math.hypot(mid1_x - mid2_x, mid1_y - mid2_y) / max(mean_diag, 1e-5)
        if mid_shift_pct > 0.12:
            return False, float("inf"), {}, f"mid_shift={mid_shift_pct:.2f}"

        # 6. Interior corner angles must stay within [55°, 125°]
        for i in range(4):
            prev_p = ordered[(i - 1) % 4]
            curr_p = ordered[i]
            next_p = ordered[(i + 1) % 4]
            v1x, v1y = prev_p["x"] - curr_p["x"], prev_p["y"] - curr_p["y"]
            v2x, v2y = next_p["x"] - curr_p["x"], next_p["y"] - curr_p["y"]
            denom = max(math.hypot(v1x, v1y) * math.hypot(v2x, v2y), 1e-5)
            cos_ang = np.clip((v1x * v2x + v1y * v2y) / denom, -1.0, 1.0)
            deg = math.degrees(math.acos(cos_ang))
            if not (55.0 <= deg <= 125.0):
                return False, float("inf"), {}, f"angle={deg:.0f}"

        h, w = enhanced_gray.shape
        qcx_f = sum(p["x"] for p in pts) / 4.0
        qcy_f = sum(p["y"] for p in pts) / 4.0
        qcx = int(np.clip(qcx_f, 2, w - 3))
        qcy = int(np.clip(qcy_f, 2, h - 3))
        plate_lum = float(np.mean(enhanced_gray[qcy - 2:qcy + 3, qcx - 2:qcx + 3]))

        if plate_lum < 45.0:
            return False, float("inf"), {}, f"lum={plate_lum:.0f}"

        # Score by geometric squareness error (lower = closer to true square)
        side_err = sum(abs(s - mean_side) / max(mean_side, 1e-5) for s in sides)
        diag_err = abs(d1 - d2) / max(mean_diag, 1e-5)
        shape_error = side_err + diag_err + (2.0 * mid_shift_pct)

        metrics = {
            "quad_cx": round(qcx_f, 1),
            "quad_cy": round(qcy_f, 1),
            "min_s": round(min_s, 2),
            "aspect": round(aspect, 3),
            "r_over_s": round(r_over_s, 3),
            "plate_lum": round(plate_lum, 1),
        }
        return True, shape_error, metrics, "OK"

    def _ring_contrast(self, enhanced_gray, cx: float, cy: float, r: float) -> tuple[bool, float]:
        h, w = enhanced_gray.shape
        ring_r = max(r * 1.8, r + 2.2)
        samples = []
        for deg in range(0, 360, 45):
            sx = int(round(cx + ring_r * math.cos(math.radians(deg))))
            sy = int(round(cy + ring_r * math.sin(math.radians(deg))))
            if 0 <= sx < w and 0 <= sy < h:
                samples.append(float(enhanced_gray[sy, sx]))
        if len(samples) < 4:
            return False, 0.0
        center_val = float(enhanced_gray[int(np.clip(cy, 0, h - 1)), int(np.clip(cx, 0, w - 1))])
        contrast = float(np.mean(samples) - center_val)
        return (contrast > 22.0 and center_val < 170.0), contrast

    def extract(self, frame):
        """Returns (detected, err_x_deg, err_y_deg, yaw_skew, debug_frame, log_row)."""
        h, w = frame.shape[:2]
        cx_frame, cy_frame = w // 2, h // 2

        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        enhanced = self.clahe.apply(gray)
        blurred = cv2.GaussianBlur(enhanced, (3, 3), 0)

        thresh = cv2.adaptiveThreshold(blurred, 255, cv2.ADAPTIVE_THRESH_GAUSSIAN_C,
                                       cv2.THRESH_BINARY_INV, 51, 9)
        thresh = cv2.morphologyEx(thresh, cv2.MORPH_CLOSE, self.morph_kernel)

        debug_frame = cv2.cvtColor(thresh, cv2.COLOR_GRAY2BGR) if self.show_thresh_view else frame.copy()

        contours, _ = cv2.findContours(thresh, cv2.RETR_LIST, cv2.CHAIN_APPROX_SIMPLE)
        candidates = []
        drop_area = drop_circ = drop_ring = 0

        for cnt in contours:
            area = cv2.contourArea(cnt)
            if not (3.0 <= area <= 4500.0):
                drop_area += 1
                continue
            perim = cv2.arcLength(cnt, True)
            if perim == 0:
                drop_circ += 1
                continue
            circ = 4 * np.pi * area / (perim * perim)
            if circ < 0.55:
                drop_circ += 1
                continue
            _, radius = cv2.minEnclosingCircle(cnt)
            fill = area / max(np.pi * radius * radius, 1e-5)
            if not (1.0 <= radius <= 45.0) or fill < 0.48:
                drop_circ += 1
                continue
            M = cv2.moments(cnt)
            if M["m00"] == 0:
                continue
            cx, cy = float(M["m10"] / M["m00"]), float(M["m01"] / M["m00"])
            passed_ring, contrast = self._ring_contrast(blurred, cx, cy, radius)
            if passed_ring:
                candidates.append({
                    "x": cx, "y": cy, "r": float(radius), "area": float(area),
                    "circ": round(circ, 3), "contrast": round(contrast, 1)
                })
            else:
                drop_ring += 1

        circles = [
            c1 for i, c1 in enumerate(candidates)
            if not any(i != j and math.hypot(c1["x"] - c2["x"], c1["y"] - c2["y"]) < c1["r"] * 0.9
                       and c1["area"] > c2["area"] for j, c2 in enumerate(candidates))
        ]

        for c in circles:
            cx_i, cy_i, r_i = int(c["x"]), int(c["y"]), int(c["r"])
            cv2.circle(debug_frame, (cx_i, cy_i), r_i + 2, (255, 200, 0), 1)
            cv2.putText(debug_frame, f"{int(c['area'])}", (cx_i + r_i + 3, cy_i),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.38, (255, 200, 0), 1)

        best_group = None
        best_score = float("inf")
        best_metrics = {}
        last_reject = "need 4 cands"

        top_cands = sorted(circles, key=lambda c: c["contrast"], reverse=True)[:14]

        for combo in combinations(top_cands, 4):
            group = sorted(combo, key=lambda c: c["area"], reverse=True)
            small_areas = [c["area"] for c in group[1:]]
            ratio_big = group[0]["area"] / max(np.mean(small_areas), 1e-5)
            ratio_second = group[0]["area"] / max(group[1]["area"], 1e-5)
            ratio_small = max(small_areas) / max(min(small_areas), 1e-5)

            if not (1.12 <= ratio_big <= 12.0):
                last_reject = f"big_ratio={ratio_big:.2f}"
                continue
            if ratio_second < 1.06:
                last_reject = f"2nd_ratio={ratio_second:.2f}"
                continue
            if ratio_small > 4.50:
                last_reject = f"small_spread={ratio_small:.2f}"
                continue

            valid, score, metrics, reason = self._is_valid_quad(group, blurred)
            if valid:
                if self.prev_quad_center is not None:
                    jump = math.hypot(metrics["quad_cx"] - self.prev_quad_center[0],
                                      metrics["quad_cy"] - self.prev_quad_center[1])
                    if jump > 120.0:
                        last_reject = f"jump={jump:.0f}px"
                        continue

                if self.prev_big_pos is not None:
                    dist_big = math.hypot(group[0]["x"] - self.prev_big_pos[0],
                                          group[0]["y"] - self.prev_big_pos[1])
                    if dist_big > 65.0:
                        last_reject = f"big_jump={dist_big:.0f}px"
                        continue

                if score < best_score:
                    best_score = score
                    best_group = group
                    metrics["big_ratio"] = round(ratio_big, 3)
                    metrics["small_spread"] = round(ratio_small, 3)
                    metrics["min_circ"] = round(min(c["circ"] for c in group), 3)
                    metrics["min_contrast"] = round(min(c["contrast"] for c in group), 1)
                    best_metrics = metrics
            else:
                last_reject = reason

        if best_group is not None:
            self.confirm_frames += 1
            self.miss_frames = 0
            if self.confirm_frames >= 2:
                self.last_valid_group = best_group
                self.last_metrics = best_metrics
                self.prev_quad_center = (best_metrics["quad_cx"], best_metrics["quad_cy"])
        else:
            self.confirm_frames = 0
            self.miss_frames += 1
            if self.miss_frames > 6:
                self.last_valid_group = None
                self.prev_quad_center = None
                self.prev_big_pos = None

        cv2.drawMarker(debug_frame, (cx_frame, cy_frame), (255, 0, 0), cv2.MARKER_CROSS, 24, 1)
        view_label = "BINARY [t]" if self.show_thresh_view else "COLOR [t]"

        if self.last_valid_group is None:
            self.smooth_yaw_skew = 0.0
            self.prev_big_area = 0.0
            cv2.putText(debug_frame, f"STATE: SEARCHING ({last_reject})", (12, 24),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 165, 255), 2)
            cv2.putText(debug_frame, f"Cands:{len(circles)} (drop A:{drop_area} C:{drop_circ} R:{drop_ring}) | {view_label}",
                        (12, h - 12), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (200, 200, 200), 1)
            log_row = [
                "SEARCHING", last_reject, len(circles), drop_area, drop_circ, drop_ring,
                0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
            ]
            return False, 0.0, 0.0, 0.0, debug_frame, log_row

        p0, p1, p2, p3 = self._order_quad_anchored(self.last_valid_group)
        self.prev_big_pos = (p0["x"], p0["y"])

        area_delta = round(p0["area"] - self.prev_big_area, 1) if self.prev_big_area > 0 else 0.0
        self.prev_big_area = p0["area"]

        side_px = self.last_metrics.get("min_s", 101.0)
        offset_x_px = -0.9657 * side_px + 12.22
        offset_y_px = 0.5701 * side_px + 4.39

        err_x_deg = round((p0["x"] - (cx_frame + offset_x_px)) * (CAMERA_H_FOV / w), 2)
        err_y_deg = round((p0["y"] - (cy_frame + offset_y_px)) * (CAMERA_V_FOV / h), 2)

        left_edge = math.hypot(p1["x"] - p0["x"], p1["y"] - p0["y"])
        right_edge = math.hypot(p3["x"] - p2["x"], p3["y"] - p2["y"])
        raw_skew = (left_edge - right_edge) / max(left_edge, right_edge, 1e-5)
        self.smooth_yaw_skew = 0.35 * raw_skew + 0.65 * self.smooth_yaw_skew
        yaw_skew = round(self.smooth_yaw_skew, 3)

        if yaw_skew > YAW_SKEW_TOLERANCE:
            align_text = "TURN RX RIGHT >>"
            align_color = (0, 165, 255)
        elif yaw_skew < -YAW_SKEW_TOLERANCE:
            align_text = "<< TURN RX LEFT"
            align_color = (0, 165, 255)
        else:
            align_text = "PLATE ALIGNED"
            align_color = (0, 255, 0)

        quad_pts = np.array([[int(p["x"]), int(p["y"])] for p in (p0, p1, p2, p3)], np.int32)
        cv2.polylines(debug_frame, [quad_pts], True, (255, 255, 0), 2)

        labels = ["p0:BIG", "p1:TL", "p2:TR", "p3:BR"]
        for idx, pt in enumerate((p0, p1, p2, p3)):
            px, py, pr = int(pt["x"]), int(pt["y"]), int(pt["r"])
            if idx == 0:
                cv2.circle(debug_frame, (px, py), pr, (0, 0, 255), 3)
            else:
                cv2.circle(debug_frame, (px, py), pr, (0, 255, 0), 2)
            cv2.putText(debug_frame, labels[idx], (px - 18, py - pr - 5),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.42, (255, 255, 255), 1)

        tx, ty = int(p0["x"]), int(p0["y"])
        cv2.line(debug_frame, (int(round(cx_frame + offset_x_px)), int(round(cy_frame + offset_y_px))), (tx, ty), (0, 255, 255), 2)

        cv2.putText(debug_frame, f"LOCKED | err_x:{err_x_deg:+.2f} err_y:{err_y_deg:+.2f} skew:{yaw_skew:+.3f}",
                    (12, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 255, 255), 2)
        cv2.putText(debug_frame, align_text, (12, 50),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.65, align_color, 2)

        avg_small = sum(p["area"] for p in (p1, p2, p3)) / 3.0
        lum_val = self.last_metrics.get("plate_lum", 0.0)
        cv2.putText(debug_frame,
                    f"Cands:{len(circles)} | Big:{int(p0['area'])}px Small:{int(avg_small)}px | Lum:{int(lum_val)} | {view_label}",
                    (12, h - 12), cv2.FONT_HERSHEY_SIMPLEX, 0.48, (255, 255, 255), 1)

        log_row = [
            "LOCKED", "OK", len(circles), drop_area, drop_circ, drop_ring,
            round(p0["area"], 1), round(p1["area"], 1), round(p2["area"], 1), round(p3["area"], 1),
            area_delta,
            self.last_metrics.get("big_ratio", 0), self.last_metrics.get("small_spread", 0),
            self.last_metrics.get("min_s", 0), self.last_metrics.get("aspect", 0),
            self.last_metrics.get("r_over_s", 0), self.last_metrics.get("min_circ", 0),
            self.last_metrics.get("min_contrast", 0), lum_val,
            self.last_metrics.get("quad_cx", 0), self.last_metrics.get("quad_cy", 0),
            yaw_skew
        ]
        return True, err_x_deg, err_y_deg, yaw_skew, debug_frame, log_row


def main():
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 1048576)
    sock.bind((UDP_IP, UDP_PORT))
    sock.setblocking(False)

    tracker = MinimalTracker()
    buffers = {}
    last_id = -1
    frame_num = 0

    cv2.namedWindow("ESP32-CAM Minimal Tracker", cv2.WINDOW_NORMAL)
    status_canvas = np.zeros((480, 640, 3), dtype=np.uint8)
    cv2.putText(status_canvas, f"Waiting for ESP32-CAM stream on UDP :{UDP_PORT}...",
                (30, 240), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 255), 2)
    cv2.imshow("ESP32-CAM Minimal Tracker", status_canvas)

    print(f"Saving log to: {LOG_FILE}")
    print(f"Listening on UDP :{UDP_PORT} ('t' = binary view, 'q' = quit)...")

    with open(LOG_FILE, "w", newline="") as f:
        writer = csv.writer(f)
        writer.writerow([
            "timestamp", "frame", "state", "reason",
            "cands", "drop_area", "drop_circ", "drop_ring",
            "big_area", "p1_area", "p2_area", "p3_area",
            "area_delta", "big_ratio", "small_spread",
            "min_s", "aspect", "r_over_s", "min_circ",
            "min_contrast", "plate_lum", "quad_cx", "quad_cy", "yaw_skew"
        ])
        f.flush()

        while True:
            latest_jpeg = None
            latest_sender = None

            while True:
                try:
                    pkt, sender_addr = sock.recvfrom(2048)
                except BlockingIOError:
                    break

                if len(pkt) < 5:
                    continue

                fid, idx, total, _ = pkt[:4]
                if last_id != -1 and ((fid - last_id) & 0xFF) > 128:
                    continue

                if fid not in buffers:
                    if len(buffers) >= 3:
                        del buffers[next(iter(buffers))]
                    buffers[fid] = {"total": total, "chunks": {}}

                buffers[fid]["chunks"][idx] = pkt[4:]

                if len(buffers[fid]["chunks"]) == buffers[fid]["total"]:
                    buf = buffers.pop(fid)
                    last_id = fid
                    latest_jpeg = b"".join(buf["chunks"][i] for i in range(buf["total"]))
                    latest_sender = sender_addr

            if latest_jpeg is not None:
                frame_num += 1
                frame = cv2.imdecode(np.frombuffer(latest_jpeg, np.uint8), cv2.IMREAD_COLOR)
                if frame is not None:
                    if CAMERA_UPSIDE_DOWN:
                        frame = cv2.rotate(frame, cv2.ROTATE_180)
                    detected, errXDeg, errYDeg, yawSkew, debugFrame, log_row = tracker.extract(frame)
                    sock.sendto(struct.pack("<Bfff", int(detected), errXDeg, errYDeg, yawSkew), latest_sender)

                    writer.writerow([f"{time.time():.3f}", frame_num] + log_row)
                    if frame_num % 10 == 0:
                        f.flush()

                    cv2.imshow("ESP32-CAM Minimal Tracker", debugFrame)

            key = cv2.waitKey(1) & 0xFF
            if key == ord("q"):
                break
            elif key == ord("t"):
                tracker.show_thresh_view = not tracker.show_thresh_view

    sock.close()
    cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
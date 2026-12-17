"""OpenCV perspective-homography speed estimator and synthetic rural-road test generator.

Uses real OpenCV background subtraction, morphological filtering, contour tracking,
and 4-point perspective homography to measure vehicle speed in meters/second.
Includes an image-quality / glare / fog estimator so the fusion engine can honestly
down-weight vision when night high-beam bloom, monsoon rain, or fog degrades tracking.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Dict, List, Optional, Tuple

import cv2
import numpy as np

from gramveg.physics_engine import VehicleClass, WeatherCondition


FRAME_WIDTH = 640
FRAME_HEIGHT = 360

# 4-point image trapezoid (x, y) corresponding to a 12m wide x 45m long highway zone
IMAGE_ROAD_QUAD = np.array(
    [
        [240.0, 120.0],  # far-left (y_m = 45m)
        [400.0, 120.0],  # far-right
        [590.0, 340.0],  # near-right (y_m = 0m)
        [50.0, 340.0],   # near-left
    ],
    dtype=np.float32,
)

WORLD_ROAD_QUAD = np.array(
    [
        [0.0, 45.0],
        [10.0, 45.0],
        [10.0, 0.0],
        [0.0, 0.0],
    ],
    dtype=np.float32,
)


@dataclass
class VisionMeasurement:
    """Output of OpenCV speed tracking on a frame sequence."""

    estimated_speed_kmh: Optional[float]
    vision_quality: float
    glare_fraction: float
    contrast_score: float
    tracked_frames: int
    total_frames: int
    failure_reason: Optional[str]
    annotated_frame_bgr: Optional[np.ndarray] = None


def assess_frame_quality(frame_bgr: np.ndarray) -> Tuple[float, float, float]:
    """Estimate vision reliability from contrast, high-beam glare, and rain-streak noise."""
    gray = cv2.cvtColor(frame_bgr, cv2.COLOR_BGR2GRAY)
    contrast = float(np.std(gray))
    glare_fraction = float(np.mean(gray >= 245))

    # Rain streaks & spray produce high-frequency pixel spikes relative to a smoothed road plane
    smoothed = cv2.GaussianBlur(gray, (5, 5), 0)
    hf_noise = float(np.mean(cv2.absdiff(gray, smoothed)))
    noise_penalty = max(0.0, min(0.70, (hf_noise - 4.2) / 9.0))

    # Contrast below ~18 indicates dense fog or washed-out frame;
    # glare_fraction > 0.04 indicates oncoming headlight bloom saturating the ROI.
    contrast_norm = min(1.0, max(0.0, (contrast - 8.0) / 38.0))
    glare_penalty = min(0.80, glare_fraction * 6.5)

    # Dark night frames with low ambient light also lose vehicle silhouette edges
    mean_luma = float(np.mean(gray))
    darkness_penalty = 0.0
    if mean_luma < 45.0:
        darkness_penalty = min(0.35, (45.0 - mean_luma) / 90.0)

    quality = max(
        0.05,
        min(
            1.0,
            contrast_norm * (1.0 - glare_penalty) * (1.0 - darkness_penalty) * (1.0 - noise_penalty),
        ),
    )
    return round(quality, 3), round(glare_fraction, 4), round(contrast, 2)


class HomographySpeedTracker:
    """Calibrated single-camera speed tracker using MOG2 + perspective homography."""

    def __init__(self, fps: float = 20.0) -> None:
        self.fps = fps
        self.homography = cv2.getPerspectiveTransform(IMAGE_ROAD_QUAD, WORLD_ROAD_QUAD)
        self.inv_homography = cv2.getPerspectiveTransform(WORLD_ROAD_QUAD, IMAGE_ROAD_QUAD)

    def _image_to_world(self, x_px: float, y_px: float) -> Tuple[float, float]:
        pt = np.array([[[x_px, y_px]]], dtype=np.float32)
        mapped = cv2.perspectiveTransform(pt, self.homography)[0][0]
        return float(mapped[0]), float(mapped[1])

    def _world_to_image(self, x_m: float, y_m: float) -> Tuple[int, int]:
        pt = np.array([[[x_m, y_m]]], dtype=np.float32)
        mapped = cv2.perspectiveTransform(pt, self.inv_homography)[0][0]
        return int(round(mapped[0])), int(round(mapped[1]))

    def process_sequence(
        self,
        frames_bgr: List[np.ndarray],
        warmup_frames: int = 8,
    ) -> VisionMeasurement:
        """Track the primary approaching vehicle across a sequence of BGR frames."""
        if len(frames_bgr) <= warmup_frames + 2:
            return VisionMeasurement(
                estimated_speed_kmh=None,
                vision_quality=0.05,
                glare_fraction=0.0,
                contrast_score=0.0,
                tracked_frames=0,
                total_frames=len(frames_bgr),
                failure_reason="Insufficient frames for background model warmup.",
            )

        subtractor = cv2.createBackgroundSubtractorMOG2(
            history=60, varThreshold=28, detectShadows=False
        )

        # Build ROI mask inside the calibrated highway trapezoid
        roi_mask = np.zeros((FRAME_HEIGHT, FRAME_WIDTH), dtype=np.uint8)
        cv2.fillPoly(roi_mask, [IMAGE_ROAD_QUAD.astype(np.int32)], 255)

        kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))
        world_y_samples: List[Tuple[int, float]] = []
        qualities: List[float] = []
        glares: List[float] = []
        contrasts: List[float] = []
        best_annotated: Optional[np.ndarray] = None
        last_bbox: Optional[Tuple[int, int, int, int]] = None

        for idx, frame in enumerate(frames_bgr):
            q, glare, contrast = assess_frame_quality(frame)
            if idx >= warmup_frames:
                qualities.append(q)
                glares.append(glare)
                contrasts.append(contrast)

            fg_mask = subtractor.apply(frame)
            if idx < warmup_frames:
                continue

            fg_mask = cv2.bitwise_and(fg_mask, roi_mask)
            fg_mask = cv2.morphologyEx(fg_mask, cv2.MORPH_OPEN, kernel)
            fg_mask = cv2.morphologyEx(fg_mask, cv2.MORPH_CLOSE, kernel)

            contours, _ = cv2.findContours(fg_mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            candidates = [c for c in contours if cv2.contourArea(c) >= 180]
            if candidates:
                largest = max(candidates, key=cv2.contourArea)
                x, y, w, h = cv2.boundingRect(largest)
                # Bottom-center of bounding box approximates tire-ground contact point
                cx_px = x + w * 0.5
                cy_px = y + h
                _, y_m = self._image_to_world(cx_px, cy_px)
                if 1.0 <= y_m <= 44.0:
                    world_y_samples.append((idx, y_m))
                    last_bbox = (x, y, w, h)

            if idx == len(frames_bgr) - 4 or (best_annotated is None and last_bbox is not None):
                best_annotated = frame.copy()

        avg_q = round(float(np.mean(qualities)) if qualities else 0.1, 3)
        avg_glare = round(float(np.mean(glares)) if glares else 0.0, 4)
        avg_contrast = round(float(np.mean(contrasts)) if contrasts else 0.0, 2)

        est_speed: Optional[float] = None
        failure_reason: Optional[str] = None

        if len(world_y_samples) < 4:
            failure_reason = "Insufficient foreground detections in calibrated ROI (fog/glare/occlusion)."
        else:
            # Robust median slope via Theil-Sen / pairwise velocities to ignore rain/glare outliers
            times = np.array([f / self.fps for f, _ in world_y_samples], dtype=np.float64)
            ys = np.array([ym for _, ym in world_y_samples], dtype=np.float64)
            dt_span = times[-1] - times[0]
            if dt_span < 0.15:
                failure_reason = "Track duration too short (<0.15s) for reliable velocity regression."
            else:
                # Fit robust linear regression (iteratively reweighted / median pairwise slopes)
                slopes: List[float] = []
                n = len(times)
                for i in range(n):
                    for j in range(i + 1, n):
                        dt = times[j] - times[i]
                        if dt >= 0.15:
                            slopes.append(abs(ys[j] - ys[i]) / dt)
                if slopes:
                    v_mps = float(np.median(slopes))
                    est_speed = round(v_mps * 3.6, 1)
                    if est_speed > 180.0 or est_speed < 2.0:
                        failure_reason = f"Implausible optical speed ({est_speed} km/h) due to glare/rain artifacts."
                        est_speed = None
                else:
                    failure_reason = "No valid time-separated sample pairs."

        if best_annotated is None:
            best_annotated = frames_bgr[-1].copy()

        # Draw diagnostic overlay on annotated frame
        pts = IMAGE_ROAD_QUAD.astype(np.int32).reshape((-1, 1, 2))
        cv2.polylines(best_annotated, [pts], isClosed=True, color=(0, 215, 255), thickness=2)
        if last_bbox is not None:
            x, y, w, h = last_bbox
            cv2.rectangle(best_annotated, (x, y), (x + w, y + h), (40, 230, 120), 2)
        label = (
            f"CV Est: {est_speed:.1f} km/h | Q={avg_q:.2f}"
            if est_speed is not None
            else f"CV LOST ({failure_reason or 'low quality'}) | Q={avg_q:.2f}"
        )
        cv2.rectangle(best_annotated, (8, 8), (632, 42), (15, 20, 30), -1)
        cv2.putText(
            best_annotated,
            label[:68],
            (16, 31),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.55,
            (80, 255, 160) if est_speed is not None else (80, 120, 255),
            2,
            cv2.LINE_AA,
        )

        return VisionMeasurement(
            estimated_speed_kmh=est_speed,
            vision_quality=avg_q,
            glare_fraction=avg_glare,
            contrast_score=avg_contrast,
            tracked_frames=len(world_y_samples),
            total_frames=max(1, len(frames_bgr) - warmup_frames),
            failure_reason=failure_reason,
            annotated_frame_bgr=best_annotated,
        )


def generate_synthetic_highway_sequence(
    true_speed_kmh: float,
    weather: WeatherCondition,
    vehicle_class: VehicleClass = VehicleClass.CAR_SUV,
    crossing_occupied: bool = False,
    fps: float = 20.0,
    total_frames: int = 34,
    warmup_frames: int = 8,
    seed: int = 42,
) -> List[np.ndarray]:
    """Render a calibrated synthetic Indian rural highway clip with realistic degradations."""
    rng = np.random.default_rng(seed)
    inv_h = cv2.getPerspectiveTransform(WORLD_ROAD_QUAD, IMAGE_ROAD_QUAD)

    def w2i(x_m: float, y_m: float) -> Tuple[int, int]:
        pt = np.array([[[x_m, y_m]]], dtype=np.float32)
        m = cv2.perspectiveTransform(pt, inv_h)[0][0]
        return int(round(m[0])), int(round(m[1]))

    # Base empty road template
    is_night = weather == WeatherCondition.NIGHT_GLARE
    is_monsoon = weather == WeatherCondition.HEAVY_MONSOON
    is_rain = weather == WeatherCondition.LIGHT_RAIN
    is_fog = weather == WeatherCondition.DENSE_FOG

    base = np.zeros((FRAME_HEIGHT, FRAME_WIDTH, 3), dtype=np.uint8)
    if is_night:
        base[:, :] = (16, 18, 22)
        asphalt_color = (26, 28, 32)
        shoulder_color = (20, 26, 18)
    else:
        base[:, :] = (145, 175, 195)  # sky
        base[115:, :] = (58, 92, 54)   # rural verge
        asphalt_color = (64, 66, 70) if not is_monsoon else (42, 45, 50)
        shoulder_color = (82, 76, 62)

    road_poly = np.array([w2i(-1.0, 45.0), w2i(11.0, 45.0), w2i(11.0, 0.0), w2i(-1.0, 0.0)], dtype=np.int32)
    cv2.fillPoly(base, [road_poly], shoulder_color)
    asphalt_poly = IMAGE_ROAD_QUAD.astype(np.int32)
    cv2.fillPoly(base, [asphalt_poly], asphalt_color)

    # Center dashed divider
    for y_start in range(2, 44, 6):
        p1 = w2i(5.0, float(y_start))
        p2 = w2i(5.0, float(min(45, y_start + 3)))
        cv2.line(base, p1, p2, (210, 210, 210) if not is_night else (120, 120, 120), 2)

    # Village zebra crossing near y_m = 3m..5m
    for x_stripe in np.linspace(1.0, 9.0, 6):
        p1 = w2i(float(x_stripe), 3.0)
        p2 = w2i(float(x_stripe), 5.2)
        cv2.line(base, p1, p2, (220, 220, 215) if not is_night else (130, 130, 130), 4)

    # Vehicle physical dimensions (width_m, height_m)
    dims: Dict[VehicleClass, Tuple[float, float]] = {
        VehicleClass.TWO_WHEELER: (0.85, 1.45),
        VehicleClass.CAR_SUV: (1.85, 1.55),
        VehicleClass.BUS_TRUCK: (2.45, 3.10),
        VehicleClass.TRACTOR_SLOW: (2.10, 2.20),
    }
    vw, vh = dims.get(vehicle_class, (1.85, 1.55))
    v_mps = true_speed_kmh / 3.6

    frames: List[np.ndarray] = []
    for idx in range(total_frames):
        frame = base.copy()

        # Optional pedestrian/two-wheeler waiting inside village crossing
        if crossing_occupied:
            px, py = w2i(7.8, 4.0)
            cv2.circle(frame, (px, py - 18), 6, (40, 180, 255), -1)
            cv2.rectangle(frame, (px - 6, py - 12), (px + 6, py), (30, 140, 230), -1)

        # Render moving vehicle after warmup
        if idx >= warmup_frames:
            t_move = (idx - warmup_frames) / fps
            y_m = 42.0 - v_mps * t_move
            if 1.5 <= y_m <= 44.0:
                x_center = 2.6
                bl = w2i(x_center - vw / 2.0, y_m)
                br = w2i(x_center + vw / 2.0, y_m)
                px_w = max(14, abs(br[0] - bl[0]))
                px_h = max(14, int(px_w * (vh / vw)))
                x1 = min(bl[0], br[0])
                y2 = bl[1]
                y1 = max(20, y2 - px_h)
                x2 = x1 + px_w

                body_color = (40, 95, 210) if vehicle_class == VehicleClass.BUS_TRUCK else (205, 215, 225)
                if is_night:
                    body_color = (48, 52, 58)
                cv2.rectangle(frame, (x1, y1), (x2, y2), body_color, -1)
                cv2.rectangle(frame, (x1 + 3, y1 + 3), (x2 - 3, y1 + max(4, px_h // 3)), (90, 120, 145), -1)

                # Headlight bloom at night causes realistic glare saturation
                if is_night:
                    hl_y = y2 - max(4, px_h // 4)
                    for hx in (x1 + max(3, px_w // 5), x2 - max(3, px_w // 5)):
                        cv2.circle(frame, (hx, hl_y), max(10, px_w // 3), (255, 255, 250), -1)
                        # Simulated lens flare halo
                        overlay = frame.copy()
                        cv2.circle(overlay, (hx, hl_y), max(28, px_w), (245, 245, 235), -1)
                        frame = cv2.addWeighted(overlay, 0.45, frame, 0.55, 0)

        # Weather degradations
        if is_rain or is_monsoon:
            streak_count = 70 if is_rain else 240
            for _ in range(streak_count):
                rx = int(rng.integers(0, FRAME_WIDTH))
                ry = int(rng.integers(0, FRAME_HEIGHT))
                length = int(rng.integers(14, 34))
                cv2.line(frame, (rx, ry), (rx - 4, ry + length), (195, 205, 215), 1 if is_rain else 2)
            if is_monsoon:
                frame = cv2.GaussianBlur(frame, (5, 5), 1.4)
                frame = (frame * 0.78).astype(np.uint8)

        if is_fog:
            fog_layer = np.full_like(frame, 205)
            frame = cv2.addWeighted(frame, 0.24, fog_layer, 0.76, 0)

        frames.append(frame)

    return frames

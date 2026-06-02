"""Map MediaPipe 21 hand landmarks to the calibrated ORCA hand 16 DOF.

Joint convention used here:
- Finger flexion is positive.
- Finger MCP abduction/adduction is positive toward the pinky and negative
  toward the thumb.
- Thumb CMC adduction toward the middle finger is positive.
- Thumb MCP motion away from the middle finger is negative.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Any

import numpy as np


FINGER_JOINT_COUNTS = {
    "thumb": 4,
    "index": 3,
    "middle": 3,
    "ring": 3,
    "pinky": 3,
}


FINGER_LANDMARKS = {
    "thumb": (1, 2, 3, 4),
    "index": (5, 6, 7, 8),
    "middle": (9, 10, 11, 12),
    "ring": (13, 14, 15, 16),
    "pinky": (17, 18, 19, 20),
}


@dataclass(frozen=True)
class JointLimit:
    finger: str
    index: int
    name: str
    angle_min: float
    angle_max: float
    servo_min: float
    servo_max: float
    ratio: float
    offset: float
    safe_angle_min: float
    safe_angle_max: float


def clamp(value: float, lower: float, upper: float) -> float:
    return max(lower, min(upper, value))


def _as_float(cfg: dict[str, Any], key: str, finger: str, index: int) -> float:
    if key not in cfg:
        raise ValueError(f"Missing {key!r} for {finger}[{index}] in calibration data")
    return float(cfg[key])


def build_joint_limits(calibration: dict[str, list[dict[str, Any]]]) -> dict[str, list[JointLimit]]:
    """Build 16 calibrated joint limits from calibration.json data.

    The safe angle interval is the intersection of:
    - angle_min / angle_max
    - servo_min / servo_max mapped back through servo = ratio * angle + offset
    """
    limits: dict[str, list[JointLimit]] = {}

    for finger, expected_count in FINGER_JOINT_COUNTS.items():
        if finger not in calibration:
            raise ValueError(f"Missing finger {finger!r} in calibration data")
        if len(calibration[finger]) != expected_count:
            raise ValueError(
                f"{finger} must have {expected_count} calibrated joints, "
                f"got {len(calibration[finger])}"
            )

        finger_limits = []
        for index, cfg in enumerate(calibration[finger]):
            angle_min = _as_float(cfg, "angle_min", finger, index)
            angle_max = _as_float(cfg, "angle_max", finger, index)
            servo_min = _as_float(cfg, "servo_min", finger, index)
            servo_max = _as_float(cfg, "servo_max", finger, index)
            ratio = _as_float(cfg, "ratio", finger, index)
            offset = _as_float(cfg, "offset", finger, index)
            if ratio == 0:
                raise ValueError(f"ratio cannot be zero for {finger}[{index}]")

            servo_angle_a = (servo_min - offset) / ratio
            servo_angle_b = (servo_max - offset) / ratio
            servo_angle_min = min(servo_angle_a, servo_angle_b)
            servo_angle_max = max(servo_angle_a, servo_angle_b)

            safe_min = max(angle_min, servo_angle_min)
            safe_max = min(angle_max, servo_angle_max)
            if safe_min > safe_max:
                raise ValueError(
                    f"No valid safe range for {finger}[{index}] "
                    f"({cfg.get('name', f'J{index}')})"
                )

            finger_limits.append(
                JointLimit(
                    finger=finger,
                    index=index,
                    name=str(cfg.get("name", f"J{index}")),
                    angle_min=angle_min,
                    angle_max=angle_max,
                    servo_min=servo_min,
                    servo_max=servo_max,
                    ratio=ratio,
                    offset=offset,
                    safe_angle_min=safe_min,
                    safe_angle_max=safe_max,
                )
            )
        limits[finger] = finger_limits

    return limits


def _angle_between(v1: np.ndarray, v2: np.ndarray) -> float:
    norm = float(np.linalg.norm(v1) * np.linalg.norm(v2))
    if norm < 1e-8:
        return 180.0
    cos_angle = float(np.dot(v1, v2) / norm)
    return float(np.degrees(np.arccos(np.clip(cos_angle, -1.0, 1.0))))


def _normalize(v: np.ndarray) -> np.ndarray:
    norm = float(np.linalg.norm(v))
    if norm < 1e-8:
        return np.zeros_like(v)
    return v / norm


def _joint_bend_deg(points: np.ndarray, a: int, b: int, c: int) -> float:
    """Return positive flexion in degrees from three landmarks.

    A straight finger is close to 180 degrees and maps to 0. A curled finger
    approaches 90 degrees or below and maps toward roughly 90 degrees.
    """
    angle = _angle_between(points[a] - points[b], points[c] - points[b])
    return clamp(180.0 - angle, 0.0, 120.0)


def _palm_frame(points: np.ndarray) -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
    wrist = points[0]
    index_base = points[5]
    middle_base = points[9]
    pinky_base = points[17]

    y_axis = _normalize(middle_base - wrist)
    x_axis = pinky_base - index_base
    x_axis = x_axis - np.dot(x_axis, y_axis) * y_axis
    x_axis = _normalize(x_axis)
    z_axis = _normalize(np.cross(x_axis, y_axis))
    return wrist, x_axis, y_axis, z_axis


def _signed_spread_deg(
    points: np.ndarray,
    start_idx: int,
    end_idx: int,
    x_axis: np.ndarray,
    y_axis: np.ndarray,
) -> float:
    """Signed palm-plane angle; positive is toward pinky, negative toward thumb."""
    vec = points[end_idx] - points[start_idx]
    x = float(np.dot(vec, x_axis))
    y = float(np.dot(vec, y_axis))
    return float(np.degrees(np.arctan2(x, y)))


def landmarks_to_features(landmarks: np.ndarray) -> dict[str, list[float]]:
    """Convert MediaPipe's 21 landmarks into 16 signed geometric features.

    Output order matches the calibrated controller:
    thumb: CMC spread, MCP spread, PIP flexion, DIP flexion
    other fingers: MCP spread, PIP flexion, DIP flexion
    """
    if landmarks.shape != (21, 3):
        raise ValueError(f"Expected landmarks shape (21, 3), got {landmarks.shape}")

    _, x_axis, y_axis, _ = _palm_frame(landmarks)
    features: dict[str, list[float]] = {}

    for finger in ("index", "middle", "ring", "pinky"):
        base, pip, dip, tip = FINGER_LANDMARKS[finger]
        features[finger] = [
            _signed_spread_deg(landmarks, 0, base, x_axis, y_axis),
            _joint_bend_deg(landmarks, base, pip, dip),
            _joint_bend_deg(landmarks, pip, dip, tip),
        ]

    thumb_base, thumb_mcp, thumb_ip, thumb_tip = FINGER_LANDMARKS["thumb"]
    features["thumb"] = [
        _signed_spread_deg(landmarks, 0, thumb_base, x_axis, y_axis),
        _signed_spread_deg(landmarks, thumb_base, thumb_mcp, x_axis, y_axis),
        _joint_bend_deg(landmarks, thumb_base, thumb_mcp, thumb_ip),
        _joint_bend_deg(landmarks, thumb_mcp, thumb_ip, thumb_tip),
    ]

    return features


class OrcaAngleMapper:
    """Stateful mapper with safety clamping and low-pass smoothing."""

    def __init__(
        self,
        calibration: dict[str, list[dict[str, Any]]],
        smoothing: float = 0.35,
        max_delta_deg: float = 6.0,
        flexion_scale: float = 1.0,
        abduction_scale: float = 1.0,
    ) -> None:
        self.limits = build_joint_limits(calibration)
        self.smoothing = clamp(smoothing, 0.0, 1.0)
        self.max_delta_deg = max(0.0, max_delta_deg)
        self.flexion_scale = flexion_scale
        self.abduction_scale = abduction_scale
        self._last_angles: dict[str, list[float]] | None = None
        self._zero_features: dict[str, list[float]] | None = None

    def set_zero_from_landmarks(self, landmarks_list: list[np.ndarray]) -> None:
        if not landmarks_list:
            raise ValueError("Cannot calibrate zero from an empty landmark list")

        accum: dict[str, list[float]] | None = None
        for landmarks in landmarks_list:
            features = landmarks_to_features(landmarks)
            if accum is None:
                accum = {finger: [0.0] * len(values) for finger, values in features.items()}
            for finger, values in features.items():
                for i, value in enumerate(values):
                    accum[finger][i] += value

        assert accum is not None
        count = float(len(landmarks_list))
        self._zero_features = {
            finger: [value / count for value in values] for finger, values in accum.items()
        }
        self._last_angles = None

    def map_landmarks(self, landmarks: np.ndarray) -> dict[str, list[float]]:
        features = landmarks_to_features(landmarks)
        raw_angles = self.features_to_angles(features)
        safe_angles = self.validate_and_clamp(raw_angles)

        if self._last_angles is None:
            self._last_angles = safe_angles
            return safe_angles

        smoothed: dict[str, list[float]] = {}
        for finger, values in safe_angles.items():
            prev_values = self._last_angles[finger]
            out = []
            for prev, target in zip(prev_values, values, strict=True):
                filtered = prev + self.smoothing * (target - prev)
                if self.max_delta_deg > 0:
                    filtered = clamp(filtered, prev - self.max_delta_deg, prev + self.max_delta_deg)
                out.append(filtered)
            smoothed[finger] = out

        smoothed = self.validate_and_clamp(smoothed)
        self._last_angles = smoothed
        return smoothed

    def _neutral_angle(self, limit: JointLimit) -> float:
        return clamp(0.0, limit.safe_angle_min, limit.safe_angle_max)

    def features_to_angles(self, features: dict[str, list[float]]) -> dict[str, list[float]]:
        angles: dict[str, list[float]] = {}
        for finger, limits in self.limits.items():
            if finger not in features:
                raise ValueError(f"Missing feature values for {finger}")
            if len(features[finger]) != len(limits):
                raise ValueError(f"{finger} feature count mismatch")

            values = []
            zero_values = None if self._zero_features is None else self._zero_features[finger]
            for i, (feature, limit) in enumerate(zip(features[finger], limits, strict=True)):
                zero_feature = 0.0 if zero_values is None else zero_values[i]
                delta = float(feature) - zero_feature
                neutral = self._neutral_angle(limit)

                if i == 0 or (finger == "thumb" and i == 1):
                    angle = neutral + delta * self.abduction_scale
                else:
                    angle = neutral + max(0.0, delta) * self.flexion_scale
                values.append(angle)
            angles[finger] = values
        return angles

    def validate_and_clamp(self, angles: dict[str, list[float]]) -> dict[str, list[float]]:
        safe: dict[str, list[float]] = {}
        for finger, limits in self.limits.items():
            if finger not in angles:
                raise ValueError(f"Missing output angles for {finger}")
            if len(angles[finger]) != len(limits):
                raise ValueError(f"{finger} must have {len(limits)} angles")

            values = []
            for angle, limit in zip(angles[finger], limits, strict=True):
                angle = clamp(float(angle), limit.safe_angle_min, limit.safe_angle_max)
                servo_pos = limit.ratio * angle + limit.offset
                if servo_pos < limit.servo_min:
                    angle = (limit.servo_min - limit.offset) / limit.ratio
                elif servo_pos > limit.servo_max:
                    angle = (limit.servo_max - limit.offset) / limit.ratio
                angle = clamp(float(angle), limit.safe_angle_min, limit.safe_angle_max)
                values.append(angle)
            safe[finger] = values

        extra = set(angles) - set(self.limits)
        if extra:
            raise ValueError(f"Unexpected output fingers: {sorted(extra)}")
        return safe

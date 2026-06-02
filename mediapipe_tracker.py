"""MediaPipe hand landmark tracking for ORCA hand teleoperation."""

from __future__ import annotations

from dataclasses import dataclass

import cv2
import mediapipe as mp
import numpy as np


HAND_CONNECTIONS = [
    (0, 1),
    (1, 2),
    (2, 3),
    (3, 4),
    (0, 5),
    (5, 6),
    (6, 7),
    (7, 8),
    (5, 9),
    (9, 10),
    (10, 11),
    (11, 12),
    (9, 13),
    (13, 14),
    (14, 15),
    (15, 16),
    (13, 17),
    (0, 17),
    (17, 18),
    (18, 19),
    (19, 20),
]


@dataclass(frozen=True)
class HandFrame:
    landmarks: np.ndarray
    handedness: str
    image_landmarks: object
    frame: np.ndarray


def _ensure_solutions_api() -> None:
    """mediapipe-numpy2 may not expose solutions at the package top level."""
    if hasattr(mp, "solutions"):
        return

    import types
    from mediapipe.python.solutions import drawing_styles, drawing_utils, hands

    mp.solutions = types.SimpleNamespace(
        drawing_utils=drawing_utils,
        drawing_styles=drawing_styles,
        hands=hands,
    )


class MediaPipeHandTracker:
    """OpenCV webcam wrapper around MediaPipe Hands."""

    def __init__(
        self,
        camera_index: int = 0,
        handedness: str = "right",
        confidence: float = 0.7,
    ) -> None:
        _ensure_solutions_api()
        self.camera_index = camera_index
        self.handedness = handedness.lower()
        self.cap = cv2.VideoCapture(camera_index)
        if not self.cap.isOpened():
            raise RuntimeError(f"Failed to open camera {camera_index}")

        self.hands = mp.solutions.hands.Hands(
            static_image_mode=False,
            max_num_hands=1,
            model_complexity=1,
            min_detection_confidence=confidence,
            min_tracking_confidence=confidence,
        )

    def read(self) -> HandFrame | None:
        ok, frame = self.cap.read()
        if not ok or frame is None:
            return None

        rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
        result = self.hands.process(rgb)
        if not result.multi_hand_landmarks:
            return HandFrame(
                landmarks=np.empty((0, 3), dtype=np.float32),
                handedness="",
                image_landmarks=None,
                frame=frame,
            )

        handedness = ""
        if result.multi_handedness:
            handedness = result.multi_handedness[0].classification[0].label.lower()
        if self.handedness != "any" and handedness and handedness != self.handedness:
            return HandFrame(
                landmarks=np.empty((0, 3), dtype=np.float32),
                handedness=handedness,
                image_landmarks=None,
                frame=frame,
            )

        image_landmarks = result.multi_hand_landmarks[0]
        landmarks = np.array(
            [[lm.x, lm.y, lm.z] for lm in image_landmarks.landmark],
            dtype=np.float32,
        )
        return HandFrame(
            landmarks=landmarks,
            handedness=handedness,
            image_landmarks=image_landmarks,
            frame=frame,
        )

    def draw(self, hand_frame: HandFrame) -> np.ndarray:
        frame = hand_frame.frame.copy()
        if hand_frame.image_landmarks is None:
            return frame

        mp.solutions.drawing_utils.draw_landmarks(
            frame,
            hand_frame.image_landmarks,
            mp.solutions.hands.HAND_CONNECTIONS,
            mp.solutions.drawing_styles.get_default_hand_landmarks_style(),
            mp.solutions.drawing_styles.get_default_hand_connections_style(),
        )
        return frame

    def close(self) -> None:
        self.hands.close()
        self.cap.release()

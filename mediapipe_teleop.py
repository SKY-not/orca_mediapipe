"""Teleoperate the 16-DOF ORCA hand with MediaPipe landmarks.

Default mode is dry-run. Add --enable-hardware to send commands to the hand.
"""

from __future__ import annotations

import argparse
import json
import os
import time

from orca_angle_mapper import OrcaAngleMapper


PROJECT_ROOT = os.path.dirname(os.path.abspath(__file__))
DEFAULT_CALIBRATION = os.path.join(PROJECT_ROOT, "calibration.json")


def load_calibration(path: str) -> dict:
    with open(path, "r", encoding="utf-8") as f:
        return json.load(f)


def format_angles(angles: dict[str, list[float]]) -> str:
    parts = []
    for finger in ("thumb", "index", "middle", "ring", "pinky"):
        values = ", ".join(f"{v:6.1f}" for v in angles[finger])
        parts.append(f"{finger}: [{values}]")
    return " | ".join(parts)


def draw_angles_overlay(cv2_module, frame, angles: dict[str, list[float]] | None):
    if angles is None:
        return frame

    overlay = frame.copy()
    y = 24
    line_height = 22
    font = cv2_module.FONT_HERSHEY_SIMPLEX
    cv2_module.rectangle(overlay, (8, 8), (500, 132), (0, 0, 0), -1)
    cv2_module.addWeighted(overlay, 0.55, frame, 0.45, 0, frame)

    for finger in ("thumb", "index", "middle", "ring", "pinky"):
        values = " ".join(f"{v:6.1f}" for v in angles[finger])
        text = f"{finger:<6} {values}"
        cv2_module.putText(
            frame,
            text,
            (16, y),
            font,
            0.52,
            (80, 255, 120),
            1,
            cv2_module.LINE_AA,
        )
        y += line_height
    return frame


def print_joint_limits(mapper: OrcaAngleMapper) -> None:
    print("[limits] calibrated 16-DOF safe angle ranges:")
    for finger in ("thumb", "index", "middle", "ring", "pinky"):
        chunks = []
        for joint in mapper.limits[finger]:
            chunks.append(
                f"{joint.name}:{joint.safe_angle_min:.1f}..{joint.safe_angle_max:.1f}"
            )
        print(f"  {finger}: " + ", ".join(chunks))


def open_hand_controller(args: argparse.Namespace):
    from hand_controller import HandController

    hand = HandController(port=args.port, baudrate=args.baudrate)
    hand.open()
    hand.load_calibration(args.calibration)
    return hand


def main() -> int:
    parser = argparse.ArgumentParser(
        description="MediaPipe webcam teleoperation for the calibrated 16-DOF ORCA hand."
    )
    parser.add_argument("--calibration", default=DEFAULT_CALIBRATION, help="Path to calibration.json")
    parser.add_argument("--camera", type=int, default=0, help="OpenCV camera index")
    parser.add_argument(
        "--hand",
        choices=["left", "right", "any"],
        default="right",
        help="Hand to track; use 'any' if MediaPipe handedness is mirrored",
    )
    parser.add_argument("--confidence", type=float, default=0.7, help="MediaPipe confidence")
    parser.add_argument("--show-video", action="store_true", help="Show webcam hand skeleton")
    parser.add_argument(
        "--capture-fps",
        type=float,
        default=20.0,
        help="Maximum MediaPipe capture/recognition rate",
    )
    parser.add_argument("--fps", type=float, default=10.0, help="Maximum hardware command rate")
    parser.add_argument("--smoothing", type=float, default=0.35, help="Low-pass filter factor")
    parser.add_argument(
        "--max-delta-deg",
        type=float,
        default=6.0,
        help="Maximum per-frame joint angle change after filtering",
    )
    parser.add_argument(
        "--flexion-scale",
        type=float,
        default=1.0,
        help="Scale from MediaPipe flexion degrees to commanded flexion degrees",
    )
    parser.add_argument(
        "--abduction-scale",
        type=float,
        default=1.0,
        help="Scale from MediaPipe MCP spread degrees to commanded ab/ad degrees",
    )
    parser.add_argument(
        "--calibrate-zero",
        action="store_true",
        help="Capture the current hand pose as MediaPipe zero before teleoperation",
    )
    parser.add_argument(
        "--zero-frames",
        type=int,
        default=30,
        help="Optional valid-frame target for zero calibration; 0 disables frame target",
    )
    parser.add_argument(
        "--zero-seconds",
        type=float,
        default=10.0,
        help="Seconds to average for zero calibration",
    )
    parser.add_argument(
        "--dry-run",
        action="store_true",
        help="Compatibility flag; dry-run is already the default unless --enable-hardware is set",
    )
    parser.add_argument("--enable-hardware", action="store_true", help="Actually command the hand")
    parser.add_argument("--port", default="COM8", help="Servo controller serial port")
    parser.add_argument("--baudrate", type=int, default=1000000, help="Servo controller baudrate")
    parser.add_argument("--speed", type=int, default=100, help="Servo motion speed")
    parser.add_argument("--acceleration", type=int, default=50, help="Servo motion acceleration")
    parser.add_argument(
        "--print-limits",
        action="store_true",
        help="Print calibrated 16-DOF safe angle ranges and exit",
    )
    parser.add_argument(
        "--print-every",
        type=int,
        default=10,
        help="Print one angle line every N valid MediaPipe frames",
    )
    args = parser.parse_args()

    if not os.path.exists(args.calibration):
        raise FileNotFoundError(f"Calibration file not found: {args.calibration}")

    calibration = load_calibration(args.calibration)
    mapper = OrcaAngleMapper(
        calibration=calibration,
        smoothing=args.smoothing,
        max_delta_deg=args.max_delta_deg,
        flexion_scale=args.flexion_scale,
        abduction_scale=args.abduction_scale,
    )
    if args.print_limits:
        print_joint_limits(mapper)
        return 0

    import cv2

    from mediapipe_tracker import MediaPipeHandTracker

    hand = None
    if args.enable_hardware:
        hand = open_hand_controller(args)
        print("[hardware] enabled")
    else:
        print("[dry-run] hardware disabled; add --enable-hardware to command servos")

    tracker = MediaPipeHandTracker(
        camera_index=args.camera,
        handedness=args.hand,
        confidence=args.confidence,
    )

    if args.calibrate_zero:
        print(
            f"[zero] hold the hand at zero pose; collecting for "
            f"{args.zero_seconds:.1f}s"
        )
        zero_landmarks = []
        zero_start = time.monotonic()
        while True:
            elapsed = time.monotonic() - zero_start
            if elapsed >= args.zero_seconds:
                break
            if args.zero_frames > 0 and len(zero_landmarks) >= args.zero_frames:
                break

            hand_frame = tracker.read()
            if hand_frame is None:
                continue
            if hand_frame.landmarks.shape == (21, 3):
                zero_landmarks.append(hand_frame.landmarks.copy())
                remaining = max(0.0, args.zero_seconds - elapsed)
                print(
                    f"\r[zero] {remaining:4.1f}s remaining, "
                    f"{len(zero_landmarks)} valid frames",
                    end="",
                )
            if args.show_video:
                frame = tracker.draw(hand_frame)
                cv2.imshow("ORCA MediaPipe Teleop", frame)
                cv2.waitKey(1)
        print()
        mapper.set_zero_from_landmarks(zero_landmarks)
        print("[zero] calibration complete; start moving your hand when ready")

    capture_interval = 1.0 / max(args.capture_fps, 1e-6)
    control_interval = 1.0 / max(args.fps, 1e-6)
    last_capture = 0.0
    last_send = 0.0
    valid_frames = 0
    latest_angles = None

    try:
        while True:
            now = time.monotonic()
            elapsed_since_capture = now - last_capture
            if elapsed_since_capture < capture_interval:
                time.sleep(capture_interval - elapsed_since_capture)
            last_capture = time.monotonic()

            hand_frame = tracker.read()
            if hand_frame is None:
                continue

            if hand_frame.landmarks.shape == (21, 3):
                valid_frames += 1
                angles = mapper.map_landmarks(hand_frame.landmarks)
                latest_angles = angles
                now = time.monotonic()
                if now - last_send >= control_interval:
                    last_send = now
                    if hand is not None:
                        hand.set_all_angles(
                            angles,
                            speed=args.speed,
                            acceleration=args.acceleration,
                            wait=False,
                        )
                    if args.print_every > 0 and valid_frames % args.print_every == 0:
                        print(format_angles(angles))

            if args.show_video:
                frame = tracker.draw(hand_frame)
                frame = draw_angles_overlay(cv2, frame, latest_angles)
                cv2.imshow("ORCA MediaPipe Teleop", frame)
                if cv2.waitKey(1) & 0xFF == ord("q"):
                    break
            elif cv2.waitKey(1) & 0xFF == ord("q"):
                break

    except KeyboardInterrupt:
        pass
    finally:
        tracker.close()
        cv2.destroyAllWindows()
        if hand is not None:
            hand.close()

    return 0


if __name__ == "__main__":
    raise SystemExit(main())

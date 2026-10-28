
import time
from pathlib import Path
from datetime import datetime

import cv2

from reachy_mini import ReachyMini
from reachy_mini.utils import create_head_pose


SAVE_DIR = Path(
    "/Users/victorianaibe/Documents/Stanford/Senior/Fall/"
    "CS334/Final Project/Reachy_photos"
)


def grab_jpeg(reachy_mini, timeout_s=5.0):
    """Wait for a camera frame and encode it as a high-quality JPEG."""
    deadline = time.monotonic() + timeout_s

    while time.monotonic() < deadline:
        frame = reachy_mini.media.get_frame()

        if frame is not None:
            ok, jpeg = cv2.imencode(
                ".jpg",
                frame,
                [cv2.IMWRITE_JPEG_QUALITY, 95],
            )

            if ok:
                return jpeg.tobytes()

        time.sleep(0.05)

    return None


def main():
    SAVE_DIR.mkdir(parents=True, exist_ok=True)

    with ReachyMini() as mini:
        print("Connected to Reachy Mini!")

        # Look around
        for yaw in [-25, 25, 0]:
            mini.goto_target(
                head=create_head_pose(yaw=yaw, degrees=True),
                duration=0.7,
            )
            time.sleep(0.3)

        # Countdown: three audible beeps using simple tones.
        print("Get ready for your picture!")

        import numpy as np

        sample_rate = 16000

        for i in range(3):
            print(f"{3 - i}...")
            duration = 0.12
            t = np.arange(int(sample_rate * duration)) / sample_rate
            audio = (
                0.18 * np.sin(2 * np.pi * 880 * t)
            ).astype(np.float32)

            try:
                mini.media.push_audio_sample(audio.reshape(-1, 1))
            except Exception as e:
                print(f"Countdown audio unavailable: {e}")
                break

            time.sleep(0.85)

        # Capture the image using the same approach as the working code.
        print("Taking photo...")
        jpeg_bytes = grab_jpeg(mini, timeout_s=5.0)

        if jpeg_bytes is None:
            print("ERROR: No frame available from camera.")
            print("Check that the camera is enabled and streaming.")
            return

        filename = datetime.now().strftime(
            "reachy_%Y%m%d_%H%M%S_%f.jpg"
        )
        filepath = SAVE_DIR / filename
        filepath.write_bytes(jpeg_bytes)

        print(f"Photo saved successfully:\n{filepath}")
        print(f"Image size: {len(jpeg_bytes):,} bytes")

        # Brief celebratory head turn
        for yaw in [-20, 20, 0]:
            mini.goto_target(
                head=create_head_pose(yaw=yaw, degrees=True),
                duration=0.4,
            )

        print("Photo session complete!")


if __name__ == "__main__":
    main()

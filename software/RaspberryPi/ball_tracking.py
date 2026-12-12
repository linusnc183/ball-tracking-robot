#!/usr/bin/env python3
"""
Autonomous Ball Tracking Robot

Uses a Raspberry Pi, Picamera2, and OpenCV to detect and follow
a red ball using proportional steering and ultrasonic obstacle
avoidance.

Dependencies:
    sudo apt install python3-picamera2 python3-opencv python3-numpy python3-gpiozero

Usage:
    python3 ball_tracking.py
    python3 ball_tracking.py --preview

Optional UART mode:
    python3 ball_tracking.py --uart /dev/serial0

UART mode requires python3-serial and a compatible motor controller.
"""

import argparse
from contextlib import ExitStack, closing
from queue import Empty, Full, Queue
from threading import Event, Thread
from time import monotonic, sleep

import cv2
import numpy as np
from gpiozero import DistanceSensor, Motor


# ---------------- GPIO Configuration ----------------

# BCM GPIO numbering
# Motor pins: (forward, backward)
LEFT_MOTOR = (6, 5)
RIGHT_MOTOR = (23, 22)

# Ultrasonic sensor pins: (trigger, echo)
# Echo signals must be compatible with 3.3V GPIO
LEFT_SENSOR = (12, 16)
FRONT_SENSOR = (17, 18)
RIGHT_SENSOR = (27, 24)


# ---------------- Camera Configuration ----------------

FRAME_WIDTH = 640
FRAME_HEIGHT = 480

MIN_RADIUS = 8
DEAD_ZONE = 40

FAR_RADIUS = 30
NEAR_RADIUS = 70


# ---------------- Motor Configuration ----------------

STEERING_GAIN = 0.003
MAX_TURN = 0.55

FORWARD_SPEED = 0.40
REVERSE_SPEED = 0.25

STOP = (0.0, 0.0)


# ---------------- Obstacle Avoidance ----------------

FRONT_CLEARANCE_M = 0.25
SIDE_CLEARANCE_M = 0.15

MAX_SENSOR_AGE = 0.4
MAX_FRAME_AGE = 0.3
BALL_LOSS_TIMEOUT = 1.0


# ---------------- Ball Detection ----------------

def find_ball(frame):
    """
    Detect the largest approximately circular red object.

    Returns the center coordinates and radius of the ball,
    or None if no valid ball is detected.
    """

    # Convert camera frame to HSV color space
    hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)

    # Red occupies both ends of the HSV hue spectrum
    lower_red = cv2.inRange(
        hsv, (0, 120, 70), (10, 255, 255)
    )

    upper_red = cv2.inRange(
        hsv, (170, 120, 70), (179, 255, 255)
    )

    # Combine both red color masks
    mask = cv2.bitwise_or(lower_red, upper_red)

    # Remove small regions of noise
    mask = cv2.morphologyEx(
        mask, cv2.MORPH_OPEN, None, iterations=2
    )

    # Find external contours
    contours, _ = cv2.findContours(
        mask,
        cv2.RETR_EXTERNAL,
        cv2.CHAIN_APPROX_SIMPLE
    )

    # Examine contours from largest to smallest
    for contour in sorted(
        contours, key=cv2.contourArea, reverse=True
    ):
        (x, y), radius = cv2.minEnclosingCircle(contour)

        # Ignore small objects
        if round(radius) < MIN_RADIUS:
            continue

        # Reject thin or irregularly shaped red objects
        circle_area = np.pi * radius ** 2
        contour_area = cv2.contourArea(contour)

        if contour_area >= 0.55 * circle_area:
            return round(x), round(y), round(radius)

    return None


# ---------------- Proportional Steering ----------------

def tracking_speeds(ball):
    """
    Calculate left and right motor speeds based on the
    horizontal position and apparent size of the ball.
    """

    x, _, radius = ball

    # Calculate horizontal tracking error
    error = x - FRAME_WIDTH // 2

    # Apply proportional steering outside the dead zone
    if abs(error) > DEAD_ZONE:
        turn = STEERING_GAIN * error

        # Limit steering correction
        turn = max(-MAX_TURN, min(MAX_TURN, turn))
    else:
        turn = 0.0

    speed = 0.0

    # Move forward when the ball is far away
    if radius < FAR_RADIUS:
        speed = FORWARD_SPEED

    # Reverse when the ball is too close and centered
    elif radius > NEAR_RADIUS and not turn:
        speed = -REVERSE_SPEED

    # Differential drive control
    left_speed = speed + turn
    right_speed = speed - turn

    return left_speed, right_speed


# ---------------- Obstacle Avoidance ----------------

def avoid_obstacles(speeds, distances):
    """
    Adjust motor speeds using ultrasonic sensor measurements.

    Distances are provided in meters in the order
    left, front, and right.
    """

    # Stop if tracking is inactive or sensor data is unavailable
    if speeds == STOP or None in distances:
        return STOP

    left, front, right = distances

    # Stop if both sides are obstructed
    if left < SIDE_CLEARANCE_M and right < SIDE_CLEARANCE_M:
        return STOP

    # Check for an obstacle directly ahead
    if front < FRONT_CLEARANCE_M:

        # Stop if there is insufficient clearance on either side
        if max(left, right) < FRONT_CLEARANCE_M:
            return STOP

        # Turn toward the side with more available space
        if left > right:
            return -0.35, 0.35

        return 0.35, -0.35

    # Turn right if an obstacle is on the left
    if left < SIDE_CLEARANCE_M:
        return 0.35, -0.35

    # Turn left if an obstacle is on the right
    if right < SIDE_CLEARANCE_M:
        return -0.35, 0.35

    # Continue tracking the ball
    return speeds


# ---------------- Ultrasonic Sensors ----------------

class RangeSensor(DistanceSensor):
    """
    Extend gpiozero's DistanceSensor to track when the
    most recent valid distance measurement was received.
    """

    latest = None

    def _read(self):
        fraction = super()._read()

        if fraction is not None:
            distance = fraction * self.max_distance
            self.latest = monotonic(), distance

        return fraction

    def meters(self):
        """Return a recent distance measurement in meters."""

        sample = self.latest

        if sample is None:
            return None

        timestamp, distance = sample

        # Reject outdated measurements
        if monotonic() - timestamp > MAX_SENSOR_AGE:
            return None

        return distance


# ---------------- Optional UART Communication ----------------

def uart_command(left, right):
    """
    Convert motor speed requests into single-character
    commands for an external motor controller.
    """

    if left > right:
        return b'R'

    if left < right:
        return b'L'

    if left > 0:
        return b'F'

    if left < 0:
        return b'B'

    return b'S'


# ---------------- Motor Initialization ----------------

def setup_drive(stack, uart):
    """
    Initialize direct GPIO motor control or optional
    UART communication.
    """

    if uart:
        from serial import Serial

        port = stack.enter_context(
            Serial(uart, 115200, write_timeout=0.1)
        )

        def drive(left, right):
            port.write(uart_command(left, right))

    else:
        # Initialize both DC motors
        left_motor = stack.enter_context(
            Motor(*LEFT_MOTOR)
        )

        right_motor = stack.enter_context(
            Motor(*RIGHT_MOTOR)
        )

        def drive(left, right):
            left_motor.value = left
            right_motor.value = right

    # Ensure motors are initially stopped
    drive(*STOP)

    return drive


# ---------------- Camera Thread ----------------

def capture(camera, frames, done):
    """
    Capture and process camera frames on a separate thread.

    This allows the main control loop to stop the motors
    if camera capture becomes unresponsive.
    """

    try:
        while not done.is_set():

            started = monotonic()

            # Picamera2 RGB888 provides OpenCV-compatible BGR data
            frame = camera.capture_array()

            # Detect the ball
            ball = find_ball(frame)

            try:
                frames.put_nowait((started, frame, ball))

            except Full:
                # Skip frames when the control loop is busy
                continue

    finally:
        done.set()


# ---------------- Main Control Loop ----------------

def run(camera, preview, uart):

    # Keep the frame queue small to reduce processing delay
    frames = Queue(maxsize=1)

    done = Event()

    worker = Thread(
        target=capture,
        args=(camera, frames, done),
        daemon=True
    )

    last_seen = float('-inf')
    last_frame = float('-inf')

    requested = STOP

    with ExitStack() as stack:

        if not preview:

            # Initialize motor control
            drive = setup_drive(stack, uart)

            # Initialize ultrasonic sensors
            sensors = [
                stack.enter_context(
                    RangeSensor(
                        trigger=trigger,
                        echo=echo,
                        max_distance=4,
                        queue_len=1
                    )
                )
                for trigger, echo in (
                    LEFT_SENSOR,
                    FRONT_SENSOR,
                    RIGHT_SENSOR
                )
            ]

        worker.start()

        try:
            while not done.is_set():

                try:
                    last_frame, frame, ball = frames.get(
                        timeout=0.05
                    )

                except Empty:
                    pass

                else:

                    # Update motor commands when a ball is detected
                    if ball is not None:
                        last_seen = last_frame
                        requested = tracking_speeds(ball)

                    # Camera preview without motor operation
                    if preview:

                        if ball is not None:
                            x, y, radius = ball

                            cv2.circle(
                                frame,
                                (x, y),
                                radius,
                                (0, 255, 0),
                                2
                            )

                        cv2.imshow(
                            "Ball Tracker - Press Q to Quit",
                            frame
                        )

                        if cv2.waitKey(1) & 0xFF == ord('q'):
                            return

                        continue

                if preview:
                    continue

                now = monotonic()

                # Stop if the camera freezes or the ball is lost
                if (
                    now - last_frame > MAX_FRAME_AGE
                    or now - last_seen >= BALL_LOSS_TIMEOUT
                ):
                    requested = STOP

                # Read ultrasonic sensor distances
                distances = tuple(
                    sensor.meters() for sensor in sensors
                )

                # Apply obstacle avoidance
                left_speed, right_speed = avoid_obstacles(
                    requested, distances
                )

                # Update motor outputs
                drive(left_speed, right_speed)

            raise RuntimeError(
                "Camera or tracking thread stopped"
            )

        finally:

            # Stop the camera processing thread
            done.set()

            # Stop both motors before exiting
            if not preview:
                drive(*STOP)

            worker.join(timeout=0.4)


# ---------------- Program Entry Point ----------------

def main():

    from picamera2 import Picamera2

    parser = argparse.ArgumentParser(
        description="Autonomous Ball Tracking Robot"
    )

    modes = parser.add_mutually_exclusive_group()

    modes.add_argument(
        "--preview",
        action="store_true",
        help="Display ball detection without operating motors"
    )

    modes.add_argument(
        "--uart",
        metavar="PORT",
        help="Optional serial output, e.g. /dev/serial0"
    )

    args = parser.parse_args()

    try:
        with closing(Picamera2()) as camera:

            # Configure Raspberry Pi camera
            config = camera.create_preview_configuration(
                main={
                    "format": "RGB888",
                    "size": (FRAME_WIDTH, FRAME_HEIGHT)
                },
                queue=False
            )

            camera.configure(config)
            camera.start()

            # Allow camera exposure to stabilize
            sleep(1)

            print("Ball tracking started. Press Ctrl+C to stop.")

            run(camera, args.preview, args.uart)

    except KeyboardInterrupt:
        print("Stopping robot.")

    finally:
        if args.preview:
            cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
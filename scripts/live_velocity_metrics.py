#!/usr/bin/env python3
"""Continuously report end-effector velocity tracking error."""

import json
import threading
import time
from collections import deque

import numpy as np
import rospy
from geometry_msgs.msg import TwistStamped
from std_msgs.msg import String


class LiveVelocityMetrics:
    def __init__(self):
        # STEP 1: Read settings.
        self.window = float(rospy.get_param("~window_seconds", 5.0))
        self.feedback_timeout = float(
            rospy.get_param("~feedback_timeout", 0.5)
        )
        self.max_target_age = float(
            rospy.get_param("~max_target_age", 0.1)
        )

        settings = [
            self.window,
            self.feedback_timeout,
            self.max_target_age,
        ]
        if not all(np.isfinite(x) and x > 0 for x in settings):
            raise ValueError("Time settings must be finite and positive.")

        self.lock = threading.Lock()

        # Store recent targets, measurements awaiting matching, and errors.
        self.targets = deque(maxlen=5000)
        self.pending = deque(maxlen=1000)
        self.errors = deque(maxlen=50000)

        self.last_feedback_wall = None
        self.last_sample_stamp = None
        self.last_ros_time = None
        self.last_log_wall = 0.0
        self.frame = None

        # STEP 2: Connect to the controller's evaluation topics.
        self.publisher = rospy.Publisher(
            "/fetch_velocity_metrics", String, queue_size=1
        )

        rospy.Subscriber(
            "/twist_controller/target_twist",
            TwistStamped,
            self.on_target,
            queue_size=200,
        )

        rospy.Subscriber(
            "/twist_controller/measured_twist",
            TwistStamped,
            self.on_measured,
            queue_size=200,
        )

    @staticmethod
    def unpack(message):
        """Extract timestamp, frame, and six velocity components."""
        twist = message.twist

        values = np.array([
            twist.linear.x,
            twist.linear.y,
            twist.linear.z,
            twist.angular.x,
            twist.angular.y,
            twist.angular.z,
        ])

        stamp = message.header.stamp.to_sec()
        frame = message.header.frame_id

        if stamp <= 0 or not frame or not np.all(np.isfinite(values)):
            return None

        return stamp, frame, values

    def on_target(self, message):
        target = self.unpack(message)
        if target is not None:
            with self.lock:
                self.targets.append(target)

    def on_measured(self, message):
        measurement = self.unpack(message)
        if measurement is not None:
            with self.lock:
                arrival = time.monotonic()
                self.last_feedback_wall = arrival
                self.pending.append((arrival, measurement))

    def calculate(self):
        """Match messages and calculate the current rolling RMS."""
        wall_now = time.monotonic()

        with self.lock:
            ros_now = rospy.Time.now().to_sec()

            # A simulation reset invalidates the previous time history.
            if (
                self.last_ros_time is not None
                and ros_now < self.last_ros_time
            ):
                self.targets.clear()
                self.pending.clear()
                self.errors.clear()
                self.last_feedback_wall = None
                self.last_sample_stamp = None
                self.frame = None

            self.last_ros_time = ros_now

            # STEP 3: Match measurements to preceding targets.
            #
            # Briefly wait for callbacks on the other topic to arrive.
            # Do not shift timestamps to hide actuator lag.
            while self.pending:
                arrival, measurement = self.pending[0]

                if wall_now - arrival < 0.05:
                    break

                self.pending.popleft()
                stamp, frame, measured = measurement

                if stamp > ros_now:
                    continue

                if (
                    self.last_sample_stamp is not None
                    and stamp <= self.last_sample_stamp
                ):
                    continue

                candidates = [
                    target
                    for target in self.targets
                    if target[1] == frame
                    and 0 <= stamp - target[0] <= self.max_target_age
                ]

                if not candidates:
                    continue

                target = max(candidates, key=lambda item: item[0])
                commanded = target[2]

                # Never combine errors expressed in different axes.
                if self.frame is not None and frame != self.frame:
                    self.errors.clear()

                self.frame = frame
                self.last_sample_stamp = stamp

                # STEP 4: Calculate signed component errors.
                error = commanded - measured
                self.errors.append((stamp, error))

            # Keep only samples inside the rolling time window.
            cutoff = ros_now - self.window
            while self.errors and self.errors[0][0] < cutoff:
                self.errors.popleft()

            feedback_age = (
                None
                if self.last_feedback_wall is None
                else wall_now - self.last_feedback_wall
            )

            sample_age = (
                None
                if self.last_sample_stamp is None
                else ros_now - self.last_sample_stamp
            )

            if feedback_age is None:
                status = "waiting_for_feedback"
            elif feedback_age > self.feedback_timeout:
                status = "stale_feedback"
            elif (
                not self.errors
                or sample_age is None
                or sample_age < 0
                or sample_age > self.feedback_timeout
            ):
                status = "waiting_for_matching_samples"
            else:
                status = "ok"

            result = {
                "status": status,
                "frame": self.frame,
                "window_seconds": self.window,
                "samples": len(self.errors),
                "sample_span_seconds": 0.0,
                "feedback_age_wall_seconds": feedback_age,
                "linear_rms_m_s": None,
                "angular_rms_rad_s": None,
                "per_axis_rms": None,
            }

            # STEP 5: Compute RMS over the available valid samples.
            if status == "ok":
                errors = np.array([entry[1] for entry in self.errors])
                mean_squared = np.mean(errors ** 2, axis=0)

                result["linear_rms_m_s"] = float(
                    np.sqrt(np.sum(mean_squared[:3]))
                )
                result["angular_rms_rad_s"] = float(
                    np.sqrt(np.sum(mean_squared[3:]))
                )

                axes = ["vx", "vy", "vz", "wx", "wy", "wz"]
                result["per_axis_rms"] = dict(
                    zip(axes, np.sqrt(mean_squared).tolist())
                )

                result["sample_span_seconds"] = (
                    self.errors[-1][0] - self.errors[0][0]
                )

            return result

    def run(self):
        # STEP 6: Publish continuously, even when Gazebo is paused.
        while not rospy.is_shutdown():
            result = self.calculate()

            self.publisher.publish(
                String(data=json.dumps(result, allow_nan=False))
            )

            # Print once per wall-clock second.
            now = time.monotonic()
            if now - self.last_log_wall >= 1.0:
                self.last_log_wall = now

                if result["status"] == "ok":
                    rospy.loginfo(
                        "RMS: linear=%.5f m/s | angular=%.5f rad/s | "
                        "samples=%d | span=%.2f s",
                        result["linear_rms_m_s"],
                        result["angular_rms_rad_s"],
                        result["samples"],
                        result["sample_span_seconds"],
                    )
                else:
                    rospy.loginfo("Velocity metrics: %s", result["status"])

            time.sleep(0.1)


if __name__ == "__main__":
    rospy.init_node("live_velocity_metrics")
    LiveVelocityMetrics().run()
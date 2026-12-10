"""Gazebo Transport client for clock, ground-truth pose/odometry, sonar, and ocean current."""

from __future__ import annotations

import csv
import math
import threading
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Optional

import gz.msgs10.clock_pb2 as clock_pb2
import gz.msgs10.laserscan_pb2 as laserscan_pb2
import gz.msgs10.odometry_pb2 as odometry_pb2
import gz.msgs10.pose_v_pb2 as pose_v_pb2
import gz.msgs10.vector3d_pb2 as vector3d_pb2
import gz.transport13


@dataclass
class PoseSample:
    """Ground-truth vehicle pose and linear velocity at a Gazebo simulation timestamp."""

    sim_time: float
    x: float
    y: float
    z: float
    qx: float
    qy: float
    qz: float
    qw: float
    vx: float = 0.0
    vy: float = 0.0
    vz: float = 0.0


class GzClient:
    """Thin gz-transport13 client tracking /clock, pose/odometry, sonar, and /ocean_current."""

    def __init__(
        self,
        world_name: str,
        model_name: str,
        sonar_topic: Optional[str] = "ping_link/sensor/sonar",
        use_odometry: bool = False,
        record_hz: float = 20.0,
    ) -> None:
        self.world_name = world_name
        self.model_name = model_name
        self.sonar_topic = sonar_topic
        self.use_odometry = use_odometry
        self._record_period = (1.0 / record_hz) if record_hz > 0 else 0.0

        self._lock = threading.Lock()
        self._closed = False
        self._sim_time: float = 0.0
        self._has_clock: bool = False
        self._got_odom: bool = False
        self._latest_pose: Optional[PoseSample] = None
        self._latest_sonar_min: Optional[float] = None
        self._last_recorded_t: float = -1.0
        self._pose_history: list[tuple[PoseSample, Optional[float]]] = []

        self._node = gz.transport13.Node()
        self._node.subscribe(clock_pb2.Clock, "/clock", self._on_clock)
        self._node.subscribe(pose_v_pb2.Pose_V, f"/world/{world_name}/pose/info", self._on_pose_v)
        if use_odometry:
            self._node.subscribe(
                odometry_pb2.Odometry,
                f"/model/{model_name}/odometry",
                self._on_odometry,
            )
        if sonar_topic:
            self._node.subscribe(laserscan_pb2.LaserScan, sonar_topic, self._on_sonar)

        self._current_pub = self._node.advertise("/ocean_current", vector3d_pb2.Vector3d)

    def _on_clock(self, msg: clock_pb2.Clock) -> None:
        if self._closed:
            return
        t = msg.sim.sec + msg.sim.nsec * 1e-9
        with self._lock:
            self._sim_time = t
            self._has_clock = True

    def _record_sample_locked(self, sample: PoseSample) -> None:
        self._latest_pose = sample
        if (
            self._last_recorded_t < 0.0
            or sample.sim_time - self._last_recorded_t >= self._record_period
        ):
            self._last_recorded_t = sample.sim_time
            self._pose_history.append((sample, self._latest_sonar_min))

    def _on_pose_v(self, msg: pose_v_pb2.Pose_V) -> None:
        if self._closed:
            return
        stamp_t = msg.header.stamp.sec + msg.header.stamp.nsec * 1e-9
        for p in msg.pose:
            if p.name != self.model_name:
                continue
            with self._lock:
                if self.use_odometry and self._got_odom:
                    return
                t = stamp_t if stamp_t > 0.0 else self._sim_time
                prev = self._latest_pose
                vx = vy = vz = 0.0
                if prev is not None and (t - prev.sim_time) > 1e-4:
                    dt = t - prev.sim_time
                    vx = (p.position.x - prev.x) / dt
                    vy = (p.position.y - prev.y) / dt
                    vz = (p.position.z - prev.z) / dt
                sample = PoseSample(
                    sim_time=t,
                    x=p.position.x,
                    y=p.position.y,
                    z=p.position.z,
                    qx=p.orientation.x,
                    qy=p.orientation.y,
                    qz=p.orientation.z,
                    qw=p.orientation.w,
                    vx=vx,
                    vy=vy,
                    vz=vz,
                )
                self._record_sample_locked(sample)
            break

    def _on_odometry(self, msg: odometry_pb2.Odometry) -> None:
        if self._closed:
            return
        stamp_t = msg.header.stamp.sec + msg.header.stamp.nsec * 1e-9
        with self._lock:
            self._got_odom = True
            t = stamp_t if stamp_t > 0.0 else self._sim_time
            sample = PoseSample(
                sim_time=t,
                x=msg.pose.position.x,
                y=msg.pose.position.y,
                z=msg.pose.position.z,
                qx=msg.pose.orientation.x,
                qy=msg.pose.orientation.y,
                qz=msg.pose.orientation.z,
                qw=msg.pose.orientation.w,
                vx=msg.twist.linear.x,
                vy=msg.twist.linear.y,
                vz=msg.twist.linear.z,
            )
            self._record_sample_locked(sample)

    def _on_sonar(self, msg: laserscan_pb2.LaserScan) -> None:
        if self._closed:
            return
        finite = [r for r in msg.ranges if math.isfinite(r) and r >= 0.0]
        val = min(finite) if finite else None
        with self._lock:
            self._latest_sonar_min = val

    @property
    def sim_time(self) -> float:
        with self._lock:
            return self._sim_time

    @property
    def latest_pose(self) -> Optional[PoseSample]:
        with self._lock:
            return self._latest_pose

    @property
    def latest_sonar_min(self) -> Optional[float]:
        with self._lock:
            return self._latest_sonar_min

    @property
    def pose_history(self) -> list[tuple[PoseSample, Optional[float]]]:
        with self._lock:
            return list(self._pose_history)

    def set_ocean_current(self, vx: float, vy: float, vz: float = 0.0) -> None:
        """Publish an ocean current vector (m/s in ENU) to /ocean_current."""
        msg = vector3d_pb2.Vector3d()
        msg.x = float(vx)
        msg.y = float(vy)
        msg.z = float(vz)
        self._current_pub.publish(msg)

    def wait_for_clock(self, wall_timeout_s: float = 30.0) -> float:
        """Block until Gazebo /clock publishes its first message."""
        deadline = time.monotonic() + wall_timeout_s
        while time.monotonic() < deadline:
            with self._lock:
                if self._has_clock:
                    return self._sim_time
            time.sleep(0.05)
        raise TimeoutError(f"Timed out waiting {wall_timeout_s}s for Gazebo /clock")

    def wait_for_pose(self, wall_timeout_s: float = 30.0) -> PoseSample:
        """Block until a ground-truth PoseSample is available for the vehicle."""
        deadline = time.monotonic() + wall_timeout_s
        while time.monotonic() < deadline:
            with self._lock:
                if self._latest_pose is not None:
                    return self._latest_pose
            time.sleep(0.05)
        raise TimeoutError(
            f"Timed out waiting {wall_timeout_s}s for pose of '{self.model_name}'"
        )

    def sleep_sim(self, duration_s: float, wall_timeout_s: Optional[float] = None) -> None:
        """Sleep for duration_s of Gazebo simulation time."""
        start = self.sim_time
        target = start + duration_s
        max_wall = wall_timeout_s if wall_timeout_s is not None else max(30.0, duration_s * 10.0)
        deadline = time.monotonic() + max_wall
        while time.monotonic() < deadline:
            if self.sim_time >= target:
                return
            time.sleep(0.02)
        raise TimeoutError(
            f"sleep_sim({duration_s}s) timed out after {max_wall}s wall "
            f"(sim_time={self.sim_time:.2f}, target={target:.2f})"
        )

    def save_ground_truth_csv(self, path: Path) -> None:
        """Write recorded pose and sonar samples to CSV."""
        with self._lock:
            rows = list(self._pose_history)
        path.parent.mkdir(parents=True, exist_ok=True)
        with path.open("w", newline="", encoding="utf-8") as f:
            writer = csv.writer(f)
            writer.writerow(
                ["sim_time", "x", "y", "z", "qx", "qy", "qz", "qw", "vx", "vy", "vz", "sonar_min"]
            )
            for sample, sonar_min in rows:
                writer.writerow(
                    [
                        f"{sample.sim_time:.6f}",
                        f"{sample.x:.6f}",
                        f"{sample.y:.6f}",
                        f"{sample.z:.6f}",
                        f"{sample.qx:.6f}",
                        f"{sample.qy:.6f}",
                        f"{sample.qz:.6f}",
                        f"{sample.qw:.6f}",
                        f"{sample.vx:.6f}",
                        f"{sample.vy:.6f}",
                        f"{sample.vz:.6f}",
                        "" if sonar_min is None else f"{sonar_min:.6f}",
                    ]
                )

    def close(self) -> None:
        """Mark client closed and release gz-transport handles."""
        self._closed = True
        self._current_pub = None
        self._node = None

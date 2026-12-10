"""MAVLink client wrapper for ArduSub SITL tests using simulation-time waits."""

from __future__ import annotations

import math
import time
from typing import Any, Callable, Optional

import pymavlink.dialects.v20.ardupilotmega as apm
import pymavlink.mavutil as mavutil

ARDUSUB_MODES: dict[str, int] = {
    **{name: mode_id for mode_id, name in mavutil.mode_mapping_sub.items()},
    "MOTOR_DETECT": 20,
    "SURFTRAK": 21,
}
ARDUSUB_MODE_NAMES: dict[int, str] = {mode_id: name for name, mode_id in ARDUSUB_MODES.items()}


class MavClient:
    """Direct pymavlink connection to ArduSub SITL paced by simulation time."""

    def __init__(
        self,
        endpoint: str = "tcp:127.0.0.1:5760",
        sim_clock: Optional[Callable[[], float]] = None,
    ) -> None:
        self.endpoint = endpoint
        self._sim_clock = sim_clock
        self.mav: Optional[mavutil.mavfile] = None
        self._last_gcs_hb_wall: float = 0.0

        self.latest_heartbeat: Optional[Any] = None
        self.latest_rangefinder: Optional[Any] = None
        self.latest_distance_sensor: Optional[Any] = None
        self.latest_global_pos: Optional[Any] = None
        self.latest_vfr_hud: Optional[Any] = None
        self.latest_attitude: Optional[Any] = None
        self.statustext_messages: list[str] = []
        self.params: dict[str, float] = {}

    def _now(self) -> tuple[float, bool]:
        """Return (current_time_s, is_sim_time)."""
        if self._sim_clock is not None:
            t = self._sim_clock()
            if t > 0.0:
                return t, True
        return time.monotonic(), False

    def connect(self, wall_timeout_s: float = 30.0) -> None:
        """Connect to ArduSub SITL, wait for vehicle heartbeat, and request telemetry streams."""
        deadline = time.monotonic() + wall_timeout_s
        last_err: Optional[Exception] = None
        conn = None

        while time.monotonic() < deadline:
            try:
                conn = mavutil.mavlink_connection(self.endpoint, source_system=255)
                break
            except OSError as exc:
                last_err = exc
                time.sleep(0.2)

        if conn is None:
            raise TimeoutError(
                f"Failed to connect to MAVLink endpoint {self.endpoint} within {wall_timeout_s}s: {last_err}"
            )

        self.mav = conn
        while time.monotonic() < deadline:
            self._send_gcs_heartbeat_if_due(force=True)
            msg = self.mav.recv_match(type="HEARTBEAT", blocking=True, timeout=0.5)
            if msg is not None and msg.type == apm.MAV_TYPE_SUBMARINE:
                self.latest_heartbeat = msg
                self.mav.target_system = msg.get_srcSystem()
                self.mav.target_component = msg.get_srcComponent()
                self._request_streams()
                return

        raise TimeoutError(
            f"Timed out waiting {wall_timeout_s}s for ArduSub HEARTBEAT on {self.endpoint}"
        )

    def _request_streams(self) -> None:
        assert self.mav is not None
        self.mav.mav.request_data_stream_send(
            self.mav.target_system,
            self.mav.target_component,
            apm.MAV_DATA_STREAM_ALL,
            10,
            1,
        )
        interval_us = 50000  # 20 Hz
        for msg_id in (173, 132, 33, 74, 30):  # RANGEFINDER, DISTANCE_SENSOR, GLOBAL_POS, VFR_HUD, ATTITUDE
            self.mav.mav.command_long_send(
                self.mav.target_system,
                self.mav.target_component,
                apm.MAV_CMD_SET_MESSAGE_INTERVAL,
                0,
                msg_id,
                interval_us,
                0,
                0,
                0,
                0,
                0,
            )

    def _send_gcs_heartbeat_if_due(self, force: bool = False) -> None:
        if self.mav is None:
            return
        now_wall = time.monotonic()
        if force or (now_wall - self._last_gcs_hb_wall >= 1.0):
            self.mav.mav.heartbeat_send(
                apm.MAV_TYPE_GCS,
                apm.MAV_AUTOPILOT_INVALID,
                0,
                0,
                0,
            )
            self._last_gcs_hb_wall = now_wall

    def _handle_msg(self, msg: Any) -> None:
        msg_type = msg.get_type()
        if msg_type == "HEARTBEAT":
            if msg.type == apm.MAV_TYPE_SUBMARINE:
                self.latest_heartbeat = msg
        elif msg_type == "RANGEFINDER":
            self.latest_rangefinder = msg
        elif msg_type == "DISTANCE_SENSOR":
            self.latest_distance_sensor = msg
        elif msg_type == "GLOBAL_POSITION_INT":
            self.latest_global_pos = msg
        elif msg_type == "VFR_HUD":
            self.latest_vfr_hud = msg
        elif msg_type == "ATTITUDE":
            self.latest_attitude = msg
        elif msg_type == "STATUSTEXT":
            text = msg.text.rstrip("\x00") if isinstance(msg.text, str) else str(msg.text)
            self.statustext_messages.append(text)
        elif msg_type == "PARAM_VALUE":
            pid = msg.param_id.rstrip("\x00") if isinstance(msg.param_id, str) else str(msg.param_id)
            self.params[pid] = float(msg.param_value)

    def poll(self, timeout_s: float = 0.05) -> list[Any]:
        """Send GCS heartbeat if due and drain pending MAVLink messages."""
        if self.mav is None:
            return []
        self._send_gcs_heartbeat_if_due()
        received: list[Any] = []
        msg = self.mav.recv_match(blocking=timeout_s > 0.0, timeout=timeout_s)
        while msg is not None:
            self._handle_msg(msg)
            received.append(msg)
            msg = self.mav.recv_match(blocking=False)
        return received

    @property
    def armed(self) -> bool:
        if self.latest_heartbeat is None:
            return False
        return bool(self.latest_heartbeat.base_mode & apm.MAV_MODE_FLAG_SAFETY_ARMED)

    @property
    def custom_mode(self) -> Optional[int]:
        if self.latest_heartbeat is None:
            return None
        return int(self.latest_heartbeat.custom_mode)

    @property
    def mode_name(self) -> Optional[str]:
        mode_id = self.custom_mode
        if mode_id is None:
            return None
        return ARDUSUB_MODE_NAMES.get(mode_id, str(mode_id))

    @property
    def rangefinder_m(self) -> Optional[float]:
        if self.latest_rangefinder is not None:
            return float(self.latest_rangefinder.distance)
        if self.latest_distance_sensor is not None:
            return float(self.latest_distance_sensor.current_distance) / 100.0
        return None

    def wait_until(
        self,
        predicate: Callable[[], bool],
        sim_timeout_s: float = 20.0,
        wall_timeout_s: float = 120.0,
        desc: str = "condition",
        on_poll: Optional[Callable[[], None]] = None,
    ) -> None:
        """Poll MAVLink until predicate returns True or sim/wall timeout expires."""
        wall_deadline = time.monotonic() + wall_timeout_s
        start_t, was_sim = self._now()

        while time.monotonic() < wall_deadline:
            self.poll(0.05)
            if on_poll is not None:
                on_poll()
            if predicate():
                return
            now_t, is_sim = self._now()
            if is_sim != was_sim:
                start_t, was_sim = now_t, is_sim
            if now_t - start_t >= sim_timeout_s:
                break

        now_t, is_sim = self._now()
        recent = self.statustext_messages[-5:]
        raise TimeoutError(
            f"Timed out waiting for {desc} "
            f"(elapsed={'sim' if is_sim else 'wall'} {now_t - start_t:.2f}s/{sim_timeout_s}s, "
            f"armed={self.armed}, mode={self.mode_name}, recent_statustext={recent})"
        )

    def sleep_sim(
        self,
        duration_s: float,
        wall_timeout_s: float = 120.0,
        on_poll: Optional[Callable[[], None]] = None,
    ) -> None:
        """Advance duration_s of simulation time while continuing to poll MAVLink."""
        start_t, was_sim = self._now()
        wall_deadline = time.monotonic() + wall_timeout_s
        while time.monotonic() < wall_deadline:
            self.poll(0.05)
            if on_poll is not None:
                on_poll()
            now_t, is_sim = self._now()
            if is_sim != was_sim:
                start_t, was_sim = now_t, is_sim
            if now_t - start_t >= duration_s:
                return
        raise TimeoutError(f"MavClient.sleep_sim({duration_s}s) hit wall_timeout={wall_timeout_s}s")

    def get_param(self, name: str, sim_timeout_s: float = 10.0) -> float:
        """Read a vehicle parameter value."""
        assert self.mav is not None
        self.mav.mav.param_request_read_send(
            self.mav.target_system,
            self.mav.target_component,
            name.encode("ascii"),
            -1,
        )
        wall_deadline = time.monotonic() + 60.0
        start_t, was_sim = self._now()
        while time.monotonic() < wall_deadline:
            self._send_gcs_heartbeat_if_due()
            msg = self.mav.recv_match(blocking=True, timeout=0.05)
            while msg is not None:
                self._handle_msg(msg)
                if msg.get_type() == "PARAM_VALUE" and msg.param_id.rstrip("\x00") == name:
                    return float(msg.param_value)
                msg = self.mav.recv_match(blocking=False)
            now_t, is_sim = self._now()
            if is_sim != was_sim:
                start_t, was_sim = now_t, is_sim
            if now_t - start_t >= sim_timeout_s:
                break
        raise TimeoutError(f"Timed out reading param '{name}'")

    def set_param(
        self,
        name: str,
        value: float,
        verify: bool = True,
        sim_timeout_s: float = 10.0,
    ) -> None:
        """Set a vehicle parameter and optionally verify the PARAM_VALUE response."""
        assert self.mav is not None
        self.mav.mav.param_set_send(
            self.mav.target_system,
            self.mav.target_component,
            name.encode("ascii"),
            float(value),
            apm.MAV_PARAM_TYPE_REAL32,
        )
        if not verify:
            return
        wall_deadline = time.monotonic() + 60.0
        start_t, was_sim = self._now()
        while time.monotonic() < wall_deadline:
            self._send_gcs_heartbeat_if_due()
            msg = self.mav.recv_match(blocking=True, timeout=0.05)
            while msg is not None:
                self._handle_msg(msg)
                if msg.get_type() == "PARAM_VALUE" and msg.param_id.rstrip("\x00") == name:
                    if math.isclose(float(msg.param_value), float(value), rel_tol=1e-4, abs_tol=1e-4):
                        return
                msg = self.mav.recv_match(blocking=False)
            now_t, is_sim = self._now()
            if is_sim != was_sim:
                start_t, was_sim = now_t, is_sim
            if now_t - start_t >= sim_timeout_s:
                break
        raise TimeoutError(f"Timed out verifying param '{name}={value}'")

    def set_mode(self, mode_name: str, sim_timeout_s: float = 15.0) -> None:
        """Switch ArduSub flight mode by name (e.g. 'ALT_HOLD', 'SURFTRAK', 'GUIDED')."""
        assert self.mav is not None
        key = mode_name.upper()
        if key not in ARDUSUB_MODES:
            raise ValueError(f"Unknown ArduSub mode '{mode_name}' (known: {sorted(ARDUSUB_MODES)})")
        mode_id = ARDUSUB_MODES[key]
        last_send_t = -1e9

        def _send_if_due() -> None:
            nonlocal last_send_t
            now_t, _ = self._now()
            if now_t - last_send_t >= 1.0:
                self.mav.mav.set_mode_send(
                    self.mav.target_system,
                    apm.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
                    mode_id,
                )
                last_send_t = now_t

        _send_if_due()
        self.wait_until(
            lambda: self.custom_mode == mode_id,
            sim_timeout_s=sim_timeout_s,
            desc=f"mode {key} ({mode_id})",
            on_poll=_send_if_due,
        )

    def _set_armed(self, target_armed: bool, sim_timeout_s: float) -> None:
        assert self.mav is not None
        arm_val = 1.0 if target_armed else 0.0
        last_send_t = -1e9

        def _send_if_due() -> None:
            nonlocal last_send_t
            now_t, _ = self._now()
            if now_t - last_send_t >= 1.0:
                self.mav.mav.command_long_send(
                    self.mav.target_system,
                    self.mav.target_component,
                    apm.MAV_CMD_COMPONENT_ARM_DISARM,
                    0,
                    arm_val,
                    0,
                    0,
                    0,
                    0,
                    0,
                    0,
                )
                last_send_t = now_t

        _send_if_due()
        self.wait_until(
            lambda: self.armed is target_armed,
            sim_timeout_s=sim_timeout_s,
            desc="armed" if target_armed else "disarmed",
            on_poll=_send_if_due,
        )

    def arm(self, sim_timeout_s: float = 20.0) -> None:
        """Arm the vehicle and wait for HEARTBEAT armed flag."""
        self._set_armed(True, sim_timeout_s)

    def disarm(self, sim_timeout_s: float = 15.0) -> None:
        """Disarm the vehicle and wait for HEARTBEAT disarmed flag."""
        self._set_armed(False, sim_timeout_s)

    def send_rc_override(self, channels: dict[int, int]) -> None:
        """Send RC_CHANNELS_OVERRIDE (1-indexed channels 1..8; omitted channels are ignored)."""
        assert self.mav is not None
        vals = [65535] * 8
        for ch, pwm in channels.items():
            if not 1 <= ch <= 8:
                raise ValueError(f"RC channel must be 1..8, got {ch}")
            vals[ch - 1] = int(pwm)
        self.mav.mav.rc_channels_override_send(
            self.mav.target_system,
            self.mav.target_component,
            *vals,
        )

    def hold_rc_override(
        self,
        channels: dict[int, int],
        duration_sim_s: float,
        refresh_sim_s: float = 0.2,
    ) -> None:
        """Maintain RC_CHANNELS_OVERRIDE refreshed at ~5 Hz sim time for duration_sim_s."""
        last_send_t = -1e9

        def _refresh() -> None:
            nonlocal last_send_t
            now_t, _ = self._now()
            if now_t - last_send_t >= refresh_sim_s:
                self.send_rc_override(channels)
                last_send_t = now_t

        _refresh()
        self.sleep_sim(duration_sim_s, on_poll=_refresh)

    def clear_rc_override(self) -> None:
        """Release all RC channel overrides (send 0 on channels 1..8)."""
        if self.mav is None:
            return
        self.mav.mav.rc_channels_override_send(
            self.mav.target_system,
            self.mav.target_component,
            0,
            0,
            0,
            0,
            0,
            0,
            0,
            0,
        )

    def send_manual_control(
        self,
        x: int = 0,
        y: int = 0,
        z: int = 500,
        r: int = 0,
        buttons: int = 0,
        buttons2: int = 0,
    ) -> None:
        """Send a MAVLink MANUAL_CONTROL message."""
        assert self.mav is not None
        self.mav.mav.manual_control_send(
            self.mav.target_system,
            int(x),
            int(y),
            int(z),
            int(r),
            int(buttons),
            int(buttons2),
        )

    def clear_statustext(self) -> None:
        """Clear accumulated STATUSTEXT messages."""
        self.statustext_messages.clear()

    def wait_statustext(
        self,
        substring: str,
        sim_timeout_s: float = 20.0,
        wall_timeout_s: float = 120.0,
    ) -> str:
        """Wait for a STATUSTEXT message containing substring and return it."""
        self.wait_until(
            lambda: any(substring in m for m in self.statustext_messages),
            sim_timeout_s=sim_timeout_s,
            wall_timeout_s=wall_timeout_s,
            desc=f"STATUSTEXT containing {substring!r}",
        )
        for msg in self.statustext_messages:
            if substring in msg:
                return msg
        raise RuntimeError(f"Unreachable: STATUSTEXT {substring!r} disappeared")

    def wait_param(
        self,
        name: str,
        sim_timeout_s: float = 20.0,
        wall_timeout_s: float = 120.0,
    ) -> float:
        """Poll for a parameter (e.g. a Lua script param) until PARAM_VALUE is received."""
        assert self.mav is not None
        self.params.pop(name, None)
        last_send_t = -1e9

        def _req_if_due() -> None:
            nonlocal last_send_t
            now_t, _ = self._now()
            if now_t - last_send_t >= 1.0:
                self.mav.mav.param_request_read_send(
                    self.mav.target_system,
                    self.mav.target_component,
                    name.encode("ascii"),
                    -1,
                )
                last_send_t = now_t

        _req_if_due()
        self.wait_until(
            lambda: name in self.params,
            sim_timeout_s=sim_timeout_s,
            wall_timeout_s=wall_timeout_s,
            desc=f"parameter {name}",
            on_poll=_req_if_due,
        )
        return self.params[name]

    def wait_rangefinder(
        self,
        min_m: float = 0.2,
        max_m: float = 50.0,
        sim_timeout_s: float = 15.0,
    ) -> float:
        """Wait for a valid rangefinder reading within [min_m, max_m]."""
        self.wait_until(
            lambda: self.rangefinder_m is not None and min_m <= self.rangefinder_m <= max_m,
            sim_timeout_s=sim_timeout_s,
            desc=f"rangefinder in [{min_m}, {max_m}] m",
        )
        assert self.rangefinder_m is not None
        return self.rangefinder_m

    def close(self) -> None:
        """Close the underlying pymavlink socket."""
        if self.mav is not None:
            try:
                self.mav.close()
            finally:
                self.mav = None

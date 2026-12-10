"""Session lifecycle manager for headless or GUI Gazebo Harmonic + ArduSub SITL runs."""

from __future__ import annotations

import os
import shutil
import subprocess
import tempfile
import time
import xml.etree.ElementTree as ET
from dataclasses import dataclass, field
from pathlib import Path
from typing import Optional

from .gz_client import GzClient
from .mav_client import MavClient

REPO_DIR = Path(__file__).resolve().parent.parent


def _resolve_ardusub_bin(explicit: Optional[Path]) -> Path:
    candidates: list[Path] = []
    if explicit is not None:
        candidates.append(Path(explicit))
    env_bin = os.environ.get("BLUEROV2_ARDUSUB_BIN")
    if env_bin:
        candidates.append(Path(env_bin))
    candidates.append(Path("/workspace/bin/ardusub"))
    ap_home = os.environ.get("ARDUPILOT_HOME")
    if ap_home:
        candidates.append(Path(ap_home) / "build/sitl/bin/ardusub")
    candidates.append(REPO_DIR.parent / "ardupilot/build/sitl/bin/ardusub")

    for cand in candidates:
        if cand.is_file() and os.access(cand, os.X_OK):
            return cand.resolve()

    checked = "\n  ".join(str(c) for c in candidates)
    raise FileNotFoundError(
        f"ArduSub SITL binary not found or not executable. Checked:\n  {checked}"
    )


def _resolve_default_params_dir(ardusub_bin: Path) -> Optional[Path]:
    candidates: list[Path] = []
    env_dir = os.environ.get("BLUEROV2_DEFAULT_PARAMS_DIR")
    if env_dir:
        candidates.append(Path(env_dir))
    candidates.append(Path("/workspace/default_params"))
    ap_home = os.environ.get("ARDUPILOT_HOME")
    if ap_home:
        candidates.append(Path(ap_home) / "Tools/autotest/default_params")
    candidates.append(ardusub_bin.parent.parent.parent.parent / "Tools/autotest/default_params")
    candidates.append(REPO_DIR.parent / "ardupilot/Tools/autotest/default_params")

    for cand in candidates:
        if cand.is_dir():
            return cand.resolve()
    return None


def _tail_file(path: Path, lines: int = 40) -> str:
    if not path.is_file():
        return "<log file missing>"
    content = path.read_text(encoding="utf-8", errors="replace").splitlines()
    return "\n".join(content[-lines:])


def patch_world_physics(
    src_world: Path,
    dst_world: Path,
    real_time_factor: float,
) -> tuple[str, str]:
    """Copy src_world to dst_world with real_time_factor patched; return (world_name, model_name)."""
    tree = ET.parse(src_world)
    root = tree.getroot()
    world_elem = root.find("world")
    if world_elem is None:
        raise ValueError(f"No <world> element found in {src_world}")

    world_name = world_elem.attrib.get("name", src_world.stem)

    model_name = "bluerov2_ping"
    for inc in world_elem.findall("include"):
        uri = inc.findtext("uri", "").strip()
        if uri.startswith("model://"):
            candidate = uri[len("model://") :]
            if candidate.startswith("bluerov2"):
                model_name = candidate
                break

    physics_elem = world_elem.find("physics")
    if physics_elem is None:
        physics_elem = ET.Element("physics", {"name": "default_physics", "type": "dart"})
        world_elem.insert(0, physics_elem)

    step_elem = physics_elem.find("max_step_size")
    if step_elem is None:
        step_elem = ET.SubElement(physics_elem, "max_step_size")
        step_elem.text = "0.001"

    rtf_elem = physics_elem.find("real_time_factor")
    if rtf_elem is None:
        rtf_elem = ET.SubElement(physics_elem, "real_time_factor")
    rtf_elem.text = f"{real_time_factor:g}"

    dst_world.parent.mkdir(parents=True, exist_ok=True)
    tree.write(dst_world, encoding="utf-8", xml_declaration=True)
    return world_name, model_name


@dataclass
class SimConfig:
    """Configuration for a Gazebo Harmonic + ArduSub SITL simulation session."""

    world: str = "bluerov2_ping.world"
    world_name: Optional[str] = None
    model_name: Optional[str] = None
    frame: str = "vectored"
    ardusub_bin: Optional[Path] = None
    param_files: list[Path] = field(default_factory=list)
    extra_params: dict[str, float] = field(default_factory=dict)
    include_default_params: bool = True
    lua_scripts: list[Path] = field(default_factory=list)
    home: str = "33.810313,-118.393867,-0.1,0"
    speedup: Optional[float] = None
    headless: bool = True
    real_time_factor: Optional[float] = None
    wipe: bool = True
    run_dir: Optional[Path] = None
    gz_verbosity: int = 2
    sonar_topic: Optional[str] = "ping_link/sensor/sonar"
    use_odometry: bool = False


class GazeboSimSession:
    """Context manager running Gazebo Harmonic + ArduSub SITL and collecting artifacts."""

    def __init__(self, config: Optional[SimConfig] = None) -> None:
        self.config = config or SimConfig()
        self._gz_proc: Optional[subprocess.Popen[str]] = None
        self._ardusub_proc: Optional[subprocess.Popen[str]] = None
        self._gz_log_fh = None
        self._ardusub_log_fh = None
        self.gz: Optional[GzClient] = None
        self.mav: Optional[MavClient] = None
        self.run_dir: Path = Path(".")
        self.world_name: str = ""
        self.model_name: str = ""
        self._start_wall: float = 0.0
        self._start_sim: float = 0.0
        self._end_wall: float = 0.0
        self._end_sim: float = 0.0

    @property
    def bin_logs(self) -> list[Path]:
        logs_dir = self.run_dir / "logs"
        if not logs_dir.is_dir():
            return []
        return sorted(logs_dir.glob("*.BIN"))

    @property
    def effective_rtf(self) -> float:
        wall_dt = (self._end_wall or time.monotonic()) - self._start_wall
        sim_dt = (self._end_sim or (self.gz.sim_time if self.gz else 0.0)) - self._start_sim
        if wall_dt <= 0.0:
            return 0.0
        return sim_dt / wall_dt

    def dive_to_z(
        self,
        target_z: float,
        mode: str = "ALT_HOLD",
        tolerance_m: float = 0.25,
        settle_sim_s: float = 1.5,
        sim_timeout_s: float = 30.0,
    ) -> float:
        """Heave in ALT_HOLD/SURFTRAK until Gazebo ENU z is within tolerance_m of target_z."""
        assert self.gz is not None and self.mav is not None
        self.mav.set_mode(mode, sim_timeout_s=15.0)
        last_send_t = -1e9

        def _drive() -> None:
            nonlocal last_send_t
            now_t = self.gz.sim_time
            if now_t - last_send_t >= 0.2:
                pose = self.gz.latest_pose
                rc3 = 1500
                if pose is not None and abs(pose.z - target_z) > tolerance_m:
                    rc3 = 1350 if pose.z > target_z else 1650
                self.mav.send_rc_override(
                    {1: 1500, 2: 1500, 3: rc3, 4: 1500, 5: 1500, 6: 1500}
                )
                last_send_t = now_t

        self.mav.wait_until(
            lambda: self.gz.latest_pose is not None and abs(self.gz.latest_pose.z - target_z) <= tolerance_m,
            sim_timeout_s=sim_timeout_s,
            desc=f"ENU z={target_z:.2f}±{tolerance_m:.2f} m",
            on_poll=_drive,
        )
        self.mav.hold_rc_override(
            {1: 1500, 2: 1500, 3: 1500, 4: 1500, 5: 1500, 6: 1500},
            duration_sim_s=settle_sim_s,
        )
        assert self.gz.latest_pose is not None
        return self.gz.latest_pose.z

    def dive_to_range(
        self,
        target_range_m: float,
        mode: str = "ALT_HOLD",
        tolerance_m: float = 0.3,
        settle_sim_s: float = 1.5,
        sim_timeout_s: float = 30.0,
    ) -> float:
        """Heave in mode until MAVLink rangefinder is within tolerance_m of target_range_m."""
        assert self.gz is not None and self.mav is not None
        self.mav.set_mode(mode, sim_timeout_s=15.0)
        self.mav.wait_rangefinder(sim_timeout_s=15.0)
        last_send_t = -1e9

        def _drive() -> None:
            nonlocal last_send_t
            now_t = self.gz.sim_time
            if now_t - last_send_t >= 0.2:
                rf = self.mav.rangefinder_m
                rc3 = 1500
                if rf is not None and abs(rf - target_range_m) > tolerance_m:
                    rc3 = 1350 if rf > target_range_m else 1650
                self.mav.send_rc_override(
                    {1: 1500, 2: 1500, 3: rc3, 4: 1500, 5: 1500, 6: 1500}
                )
                last_send_t = now_t

        self.mav.wait_until(
            lambda: self.mav.rangefinder_m is not None
            and abs(self.mav.rangefinder_m - target_range_m) <= tolerance_m,
            sim_timeout_s=sim_timeout_s,
            desc=f"rangefinder={target_range_m:.2f}±{tolerance_m:.2f} m",
            on_poll=_drive,
        )
        self.mav.hold_rc_override(
            {1: 1500, 2: 1500, 3: 1500, 4: 1500, 5: 1500, 6: 1500},
            duration_sim_s=settle_sim_s,
        )
        assert self.mav.rangefinder_m is not None
        return self.mav.rangefinder_m

    def watch_range_maintained(
        self,
        target_range_m: float,
        delta_m: float,
        duration_sim_s: float,
        rc_channels: Optional[dict[int, int]] = None,
        use_mavlink: bool = False,
    ) -> float:
        """Assert range stays within target_range_m ± delta_m for duration_sim_s; return max error."""
        assert self.gz is not None and self.mav is not None
        last_send_t = -1e9
        max_err = 0.0
        samples = 0

        def _check() -> None:
            nonlocal last_send_t, max_err, samples
            now_t = self.gz.sim_time
            if rc_channels is not None and now_t - last_send_t >= 0.2:
                self.mav.send_rc_override(rc_channels)
                last_send_t = now_t

            r = self.mav.rangefinder_m if use_mavlink else self.gz.latest_sonar_min
            if r is not None:
                samples += 1
                err = abs(r - target_range_m)
                if err > max_err:
                    max_err = err
                assert err <= delta_m, (
                    f"Range {r:.3f}m deviated {err:.3f}m > {delta_m:.3f}m "
                    f"from target {target_range_m:.3f}m at sim_t={now_t:.2f}s"
                )

        _check()
        self.mav.sleep_sim(duration_sim_s, on_poll=_check)
        assert samples > 0, "No range samples received during watch_range_maintained"
        return max_err

    def _resolve_world_path(self) -> Path:
        world_path = Path(self.config.world)
        if world_path.is_file():
            return world_path.resolve()
        repo_world = REPO_DIR / "worlds" / self.config.world
        if repo_world.is_file():
            return repo_world.resolve()
        raise FileNotFoundError(f"Gazebo world not found: {self.config.world}")

    def _stage_run_dir(self, ardusub_bin: Path) -> Path:
        if self.config.run_dir is not None:
            run_dir = Path(self.config.run_dir)
            run_dir.mkdir(parents=True, exist_ok=True)
        else:
            run_dir = Path(tempfile.mkdtemp(prefix="bluerov2_sim_"))
        self.run_dir = run_dir.resolve()

        scripts_dir = self.run_dir / "scripts"
        scripts_dir.mkdir(parents=True, exist_ok=True)
        for lua in self.config.lua_scripts:
            lua_path = Path(lua)
            if not lua_path.is_file():
                raise FileNotFoundError(f"Lua script not found: {lua_path}")
            shutil.copy2(lua_path, scripts_dir / lua_path.name)

        defaults_parm = self.run_dir / "defaults.parm"
        lines: list[str] = []
        if self.config.include_default_params:
            if self.config.frame not in ("vectored", "vectored_6dof"):
                raise ValueError(f"Unsupported frame '{self.config.frame}'")
            default_name = "sub-6dof.parm" if self.config.frame == "vectored_6dof" else "sub.parm"
            params_dir = _resolve_default_params_dir(ardusub_bin)
            if params_dir is not None and (params_dir / default_name).is_file():
                base_file = params_dir / default_name
                lines.append(f"# === {base_file} ===")
                lines.append(base_file.read_text(encoding="utf-8").rstrip())
                lines.append("")

        for pfile in self.config.param_files:
            p_path = Path(pfile)
            if not p_path.is_file():
                raise FileNotFoundError(f"Parameter file not found: {p_path}")
            lines.append(f"# === {p_path} ===")
            lines.append(p_path.read_text(encoding="utf-8").rstrip())
            lines.append("")

        if self.config.extra_params:
            lines.append("# === extra_params ===")
            for k, v in self.config.extra_params.items():
                lines.append(f"{k} {v}")
            lines.append("")

        defaults_parm.write_text("\n".join(lines), encoding="utf-8")
        return defaults_parm

    def __enter__(self) -> GazeboSimSession:
        ardusub_bin = _resolve_ardusub_bin(self.config.ardusub_bin)
        src_world = self._resolve_world_path()
        defaults_parm = self._stage_run_dir(ardusub_bin)

        rtf = self.config.real_time_factor
        if rtf is None:
            rtf = 0.0 if self.config.headless else 1.0

        speedup = self.config.speedup
        if speedup is None:
            speedup = float(os.environ.get("BLUEROV2_TEST_SPEEDUP", "1.0"))

        dst_world = self.run_dir / src_world.name
        parsed_world, parsed_model = patch_world_physics(src_world, dst_world, rtf)
        self.world_name = self.config.world_name or parsed_world
        self.model_name = self.config.model_name or parsed_model

        gz_env = os.environ.copy()
        gz_resource_parts = [str(REPO_DIR / "models"), str(REPO_DIR / "worlds")]
        if gz_env.get("GZ_SIM_RESOURCE_PATH"):
            gz_resource_parts.append(gz_env["GZ_SIM_RESOURCE_PATH"])
        gz_env["GZ_SIM_RESOURCE_PATH"] = ":".join(gz_resource_parts)

        gz_cmd = ["gz", "sim"]
        if self.config.headless:
            gz_cmd.extend(["-s", "-r", "--headless-rendering", "--render-engine-server", "ogre2"])
        else:
            gz_cmd.append("-r")
        gz_cmd.extend(["-v", str(self.config.gz_verbosity), str(dst_world)])

        gz_log_path = self.run_dir / "gazebo.log"
        self._gz_log_fh = gz_log_path.open("w", encoding="utf-8")

        try:
            self._gz_proc = subprocess.Popen(
                gz_cmd,
                cwd=self.run_dir,
                env=gz_env,
                stdout=self._gz_log_fh,
                stderr=subprocess.STDOUT,
                text=True,
            )

            self.gz = GzClient(
                world_name=self.world_name,
                model_name=self.model_name,
                sonar_topic=self.config.sonar_topic,
                use_odometry=self.config.use_odometry,
            )

            # Wait for /clock while checking that gz sim stays alive
            deadline = time.monotonic() + 30.0
            while True:
                if self._gz_proc.poll() is not None:
                    raise RuntimeError(
                        f"gz sim exited early (rc={self._gz_proc.returncode}):\n"
                        f"{_tail_file(gz_log_path)}"
                    )
                try:
                    self.gz.wait_for_clock(wall_timeout_s=0.5)
                    break
                except TimeoutError:
                    if time.monotonic() >= deadline:
                        raise TimeoutError(
                            f"Timed out waiting for Gazebo /clock:\n{_tail_file(gz_log_path)}"
                        )

            ardusub_cmd = [
                str(ardusub_bin),
                "-M",
                "JSON",
                "-I0",
                "--home",
                self.config.home,
                "--defaults",
                str(defaults_parm),
                "--serial0",
                "tcp:0",
                "--speedup",
                f"{speedup:g}",
            ]
            if self.config.wipe:
                ardusub_cmd.append("--wipe")

            ardusub_log_path = self.run_dir / "ardusub.log"
            self._ardusub_log_fh = ardusub_log_path.open("w", encoding="utf-8")
            self._ardusub_proc = subprocess.Popen(
                ardusub_cmd,
                cwd=self.run_dir,
                stdout=self._ardusub_log_fh,
                stderr=subprocess.STDOUT,
                text=True,
            )

            self.mav = MavClient("tcp:127.0.0.1:5760", sim_clock=lambda: self.gz.sim_time)
            self.mav.connect(wall_timeout_s=30.0)
            self.gz.wait_for_pose(wall_timeout_s=15.0)

            self._start_wall = time.monotonic()
            self._start_sim = self.gz.sim_time
            return self
        except Exception:
            self.__exit__(None, None, None)
            raise

    @staticmethod
    def _terminate_proc(proc: Optional[subprocess.Popen[str]], timeout_s: float = 5.0) -> None:
        if proc is None or proc.poll() is not None:
            return
        proc.terminate()
        try:
            proc.wait(timeout=timeout_s)
        except subprocess.TimeoutExpired:
            proc.kill()
            proc.wait(timeout=2.0)

    def __exit__(self, exc_type, exc_val, exc_tb) -> None:
        self._end_wall = time.monotonic()
        if self.gz is not None:
            self._end_sim = self.gz.sim_time

        if self.mav is not None:
            try:
                self.mav.close()
            except Exception:
                pass
            self.mav = None

        self._terminate_proc(self._ardusub_proc, timeout_s=5.0)
        self._ardusub_proc = None

        if self.gz is not None:
            try:
                self.gz.save_ground_truth_csv(self.run_dir / "ground_truth.csv")
            except Exception:
                pass
            try:
                self.gz.close()
            except Exception:
                pass
            self.gz = None

        self._terminate_proc(self._gz_proc, timeout_s=5.0)
        self._gz_proc = None

        if self._ardusub_log_fh is not None:
            self._ardusub_log_fh.close()
            self._ardusub_log_fh = None
        if self._gz_log_fh is not None:
            self._gz_log_fh.close()
            self._gz_log_fh = None

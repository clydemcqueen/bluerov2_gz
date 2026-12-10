# bluerov2_sim — Writing ArduSub Gazebo Autotests

`bluerov2_sim` is a `pytest` harness for running automated ArduSub SITL tests using Gazebo Harmonic.

## Two-tier testing

Use both tiers together rather than duplicating every test in Gazebo:

- **`AutoTestSub` + `SIM_Submarine` at 20x–100x** for fast logic and state-machine regression tests.
- **`bluerov2_sim` + Gazebo Harmonic at 2x–5x:** for slower but higher fidelity simulations that require better physics and sensors like DVLs and cameras.

## Comparing `AutoTestSub` and `bluerov2_sim`

| Aspect | `AutoTestSub` (`SIM_Submarine`) | `bluerov2_sim` (Gazebo + `pytest`) |
|---|---|---|
| Test structure | Subclass `ardusub.AutoTestSub` + custom `run_sitl_test.py` that `chdir`s into `ARDUPILOT_HOME` | Standard `pytest` functions using `gazebo_sim_factory` |
| Setup & Lua staging | Boot SITL → `install_script()` → `set_parameters()` → `reboot_sitl()` | Pass `lua_scripts`, `param_files`, `extra_params` up front; staged before `ardusub` starts |
| Assertions | Raise `NotAchievedException` | Standard Python `assert`, pytest `-k` filtering, `@pytest.mark.parametrize` |
| Terrain & rangefinder | `sub_test_synthetic_seafloor.lua` (`RNGFND1_TYPE=36`, `#TR#` text, `SCR_USER4` forces target) | Real 3D Gazebo geometry (`sand_heightmap`), `RNGFND1_TYPE=100` (or `10` with MAVLink bridge); SURFTRAK locks onto real range at mode entry |
| Ground truth | Parse `#TR#` from `STATUSTEXT` or `SIMSTATE` | `sim.gz.latest_pose`, `sim.gz.latest_sonar_min`, `ground_truth.csv`, and `logs/*.BIN` |
| Speed & isolation | 20x–100x; single reused SITL process | 2x–5x; fresh `run_dir` and isolated Docker bridge network per test |

## Side-by-side API mapping

| `AutoTestSub` (`Tools/autotest/ardusub.py`) | `bluerov2_sim` equivalent |
|---|---|
| `install_script(...)` + `set_parameters(...)` + `reboot_sitl()` | `gazebo_sim_factory(world=..., param_files=[...], lua_scripts=[...], extra_params={...})` |
| `self.change_mode(21)` | `sim.mav.set_mode("SURFTRAK")` *(uses `ARDUSUB_MODES["SURFTRAK"] = 21`)* |
| `self.set_parameter(name, val)` | `sim.mav.set_param(name, val)` |
| `self.get_parameter(name)` | `sim.mav.get_param(name)` *(or `sim.mav.wait_param(name)` for Lua params on boot)* |
| `self.delay_sim_time(s)` | `sim.mav.sleep_sim(s)` *(keeps MAVLink polling and GCS heartbeats active)* |
| `self.set_rc(ch, pwm)` | `sim.mav.hold_rc_override({ch: pwm, ...}, duration_sim_s=...)` |
| `self.wait_text(substr, check_context=True)` | `sim.mav.clear_statustext()` then `sim.mav.wait_statustext(substr, sim_timeout_s=...)` |
| `self.dive(target_z, mode="ALT_HOLD")` | `sim.dive_to_z(target_z)` *(ENU `z`, negative underwater)* or `sim.dive_to_range(target_m)` |
| `self.watch_true_distance_maintained(tgt, delta, timeout)` | `sim.watch_range_maintained(tgt, delta_m=delta, duration_sim_s=timeout, rc_channels=...)` |
| `self.reboot_sitl()` *(persistence test)* | Open a second `GazeboSimSession` with `wipe=False` and the same `run_dir` |

## Key differences to watch

1. **No initial reboot needed:** `GazeboSimSession` stages `lua_scripts` into `<run_dir>/scripts/` and builds `<run_dir>/defaults.parm` (`sub.parm` or `sub-6dof.parm` + `param_files` + `extra_params`) before launching `ardusub`.
2. **Race-free Lua startup:** `ardusub` starts Lua scripts immediately on boot, sometimes before TCP `5760` connects, so `"loaded"` `STATUSTEXT` can be missed. Use `sim.mav.wait_param("STUN_ENABLE")` to wait for a script's parameter table instead.
3. **SURFTRAK target lock:** Unlike `sub_test_synthetic_seafloor.lua` (`SCR_USER4`), Gazebo tests enter `SURFTRAK` the way the real ROV does — ArduSub locks onto the current rangefinder reading at mode entry. Use `sim.dive_to_range(...)` before switching to `SURFTRAK`.
4. **RC override timeouts:** ArduSub times out `RC_CHANNELS_OVERRIDE` after ~3 s without updates. Always use `sim.mav.hold_rc_override(...)` or `sim.watch_range_maintained(..., rc_channels=...)` rather than a one-shot `send_rc_override()` followed by `sleep_sim()`.
5. **No top-level `bluerov2_sim` import before `pytest_plugins`:** In test files outside `bluerov2_gz`, declare `pytest_plugins = ["bluerov2_sim.pytest_plugin"]` and avoid importing `bluerov2_sim` at module top level so `pytest_configure` registers its protobuf warning filters before `gz.msgs10` loads.

## Running tests from another repo

From any project (such as `surftrak2`), point `docker/test.sh` at `--project`:

```bash
~/host_ws/bluerov2_gz/docker/test.sh \
  --project ~/host_ws/surftrak2 \
  --speedup 3 \
  -- pytest tests_gz/ -v -s
```

Minimal test skeleton:

```python
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parent.parent
pytest_plugins = ["bluerov2_sim.pytest_plugin"]


def test_example_gz(gazebo_sim_factory):
    sim = gazebo_sim_factory(
        world="bluerov2_ping.world",
        param_files=[REPO_ROOT / "params/surftrak_gz.params"],
        lua_scripts=[REPO_ROOT / "lua/surftrak_autotune.lua"],
        extra_params={"FS_GCS_ENABLE": 0},
    )

    with sim:
        sim.mav.wait_param("STUN_ENABLE", sim_timeout_s=20.0)
        sim.mav.set_param("STUN_ENABLE", 1)
        sim.mav.arm()
        sim.dive_to_range(4.0)
        sim.mav.set_mode("SURFTRAK")
        ...
        sim.mav.clear_rc_override()
        sim.mav.disarm()

    assert sim.bin_logs
    assert (sim.run_dir / "ground_truth.csv").is_file()
```

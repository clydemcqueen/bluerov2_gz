"""End-to-end smoke test verifying headless Gazebo + ArduSub SITL + bluerov2_sim harness."""

from __future__ import annotations

import math

from bluerov2_sim import ARDUSUB_MODES

pytest_plugins = ["bluerov2_sim.pytest_plugin"]


def test_bluerov2_ping_smoke(bluerov2_ping_sim) -> None:
    with bluerov2_ping_sim as sim:
        assert sim.gz is not None
        assert sim.mav is not None

        pose0 = sim.gz.latest_pose
        assert pose0 is not None
        assert -2.5 < pose0.z < -1.5, f"Unexpected initial Gazebo z={pose0.z}"

        rf0 = sim.mav.wait_rangefinder(min_m=0.5, max_m=20.0, sim_timeout_s=15.0)
        assert 0.5 < rf0 < 20.0

        sim.mav.arm(sim_timeout_s=20.0)
        sim.mav.set_mode("ALT_HOLD", sim_timeout_s=15.0)

        z_before = sim.gz.latest_pose.z
        sim.mav.hold_rc_override(
            {1: 1500, 2: 1500, 3: 1400, 4: 1500, 5: 1500, 6: 1500},
            duration_sim_s=3.0,
        )
        sim.mav.hold_rc_override(
            {1: 1500, 2: 1500, 3: 1500, 4: 1500, 5: 1500, 6: 1500},
            duration_sim_s=3.0,
        )
        z_after = sim.gz.latest_pose.z
        assert z_after < z_before - 0.25, f"Expected descent: before={z_before:.2f}, after={z_after:.2f}"
        assert z_after < -0.5, f"Too close to surface: z={z_after:.2f}"

        sim.mav.set_mode("SURFTRAK", sim_timeout_s=15.0)
        assert sim.mav.custom_mode == ARDUSUB_MODES["SURFTRAK"]

        start_pose = sim.gz.latest_pose
        sim.mav.hold_rc_override(
            {1: 1500, 2: 1500, 3: 1500, 4: 1500, 5: 1600, 6: 1500},
            duration_sim_s=4.0,
        )
        end_pose = sim.gz.latest_pose
        travel_xy = math.hypot(end_pose.x - start_pose.x, end_pose.y - start_pose.y)
        assert travel_xy > 0.3, f"Expected forward travel > 0.3 m, got {travel_xy:.3f} m"

        rf1 = sim.mav.wait_rangefinder(min_m=0.3, max_m=20.0, sim_timeout_s=5.0)
        assert 0.3 < rf1 < 20.0

        sim.mav.clear_rc_override()
        sim.mav.disarm(sim_timeout_s=15.0)

    assert len(sim.bin_logs) >= 1, f"Expected .BIN log in {sim.run_dir / 'logs'}"
    assert sim.bin_logs[0].stat().st_size > 0

    gt_csv = sim.run_dir / "ground_truth.csv"
    assert gt_csv.is_file()
    data_lines = [line for line in gt_csv.read_text(encoding="utf-8").splitlines()[1:] if line.strip()]
    assert len(data_lines) > 20, f"Expected > 20 ground-truth rows, got {len(data_lines)}"

    sim_elapsed = sim._end_sim - sim._start_sim
    wall_elapsed = sim._end_wall - sim._start_wall
    print(
        f"\nsmoke stats: sim_time={sim_elapsed:.2f}s wall_time={wall_elapsed:.2f}s "
        f"effective_rtf={sim.effective_rtf:.2f}x bin_log={sim.bin_logs[0].name}"
    )

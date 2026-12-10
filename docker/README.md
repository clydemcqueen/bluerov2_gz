# bluerov2_gz Docker Environment

Ubuntu 24.04 + Gazebo Harmonic + `ardupilot_gazebo` (`ArduPilotPlugin`) + Python Gazebo/MAVLink tools.

The `ardusub` SITL binary, parameter files, and Lua scripts are bind-mounted from the host at runtime (rather than baked into the image), so switching ArduPilot branches or editing Lua scripts requires no image rebuild.

## Build the image

```bash
./build.sh
```

This builds `bluerov2_gz:harmonic` and auto-detects your host UID/GID and `render` group ID.

## One-command manual piloting with GCS on the host

Run the GCS on the host with:
- Vehicle address: `127.0.0.1`
- Custom MAVLink2REST URI: `udpin:0.0.0.0:14550`

Launch Gazebo + ArduSub inside Docker (auto-detect graphics and use `--net=host`):

```bash
./sim.sh \
  --world bluerov2_ping.world \
  --ardusub /path/to/ardupilot/build/sitl/bin/ardusub \
  --params "/path/to/params/test.params \
  --lua /path/to/scripts/test.lua
```

Notes:
- `--ardusub` defaults to `$ARDUPILOT_HOME/build/sitl/bin/ardusub` (or `../ardupilot/build/sitl/bin/ardusub`).
- Lua scripts passed via `--lua` are staged automatically into `<run-dir>/scripts/`.
- Use `--no-wipe --run-dir <dir>` to preserve `eeprom.bin` across reboots (for parameter persistence).
- Closing the Gazebo GUI window (or pressing Ctrl-C) stops ArduSub and prints the `<run-dir>` path containing `.BIN` dataflash logs.
- Run `./sim.sh --help` for all options (`--frame`, `--headless`, `--graphics`, `--speedup`, `--no-ardusub`).

## Interactive container shell

```bash
./run.sh [auto|nvidia|intel|cpu] [command...]
```

Examples:
```bash
./run.sh
./run.sh cpu bash -c 'gz sim --version'
```

## Automated Headless Tests (`test.sh`)

Run `pytest` suites using `bluerov2_sim` in an isolated-network container (safe to run alongside manual `sim.sh` or host GCS sessions):

```bash
# Run bluerov2_gz smoke tests
./test.sh --speedup 2 -- pytest tests/ -v -s

# Run Gazebo tests from an external project (e.g. surftrak2)
./test.sh --project ~/host_ws/surftrak2 --speedup 5 -- pytest tests_gz/ -v
```

Notes:
- Sets `real_time_factor` to `0` on a temporary copy of the world so lockstep runs at `--speedup`.
- Captures per-test artifacts (`logs/*.BIN`, `ground_truth.csv`, `defaults.parm`, `ardusub.log`, `gazebo.log`) under `--artifacts-dir` (default: `<project_or_repo>/test_artifacts/<timestamp>`).
- Run `./test.sh --help` for all options.

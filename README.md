# KosmOSS

[![Python CI](https://github.com/Kosmos-Industries/KosmOSS/actions/workflows/python.yml/badge.svg?branch=main)](https://github.com/Kosmos-Industries/KosmOSS/actions/workflows/python.yml)
[![Rust CI](https://github.com/Kosmos-Industries/KosmOSS/actions/workflows/rust.yml/badge.svg)](https://github.com/Kosmos-Industries/KosmOSS/actions/workflows/rust.yml)

Lightning fast aerospace software.

## Overview
KosmOSS is a comprehensive spacecraft simulation and control software stack written in Rust, with Python visualization tools. It includes:

- Low-fidelity orbital mechanics simulation with Earth gravity model
- Quaternion-based attitude dynamics and control
- Hohmann transfer guidance for orbit raising/lowering
- Real-time Earth orientation parameters (EOP) for coordinate transformations (pulled from Celestrak)
- Low-fidelity atmospheric drag model
- Interactive HTML mission dashboard (ground track, 3D trajectory, linked telemetry)
- Energy and angular momentum conservation tracking

KosmOSS is currently in an alpha state, providing a 6DOF simulation environment for spacecraft dynamics and control.
The default scenario (`MissionConfig::default()` in `src/mission.rs`) is an orbit raise: a tumbling
smallsat on a 300 × 400 km near-polar orbit detumbles, is commanded to maneuver at T+1000 s, burns
prograde at the next periapsis to raise apoapsis to 800 km, and coasts up to the new apoapsis. If a
scenario re-enters, the run stops at ground impact.

## Requirements

### Rust
- Rust 1.88 or later (stable)

### Python (for visualization)
- Python 3.10+
- [Poetry](https://python-poetry.org/) (or `pip install -r viz/requirements.txt`)

## Setup

1. Clone the repository:
```bash
git clone https://github.com/Kosmos-Industries/KosmOSS.git
cd KosmOSS
```

2. Install Python dependencies using Poetry:
```bash
poetry install
```

## Usage

### Running the simulation
```bash
cargo run --release
```

Telemetry is written to `output/simulation_data.csv`.

At build time, `build.rs` downloads Earth Orientation Parameters (EOP) from CelesTrak and embeds them in
the binary. If the download fails, the build still succeeds: the simulation then tries a runtime download
and finally falls back to default EOP values (affecting only ground-track accuracy). Set
`KOSMOSS_SKIP_EOP_DOWNLOAD=1` to build fully offline.

### Mission dashboard
```bash
poetry run python -m viz.mission_dashboard --open
```

This writes `output/mission_dashboard.html`, a single self-contained page that works offline:

- Mission summary: duration, peak/final altitude, peak body rate, time to detumble, outcome
- Operational-mode timeline, with mode colours carried through the ground track and 3D trajectory
- Ground track on a world map and an interactive 3D inertial trajectory
- Linked telemetry charts (zooming one zooms all): altitude, body rates against FSM thresholds,
  control torque against the actuator limit, attitude quaternion, thrust
- Energy and angular momentum drift, an altitude-vs-speed plot, and mode-transition and telemetry tables

Use `--csv` and `--out` to choose other input and output paths.

### Using the library
The simulation is also a library crate (`kosmoss`), split into `physics`, `integrators`, `gnc`, `fsm`,
`coordinates`, `models`, `numerics` and `mission`. Run `cargo doc --open` for the API docs.

## Finite State Machine (FSM)

The spacecraft simulation includes a state machine that manages different operational modes:

### States
- **Safe Mode**: Initial state with minimal system activity
- **Detumbling**: Active attitude control to reduce angular velocity
- **Nominal Operation**: Normal orbital operations
- **Maneuver Preparation**: Pre-maneuver checks and preparation
- **Maneuvering**: Active orbital maneuver execution
- **Emergency**: Fault handling and recovery

### State Transitions
- Safe Mode → Detumbling: When angular velocity exceeds threshold
- Detumbling → Nominal Operation: When angular velocity is stabilized
- Nominal Operation → Maneuver Prep: When maneuver is commanded
- Maneuver Prep → Maneuvering: After preparation period
- Nominal Operation / Maneuvering → Emergency: When angular velocity exceeds the safety threshold
- Emergency → Safe Mode: After recovery period

### Control Authority
The FSM determines:
- When attitude control can be applied
- When orbital maneuvers can be executed
- Safety constraints for spacecraft operations

### Usage
The FSM automatically evaluates state transitions based on spacecraft dynamics and mission time. Maneuvers can only be commanded during Nominal Operation state.

Example state sequence:
Safe Mode → Detumbling → Nominal Operation → Maneuver Prep → Maneuvering → Nominal Operation

## Contributing

We welcome contributions! Please:

1. Fork the repository
2. Create a feature branch
3. Make your changes
4. Run tests and formatting:
```bash
cargo fmt --all
cargo clippy --all-targets
cargo test
poetry run ruff format viz && poetry run ruff check viz
poetry run pytest
```
5. Create a pull request

## License

This project is licensed under the Apache 2.0 License. See the LICENSE file for details.
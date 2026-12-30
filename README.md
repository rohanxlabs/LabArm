# LabArm

**Physics-based healthcare laboratory sample-handling and sorting simulation using MuJoCo**

## Overview

LabArm is a simulation-only robotics engineering project that implements automated sorting of healthcare blood collection tubes using a Franka Panda robotic manipulator with custom V-groove gripper fingertips.

The simulation handles capped BD Vacutainer 13×75mm blood collection tubes as independent dynamic objects, picking them from a mixed input rack and sorting them by category into destination racks.

**This is a research simulation project. It is not intended for clinical deployment or operation on real medical samples.**

## Features

- **Robot**: Franka Emika Panda 7-DOF manipulator with custom parallel-jaw gripper
- **Objects**: BD Vacutainer 13×75mm capped blood collection tubes (4 categories)
- **Task**: Autonomous sorting from mixed 2×4 input rack to four 1×4 output racks
- **Physics**: MuJoCo 4.2.0 simulation with realistic contact dynamics
- **Perception**: Ground truth from simulator (Version 1); camera-based vision planned for future
- **Control**: Classical robotics methods (differential IK, trajectory planning, contact monitoring)

## Tube Categories (Simulated)

- **Lavender cap**: EDTA anticoagulant
- **Light blue cap**: Sodium citrate
- **Red cap**: No additive (serum)
- **Green cap**: Lithium heparin

## Technical Stack

- **Python**: 3.12
- **MuJoCo**: 4.2.0 (physics simulation)
- **MuJoCo Menagerie**: 2026.12.10 (Franka Panda model)
- **Mink**: 1.5.0 (differential inverse kinematics)
- **quadprog**: QP solver backend for Mink
- **NumPy**: Numerical operations
- **SciPy**: Spatial transformations
- **PyYAML**: Configuration management
- **Pytest**: Testing framework

## Installation

### Requirements

- Python 3.12.x
- Windows 11 (primary development platform)

### Setup

```bash
# Clone the repository
git clone <repository-url>
cd LabArm

# Create virtual environment
python -m venv .venv
.venv\Scripts\activate

# Install uv package manager
pip install uv

# Install project dependencies
uv pip install -e .

# Install development dependencies
uv pip install -e ".[dev]"
```

### Verify Installation

```bash
python -c "import mujoco; print(f'MuJoCo: {mujoco.__version__}')"
```

Expected output: `MuJoCo: 4.2.0`

## Project Structure

```
LabArm/
├── configs/          # Configuration files (YAML)
├── docs/             # Documentation and design specifications
├── src/tubesim/      # Main Python package (implemented in Phase 1+)
├── scripts/          # Utility scripts (implemented in Phase 1+)
├── tests/            # Test suite (implemented in Phase 1+)
├── assets/           # Meshes, textures, materials (created in Phase 1+)
└── outputs/          # Simulation logs, videos, metrics (generated at runtime)
```

## Development Phases

LabArm follows a structured 10-phase development roadmap:

- **P0**: Project foundation and specification ✅ (current)
- **P1**: Mechanical design (gripper, tubes, racks)
- **P2**: MuJoCo scene construction and physics validation
- **P3**: Robot kinematics and trajectory planning
- **P4**: Physical gripper operation and grasp validation
- **P5**: Tube insertion and placement verification
- **P6**: Automated multi-tube sorting with state machine
- **P7**: Randomized benchmark and performance evaluation
- **P8**: Camera-based perception
- **P9**: Documentation, demonstration, and release

See `docs/phases.md` for complete roadmap details.

## Documentation

- **[Technical Specification](docs/spec.md)**: Authoritative project specification
- **[Development Phases](docs/phases.md)**: Complete implementation roadmap
- **[Software Interfaces](docs/interfaces.md)**: Component contracts and APIs
- **[Design Documents](docs/design/)**: Detailed subsystem designs
- **[Progress Tracking](docs/progress.md)**: Phase completion status
- **[Limitations](docs/limitations.md)**: Known simplifications and future work

## Configuration

All simulation parameters are defined in YAML configuration files under `configs/`:

- `simulation.yaml` — Physics solver and timestep settings
- `robot.yaml` — Panda joint limits and control parameters
- `gripper.yaml` — Custom fingertip geometry and actuation
- `tube.yaml` — BD Vacutainer dimensions and physical properties
- `rack.yaml` — Hole dimensions and spacing
- `task.yaml` — Sorting task parameters
- `layout.yaml` — Environment layout and positions
- `benchmark.yaml` — Evaluation metrics and episode settings

## Tested Environment

- **Platform**: Windows 11 23H2
- **Python**: 3.12.8
- **MuJoCo**: 4.2.0
- **MuJoCo Menagerie**: 2026.12.10
- **Mink**: 1.5.0
- **NumPy**: 1.26.4
- **SciPy**: 1.11.4

Linux and macOS compatibility has not been verified.

## Usage

*Implementation pending — usage examples will be added in Phase 2+*

Basic workflow (planned):
```bash
# Run single sorting episode
python scripts/run_episode.py --config configs/task.yaml

# Run benchmark suite
python scripts/run_benchmark.py --episodes 100

# Visualize results
python scripts/render_results.py --log outputs/logs/episode_001.json
```

## Testing

```bash
# Run all tests
pytest

# Run specific test module
pytest tests/test_kinematics.py

# Run with verbose output
pytest -v
```

## Contributing

This is a research project. Development follows strict phase-gate criteria defined in `docs/phases.md`.

See `AGENTS.md` for development rules and coding standards.

## License

MIT License — see LICENSE file for details.

## Safety Notice

**This is a simulation-only project.**

The simulated tube categories and handling procedures are for robotics research purposes only and do not represent validated clinical laboratory protocols. This software must not be used to control real medical equipment or handle actual patient samples.

## Citation

If you use LabArm in your research, please cite:

```
LabArm: Physics-based Healthcare Laboratory Sample-Handling Simulation
[Authors, Year]
[Repository URL]
```

## Contact

[Contact information to be added]

---

**Current Status**: Phase 0 (Foundation) — Specification complete, implementation begins Phase 1

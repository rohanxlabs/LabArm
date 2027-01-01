# LabArm Technical Specification

**Version:** 1.1
**Date:** December 30, 2026  
**Status:** Phase 1 accepted provisional simulation baseline; physical validation pending

**Documentation status:** This specification contains planned scope and interface material. Items not present in `src/tubesim/` or `tests/` are marked **Planned, not implemented** where applicable.

## 1. Project Objective

Develop a complete physics-based healthcare laboratory sample-handling and sorting simulation using MuJoCo. The simulation will use a Franka Panda robotic manipulator equipped with a custom parallel-jaw gripper featuring V-groove fingertips to handle capped blood collection tubes, pick them from a mixed input rack, identify their categories using simulator-provided ground truth, and place them into appropriate destination racks.

**This is a simulation-only robotics engineering project. It is not intended for clinical deployment or operation on real medical samples.**

## 2. Scope

### 2.1 In Scope

- **Robot**: Franka Emika Panda 7-DOF manipulator from MuJoCo Menagerie
- **Custom Gripper**: V-groove parallel-jaw fingertips (custom design)
- **Objects**: BD Vacutainer 13×75mm capped blood collection tubes (4 categories)
- **Task**: Automated sorting from one 2×4 input rack to four 1×4 output racks
- **Physics**: Full MuJoCo dynamics simulation with contact forces
- **Perception**: Ground truth from simulator (Version 1)
- **Control**: Classical robotics methods (IK, trajectory planning, PD control)
- **Evaluation**: Quantitative benchmarking of sorting performance

### 2.2 Out of Scope (Future Work)

- Real-world robot deployment
- Computer vision and camera-based perception (deferred to Phase 8)
- Reinforcement learning or learned control policies
- LLM-based robot control
- Multi-arm coordination
- Filled tubes with liquid dynamics
- Complex tube closure mechanisms
- Clinical laboratory protocol validation

## 3. Technical Stack

### 3.1 Core Dependencies

| Component | Version | Purpose |
|-----------|---------|---------|
| Python | 3.12.x | Primary language |
| MuJoCo | 4.2.0 | Physics simulation engine |
| MuJoCo Menagerie | 2026.12.10 | Franka Panda model source |
| Mink | 1.5.0 | Differential inverse kinematics |
| DAQP | ≥0.5.1 | QP solver backend (preferred) |
| quadprog | ≥0.1.12 | QP solver backend (fallback) |
| NumPy | 1.26.4 | Numerical operations (locked) |
| SciPy | 1.17.1 | Spatial transformations (locked) |
| PyYAML | ≥6.0.1 | Configuration file parsing |
| Pytest | ≥8.0.0 | Testing framework |

### 3.2 Development Environment

- **Platform**: Windows 11 (primary), Linux/macOS (future)
- **Package Manager**: uv with locked dependencies
- **Build System**: hatchling (PEP 621 compliant)

## 4. Robot Specification

### 4.1 Franka Emika Panda

**Base Model**: Franka Emika Panda from MuJoCo Menagerie 2026.12.10

**Degrees of Freedom**: 7 (arm) + 2 (gripper fingers)

**Joint Configuration**:
- Joint 1-7: Revolute joints (arm)
- Joint 8-9: Prismatic joints (gripper fingers)

**Actuators**:
- Actuator 1-7: Position control with internal gain/bias (arm joints)
- Actuator 8: Position control (gripper, shared between fingers via tendon)
- Type: MuJoCo general actuators (dyntype=0, gaintype=0, biastype=1)

**Control Architecture**:
- Mink IK solver outputs joint velocities satisfying Cartesian constraints
- Velocities integrated to position targets: `q_target = q_current + v_mink * dt`
- Position targets sent to actuators, which perform internal position tracking
- Gripper actuator directly commanded with desired finger separation

**Workspace**:
- Reach: ~855 mm from base
- Payload: 3 kg (not critical for empty tubes)

**Modifications**:
- Replace standard Panda hand with custom V-groove gripper
- Preserve original arm structure and actuators
- Maintain finger synchronization constraints (via original tendon)

### 4.2 Custom V-Groove Gripper

**Type**: Parallel-jaw gripper with synchronized fingers

**Fingertip Geometry**:
- 90-degree included V-groove design candidate for a provisional 13 mm tube body
- Vertex-to-axis depth: 9.192 mm; groove mouth: 18.385 mm
- Finger transverse envelope: 23.385 mm; axial pad height: 18 mm
- Grasp centre: 59 mm from tube body-bottom datum; nominal 7 mm cap-interface gap

**Actuation**:
- Synchronized fingers (the design preserves the existing Panda synchronization interface)
- Opening reference: opposing groove vertex-plane separation
- Design grasp opening: 18.385 mm; official showcase simulation maximum opening: 26 mm
- Symmetric travel from max to grasp opening: 3.808 mm per finger
- Force values remain tunable simulation estimates, not validated crush-safe limits

**Design Constraints**:
- Input rack uses a 27 mm simulation pitch for the validated pre-grasp sweep; output racks retain the 22 mm candidate pitch
- Nominal projected body clearance is 8.808 mm at input pitch and 3.808 mm at output pitch
- Full hand/adapter sweep and cap interference require CAD validation
- See `docs/design/gripper_design.md` and `docs/design/geometric_analysis.md`

**Status**: Dynamic pre-closure approach and stationary contact grasp validated in MuJoCo; stable pickup during lifting remains open. Physical fit is unverified.

## 5. Object Specification

### 5.1 BD Vacutainer 13×75mm Tubes

**Representative Reference**: BD Vacutainer catalog 367841, K2EDTA, nominal 13 × 75 mm family. The BD page identifies the product; capped envelope values use secondary family documentation pending a matching manufacturer drawing. See `docs/design/tube_design.md`.
- Body outer diameter: 13.0 mm
- Body length: 75.0 mm
- Cap outer diameter: 13.0 mm in the showcase simulation (authorized geometry simplification from the provisional 16.5 mm secondary reference)
- Overall capped length: 81.0 mm
- Cap height: ~6.0 mm (DERIVED: 81mm - 75mm)

**Physical Properties** (ASSUMED — require validation):
- Mass: 8.0 g (empty tube + cap)
- Moment of inertia: Computed from cylindrical model
- Material: Polypropylene body, rubber cap
- Density: Computed from mass and geometry

**Contact Properties** (ASSUMED):
- Static friction coefficient: 0.6 (plastic-plastic)
- Dynamic friction coefficient: 0.4
- Rolling friction: 0.001
- Restitution: 0.3

**Tube Categories** (simulated colors only):
1. **Lavender cap**: EDTA anticoagulant
2. **Light blue cap**: Sodium citrate
3. **Red cap**: No additive (serum)
4. **Green cap**: Lithium heparin

**Modeling**:
- Cap and body are separate collision geoms attached to one independent rigid body with one free joint
- Visual geometry distinguishes cap and body
- Collision geometry uses simplified cylinders
- Each tube is independent dynamic object

**Critical Constraint**: Tubes remain independent dynamic objects throughout manipulation. No artificial attachment, welding, or teleportation permitted.

## 6. Rack Specification

### 6.1 Input Rack

**Configuration**: 2 rows × 4 columns = 8 positions

**Purpose**: Holds mixed tubes requiring sorting

**Initial State**: 8 tubes in random category arrangement

### 6.2 Output Racks

**Configuration**: Four separate 1×4 racks (one per category)

**Purpose**: Destination for sorted tubes

**Initial State**: Empty

### 6.3 Rack Geometry

**Aperture**: Square 16 mm opening on 22 mm pitch (design candidate). Conservative inscribed radial clearance around the provisional 13 mm body is 1.5 mm. Composite collision comprises perimeter rails, inter-opening webs and separate support pads; no collision plate spans an aperture.

**Hole Depth**:
- Insertion depth: 40 mm (tube supported, cap visible) (TUNABLE)
- Bottom clearance: 5 mm
- Total hole depth: 45 mm (DERIVED)

**Hole Center Spacing**: 22 mm candidate. For the 13 mm showcase cap, nominal adjacent cap clearance is 9 mm; projected gripper-to-neighbor-body gap is 3.808 mm. These static calculations do not prove swept access.

Geometric calculations and assumptions are recorded in `docs/design/geometric_analysis.md`.

**Insertion Budget Candidate**: `0.5 mm + 40 mm * tan(1 deg) = 1.1982 mm`, versus 1.5 mm radial clearance, leaving 0.3018 mm arithmetic margin. This two-term budget uses assumptions and is not physically validated. The earlier 14 mm round-hole candidate fails the same budget.

**Rack Material**:
- Material: Rigid plastic or metal
- Color: Distinct from tubes for visual clarity

## 7. Environment Specification

### 7.1 Laboratory Table

**Dimensions** (TUNABLE):
- Length: 1200 mm
- Width: 800 mm
- Height: 750 mm (standard lab table)

**Material**:
- Surface: Low-friction laminate
- Static friction: 0.4 (ASSUMED)
- Dynamic friction: 0.3 (ASSUMED)

### 7.2 Layout

**Coordinate System**: Right-handed W at the Panda base mounting-plane centre, +X forward, +Y left, +Z up. Table, rack, hand and TCP datums are defined in `docs/design/coordinate_frames.md` and `configs/layout.yaml`. Rack locations remain provisional; reachability is a Phase 2 check.

**Component Positions** (TUNABLE):
- Input and output rack frame positions: defined provisionally in `configs/layout.yaml`
- Robot base: fixed at W origin; reachability remains a Phase 2 check

**Reachability Verification** (Phase 2):
- All rack positions within Panda workspace
- Collision-free trajectories available
- Comfortable joint configurations (avoid singularities)

### 7.3 Lighting and Rendering

- Ambient light for visibility
- Optional directional lights for shadows
- Camera viewpoint for recording episodes
- Deferred to Phase 2

## 8. Perception Specification

### 8.1 Ground Truth Perception (Version 1)

**Capability**: Perfect state information from simulator

**Tube State Information**:
- Position: 3D coordinates in world frame (meters)
- Orientation: Quaternion [w, x, y, z]
- Category: {LAVENDER, LIGHT_BLUE, RED, GREEN}
- Grasp state: Boolean (grasped / not grasped)

**Rack State Information**:
- Hole occupancy: Boolean per hole
- Tube ID in each occupied hole

**Robot State Information**:
- Joint positions: 7-DOF arm
- Joint velocities: 7-DOF arm
- End-effector pose: SE(3) transformation
- Gripper opening: Finger separation distance
- Contact forces: Gripper-tube contacts

**Interface**: Direct access to `mujoco.MjData` structure

### 8.2 Camera-Based Perception (Version 2 — Phase 8)

**Deferred to future phase**. Interface defined but not implemented.

**Planned Capability**:
- RGB camera observations
- Color-based tube classification
- Pose estimation from visual features
- Integration with existing control pipeline

## 9. Control Architecture

### 9.1 Control Hierarchy

**Level 1: Joint Control**
- Position control via MuJoCo general actuators
- Actuators perform internal position tracking with gain/bias
- Operates at simulation timestep frequency

**Level 2: Kinematic Control**
- Differential inverse kinematics (Mink)
- Cartesian velocity commands → joint velocities
- Velocity integration to position targets
- Trajectory execution with waypoint interpolation

**Level 3: Manipulation Primitives**
- Pick(tube_id): Grasp tube from current location
- Place(target_pose): Release tube at target
- Insert(rack_id, hole_id): Insert tube into rack hole
- Home(): Return to neutral configuration

**Level 4: Task Execution**
- State machine for sorting task
- Error detection and recovery
- Episode management

### 9.2 Inverse Kinematics

**Method**: Mink differential IK with QP solver

**End-Effector**: Site frame attached to gripper center

**Target Specification**: SE(3) pose [position(3), quaternion(4)]

**Constraints**:
- Joint limits
- Collision avoidance (future)
- Singularity avoidance

**Solver Parameters** (TUNABLE):
- Maximum iterations
- Convergence tolerance
- Step size

### 9.3 Gripper Control

**Actuation**: Position control of finger separation

**Commands**:
- Open(width): Set target opening width
- Close(force): Close until contact or force limit
- Hold(): Maintain current position

**Feedback**:
- Contact detection: Monitor gripper-tube contacts
- Grasp stability: Check contact forces
- Slip detection: Monitor relative motion (future)

**Parameters** (TUNABLE):
- Maximum closing force
- Grasp force threshold
- Opening/closing velocity

## 10. Manipulation Strategy

### 10.1 Pick Sequence

1. **Approach**: Move to pre-grasp pose above tube
2. **Descend**: Lower gripper to grasp height
3. **Grasp**: Close fingers until contact detected
4. **Verify**: Check grasp stability
5. **Lift**: Raise tube clear of rack
6. **Transport**: Move to destination

### 10.2 Place Sequence

1. **Approach**: Move to pre-insertion pose above target hole
2. **Align**: Orient tube vertically (±1°)
3. **Descend**: Lower tube toward hole
4. **Insert**: Guide tube into hole with force feedback
5. **Release**: Open gripper fingers
6. **Retract**: Withdraw gripper from rack

### 10.3 Error Recovery

**Grasp Failure**:
- Retry grasp with adjusted approach
- Maximum attempts: 3 (TUNABLE)
- Failure → skip tube, continue with next

**Insertion Failure**:
- Retry alignment and insertion
- Maximum attempts: 2 (TUNABLE)
- Failure → place tube in holding area

**Collision**:
- Emergency stop
- Assess situation
- Replan trajectory or abort

## 11. Task Specification

### 11.1 Sorting Task

**Objective**: Sort all tubes from input rack to correct output racks

**Success Criteria**:
- All tubes in correct destination rack
- No tubes dropped or misplaced
- No collisions causing simulation instability
- Completed within timeout

**Task Parameters** (TUNABLE):
- Maximum episode time: 300 seconds
- Tube count: 8 (fills input rack)
- Category distribution: 2 tubes per category

### 11.2 Episode Structure

1. **Reset**: Initialize scene with randomized tube arrangement
2. **Perception**: Identify tube positions and categories
3. **Planning**: Determine sorting sequence
4. **Execution**: Pick and place each tube
5. **Verification**: Check task completion
6. **Logging**: Record performance metrics

### 11.3 State Machine

**States**:
- IDLE: Awaiting task start
- OBSERVE: Scan environment and plan
- APPROACH_TUBE: Navigate to target tube
- GRASP_TUBE: Execute grasp sequence
- TRANSPORT: Move grasped tube
- INSERT_TUBE: Place tube in destination
- VERIFY: Check insertion success
- COMPLETE: All tubes sorted
- ERROR: Recoverable failure state
- FAILED: Unrecoverable failure, abort episode

**Transitions**: Defined by success/failure of manipulation primitives

## 12. Simulation Parameters

### 12.1 Physics Configuration

**Timestep**: 0.002 seconds (500 Hz) (TUNABLE)

**Solver**:
- Integrator: Implicit (configured choice, MuJoCo default is Euler)
- Iterations: 50 (TUNABLE)
- Tolerance: 1e-6 (TUNABLE)

**Contact Model**:
- Soft contacts with pyramidal friction cone
- Friction parameters: sliding, torsional, and rolling coefficients; sliding friction applies along both tangent directions for condim=3
- Contact compliance: solimp/solref control contact penetration and damping
- Static friction emerges from solver convergence, not separate parameter
- Contact pair generation: Dynamic
- Condim: 3 (friction in both tangent directions)

**Gravity**: [0, 0, -9.81] m/s²

### 12.2 Numerical Stability

**Guidelines**:
- Avoid excessive contact stiffness
- Use appropriate damping on joints
- Limit actuator forces to realistic values
- Monitor for interpenetration or instability
- Tune solver iterations if needed

## 13. Evaluation Specification

### 13.1 Performance Metrics

**Primary Metrics**:
- **Success rate**: Fraction of tubes correctly sorted
- **Completion time**: Time to sort all tubes (successful episodes)
- **Grasp success rate**: Fraction of grasp attempts succeeding
- **Insertion success rate**: Fraction of insertion attempts succeeding

**Secondary Metrics**:
- Drop rate: Tubes lost during manipulation
- Collision count: Unintended collisions
- Recovery attempts: Error recoveries per episode
- Joint effort: RMS torques across episode

### 13.2 Benchmark Protocol

**Episodes**: 100 episodes with randomized initial configurations

**Randomization**:
- Tube positions within rack holes (small perturbations)
- Tube orientations (vertical ±5°)
- Category arrangement (uniform distribution)

**Reporting**:
- Mean and standard deviation for each metric
- Distribution plots for completion time
- Failure mode analysis
- Comparison to baseline performance

### 13.3 Baseline Performance Targets

**Target Performance** (to be validated in Phase 7):
- Success rate: >95%
- Average completion time: <120 seconds
- Grasp success: >98%
- Insertion success: >95%

**Note**: Targets are aspirational. Actual achievable performance determined empirically.

## 14. Software Architecture

### 14.1 Module Organization

```
tubesim/
├── config.py              # Configuration loading
├── model/                 # Scene construction
│   ├── scene_builder.py   # Assemble complete scene
│   ├── geometry.py        # Geometric calculations
│   ├── rack_builder.py    # Rack model generation
│   ├── tube_builder.py    # Tube model generation
│   └── model_ids.py       # Body/geom ID management
├── simulation/            # Runtime management
│   ├── runtime.py         # Simulation stepping and control
│   ├── reset.py           # Episode initialization
│   └── viewer.py          # Visualization
├── robot/                 # Robot control
│   ├── panda.py           # Panda-specific configuration
│   ├── kinematics.py      # FK/IK utilities
│   ├── arm_controller.py  # Joint control
│   └── robot_state.py     # State queries
├── gripper/               # Gripper control
│   ├── controller.py      # Actuation commands
│   ├── contact_monitor.py # Contact detection
│   └── grasp_monitor.py   # Grasp stability
├── planning/              # Motion planning
│   ├── ik.py              # Mink integration
│   ├── trajectory.py      # Path generation
│   └── collision.py       # Collision checking (future)
├── manipulation/          # High-level primitives
│   ├── pick_place.py      # Pick and place logic
│   ├── insertion.py       # Rack insertion control
│   └── verification.py    # Action verification
├── perception/            # State observation
│   ├── interface.py       # Abstract perception API
│   ├── ground_truth.py    # Direct state access (V1)
│   ├── camera.py          # Camera-based (V2, future)
│   └── color_classifier.py # Tube classification (V2)
├── tasks/                 # Task management
│   ├── state_machine.py   # Task state machine
│   ├── sorter.py          # Sorting logic
│   ├── scheduler.py       # Action sequencing
│   └── failures.py        # Error handling
├── evaluation/            # Benchmarking
│   ├── episode_runner.py  # Episode execution
│   ├── episode_logger.py  # Data recording
│   ├── metrics.py         # Metric computation
│   └── benchmark.py       # Benchmark orchestration
└── utils/                 # Shared utilities
    ├── logging.py         # Logging configuration
    └── validation.py      # Input validation
```

### 14.2 Configuration System

**Format**: YAML files in `configs/`

**Loading**: Centralized through `tubesim.config` module

**Validation**: **Planned, not implemented**. Configuration is currently loaded as YAML mappings without Pydantic schema models.

**Hot-Reloading**: Not supported (reload requires scene rebuild)

### 14.3 Data Flow

1. **Initialization**: Load configs → Build scene → Compile model
2. **Episode Start**: Reset environment → Randomize tubes → Initialize state machine
3. **Control Loop**: Observe → Plan → Execute → Verify → Log
4. **Episode End**: Compute metrics → Save results → Reset for next episode

## 15. Testing Strategy

### 15.1 Test Categories

**Smoke Tests** (Phase 1):
- Dependency compatibility
- Panda model loading
- MjSpec compilation
- Mink initialization

**Unit Tests** (Phase 2+):
- Geometric calculations
- Configuration loading
- Coordinate transformations
- Grasp stability checks

**Integration Tests** (Phase 3+):
- IK solver integration
- Trajectory execution
- Contact detection
- Full manipulation primitives

**Physics Validation Tests** (Phase 2+):
- Gravity verification
- Contact dynamics
- Friction behavior
- Energy conservation

**System Tests** (Phase 6+):
- Complete sorting episodes
- Error recovery sequences
- Edge cases and failure modes

**Benchmark Tests** (Phase 7):
- Performance metrics
- Statistical analysis
- Regression testing

### 15.2 Test Execution

- Run via pytest
- Automated in CI pipeline (future)
- Required before phase completion
- Results logged and versioned

## 16. Documentation Requirements

### 16.1 Code Documentation

- Docstrings for all public functions (Google style)
- Type hints for all function signatures
- Inline comments for complex logic
- README files in each module directory

### 16.2 Design Documentation

- System architecture overview
- Detailed subsystem designs
- Interface specifications
- Geometric analysis and calculations
- Decision rationale and tradeoffs

### 16.3 User Documentation

- Installation guide
- Usage examples
- Configuration reference
- Troubleshooting guide
- API reference (auto-generated)

## 17. Limitations and Assumptions

See `docs/limitations.md` for comprehensive list.

**Key Limitations**:
- Empty tubes only (no liquid dynamics)
- Ground truth perception (no vision uncertainty)
- Single manipulator (no multi-arm coordination)
- Simplified tube geometry (no detailed closure mechanism)
- Assumes perfect robot model (no calibration errors)

**Key Assumptions**:
- Tube mass and inertia values are estimates
- Friction coefficients are typical values
- Control gains require empirical tuning
- Output rack pitch candidate: 22 mm; input simulation override: 27 mm. Physical rack compatibility remains unvalidated; see `docs/design/rack_design.md`

## 18. Future Extensions

**Phase 8**: Camera-based perception with color classification

**Post-Phase 9**:
- Filled tubes with liquid sloshing
- Multiple simultaneous tubes
- Deformable tube models
- Learning-based control
- Multi-arm coordination
- Real-world robot deployment

## 19. References

- **MuJoCo Documentation**: https://mujoco.readthedocs.io/
- **MuJoCo Menagerie**: https://github.com/google-deepmind/mujoco_menagerie
- **Mink Documentation**: https://github.com/kevinzakka/mink
- **Franka Emika Panda**: Technical specifications
- **BD Vacutainer**: Product specifications

## 20. Version History

| Version | Date | Changes |
|---------|------|---------|
| 1.0 | 2026-12-30 | Initial specification (Phase 0 complete) |

---

**Approval Status**: Phase 0 — Specification complete, awaiting implementation phases

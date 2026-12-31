# LabArm Software Interfaces

**Component contracts and API specifications**

---

## 1. Overview

This document defines the interfaces between major software components in LabArm. Each interface specifies responsibilities, inputs, outputs, data formats, state requirements, and failure behavior.

### Interface Design Principles

- **Explicit Dependencies**: Pass state through function parameters, not global variables
- **Type Safety**: All public functions use type hints
- **Clear Contracts**: Document preconditions, postconditions, and invariants
- **Fail Fast**: Validate inputs at module boundaries
- **Stateless Where Possible**: Prefer pure functions to stateful objects

---

## 2. Configuration System

### 2.1 Configuration Loader

**Module**: `tubesim.config`

**Responsibility**: Load and validate YAML configuration files, provide typed access to parameters

**Functions**:

```python
def load_config(config_path: Path) -> Dict[str, Any]:
    """Load configuration from YAML file.

    Args:
        config_path: Absolute path to YAML configuration file

    Returns:
        Parsed configuration as nested dictionary

    Raises:
        FileNotFoundError: Config file does not exist
        yaml.YAMLError: Invalid YAML syntax
        ValidationError: Configuration fails schema validation
    """
```

```python
def get_simulation_config() -> SimulationConfig:
    """Load and validate simulation configuration.

    Returns:
        Pydantic model with validated simulation parameters

    Raises:
        ValidationError: Configuration invalid or missing required fields
    """
```

**Data Formats**:
- Input: YAML files with inline documentation
- Output: Pydantic models with validated types
- Units: SI (meters, kilograms, seconds, radians)

**State Mutation**: READ-ONLY (caches loaded configs)

**Dependencies**: None (root module)

---

## 3. Model Construction

### 3.1 Scene Builder

**Module**: `tubesim.model.scene_builder`

**Responsibility**: Assemble complete MuJoCo scene from components (Panda, gripper, tubes, racks, table)

**Functions**:

```python
def build_scene(
    sim_config: SimulationConfig,
    robot_config: RobotConfig,
    gripper_config: GripperConfig,
    tube_config: TubeConfig,
    rack_config: RackConfig,
    layout_config: LayoutConfig
) -> mujoco.MjModel:
    """Build complete MuJoCo scene.

    Args:
        sim_config: Physics and solver parameters
        robot_config: Panda configuration
        gripper_config: Custom gripper geometry
        tube_config: Tube dimensions and properties
        rack_config: Rack dimensions and spacing
        layout_config: Environment layout

    Returns:
        Compiled MuJoCo model ready for simulation

    Raises:
        RuntimeError: Model compilation failed
        ValueError: Invalid configuration parameters
    """
```

**Data Formats**:
- Input: Pydantic configuration objects
- Output: `mujoco.MjModel` compiled model
- Intermediate: `mujoco.MjSpec` for programmatic construction

**State Mutation**: Creates new model (no external state modified)

**Dependencies**:
- MuJoCo Menagerie (Panda model)
- Geometry module (geometric calculations)
- Tube builder, rack builder (component generation)

---

### 3.2 Geometry Utilities

**Module**: `tubesim.model.geometry`

**Responsibility**: Geometric calculations for model construction

**Functions**:

```python
def compute_cylinder_inertia(
    mass: float,
    radius: float,
    length: float
) -> np.ndarray:
    """Compute moment of inertia for solid cylinder.

    Args:
        mass: Mass in kg
        radius: Radius in meters
        length: Length in meters

    Returns:
        Inertia tensor as (3,3) array in body frame [Ixx, Iyy, Izz, Ixy, Ixz, Iyz]
    """
```

```python
def pose_to_xyzquat(pose: np.ndarray) -> Tuple[np.ndarray, np.ndarray]:
    """Convert SE(3) pose matrix to position and quaternion.

    Args:
        pose: 4x4 homogeneous transformation matrix

    Returns:
        position: (3,) array [x, y, z] in meters
        quaternion: (4,) array [w, x, y, z]
    """
```

**Data Formats**:
- Poses: 4×4 homogeneous matrices or [pos(3), quat(4)]
- Positions: (3,) arrays in meters
- Orientations: (4,) quaternion arrays [w, x, y, z]
- Inertia: (6,) arrays [Ixx, Iyy, Izz, Ixy, Ixz, Iyz]

**State Mutation**: PURE FUNCTIONS (no state)

**Dependencies**: NumPy, SciPy (spatial transformations)

---

## 4. Simulation Runtime

### 4.1 Simulation Manager

**Module**: `tubesim.simulation.runtime`

**Responsibility**: Manage simulation stepping, control injection, and time synchronization

**Functions**:

```python
def step(
    model: mujoco.MjModel,
    data: mujoco.MjData,
    control: Optional[np.ndarray] = None
) -> None:
    """Execute one simulation step with optional control.

    Args:
        model: MuJoCo model
        data: MuJoCo data (modified in-place)
        control: Joint torques as (nv,) array, or None for passive

    Side Effects:
        Modifies data.qpos, data.qvel, data.time, etc.
    """
```

**Data Formats**:
- Control: (nv,) array of joint torques in N⋅m
- State: Stored in `mujoco.MjData` structure
- Time: Simulation time in seconds

**Required MuJoCo State**: Valid compiled model and initialized data

**State Mutation**: MODIFIES `mjData` in-place

**Dependencies**: MuJoCo

---

### 4.2 Episode Reset

**Module**: `tubesim.simulation.reset`

**Responsibility**: Initialize and randomize scene for new episodes

**Functions**:

```python
def reset_episode(
    model: mujoco.MjModel,
    data: mujoco.MjData,
    tube_positions: Optional[List[TubePosition]] = None,
    seed: Optional[int] = None
) -> EpisodeState:
    """Reset environment for new episode.

    Args:
        model: MuJoCo model
        data: MuJoCo data to reset
        tube_positions: Specific tube positions, or None for random
        seed: Random seed for reproducibility

    Returns:
        Initial episode state with tube IDs, positions, categories

    Side Effects:
        Resets data to initial configuration
        Randomizes tube arrangement if positions not specified
    """
```

**Data Formats**:
- TubePosition: {tube_id, rack_id, hole_id, category}
- EpisodeState: Initial state metadata

**State Mutation**: RESETS `mjData` to initial conditions

**Dependencies**: Model builder, randomization utilities

---

## 5. Robot Control

### 5.1 Robot State and Forward Kinematics

**Module**: `tubesim.robot.robot_state`

**Responsibility**: Read the seven Panda arm joints and configured TCP site from compiled MuJoCo state.

`read_arm_state(model, data, site_name="labarm_tcp")` returns seven joint positions and velocities plus TCP position and rotation in world coordinates. It reads qpos/DOF addresses from the compiled model rather than assuming `nq`, `nv`, and `nu` are equal. It calls `mj_forward` to refresh derived site values.

**Dependencies**: MuJoCo (uses `data.site_xpos` and `data.site_xmat`)

---

### 5.2 Inverse Kinematics

**Module**: `tubesim.planning.ik`

**Responsibility**: Compute one live-state differential IK step for the world-frame TCP target using Mink 1.5.

`DifferentialIK.step(data, target_world, posture_target=None)` constructs a Mink `Configuration` from current full `data.qpos`, applies a site `FrameTask`, compiled joint limits, named arm velocity limits, and a `DofFreezingTask` for every non-arm DOF. It integrates the full tangent velocity for one timestep and extracts only the seven arm position targets.

The target is an absolute world-frame Mink `SE3`. QP failure, invalid state, or non-finite output raises an error and stops the motion.

**Dependencies**: Mink, DAQP (configured QP solver; quadprog fallback), MuJoCo

---

### 5.3 Joint Controller

**Module**: `tubesim.robot.arm_controller`

**Responsibility**: Integrate Mink velocity commands and write targets only to the original seven Panda arm position actuators.

**Functions**:

```python
def integrate_velocity_command(
    q_current: np.ndarray,
    v_command: np.ndarray,
    dt: float
) -> np.ndarray:
    """Integrate joint velocities to position targets.

    Args:
        q_current: Current joint positions (7,) in radians
        v_command: Commanded joint velocities (7,) in rad/s (from Mink)
        dt: Time step in seconds

    Returns:
        Target joint positions (7,) for actuators: q_current + v_command * dt
    """
```

```python
def set_actuator_position_targets(
    model: mujoco.MjModel,
    data: mujoco.MjData,
    q_target: np.ndarray
) -> None:
    """Set position targets for arm actuators.

    Args:
        model: MuJoCo model
        data: MuJoCo data
        q_target: Target joint positions (7,) in radians

    Side Effects:
        Maps arm joints to actuators from compiled joint transmissions and sets
        those `data.ctrl` entries. The original tendon actuator remains untouched.
    """
```

```python
def compute_pd_control(
    q_desired: np.ndarray,
    q_current: np.ndarray,
    qd_current: np.ndarray,
    kp: np.ndarray,
    kd: np.ndarray
) -> np.ndarray:
    """[DEPRECATED - Panda uses internal position control, not external PD]

    Compute PD control torques for external torque control.

    Args:
        q_desired: Target joint positions (7,) in radians
        q_current: Current joint positions (7,) in radians
        qd_current: Current joint velocities (7,) in rad/s
        kp: Proportional gains (7,) in N⋅m/rad
        kd: Derivative gains (7,) in N⋅m⋅s/rad

    Returns:
        Joint torques (7,) in N⋅m
    """
```

**Data Formats**:
- Positions: (7,) arrays in radians
- Velocities: (7,) arrays in rad/s
- Gains: (7,) arrays (per-joint)
- Torques: (7,) arrays in N⋅m

**State Mutation**: PURE FUNCTION (no state)

**Dependencies**: NumPy

---

### 5.4 Phase 3 Motion Trajectory

The `tube_00` demonstration uses a joint-space minimum-jerk reference from home to the configured approach joint waypoint. Each sampled joint reference is evaluated with MuJoCo forward kinematics, and the resulting TCP pose becomes the world-frame target for the live-state Mink step. The return uses the same joint-space path in reverse. Cartesian interpolation is available as a helper but is not used by this demonstration.

---

The compiled Phase 2 scene has `nu=8` and `nv=57`: actuator 8 drives the original gripper tendon, while tube free joints contribute additional velocity coordinates. Never use `nv` as actuator count or write a full velocity vector directly to `data.ctrl`.

## 6. Gripper Control

### 6.1 Gripper Controller

**Module**: `tubesim.gripper.controller`

**Responsibility**: Convert the configured V-vertex-plane opening to synchronized
finger-joint position and command the original Panda tendon actuator (`actuator8`).

**Functions**:

```python
def set_gripper_position(
    model: mujoco.MjModel,
    data: mujoco.MjData,
    configs: dict[str, dict[str, Any]],
    target_width: float
) -> None:
    """Command gripper to target opening width.

    Args:
        model: MuJoCo model
        data: MuJoCo data
        configs: Loaded project configuration
        target_width: Desired finger separation in meters

    Side Effects:
        Sets only data.ctrl[actuator8]; arm actuator targets are unchanged

    Raises:
        ValueError: target_width outside configured or compiled gripper limits
    """
```

**Data Formats**:
- target_width: float in meters (distance between opposing V vertex planes)
- Control: Written to `data.ctrl[actuator8]`

**Required MuJoCo State**: Valid model and data

**State Mutation**: MODIFIES `data.ctrl[actuator8]`

**Dependencies**: MuJoCo, gripper configuration

---

### 6.2 Contact Monitor

**Module**: `tubesim.gripper.contact_monitor`

**Responsibility**: Detect and report gripper-tube contacts

**Functions**:

```python
def get_gripper_contacts(
    model: mujoco.MjModel,
    data: mujoco.MjData,
    tube_geom_ids: tuple[int, ...] | list[int]
) -> tuple[GripperContact, ...]:
    """Query active gripper-tube contacts.

    Args:
        model: MuJoCo model
        data: MuJoCo data with valid contacts
        tube_geom_ids: Geom IDs of tube collision geometries

    Returns:
        Immutable records for active finger-to-tube contacts, including
        finger_name, finger_geom, tube_geom, position, distance, and
        normal_force in newtons

    Required State:
        mj_step or mj_forward must have been called (contacts computed)
    """
```

**Data Formats**:
- GripperContact: {finger_name, finger_geom, tube_geom, position(3), distance, normal_force}
- Distance: MuJoCo contact distance in meters (negative means penetration)
- Normal force: Magnitude in Newtons from MuJoCo contact wrench

**Required MuJoCo State**: `data.contact` populated (after `mj_step` or `mj_forward`)

**State Mutation**: READ-ONLY

**Dependencies**: MuJoCo

---

### 6.3 Grasp Monitor

**Module**: `tubesim.gripper.grasp_monitor`

**Responsibility**: Validate grasp stability

**Functions**:

```python
def is_grasp_stable(
    model: mujoco.MjModel,
    data: mujoco.MjData,
    tube_body_id: int,
    min_contacts: int = 2,
    min_force: float = 0.10
) -> bool:
    """Check if tube is stably grasped.

    Args:
        model: MuJoCo model
        data: MuJoCo data
        tube_body_id: Body ID of grasped tube
        min_contacts: Minimum contact count for stability
        min_force: Minimum contact force in Newtons

    Returns:
        True if grasp meets stability criteria, False otherwise
    """
```

**Data Formats**:
- tube_body_id: int (MuJoCo body ID)
- Thresholds: Configured values (count, force in N)
- Output: Boolean

**Required MuJoCo State**: Valid contact data

**State Mutation**: READ-ONLY

**Dependencies**: Contact monitor, MuJoCo

---

## 7. Perception

### 7.1 Perception Interface (Abstract)

**Module**: `tubesim.perception.interface`

**Responsibility**: Define abstract perception API for ground truth and camera implementations

**Functions**:

```python
class PerceptionInterface(ABC):
    @abstractmethod
    def get_tube_poses(self) -> Dict[int, np.ndarray]:
        """Get poses of all tubes.

        Returns:
            Dictionary mapping tube_id -> pose(7) [pos(3), quat(4)]
        """
        pass

    @abstractmethod
    def get_tube_categories(self) -> Dict[int, TubeCategory]:
        """Get categories of all tubes.

        Returns:
            Dictionary mapping tube_id -> category enum
        """
        pass

    @abstractmethod
    def get_rack_occupancy(self, rack_id: int) -> List[Optional[int]]:
        """Get tube IDs in rack holes.

        Args:
            rack_id: Rack identifier

        Returns:
            List of tube IDs (or None for empty holes), indexed by hole number
        """
        pass
```

**Data Formats**:
- Poses: (7,) arrays [position(3) meters, quaternion(4)]
- Categories: TubeCategory enum {LAVENDER, LIGHT_BLUE, RED, GREEN}
- Occupancy: List[Optional[int]] (tube IDs or None)

**State Mutation**: Implementation-dependent (see concrete classes)

**Dependencies**: None (interface only)

---

### 7.2 Ground Truth Perception

**Module**: `tubesim.perception.ground_truth`

**Responsibility**: Provide perfect state information from simulator

**Functions**:

```python
class GroundTruthPerception(PerceptionInterface):
    def __init__(self, model: mujoco.MjModel, data: mujoco.MjData):
        """Initialize ground truth perception.

        Args:
            model: MuJoCo model
            data: MuJoCo data (accessed for each query)
        """

    def get_tube_poses(self) -> Dict[int, np.ndarray]:
        """Get exact tube poses from simulation state.

        Returns:
            Dictionary mapping tube_id -> pose(7) [pos(3), quat(4)]

        Required State:
            data.xpos, data.xquat must be valid (after mj_forward/mj_step)
        """
```

**Data Formats**: Same as interface

**Required MuJoCo State**: `data.xpos`, `data.xquat` valid (after kinematics update)

**State Mutation**: READ-ONLY

**Failure Behavior**:
- Raises `ValueError` if body ID not found
- Raises `RuntimeError` if mjData uninitialized

**Dependencies**: MuJoCo, tube body ID registry

---

### 7.3 Camera Perception (Future — Phase 8)

**Module**: `tubesim.perception.camera`

**Responsibility**: Detect and localize tubes from RGB camera images

**Interface**: Implements `PerceptionInterface`

**Additional Functions**:

```python
class CameraPerception(PerceptionInterface):
    def __init__(self, model: mujoco.MjModel, data: mujoco.MjData, camera_config: CameraConfig):
        """Initialize camera-based perception."""

    def capture_image(self) -> np.ndarray:
        """Render RGB image from camera.

        Returns:
            RGB image as (height, width, 3) uint8 array
        """

    def detect_tubes(self, image: np.ndarray) -> List[TubeDetection]:
        """Detect tubes in image.

        Args:
            image: RGB image (height, width, 3)

        Returns:
            List of TubeDetection with bounding boxes, poses, categories
        """
```

**Data Formats**:
- Images: (H, W, 3) uint8 arrays
- TubeDetection: {tube_id, bbox, pose_estimate, category, confidence}

**Required MuJoCo State**: Valid rendering context

**State Mutation**: May modify rendering state temporarily

**Failure Behavior**:
- Returns empty list if no tubes detected
- Raises `RuntimeError` if rendering fails
- May return incorrect poses (vision uncertainty)

**Dependencies**: MuJoCo rendering, OpenCV (future), classification model

---

## 8. Manipulation Primitives

### 8.1 Pick-Place Controller

**Module**: `tubesim.manipulation.pick_place`

**Responsibility**: High-level pick and place operations

**Functions**:

```python
def pick_tube(
    model: mujoco.MjModel,
    data: mujoco.MjData,
    tube_id: int,
    tube_pose: np.ndarray,
    trajectory_generator: TrajectoryGenerator,
    gripper_controller: GripperController
) -> PickResult:
    """Pick tube from current location.

    Args:
        model: MuJoCo model
        data: MuJoCo data
        tube_id: Tube identifier
        tube_pose: Current tube pose (7,) [pos(3), quat(4)]
        trajectory_generator: Trajectory planning interface
        gripper_controller: Gripper control interface

    Returns:
        PickResult with success status, grasp quality, execution time

    Side Effects:
        Modifies data through simulation steps

    Raises:
        ManipulationError: Grasp failed after max attempts
    """
```

```python
def place_tube(
    model: mujoco.MjModel,
    data: mujoco.MjData,
    target_pose: np.ndarray,
    trajectory_generator: TrajectoryGenerator,
    gripper_controller: GripperController
) -> PlaceResult:
    """Place tube at target location.

    Args:
        model: MuJoCo model
        data: MuJoCo data
        target_pose: Desired tube pose (7,) [pos(3), quat(4)]
        trajectory_generator: Trajectory planning interface
        gripper_controller: Gripper control interface

    Returns:
        PlaceResult with success status, placement error, execution time
    """
```

**Data Formats**:
- Poses: (7,) arrays [position(3), quaternion(4)]
- Results: Dataclasses with {success: bool, ...}

**Required MuJoCo State**: Valid model and data

**State Mutation**: MODIFIES data through simulation execution

**Failure Behavior**:
- Returns PickResult(success=False) on grasp failure
- Returns PlaceResult(success=False) on placement failure
- Raises ManipulationError on unrecoverable errors

**Dependencies**: IK solver, trajectory generator, gripper controller, grasp monitor

---

### 8.2 Insertion Controller

**Module**: `tubesim.manipulation.insertion`

**Responsibility**: Guide tube into rack hole with force feedback

**Functions**:

```python
def insert_tube(
    model: mujoco.MjModel,
    data: mujoco.MjData,
    rack_id: int,
    hole_id: int,
    max_force: float = 5.0,
    max_attempts: int = 2
) -> InsertionResult:
    """Insert held tube into rack hole.

    Args:
        model: MuJoCo model
        data: MuJoCo data (tube must be grasped)
        rack_id: Target rack identifier
        hole_id: Target hole index (0-based)
        max_force: Maximum insertion force in Newtons
        max_attempts: Retry attempts on alignment failure

    Returns:
        InsertionResult with success, insertion_depth, alignment_error

    Preconditions:
        Tube must be grasped by gripper

    Side Effects:
        Modifies data through simulation
        May release gripper on success

    Failure Modes:
        - Alignment error too large
        - Excessive force detected
        - Tube slips from grasp
    """
```

**Data Formats**:
- rack_id, hole_id: int identifiers
- Forces: Newtons
- Results: InsertionResult dataclass

**Required MuJoCo State**: Tube grasped, valid simulation state

**State Mutation**: MODIFIES data, may release gripper

**Failure Behavior**:
- Returns InsertionResult(success=False, reason=...) on failure
- Never raises exceptions (graceful degradation)

**Dependencies**: Contact monitor, gripper controller, force sensing

---

## 9. Task Management

### 9.1 State Machine

**Module**: `tubesim.tasks.state_machine`

**Responsibility**: Manage sorting task states and transitions

**States**:
- IDLE, OBSERVE, APPROACH_TUBE, GRASP_TUBE, TRANSPORT, INSERT_TUBE, VERIFY, COMPLETE, ERROR, FAILED

**Functions**:

```python
class SortingStateMachine:
    def __init__(self, config: TaskConfig):
        """Initialize state machine with task configuration."""

    def step(
        self,
        model: mujoco.MjModel,
        data: mujoco.MjData,
        perception: PerceptionInterface,
        controllers: ControllerBundle
    ) -> StateTransition:
        """Execute one state machine step.

        Args:
            model: MuJoCo model
            data: MuJoCo data
            perception: Perception interface
            controllers: Bundle of manipulation controllers

        Returns:
            StateTransition with new state, action taken, success status

        Side Effects:
            Modifies data through controller execution
            Updates internal state
        """
```

**Data Formats**:
- StateTransition: {prev_state, next_state, action, success, metadata}
- States: Enum values

**State Mutation**: MODIFIES internal state machine state and mjData

**Failure Behavior**:
- Transitions to ERROR state on recoverable failures
- Transitions to FAILED state on unrecoverable failures
- Never raises exceptions during normal operation

**Dependencies**: Perception, manipulation controllers, scheduler

---

## 10. Evaluation

### 10.1 Episode Runner

**Module**: `tubesim.evaluation.episode_runner`

**Responsibility**: Execute complete sorting episodes

**Functions**:

```python
def run_episode(
    model: mujoco.MjModel,
    config: TaskConfig,
    seed: Optional[int] = None
) -> EpisodeResult:
    """Run one sorting episode.

    Args:
        model: MuJoCo model
        config: Task configuration
        seed: Random seed for reproducibility

    Returns:
        EpisodeResult with metrics, success status, trajectory log

    Side Effects:
        Creates new mjData, runs simulation
        Logs episode data to configured output
    """
```

**Data Formats**:
- EpisodeResult: {success, completion_time, tubes_sorted, failures, trajectory}
- Trajectory: Time series of states and actions

**State Mutation**: Creates and destroys mjData, writes log files

**Failure Behavior**:
- Always returns EpisodeResult (success=False on failure)
- Logs all errors and exceptions
- Cleans up resources on exit

**Dependencies**: State machine, perception, controllers, logger

---

### 10.2 Metrics Computer

**Module**: `tubesim.evaluation.metrics`

**Responsibility**: Compute performance metrics from episode results

**Functions**:

```python
def compute_metrics(episodes: List[EpisodeResult]) -> BenchmarkMetrics:
    """Compute aggregate metrics from episode results.

    Args:
        episodes: List of episode results

    Returns:
        BenchmarkMetrics with success rate, mean/std times, distributions
    """
```

**Data Formats**:
- BenchmarkMetrics: {success_rate, mean_time, std_time, grasp_success, ...}
- Statistical distributions

**State Mutation**: PURE FUNCTION (no external state)

**Failure Behavior**:
- Raises ValueError if episodes list empty
- Handles incomplete episodes gracefully

**Dependencies**: NumPy, SciPy (statistics)

---

## 11. Data Type Definitions

### Common Types

```python
# Spatial types
Position = np.ndarray  # (3,) in meters
Quaternion = np.ndarray  # (4,) [w, x, y, z]
Pose = np.ndarray  # (7,) [position(3), quaternion(4)]

# Robot types
JointPositions = np.ndarray  # (7,) in radians
JointVelocities = np.ndarray  # (7,) in rad/s
JointTorques = np.ndarray  # (7,) in N⋅m

# Tube types
class TubeCategory(Enum):
    LAVENDER = "lavender"
    LIGHT_BLUE = "light_blue"
    RED = "red"
    GREEN = "green"

@dataclass
class TubeState:
    tube_id: int
    pose: Pose
    category: TubeCategory
    grasped: bool

# Result types
@dataclass
class PickResult:
    success: bool
    grasp_quality: float
    execution_time: float
    failure_reason: Optional[str] = None

@dataclass
class InsertionResult:
    success: bool
    insertion_depth: float
    alignment_error: float
    failure_reason: Optional[str] = None

@dataclass
class EpisodeResult:
    success: bool
    completion_time: float
    tubes_sorted: int
    grasp_attempts: int
    insertion_attempts: int
    failures: List[str]
    trajectory: Optional[Dict] = None
```

---

## 12. Error Handling Conventions

### Exception Hierarchy

```python
class LabArmError(Exception):
    """Base exception for LabArm project."""

class ConfigurationError(LabArmError):
    """Invalid configuration parameter."""

class ModelBuildError(LabArmError):
    """MuJoCo model construction failed."""

class KinematicsError(LabArmError):
    """IK solver or FK computation failed."""

class ManipulationError(LabArmError):
    """Manipulation primitive failed unrecoverably."""

class PerceptionError(LabArmError):
    """Perception system failure."""
```

### Error Handling Strategy

- **Configuration loading**: Fail fast with `ConfigurationError`
- **Model construction**: Fail fast with `ModelBuildError`
- **IK solving**: Return `None` on failure (expected in some cases)
- **Manipulation**: Return Result objects with success=False (graceful degradation)
- **Task execution**: Catch all exceptions, log, return episode result with failure status

---

## 13. Interface Validation

Each interface will be validated through:
1. Unit tests exercising normal operation
2. Edge case tests for boundary conditions
3. Failure mode tests ensuring proper error handling
4. Integration tests verifying component composition
5. Type checking with mypy

---

**Version**: 1.0
**Last Updated**: December 30, 2026
**Status**: Phase 0 — Interface definitions complete, implementations pending

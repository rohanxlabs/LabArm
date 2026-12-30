# LabArm — Agent Development Guidelines

This document defines the development rules and constraints for AI coding agents working on the LabArm project.

## Project Overview

**LabArm** is a simulation-only robotics project that implements automated sorting of healthcare blood collection tubes using a Franka Panda manipulator with custom V-groove gripper fingertips in MuJoCo physics simulation.

## Core Engineering Integrity Rules

### 1. Phase-Based Development

**Implement only the currently authorized development phase.**

The project follows a strict phase-gate process (P0-P9). Each phase has measurable completion criteria that must be satisfied before proceeding to the next phase.

Do not implement features from future phases until the current phase is complete and approved.

Current phase status is tracked in `docs/progress.md`.

### 2. Plan Before Implementation

**Explain the implementation plan before making changes.**

For any non-trivial implementation task:
1. Read and understand the relevant specification documents
2. Identify the files to create or modify
3. Present the implementation approach
4. Wait for explicit approval before proceeding

For simple bug fixes or documentation updates, proceed directly but explain the change in the commit message.

### 3. Dependency Management

**Do not modify pinned dependencies without approval.**

All dependencies are explicitly pinned in `pyproject.toml` for reproducibility. The `uv.lock` file must be regenerated after any dependency change.

Dependency changes require:
- Technical justification
- Compatibility verification
- Update to documentation
- Explicit approval

### 4. Physical Realism Constraint

**Do not artificially attach or teleport manipulated objects.**

The tubes must remain independent dynamic objects throughout manipulation. Legitimate contact forces and friction provide the only connection between gripper and tube.

Forbidden techniques:
- Equality constraints welding tube to gripper
- Kinematic attachment during grasp
- Teleporting tube position to follow gripper
- Disabling tube dynamics during manipulation

Allowed techniques:
- Contact forces and friction
- Proper grasp force control
- Physics-based insertion
- Panda finger synchronization constraints (part of original model)

### 5. Configuration-Driven Parameters

**Keep all physical parameters configurable and documented.**

No magic numbers in implementation code. All physical quantities must be:
- Defined in YAML configuration files under `configs/`
- Documented with units (SI preferred)
- Marked with provenance: VERIFIED, ASSUMED, TUNABLE, or DERIVED
- Loaded at runtime through the configuration system

This includes:
- Geometric dimensions
- Material properties (mass, friction, elasticity)
- Control gains and limits
- Task thresholds and timeouts
- Solver parameters

### 6. Honest Evaluation

**Never hide simulation failures by relaxing evaluation thresholds without justification.**

Success criteria and evaluation metrics must remain consistent throughout development. If the robot cannot achieve the required performance:
1. Report the actual performance honestly
2. Diagnose the root cause
3. Propose technical solutions (improved controller, different approach)
4. Document limitations if fundamental

Do not:
- Lower success thresholds to make tests pass
- Cherry-pick successful episodes
- Tune evaluation metrics to favor the current implementation
- Hide failure modes in documentation

Threshold changes require explicit justification and approval.

### 7. Preserve Original Panda Model

**Preserve the original Panda model wherever possible.**

Use the Franka Panda model from MuJoCo Menagerie as the baseline. Modifications must be:
- Documented with clear technical justification
- Limited to necessary customizations (custom gripper attachment)
- Reversible through configuration
- Validated against original model behavior

Do not:
- Modify Panda joint properties without justification
- Change actuator characteristics arbitrarily
- Remove or alter existing constraints
- Restructure the kinematic tree unnecessarily

The custom V-groove gripper replaces the standard Panda hand but preserves the arm structure.

### 8. Modular Architecture

**Maintain independent software modules with documented interfaces.**

The codebase is organized into functional modules with clear responsibilities:
- Model construction (scene_builder, geometry)
- Simulation runtime (runtime, reset, viewer)
- Robot control (kinematics, arm_controller, robot_state)
- Gripper control (controller, contact_monitor, grasp_monitor)
- Planning (ik, trajectory, collision)
- Manipulation (pick_place, insertion, verification)
- Perception (ground_truth, camera, classifier)
- Task management (state_machine, sorter, scheduler)
- Evaluation (episode_runner, metrics, benchmark)

Each module must:
- Have a single clear responsibility
- Expose documented interfaces (see `docs/interfaces.md`)
- Minimize coupling to other modules
- Accept dependencies through function parameters, not global state
- Use type hints for all public functions

### 9. Test Execution and Reporting

**Run actual tests and report their results accurately.**

When implementing or modifying functionality:
1. Write tests that verify the expected behavior
2. Run the tests in the actual Python environment
3. Report the actual test output (pass/fail counts, error messages)
4. Fix failures before claiming completion

Do not:
- Claim tests pass without running them
- Fabricate test output
- Skip test execution due to "confidence" in implementation
- Mark phase complete without passing verification tests

Test results must be reproducible by others following the documented setup procedure.

### 10. Progress Tracking

**Update `docs/progress.md` after every completed phase.**

When a phase completes:
1. Verify all completion criteria are satisfied
2. Update `docs/progress.md` with completion date and summary
3. Document any deviations from the original plan
4. Note lessons learned and recommendations for next phase
5. Obtain approval before starting the next phase

Progress updates must be honest and accurate. Partial completion is documented as such.

### 11. Scope Discipline

**Do not create unnecessary features beyond the approved scope.**

The project has a defined scope in `docs/spec.md`. Feature additions require:
- Technical justification tied to project objectives
- Impact analysis on schedule and complexity
- Documentation updates
- Explicit approval

Avoid:
- "Nice to have" features not in the specification
- Premature optimization
- Unnecessary abstractions
- Gold-plating existing functionality

Build what is specified, verify it works, then stop.

### 12. Version Control Discipline

**Never commit or push changes without explicit approval.**

Git operations require explicit instruction:
- Creating commits requires approval
- Pushing to remote requires approval
- Creating branches requires approval
- Pull requests require approval

When making commits:
- Stage specific files, not `git add .`
- Write clear, descriptive commit messages
- Keep commits focused on single logical changes
- Do not commit generated files, build artifacts, or secrets

## File Organization Conventions

### Source Code Structure

```
src/tubesim/
├── __init__.py           # Package initialization
├── config.py             # Configuration loading utilities
├── model/                # MuJoCo model construction
├── simulation/           # Simulation runtime management
├── robot/                # Robot control and kinematics
├── gripper/              # Gripper control and monitoring
├── planning/             # Motion planning and IK
├── manipulation/         # High-level manipulation primitives
├── perception/           # Perception interfaces and implementations
├── tasks/                # Task-level logic and state machines
├── evaluation/           # Benchmarking and metrics
└── utils/                # Shared utilities
```

### Configuration Files

All configuration files use YAML format with:
- Inline comments documenting each parameter
- SI units for physical quantities (meters, kilograms, seconds, radians)
- Provenance tags (VERIFIED/ASSUMED/TUNABLE/DERIVED)
- Sensible default values
- Schema validation through pydantic models

### Documentation Standards

- **Specification documents**: Authoritative technical definitions
- **Design documents**: Implementation approach and analysis
- **Interface documents**: API contracts and data formats
- **Progress tracking**: Phase completion status
- **Limitations**: Known issues and future work

All documentation uses Markdown format with:
- Clear section hierarchy
- Code examples where relevant
- Diagrams in `docs/media/` where needed
- Links to related documents

### Test Organization

```
tests/
├── conftest.py                  # Pytest fixtures and configuration
├── test_config.py               # Configuration loading tests
├── test_geometry.py             # Geometric calculations
├── test_scene.py                # Model construction
├── test_robot.py                # Robot initialization
├── test_kinematics.py           # Forward/inverse kinematics
├── test_gripper.py              # Gripper actuation
├── test_grasp.py                # Grasp stability
├── test_insertion.py            # Tube insertion mechanics
├── test_sorting.py              # Task-level behavior
└── test_physics_integrity.py    # Physics validation
```

Tests must:
- Use descriptive names indicating what is tested
- Be independent (no interdependencies between tests)
- Clean up resources (close models, delete temporary files)
- Use fixtures for common setup
- Assert specific expected values, not just "no exception"

## Code Style and Standards

### Python Style

- Follow PEP 8 conventions
- Use type hints for all function signatures
- Maximum line length: 100 characters
- Use descriptive variable names
- Document public functions with docstrings (Google style)

### Type Annotations

```python
def compute_ik(
    model: mujoco.MjModel,
    data: mujoco.MjData,
    target_pose: np.ndarray,
    timeout: float = 1.0
) -> Optional[np.ndarray]:
    """Compute inverse kinematics for target end-effector pose.
    
    Args:
        model: MuJoCo model instance
        data: MuJoCo data instance
        target_pose: Target SE(3) pose as (7,) array [pos(3), quat(4)]
        timeout: Maximum solver time in seconds
        
    Returns:
        Joint positions as (7,) array, or None if no solution found
    """
    pass
```

### Error Handling

- Use specific exception types
- Provide informative error messages
- Log errors with context
- Validate inputs at module boundaries
- Fail fast on configuration errors

### Logging

Use Python's logging module:
- DEBUG: Detailed diagnostic information
- INFO: Confirmation of expected behavior
- WARNING: Unexpected but recoverable issues
- ERROR: Serious problems affecting functionality
- CRITICAL: System-level failures

## MuJoCo-Specific Conventions

### Model Construction

- Use MjSpec API for programmatic model building
- Keep MJCF models in `assets/` when loading from XML
- Use meaningful body, geom, and joint names
- Document all model modifications from Menagerie baseline
- Compile models once, reuse throughout episode

### Simulation Loop

```python
# Standard simulation step
mujoco.mj_step(model, data)

# Forward kinematics only (no integration)
mujoco.mj_forward(model, data)

# Inverse dynamics
mujoco.mj_inverse(model, data)
```

### Contact Handling

- Use `data.contact` array to query active contacts
- Check `data.ncon` for contact count
- Validate contact forces with `mujoco.mj_contactForce()`
- Monitor specific geom pairs for grasp detection

### Coordinate Frames

- World frame: MuJoCo global coordinates
- Body frames: Local to each body
- Site frames: Attachment points (e.g., end-effector)
- Use `data.site_xpos` and `data.site_xmat` for end-effector state

## Testing Requirements

### Unit Tests

Each module must have unit tests covering:
- Normal operation with valid inputs
- Edge cases and boundary conditions
- Error handling with invalid inputs
- Numerical accuracy where applicable

### Integration Tests

Test interactions between modules:
- Model construction → simulation runtime
- Perception → planning → control
- Full manipulation primitives (pick, place, insert)

### Physics Validation Tests

Verify simulation behaves physically:
- Gravity acts correctly
- Contacts prevent interpenetration
- Friction provides expected resistance
- Energy is conserved in appropriate scenarios
- Objects do not teleport or behave discontinuously

### Smoke Tests

Quick validation of environment setup:
- All dependencies importable
- MuJoCo model compilation succeeds
- Panda model loads from Menagerie
- IK solver initializes and runs
- Viewer can be instantiated

## Development Workflow

### Starting a New Phase

1. Read `docs/phases.md` for phase objectives and deliverables
2. Review relevant design documents in `docs/design/`
3. Check interface specifications in `docs/interfaces.md`
4. Present implementation plan
5. Wait for approval
6. Create feature branch (if approved)
7. Implement with frequent commits
8. Run tests continuously
9. Update documentation
10. Verify completion criteria
11. Update `docs/progress.md`
12. Request phase review

### During Implementation

- Commit logical units of work
- Run tests after each significant change
- Keep commits small and focused
- Write tests before or alongside implementation
- Document assumptions and decisions
- Ask for clarification when specifications are ambiguous

### Before Phase Completion

- All tests pass
- All completion criteria satisfied
- Documentation updated
- Configuration files complete
- Code reviewed for style and clarity
- No uncommitted changes
- Progress tracking updated

## Common Pitfalls to Avoid

### ❌ Don't

- Skip reading specifications and jump to coding
- Assume dimensions or parameters without checking documentation
- Use global variables for simulation state
- Hardcode file paths
- Ignore test failures
- Commit debugging code or print statements
- Mix multiple unrelated changes in one commit
- Implement features from future phases
- Relax success criteria to make tests pass
- Fabricate test results

### ✅ Do

- Read relevant docs before implementing
- Use configuration files for all parameters
- Pass state explicitly through function parameters
- Use pathlib for cross-platform paths
- Fix failing tests immediately
- Remove debug code before committing
- Keep commits focused on single changes
- Complete current phase before looking ahead
- Report actual performance honestly
- Run tests in real environment

## Questions and Clarifications

When encountering ambiguity:
1. Check if the answer is in `docs/spec.md` or design documents
2. Look for similar examples in the codebase
3. Check configuration files for parameter definitions
4. If still unclear, ask for clarification with:
   - What you're trying to implement
   - What aspect is ambiguous
   - Possible interpretations you've considered
   - Your recommended approach with reasoning

Do not guess or make arbitrary decisions on ambiguous specifications.

## Phase Gate Reviews

Each phase ends with a review verifying:
- All deliverables complete
- Tests pass
- Documentation updated
- Completion criteria satisfied
- Code quality acceptable
- No scope creep

Reviews may result in:
- **Approved**: Proceed to next phase
- **Approved with minor changes**: Fix issues then proceed
- **Revisions required**: Address issues and re-submit
- **Blocked**: Fundamental issues require redesign

## Resources

- **MuJoCo Documentation**: https://mujoco.readthedocs.io/
- **Mink Documentation**: https://github.com/kevinzakka/mink
- **Franka Panda**: MuJoCo Menagerie repository
- **Project Specification**: `docs/spec.md`
- **Phase Roadmap**: `docs/phases.md`
- **Interface Contracts**: `docs/interfaces.md`

---

**Remember**: The goal is to build a technically sound, reproducible robotics simulation. Take the time to do it right rather than rushing to the next phase.

Quality, honesty, and rigor are non-negotiable.

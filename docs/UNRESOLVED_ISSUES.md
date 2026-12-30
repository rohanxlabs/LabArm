# LabArm Unresolved Issues

**Status**: Phase 0 — Foundation Complete
**Last Updated**: 2026-12-30

This document tracks engineering issues requiring resolution in future phases.

---

## 1. Tube Specifications (Phase 1)

### 1.1 Catalog Number and Datasheet Traceability

**Issue**: BD Vacutainer catalog number not specified

**Current Status**: `docs/design/tube_design.md` lists "Catalog Number: TBD". Existing dimension values remain provisional until matched to a specific manufacturer datasheet.

**Impact**: Cannot verify exact product dimensions or material specifications

**Resolution Required**: Phase 1
- Identify specific BD Vacutainer product variant (13×75mm with 16.5mm cap)
- Obtain manufacturer datasheet
- Verify all dimensions against datasheet
- Document catalog number and datasheet source

**Files Affected**:
- `docs/design/tube_design.md`
- `configs/tube.yaml`

---

## 2. Gripper Geometry and Rack Spacing (Phase 1)

### 2.1 V-Groove Fingertip Design

**Issue**: V-groove geometry not finalized

**Current Status**: All geometric parameters marked TBD in `configs/gripper.yaml`

**Parameters Requiring Design**:
- Groove angle (degrees)
- Groove depth (mm)
- Fingertip thickness at tube contact height
- Fingertip length (contact patch extent)
- Complete gripper envelope dimensions

**Resolution Required**: Phase 1
- Geometric analysis of V-groove contact with 13mm tube
- CAD modeling of fingertip geometry
- Gripper envelope calculation at tube body height and cap height
- STL mesh generation for simulation

**Files Affected**:
- `configs/gripper.yaml`
- `docs/design/gripper_design.md` (to be created)

### 2.2 Rack Hole Spacing

**Issue**: Hole center spacing not finalized

**Current Status**: Deferred to Phase 1 (correctly documented in `docs/design/rack_design.md`)

**Dependencies**:
- Gripper envelope width when grasping tube
- Cap diameter clearance requirements
- Collision-free access to all rack positions

**Resolution Required**: Phase 1
- Complete gripper envelope analysis (Issue 2.1)
- Calculate minimum spacing: `max(cap_diameter + clearance, gripper_width + clearance)`
- Verify collision-free access to center positions in 2×4 rack
- Update `configs/rack.yaml` with derived spacing

**Provisional Estimate**: 20-25 mm (pending gripper envelope)

**Files Affected**:
- `configs/rack.yaml`
- `docs/design/rack_design.md`

---

## 3. Combined Insertion Tolerance Validation (Phases 1 and 5)

### 3.1 Tolerance Budget Analysis

**Issue**: 0.5mm radial clearance may be insufficient for blind insertion

**Current Status**: Warning added in audit, flagged for Phase 1 validation

**Contributing Factors**:
- Gripper positioning accuracy (IK solver + actuator precision)
- Tube straightness tolerance
- Angular misalignment (±1° → ~0.7mm lateral offset at 40mm depth)
- Rack hole perpendicularity

**Resolution Required**: Phase 1 for the geometric tolerance budget; Phase 5 for combined insertion validation during the implemented insertion primitive.
- Measure or estimate IK positioning accuracy from Mink convergence tests
- Calculate combined tolerance stack-up
- Determine if 0.5mm clearance suffices or if force feedback required
- May need to increase hole diameter or reduce insertion depth

**Files Affected**:
- `configs/rack.yaml` (hole_diameter may need adjustment)
- `docs/design/rack_design.md`
- `docs/spec.md`

---

## 4. Coordinate Frame and Table Mounting (Phase 2)

### 4.1 World Frame Definition

**Issue**: Coordinate frame conventions not fully specified

**Current Status**: `docs/spec.md` Section 7.2 defines basic frame but lacks detail

**Missing Specifications**:
- Robot base exact position relative to table
- Table corner/center as origin vs. robot base as origin
- Rack positions in world frame (absolute coordinates)
- Camera frame(s) relative to world frame (Phase 8)

**Resolution Required**: Phase 2
- Define world frame origin (robot base recommended for simplicity)
- Specify table position relative to robot base
- Document all coordinate frame transformations
- Create coordinate frame diagram

**Files Affected**:
- `docs/spec.md` Section 7.2
- `docs/design/system_design.md`
- `configs/layout.yaml`

### 4.2 Rack Positions in Workspace

**Issue**: Specific rack positions and table mounting are not finalized

**Current Status**: Marked TBD in `docs/spec.md`

**Requirements**:
- All racks within Panda reach (~855mm)
- Table height, robot base mounting, and rack mounting positions in the world frame
- Collision-free trajectories between all positions
- Comfortable joint configurations (avoid singularities)
- Reasonable travel times

**Resolution Required**: Phase 2
- Workspace reachability analysis
- Validate table dimensions/height and robot base mounting against the selected world frame
- Trajectory planning between rack positions
- Optimization for task efficiency

**Files Affected**:
- `configs/layout.yaml`
- `docs/spec.md` Section 7.2

---

## 5. Contact and Material Parameters (Phase 2-4)

### 5.1 Friction Coefficients

**Issue**: All friction values are ASSUMED, not measured

**Current Status**: Documented as ASSUMED in configs with typical values

**Assumed Values Requiring Validation**:
- Tube-gripper: mu_slide=0.6 (plastic-elastomer)
- Tube-rack: mu_slide=0.6 (plastic-plastic)
- Tube-table: mu_slide=0.4 (plastic-laminate)
- Gripper-tube: mu_slide=0.8 (elastomer-plastic)

**Resolution Options**:
- **Sim-only approach**: Tune empirically in Phase 4 for realistic behavior
- **Real-world approach**: Tribology testing if physical deployment pursued

**Files Affected**:
- `configs/simulation.yaml`
- `configs/gripper.yaml`
- `configs/tube.yaml`
- `docs/limitations.md`

### 5.2 Contact Compliance (solimp/solref)

**Issue**: Contact stiffness and damping parameters not tuned

**Current Status**: Using MuJoCo defaults, marked TUNABLE

**Resolution Required**: Phase 2-3
- Empirical tuning during simulation testing
- Balance between stability and realism
- May require adjustment for different contact pairs

**Files Affected**:
- `configs/simulation.yaml`
- `configs/gripper.yaml`
- `configs/tube.yaml`

### 5.3 Tube Mass and Inertia

**Issue**: Tube mass (8g) is estimated, not measured

**Current Status**: Documented as ASSUMED in `docs/design/tube_design.md`

**Impact**: Affects dynamic behavior during manipulation (acceleration, swing, impact)

**Resolution Options**:
- **Sim-only approach**: Tune for realistic behavior in Phase 2
- **Real-world approach**: Weigh actual BD Vacutainer tubes

**Files Affected**:
- `configs/tube.yaml`
- `docs/design/tube_design.md`

---

## 6. Control Parameters (Phase 3-4)

### 6.1 Actuator Gain/Bias Values

**Issue**: Panda actuator internal gain/bias parameters not documented

**Current Status**: `configs/robot.yaml` has empty arrays for actuator_gains and actuator_biases

**Resolution Required**: Phase 2
- Inspect Menagerie Panda model for actual gain/bias values
- Document in robot.yaml
- Verify these match Panda performance specifications

**Files Affected**:
- `configs/robot.yaml`

### 6.2 IK and Trajectory Parameters

**Issue**: Mink IK and trajectory generation parameters not tuned

**Current Status**: Default/placeholder values in `configs/robot.yaml`

**Parameters Requiring Tuning**:
- max_iterations (currently 100)
- position_tolerance (currently 0.001m)
- orientation_tolerance (currently 0.01 rad)
- max_acceleration (currently 3.0 rad/s²)
- trajectory_duration (currently 2.0s)

**Resolution Required**: Phase 3-4
- Empirical tuning during manipulation testing
- Balance speed vs. accuracy vs. stability

**Files Affected**:
- `configs/robot.yaml`

### 6.3 Gripper Control Parameters

**Issue**: Gripper force and velocity limits not validated

**Current Status**: Placeholder values in `configs/gripper.yaml`

**Parameters Requiring Validation**:
- max_force (currently 20.0 N)
- velocity (currently 0.05 m/s)
- grasp_timeout (currently 2.0 s)
- min_contact_force (currently 0.5 N)

**Resolution Required**: Phase 4
- Test grasp stability vs. force
- Verify tube not crushed
- Tune for reliable grasping

**Files Affected**:
- `configs/gripper.yaml`

---

## 7. Benchmark Configuration (Phase 7)

### 7.1 Randomization Bounds

**Issue**: Randomization ranges for benchmark not fully specified

**Current Status**: `docs/spec.md` Section 13.2 gives high-level description

**Missing Specifications**:
- Exact perturbation ranges for tube positions within rack holes
- Tube orientation randomization distribution (uniform ±5°?)
- Category arrangement randomization method
- Random seed handling for reproducibility

**Resolution Required**: Phase 7
- Finalize randomization protocol
- Document exact distributions and ranges
- Implement in episode reset logic

**Files Affected**:
- `configs/benchmark.yaml`
- `docs/spec.md` Section 13.2

---

## 8. Documentation Completeness (Ongoing)

### 8.1 Missing Design Documents

**Documents Requiring Creation**:
- `docs/design/gripper_design.md` (Phase 1)
- `docs/design/coordinate_frames.md` (Phase 2)
- `docs/design/tolerance_analysis.md` (Phase 1)

**Resolution**: Create during respective phases

### 8.2 Phase Completion Status

**Issue**: `docs/progress.md` not updated after Phase 0 corrections

**Resolution Required**: Update after this audit commit

**Files Affected**:
- `docs/progress.md`

---

## Summary by Phase

| Phase | Unresolved Issues | Critical? |
|-------|-------------------|-----------|
| Phase 1 / 5 | Tube catalog, gripper geometry, rack spacing, insertion tolerance | YES |
| Phase 2 | Coordinate frames, rack positions, contact parameters, actuator values | YES |
| Phase 3 | Control parameter tuning | MEDIUM |
| Phase 4 | Gripper tuning, friction validation | MEDIUM |
| Phase 7 | Benchmark randomization details | LOW |
| Ongoing | Documentation completeness | LOW |

---

## Approval Policy

**Phase gate advancement requires**:
- All CRITICAL issues for that phase resolved or explicitly deferred with justification
- All MEDIUM issues either resolved or have concrete resolution plan
- LOW issues documented for future resolution

**Unverified values must not be described as confirmed engineering specifications.**

---

**END OF UNRESOLVED ISSUES**

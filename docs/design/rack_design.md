# Rack Design and Geometric Analysis

## 1. Rack Configurations

### 1.1 Input Rack
- **Configuration**: 2 rows × 4 columns = 8 positions
- **Purpose**: Mixed tubes requiring sorting
- **Initial state**: All 8 positions filled with random categories

### 1.2 Output Racks
- **Configuration**: Four separate 1×4 racks (one per category)
- **Purpose**: Sorted tube destinations
- **Initial state**: All empty

## 2. Hole Geometry

### 2.1 Hole Diameter

**Derivation**:
```
Tube body diameter: 13.0 mm (ASSUMED; manufacturer datasheet traceability pending)
Insertion clearance: 0.5 mm radial (TUNABLE)
Hole diameter: 13.0 + 2×0.5 = 14.0 mm (DERIVED)
```

**Rationale**:
- 0.5mm radial clearance is a provisional starting value; it does not establish insertion feasibility
- **Tolerance Validation Required (Phase 1)**: Combined tolerance budget (gripper positioning accuracy from IK, tube straightness, angular misalignment over 40mm depth) must be calculated to verify 0.5mm clearance is sufficient for blind insertion
- Too tight: Insertion requires unrealistic precision or force feedback
- Too loose: Tubes wobble or tip over

### 2.2 Hole Depth

**Derivation**:
```
Tube insertion depth: 40 mm (tube supported, cap visible) (TUNABLE)
Bottom clearance: 5 mm (allow full insertion) (DERIVED)
Total hole depth: 45 mm (DERIVED)
```

**Insertion Depth Rationale**:
- 40mm provides stable support (>50% of body length)
- Cap remains fully visible above rack surface
- Gripper can release without collision

## 3. Hole Center Spacing

**Status**: ⚠️ **DEFERRED TO PHASE 1** — Requires complete gripper envelope analysis

### 3.1 Geometric Constraints

**Minimum spacing must satisfy**:
```
spacing >= max(
    cap_diameter + min_cap_clearance,
    gripper_envelope_width + min_gripper_clearance
)
```

Where:
- `cap_diameter = 16.5 mm` (ASSUMED; manufacturer datasheet traceability pending)
- `min_cap_clearance = 2.0 mm` (ASSUMED — tubes don't touch)
- `gripper_envelope_width = TBD` (Phase 1)
- `min_gripper_clearance = TBD` (Phase 1)

### 3.2 Analysis Required in Phase 1

**Gripper Envelope**:
- Measure fingertip thickness at tube body height
- Measure fingertip thickness at cap height (may be wider)
- Account for V-groove geometry
- Measure total gripper width when grasping tube

**Access Analysis**:
- Can gripper approach center tube in 2×4 rack?
- Does gripper collide with adjacent caps?
- Is angled approach required?

**Spacing Derivation**:
- If gripper_envelope < cap_diameter: Spacing determined by caps
- If gripper_envelope > cap_diameter: Spacing determined by gripper
- Add clearance margin for safety

**Provisional Estimate** (not finalized):
- Minimum from caps: 16.5 + 2.0 = 18.5 mm
- Gripper envelope: TBD (likely 15-25 mm)
- **Provisional spacing: 20-25 mm** (to be confirmed Phase 1)

## 4. Insertion Tolerances

### 4.1 Angular Tolerance

| Phase | Tolerance | Purpose |
|-------|-----------|---------|
| Transport | ±5° | Acceptable tilt while moving |
| Pre-insertion | ±2° | Alignment before descent |
| Insertion | ±1° | Required for successful insertion |

These are provisional planning values, not validated acceptance limits.

**Rationale**:
- 14mm hole, 13mm tube → ~0.5mm radial clearance
- At 75mm insertion depth, ±1° → ~1.3mm lateral error at tip
- Combined tolerance feasibility remains unverified

### 4.2 Lateral Tolerance

**Provisional position target**: ±0.5 mm from hole center (not validated)

**Rationale**:
- 0.5mm radial clearance is the assumed geometric budget, not a verified positioning allowance
- Requires accurate IK and trajectory execution

## 5. Rack Structure

### 5.1 Material

- **Material**: Rigid plastic or metal (simulated)
- **Color**: Distinct from tubes (e.g., white, gray)
- **Deformation**: Rigid body (no compliance)

### 5.2 Hole Array Layout

**Input Rack** (2×4):
```
Row 1: [ ]  [ ]  [ ]  [ ]
       <-spacing->
Row 2: [ ]  [ ]  [ ]  [ ]
       <-spacing->
```
Row spacing: Same as column spacing

**Output Racks** (1×4 each):
```
Rack 1 (Lavender):   [ ]  [ ]  [ ]  [ ]
Rack 2 (Light Blue): [ ]  [ ]  [ ]  [ ]
Rack 3 (Red):        [ ]  [ ]  [ ]  [ ]
Rack 4 (Green):      [ ]  [ ]  [ ]  [ ]
```

### 5.3 Rack Base

- Thickness: 10 mm (TUNABLE)
- Provides stable support
- Friction with table: Use table friction coefficient

## 6. MuJoCo Implementation

### 6.1 Geometry Generation

**Approach**: Programmatic generation in `rack_builder.py`
- Create rack base (box geom)
- Create hole cylinders (negative space via collision exclusion)
- Position holes in grid pattern
- Assign body names for hole identification

**Alternative**: STL mesh import (if complex geometry needed)

### 6.2 Hole Definition

**Collision Geometry Options**:

**Method 1** (Preferred for simple racks): Composite geometry
- Rack base as box geom
- Hole walls as separate cylinder geoms or plane geoms forming boundaries
- Tubes collide with base and walls, not hole interior
- Cannot be represented as "single box geom with internal cylindrical voids" (MuJoCo primitives don't support internal voids)

**Method 2**: Mesh geometry
- Import STL mesh with actual hole geometry
- Accurate collision representation
- Required if holes are non-cylindrical or complex

**Note**: A single primitive box geom cannot have internal holes. Holes require either composite geometry (multiple geoms) or mesh geometry.

## 7. Implementation Tasks

### Phase 1:
- [ ] Design and analyze complete gripper envelope
- [ ] Derive minimum hole spacing from geometric constraints
- [ ] Update `configs/rack.yaml` with derived spacing
- [ ] Document spacing derivation in geometric analysis report

### Phase 2:
- [ ] Implement rack builder module
- [ ] Generate rack geometry with finalized spacing
- [ ] Create hole position registry (body IDs, coordinates)
- [ ] Validate tube insertion in simulation

## 8. Validation Criteria

- [ ] Hole diameter allows tube insertion with ±1° alignment
- [ ] Hole spacing allows gripper access to all positions
- [ ] No gripper-rack collisions during insertion
- [ ] Inserted tubes remain stable and vertical
- [ ] Hole spacing documented and justified

## 9. Known Risks

**Risk**: Gripper envelope wider than expected → spacing too tight  
**Mitigation**: Phase 1 analysis before rack finalization

**Risk**: Insertion tolerance too tight for control accuracy  
**Mitigation**: Empirical tuning in Phase 5

---

**Status**: Phase 0 — Hole diameter derived, spacing deferred to Phase 1

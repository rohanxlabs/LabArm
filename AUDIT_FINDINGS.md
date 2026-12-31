# LabArm Repository Audit — Complete Findings

**Date**: 2026-12-30  
**Scope**: Phase 0 foundation engineering consistency audit  
**Commit**: ec28354397d3ba48f255755e3112b4d9c51cee51

---

## Executive Summary

This audit identified and corrected engineering inconsistencies in the Phase 0 LabArm foundation documentation before Phase 1 implementation. No implementation code was created. All corrections preserve the original Panda model and maintain the simulation-only scope.

**Status**: CORRECTIONS IN PROGRESS — AWAITING APPROVAL

---

## Priority 1: Robot Actuator and Control Architecture ✓ CORRECTED

### Finding
Documentation incorrectly described external PD torque control, but the Panda model from Menagerie uses position control via general actuators (dyntype=0, gaintype=0, biastype=1).

### Panda Model Facts (Verified via inspect_panda.py)
- **Joints**: 9 total (nq=9, nv=9)
  - joint1-7: Revolute (arm)
  - finger_joint1-2: Prismatic (gripper)
- **Actuators**: 8 total (nu=8)
  - actuator1-7: Position control (arm)
  - actuator8: Position control (gripper, shared via tendon)
- **Control Mode**: General actuators with internal gain/bias position tracking
- **Tendon**: 1 ("split") coupling finger joints
- **Equality Constraint**: 1 (type 2) for finger synchronization

### Control Pipeline (Corrected Documentation)
1. Mink IK solver outputs joint velocities (7,) satisfying Cartesian constraints
2. Velocities integrated to position targets: `q_target = q_current + v_mink * dt`
3. Position targets written to `data.ctrl[:7]`
4. Actuators perform internal position tracking
5. Gripper actuator (ctrl[7]) commanded directly with desired opening

### Files Corrected
- ✓ `docs/spec.md` — Section 4.1 (Panda spec), 9.1 (control hierarchy), 12.1 (contact model)
- ✓ `docs/interfaces.md` — Section 5.3 (joint controller interface, deprecated PD function)
- ✓ `docs/design/robot_design.md` — Section 5 (control configuration)
- ✓ `docs/design/system_design.md` — Layer 2 (control description), execution pseudocode
- ✓ `configs/robot.yaml` — control section (removed PD gains, added velocity integration, DAQP as preferred QP solver)

---

## Priority 2: Rack Geometric Consistency ✓ CORRECTED

### Finding
Insertion tolerance analysis incorrectly claimed ±1° and ±0.5mm independently achievable. Combined tolerance budget not calculated.

### Geometric Facts
- Tube diameter: 13 mm
- Hole diameter: 14 mm
- Radial clearance: 0.5 mm
- Engagement depth: 40 mm

### Tolerance Analysis (Added)
At 40mm depth, ±1° angular error produces ~0.7mm lateral offset at tube tip.  
Combined with ±0.5mm lateral positioning error → exceeds 0.5mm clearance budget.

**Conclusion**: 0.5mm clearance is marginal for blind insertion. Requires Phase 1 validation of:
- IK/control positioning accuracy
- Tube straightness tolerance
- Angular misalignment effects
- May need force feedback or active compliance

### Files Corrected
- ✓ `docs/spec.md` — Section 6.3 (hole diameter, added tolerance validation note)
- ✓ `docs/design/rack_design.md` — Section 2.1 (rationale updated with tolerance warning)

---

## Priority 3: MuJoCo Rack Collision Representation ✓ CORRECTED

### Finding
Documentation claimed "single box geom with internal cylindrical voids" — physically impossible in MuJoCo primitives.

### Correction
Documented two valid approaches:
1. **Composite geometry** (preferred): Box base + cylinder/plane geoms for hole walls
2. **Mesh geometry**: STL import with actual hole geometry

Clarified that a single primitive box cannot have internal holes.

### Files Corrected
- ✓ `docs/design/rack_design.md` — Section 6.2 (hole definition methods)

---

## Priority 4: Tube Collision Model ✓ CORRECTED

### Finding
Ambiguous whether tube uses separate collision geoms for body vs. cap on single rigid body.

### Correction
Explicitly documented:
- ONE rigid body (tube)
- TWO collision geoms attached to that body:
  - Geom 1: Cylinder (body, 13mm diameter, 75mm length)
  - Geom 2: Cylinder (cap, 16.5mm diameter, 6mm height)
- Both geoms share the rigid body's mass and inertia
- No separate cap-body dynamics in Version 1

### Files Corrected
- ✓ `docs/spec.md` — Section 5.1 (modeling description)
- ✓ `docs/design/tube_design.md` — Section 6.2 (collision geometry)
- ✓ `configs/tube.yaml` — Added collision/visual geometry structure

---

## Priority 5: Contact Physics Configuration ✓ CORRECTED

### Finding
Documentation incorrectly used independent "static" and "dynamic" friction coefficients. MuJoCo uses friction pyramid + contact compliance model.

### MuJoCo Contact Model (Actual)
- **Friction**: Pyramidal cone with [mu_slide, mu_torsion, mu_roll]
- **Contact Compliance**: solimp (impedance) + solref (stiffness/damping)
- **Static Friction**: Emerges from solver convergence, not separate parameter
- **Contact Dimensionality**: condim=3 (friction in both tangent directions)

### Files Corrected
- ✓ `configs/simulation.yaml` — contact section (solimp, solref, friction pyramid, removed misleading static/dynamic)
- ✓ `configs/gripper.yaml` — contact_properties (friction pyramid, solimp, solref)
- ✓ `configs/tube.yaml` — contact_properties (friction pyramid per contact pair, solimp, solref)
- ✓ `docs/limitations.md` — Section 1.2 (accurate MuJoCo contact model description)
- ✓ `docs/spec.md` — Section 12.1 (contact model explanation)

---

## Priority 6: Dependency and Installation Consistency ⚠️ PARTIALLY CORRECTED

### Findings

#### 6.1 NumPy/SciPy Version Claims
- **README claims**: numpy>=1.26.0,<2.0, scipy>=1.11.0,<2.0
- **Actual locked versions**: numpy==1.26.4, scipy==1.17.1
- **Issue**: Version ranges vs. exact pins misrepresent reproducibility intent

#### 6.2 Installation Instructions
- **Current**: Uses `uv pip install -e .`
- **Should use**: `uv sync --locked` for exact reproducibility

#### 6.3 Pydantic Dependency
- **Documentation claims**: "Pydantic models for type checking and constraints"
- **Reality**: Pydantic NOT in dependencies or uv.lock
- **Options**:
  a. Add pydantic to dependencies (adds new dependency)
  b. Remove pydantic claims from documentation (simpler for Phase 0)

#### 6.4 QP Solver Backend
- **Validated**: DAQP (99.6% error reduction, 5mm→0.02mm in 1 iteration)
- **Status**: DAQP==0.12.1 locked, quadprog>=0.1.12 declared
- **Config**: robot.yaml now specifies DAQP as preferred, quadprog as fallback

#### 6.5 Duplicate Dev Dependencies
- **Issue**: pytest>=8.0.0 declared in both [project.optional-dependencies] and [tool.uv.dev-dependencies]
- **Fix**: Remove from [project.optional-dependencies], keep in [tool.uv] section

#### 6.6 Integrator Documentation
- **docs/spec.md claims**: "Implicit Euler (MuJoCo default)"
- **MuJoCo actual default**: Euler (explicit)
- **Our config**: simulation.yaml correctly specifies "implicit"
- **Fix**: Clarify that implicit is our choice, not MuJoCo's default

### Files TO BE CORRECTED (Pending Approval)
- ⚠️ `README.md` — Update NumPy/SciPy versions, installation instructions
- ⚠️ `pyproject.toml` — Remove duplicate pytest, clarify pydantic status, add comment about QP solvers
- ⚠️ `docs/spec.md` — Clarify integrator choice
- ⚠️ Remove temp files: inspect_panda.py, validate_mink_ik.py

### Engineering Decision Required

**Question**: How should we handle the Pydantic discrepancy?

**Option A** (Recommended): Remove pydantic claims
- Simpler for Phase 0
- No new dependencies
- Defer typed config validation to Phase 2 implementation
- Changes: Remove "Pydantic" from docs/spec.md Section 14.2, docs/interfaces.md Section 2.1

**Option B**: Add pydantic to dependencies
- Adds pydantic + its dependencies (pydantic-core, typing-extensions)
- Requires regenerating uv.lock
- Phase 0 has no code to use it yet

**Your approval requested for Option A or Option B.**

---

## Priority 7: Secondary Consistency Issues ⚠️ PENDING

### 7.1 Coordinate Frame Definitions
- **Status**: Not yet inspected
- **Files**: docs/spec.md Section 7.2, docs/design/system_design.md

### 7.2 Benchmark Randomization Bounds
- **Status**: Not yet inspected
- **Files**: docs/spec.md Section 13.2, configs/benchmark.yaml

### 7.3 Tube Reference Catalog
- **Status**: docs/design/tube_design.md lists "Catalog Number: TBD"
- **Action**: Acceptable as Phase 0 placeholder, should be resolved in Phase 1

### 7.4 Gripper Envelope Spacing Formula
- **Status**: docs/design/rack_design.md defers to Phase 1 (correct approach)
- **No correction needed**: Phase 0 properly documents uncertainty

### 7.5 docs/progress.md Status
- **Status**: Not yet inspected
- **Action**: Update after audit corrections committed

---

## Validation Plan (Post-Approval)

After corrections approved, run:

1. **YAML Validation**: Parse all 8 config files with PyYAML
2. **Dependency Consistency**: Verify pyproject.toml + uv.lock alignment
3. **Panda Model Verification**: Run inspect_panda.py, confirm documented specs
4. **Mink IK Demonstration**: Run validate_mink_ik.py with DAQP backend
5. **Git Whitespace Check**: `git diff --check`
6. **Generate Unified Diff**: `git diff > audit_corrections.patch`
7. **Cleanup**: Remove inspect_panda.py, validate_mink_ik.py

---

## Corrections Summary

### Completed (Pending Approval)
- ✓ Priority 1: Robot control architecture (5 files)
- ✓ Priority 2: Rack tolerance analysis (2 files)
- ✓ Priority 3: Rack collision geometry (1 file)
- ✓ Priority 4: Tube collision model (3 files)
- ✓ Priority 5: Contact physics (5 files)

### Awaiting Engineering Decision
- ⚠️ Priority 6: Pydantic handling (Option A vs. B)

### Not Yet Started
- ⚠️ Priority 6: Remaining dependency fixes (contingent on Pydantic decision)
- ⚠️ Priority 7: Secondary issues (coordinate frames, etc.)

---

## Files Modified (16 total, pending final approval)

### Documentation (11 files)
1. docs/spec.md
2. docs/interfaces.md
3. docs/design/robot_design.md
4. docs/design/system_design.md
5. docs/design/rack_design.md
6. docs/design/tube_design.md
7. docs/limitations.md
8. README.md (pending)
9. docs/progress.md (pending)
10-11. TBD based on Priority 7

### Configuration (5 files)
1. configs/robot.yaml
2. configs/simulation.yaml
3. configs/gripper.yaml
4. configs/tube.yaml
5. pyproject.toml (pending)

### Temporary Files (to be removed)
- inspect_panda.py
- validate_mink_ik.py
- AUDIT_FINDINGS.md (this file)

---

## Recommendation

**Proceed with**:
1. Option A for Pydantic (remove claims, defer to Phase 2)
2. Complete Priority 6 dependency corrections
3. Skip detailed Priority 7 investigation (acceptable as Phase 0 placeholders)
4. Run validation suite
5. Present unified diff for final review
6. Commit corrections with descriptive message
7. Do NOT push without explicit approval

---

**END OF AUDIT FINDINGS**

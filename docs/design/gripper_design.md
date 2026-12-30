# Custom V-Groove Gripper Design

## 1. Design Objective

Create parallel-jaw gripper with V-groove fingertips to:
- Stably grasp 13mm diameter cylindrical tube bodies
- Accommodate 16.5mm diameter caps
- Fit between adjacent tubes in rack
- Provide high-friction contact without crushing tubes

## 2. Gripper Configuration

**Type**: Parallel-jaw with synchronized fingers (preserve Panda mechanism)

**Actuation**: Two prismatic joints (synchronized via constraint, preserve Menagerie pattern)

**Opening Range**: TBD (Phase 1 analysis required)
- Minimum: Must close around 13mm tube body
- Maximum: Must clear 16.5mm caps during approach

## 3. V-Groove Fingertip Geometry

**Status**: TO BE DETERMINED IN PHASE 1

**Parameters to Define**:
- **Groove angle**: V-angle (e.g., 60°, 90°, 120°)
- **Groove depth**: How far tube sinks into groove
- **Fingertip thickness**: Width of finger at tube contact height
- **Fingertip length**: Contact patch extent
- **Material**: High-friction elastomer (simulated)

**Design Constraints**:
- Groove must cradle 13mm tube body
- Two-point contact per finger (V-groove sides)
- Contact normal forces provide stable grasp
- Friction prevents slipping during transport

## 4. Geometric Analysis Required (Phase 1)

### 4.1 Contact Mechanics
- Compute contact patch locations on tube surface
- Verify force closure (grasp stability)
- Determine required grasp force

### 4.2 Gripper Envelope
- Calculate complete 3D envelope during actuation
- Measure fingertip thickness at tube body height
- Measure fingertip thickness at cap height
- Determine maximum gripper width when grasping tube

### 4.3 Rack Clearance
- Input: Gripper envelope, tube cap diameter (16.5mm)
- Output: Minimum rack hole spacing
- Constraint: Gripper must fit between adjacent caps
- Analysis: `spacing >= cap_diameter + gripper_envelope + clearance`

## 5. Material Properties (ASSUMED)

- **Friction coefficient**: 0.8-1.0 (elastomer-plastic) (TUNABLE)
- **Stiffness**: Soft contact model (MuJoCo contact parameters)
- **Visual**: Dark gray or black (distinct from tubes)

## 6. Implementation Tasks (Phase 1)

- [ ] Design V-groove profile (angle, depth)
- [ ] Create fingertip CAD geometry
- [ ] Export STL meshes for MuJoCo import
- [ ] Compute complete gripper envelope
- [ ] Derive rack hole spacing constraint
- [ ] Update `configs/gripper.yaml` with finalized dimensions

## 7. Implementation Tasks (Phase 2)

- [ ] Import fingertip STL meshes into MuJoCo
- [ ] Attach fingertips to Panda gripper mechanism
- [ ] Configure contact materials and friction
- [ ] Validate grasp in simulation

## 8. Validation Criteria

- [ ] Gripper grasps 13mm tube body securely
- [ ] Grasp maintained during lifting and transport
- [ ] No tube crushing or excessive deformation
- [ ] Fingertips fit between adjacent 16.5mm caps in rack
- [ ] Insertion possible without gripper-rack collision

---

**Status**: Phase 0 — Requirements defined; geometry design in Phase 1

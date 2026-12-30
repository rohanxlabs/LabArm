# Franka Panda Robot Design

## 1. Base Model

**Source**: MuJoCo Menagerie 2026.12.10 — Franka Emika Panda

**Preservation Strategy**: Use Menagerie model as-is for arm; replace hand with custom gripper

## 2. Kinematic Structure

**DOF**: 7 revolute joints (arm) + 2 prismatic joints (gripper fingers)

**Joint Names** (from Menagerie):
- `panda_joint1` through `panda_joint7`: Arm
- `panda_finger_joint1`, `panda_finger_joint2`: Gripper (to be replaced)

**End-Effector**: Site frame attached to gripper center (`panda_hand` or custom site)

## 3. Workspace

**Reach**: ~855 mm from base
**Reachability**: To be verified in Phase 2 against rack positions

**Workspace Verification Required**:
- Input rack within reach
- All four output racks within reach
- No singularities in nominal configurations
- Comfortable joint angles for all tasks

## 4. Joint Limits

Use Menagerie defaults unless modification justified

## 5. Control Configuration

**Control Mode**: Position control via MuJoCo general actuators

**Actuator Type**:
- MuJoCo general actuators (dyntype=0, gaintype=0, biastype=1)
- Perform internal position tracking with gain/bias
- Not external PD torque control

**Control Pipeline**:
1. Mink IK solver outputs joint velocities (7,) satisfying Cartesian constraints
2. Velocities integrated to position targets: `q_target = q_current + v_mink * dt`
3. Position targets written to `data.ctrl[:7]`
4. Actuators track position targets internally

**Actuator Parameters** (from Menagerie, TUNABLE if justified):
- Gain values: TBD (inspect model in Phase 2)
- Bias values: TBD (inspect model in Phase 2)
- Control ranges: Match joint limits

**Actuator Limits**:
- Use Menagerie defaults initially
- Validate against realistic performance

## 6. Modifications from Menagerie

**Allowed**:
- Replace Panda hand with custom V-groove gripper
- Adjust end-effector site position if needed
- Tune control gains

**Prohibited**:
- Modifying joint properties without justification
- Changing actuator characteristics arbitrarily
- Altering kinematic chain structure

## 7. Integration Tasks (Phase 2)

- [ ] Load Panda model from Menagerie
- [ ] Identify hand attachment point
- [ ] Remove standard hand, attach custom gripper
- [ ] Verify kinematics unchanged
- [ ] Test all 7 DOF move correctly

---

**Status**: Baseline design; implementation in Phase 2

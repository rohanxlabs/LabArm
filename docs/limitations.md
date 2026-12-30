# LabArm Limitations and Assumptions

**Known simplifications, unverified parameters, and future work**

---

## 1. Simulation vs. Reality

### 1.1 Simulation-Only Project

**Limitation**: This is a simulation-only robotics project. It is not intended for real-world deployment.

**Implications**:
- No real hardware validation
- No calibration errors or hardware imperfections
- No sensor noise or latency
- No wear, tear, or mechanical backlash
- Results may not transfer directly to physical systems

**Future Work**: Real-world robot deployment requires significant additional work including calibration, state estimation, robustness to uncertainty, and safety validation.

### 1.2 Idealized Physics

**Limitations**:
- MuJoCo contact model uses a pyramidal friction cone with sliding, torsional, and rolling coefficients, plus contact compliance (solimp, solref)
- Static friction emerges from solver convergence, not a separate parameter
- No material deformation beyond contact solver compliance
- No temperature effects
- No adhesion or surface tension
- Friction coefficients are constant (no velocity-dependent or pressure-dependent variation)

**Future Work**: More sophisticated contact models, deformable body simulation

---

## 2. Object Modeling

### 2.1 Empty Tubes Only

**Limitation**: Tubes are modeled as empty rigid bodies.

**Implications**:
- No liquid dynamics
- No sloshing or weight distribution changes
- Mass and inertia are uniform and constant
- Simpler than filled tubes

**Rationale**: Version 1 focuses on manipulation mechanics; liquid adds complexity without immediate benefit.

**Future Work** (Post-Phase 9):
- Model filled tubes with liquid simulation
- Variable fill levels
- Liquid sloshing effects on stability

### 2.2 Simplified Tube Geometry

**Limitation**: Cap and body modeled as single rigid object.

**Implications**:
- No cap-body joint or relative motion
- No detailed closure mechanism (threads, seals)
- Cap cannot be removed

**Rationale**: Sufficient for sorting task; cap removal not required.

**Future Work**:
- Separate cap and body with joint
- Detailed closure mechanism
- Cap removal and replacement tasks

### 2.3 Tube Mass and Inertia

**Assumption**: Mass = 8.0g (empty tube + cap)

**Status**: ASSUMED — not verified against actual product specifications

**Implications**:
- Inertia computed from cylindrical model
- Real tubes may have different mass distribution
- Affects dynamic behavior during manipulation

**Future Work**: Measure or obtain actual mass and inertia from manufacturer

---

## 3. Gripper and Contact

### 3.1 Gripper Geometry

**Status**: V-groove fingertip geometry TO BE DETERMINED in Phase 1

**Assumptions**:
- Friction coefficient between gripper and tube
- Contact stiffness and damping
- No gripper compliance (rigid fingers)

**Implications**:
- Gripper performance depends on Phase 1 design choices
- May require iteration to achieve stable grasping

### 3.2 Contact Properties

**Limitations**:
- Friction coefficients are estimates (not measured)
- Contact model assumes rigid bodies with soft contacts
- No adhesion, stiction variations, or surface contamination
- Constant friction (no dependence on normal force, velocity)

**Assumptions**:
| Contact Pair | μ_static | μ_dynamic | Status |
|--------------|----------|-----------|--------|
| Tube-gripper | 0.8 | 0.6 | ASSUMED |
| Tube-rack | 0.6 | 0.4 | ASSUMED |
| Tube-table | 0.4 | 0.3 | ASSUMED |

**Future Work**: Measure friction coefficients experimentally if real-world deployment pursued

### 3.3 Grasp Modeling

**Limitation**: No gripper compliance or force control sophistication.

**Implications**:
- Position-controlled gripper (not force-controlled)
- May not model gentle grasping accurately
- Tube crushing checked via contact forces but no detailed compliance

**Future Work**: Impedance control, force-torque sensing integration

---

## 4. Perception

### 4.1 Ground Truth Perception (Version 1)

**Limitation**: Perfect state information from simulator.

**Implications**:
- No detection errors
- No pose estimation uncertainty
- No occlusions
- No lighting variations
- Unrealistic compared to real vision systems

**Rationale**: Isolate manipulation challenges before adding perception uncertainty.

**Future Work** (Phase 8): Camera-based perception with:
- Detection errors
- Pose estimation noise
- Occlusion handling
- Lighting robustness

### 4.2 Category Classification

**Limitation** (Version 1): Categories provided by simulation, not detected.

**Implication**: No classification errors, no ambiguous tubes.

**Future Work** (Phase 8):
- Color-based classification from RGB images
- Classification confidence scores
- Handling misclassified tubes

---

## 5. Control and Planning

### 5.1 Control Gains

**Status**: TUNABLE — PD gains require empirical tuning

**Limitation**: Optimal gains depend on specific model and task.

**Implication**: Phase 3 tuning required; performance varies with gains.

### 5.2 Inverse Kinematics

**Limitations**:
- Mink differential IK is local solver (may not find solution if far from initial guess)
- No global planning or obstacle avoidance (Phase 1-7)
- Singularities not explicitly handled

**Future Work**:
- Sampling-based motion planning (RRT, PRM)
- Collision avoidance integration
- Singularity-robust IK

### 5.3 Trajectory Generation

**Limitation**: Simple waypoint interpolation (minimum jerk or linear).

**Implications**:
- No dynamic optimization
- May not be time-optimal
- No obstacle avoidance in trajectory

**Future Work**:
- Optimal trajectory generation
- Dynamic constraints
- Collision-aware planning

---

## 6. Task and Benchmarking

### 6.1 Task Scope

**Limitation**: Single sorting task only.

**Out of Scope**:
- Multi-step tasks beyond sorting
- Task replanning or adaptation
- Handling unexpected objects
- Collaboration with other robots

### 6.2 Randomization

**Limitation**: Limited randomization in benchmark.

**Randomized**:
- Tube positions within rack holes (small perturbations)
- Tube orientations (vertical ±5°)
- Category arrangement

**Not Randomized**:
- Rack positions
- Table properties
- Robot initial configuration
- Lighting (Version 1)

**Future Work**: Broader domain randomization for robustness evaluation

### 6.3 Performance Targets

**Status**: Aspirational targets, not guaranteed achievable.

**Targets**:
- Success rate >95%
- Average time <120s
- Grasp success >98%

**Limitation**: Actual performance determined empirically; may require multiple tuning iterations.

---

## 7. Software and Dependencies

### 7.1 Platform Support

**Tested Platform**: Windows 11

**Limitation**: Linux and macOS compatibility not verified.

**Future Work**: Cross-platform testing and validation.

### 7.2 Dependency Versions

**Status**: Pinned for reproducibility.

**Limitation**: New versions of MuJoCo, Mink, or other dependencies may introduce breaking changes.

**Mitigation**: Version pins in `pyproject.toml` and `uv.lock`.

### 7.3 Performance

**Limitation**: No performance optimization performed.

**Implications**:
- Simulation may run slower than real-time
- Benchmark may take significant wall-clock time

**Future Work**: Profiling and optimization if needed.

---

## 8. Documentation and Validation

### 8.1 Parameter Verification

**Many parameters are ASSUMED**:
- Tube mass and inertia
- Friction coefficients
- Contact stiffness and damping
- Control gains

**Implication**: Performance depends on accuracy of assumptions.

**Mitigation**: Document provenance, tune empirically, validate in simulation.

### 8.2 Real-World Transfer

**Limitation**: No real-world validation.

**Sim-to-Real Gap**:
- Contact dynamics differ
- Sensor noise present
- Latency and delays
- Calibration errors
- Environmental variations

**Future Work**: Sim-to-real transfer research, domain randomization, real robot validation.

---

## 9. Safety and Clinical Use

### 9.1 Not for Clinical Deployment

**CRITICAL LIMITATION**: This is a research simulation project.

**Not Validated**:
- Clinical laboratory protocols
- Safety standards for medical devices
- Handling of real patient samples
- Contamination prevention
- Regulatory compliance

**Warning**: This software must NEVER be used to control real medical equipment or handle actual patient samples.

### 9.2 Simulated Categories Only

**Limitation**: Tube categories and handling procedures are for robotics research purposes only.

**Implication**: Not representative of validated clinical laboratory workflows.

---

## 10. Future Extensions

**Features deferred beyond Phase 9**:

1. **Filled tubes with liquid dynamics**
2. **Deformable tube and cap models**
3. **Multi-arm coordination**
4. **Learning-based control policies**
5. **Real-world robot deployment**
6. **Advanced perception (depth cameras, tactile sensing)**
7. **Task generalization beyond sorting**
8. **Human-robot collaboration**
9. **Failure mode classification and analysis**
10. **Sim-to-real transfer validation**

---

## 11. Known Risks

| Risk | Likelihood | Impact | Mitigation |
|------|------------|--------|------------|
| Gripper design inadequate | Medium | High | Phase 1 analysis before implementation |
| Insertion tolerance too tight | Medium | Medium | Empirical tuning in Phase 5 |
| IK solver fails frequently | Low | High | Test coverage, fallback strategies |
| Performance below targets | Medium | Low | Iterative tuning, documented limitations |
| Cross-platform issues | Medium | Low | Focus on Windows, defer other platforms |

---

## 12. Assumptions Requiring Validation

**If pursuing real-world deployment, validate**:

1. Tube mass and inertia (measure actual tubes)
2. Friction coefficients (tribology testing)
3. Gripper-tube contact mechanics (force measurements)
4. Insertion force profiles (empirical data)
5. Control gains (system identification)
6. Rack dimensional tolerances (manufacturing specs)
7. Task success criteria (domain expert review)

---

**Summary**: LabArm is a valuable simulation tool for robotics research but has significant limitations. It models an idealized scenario with perfect perception, simplified physics, and unverified parameters. Results should be interpreted in this context.

**Recommendation**: Use LabArm to develop and validate manipulation algorithms, then validate on real hardware with appropriate safety measures if real-world deployment is pursued.

---

**Version**: 1.0  
**Last Updated**: December 30, 2026  
**Status**: Phase 0 — Limitations documented

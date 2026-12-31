# LabArm Development Phases

**Complete implementation roadmap from foundation to demonstration**

---

## Phase 0: Project Foundation and Engineering Specification

**Status**: ✅ COMPLETE (2026-12-30)

### Objective

Establish project foundation with complete technical specification, dependency management, configuration schemas, and development guidelines before any implementation begins.

### Engineering Tasks

- [x] Define authoritative technical specification
- [x] Establish dependency management (PEP 621 + uv)
- [x] Create configuration schemas for all subsystems
- [x] Document software architecture and interfaces
- [x] Define development phases P0-P9 with gate criteria
- [x] Establish coding standards and agent development rules
- [x] Document known limitations and assumptions
- [x] Create repository structure

### Files Created

**Root**:
- `.gitignore`
- `pyproject.toml`
- `uv.lock`
- `README.md`
- `AGENTS.md`

**Documentation**:
- `docs/spec.md`
- `docs/phases.md` (this file)
- `docs/progress.md`
- `docs/interfaces.md`
- `docs/design/system_design.md`
- `docs/design/robot_design.md`
- `docs/design/gripper_design.md`
- `docs/design/tube_design.md`
- `docs/design/rack_design.md`
- `docs/design/environment_design.md`
- `docs/limitations.md`

**Configuration**:
- `configs/simulation.yaml`
- `configs/robot.yaml`
- `configs/gripper.yaml`
- `configs/tube.yaml`
- `configs/rack.yaml`
- `configs/task.yaml`
- `configs/layout.yaml`
- `configs/benchmark.yaml`

### Dependencies

None (this is the first phase)

### Expected Deliverables

- Complete, internally consistent technical specification
- All configuration parameters documented with units and provenance
- Software architecture with defined component interfaces
- Development rules and phase-gate criteria
- Empty repository structure ready for implementation

### Testing Strategy

- Manual review of documentation completeness
- Verification of internal consistency
- Configuration schema validation
- Dependency resolution test

### Completion Criteria

- [x] All 26 files created with substantive content
- [x] No conflicting specifications between documents
- [x] All assumptions clearly marked (VERIFIED/ASSUMED/TUNABLE/DERIVED)
- [x] All component interfaces defined with contracts
- [x] BD Vacutainer dimensions correctly specified (13mm body, 16.5mm cap, 81mm total)
- [x] Rack spacing marked as DEFERRED pending gripper analysis
- [x] pyproject.toml uses PEP 621 format with pinned dependencies
- [x] uv.lock file present
- [x] QP solver explicitly included
- [x] No implementation code in src/
- [x] Phase roadmap P0-P9 complete with gate criteria

### Next Phase Prerequisites

✅ All criteria satisfied — ready to proceed to Phase 1

---

## Phase 1: Mechanical Design and Geometric Analysis

**Status**: COMPLETE - accepted provisional simulation baseline (2026-12-30)

### Objective

Establish internally consistent nominal tube, gripper, rack, insertion-budget and frame definitions for the simulation. Values without measured or manufacturer support remain explicitly provisional or assumed. Manufacturing drawings, adapter measurements, physical tolerance validation and complete physical swept-envelope validation are not required to start Phase 2.

### Engineering Tasks

- [x] Specify the nominal V-groove angle, depth, profile and fingertip dimensions
- [x] Record nominal grasp location, cap-interface clearance and gripper envelope assumptions
- [x] Derive and document the candidate rack pitch and clear apertures
- [x] Define explicit rack collision components that leave open tube passages
- [x] Document initial contact parameter estimates without claiming calibrated values
- [x] Calculate the two-term insertion budget and identify the failed 14 mm round-hole candidate
- [x] Define right-handed robot, table, rack, hand and TCP datums with an explicit assumed H-to-TCP transform
- [x] Generate preliminary visual fingertip meshes and provide a reproducible generator
- [x] Add geometry calculation helpers and tests
- [x] Update configurations, design references, progress and unresolved-issue records

### Deliverables

- Provisional V-groove fingertip STL visual assets
- Geometric calculations and explicit rack collision construction recipe
- Configuration values with provenance and units
- Coordinate-frame and layout assumptions
- Reproducible calculation tests and mesh generator
- Deferred manufacturer, adapter, physical tolerance and swept-envelope limitations

### Completion Criteria

- [x] Nominal tube, cap, gripper and rack values are internally consistent and provenance-labelled
- [x] Tube body and cap are specified as separate collision geoms on one independent free body
- [x] Rack collision recipe leaves open apertures and defines support pads separately
- [x] Nominal gripper envelope, cap clearance and rack pitch calculations are documented
- [x] Insertion arithmetic is calculated; candidate assumptions and physical-validation limitation are explicit
- [x] Coordinate frames and the assumed Panda hand-to-TCP transform are documented
- [x] Calculation tests and mesh generation checks pass
- [x] Remaining physical/manufacturer uncertainties are recorded as deferred, non-blocking items

### Gate Conditions

Phase 2 may start with this provisional simulation baseline. Phase 1 does not claim manufacturing validation, measured tube properties, physical tolerance validation, or complete physical swept-envelope clearance. Phase 2 must still compile and validate the actual simulation scene and its collision geometry.

---

## Phase 2: MuJoCo Scene Construction and Physics Validation

**Status**: COMPLETE — accepted and committed as `0319911454680ff16634bc5b6702a50c264952f9`.

### Objective

Implement MuJoCo scene builder, integrate Panda model from Menagerie, attach custom V-groove gripper, generate tube and rack models, assemble complete laboratory environment, and validate physics behavior.

### Engineering Tasks

- [ ] Implement configuration loading system (`tubesim.config`)
- [ ] Create scene builder framework using MjSpec
- [ ] Load Franka Panda from Menagerie
- [ ] Attach custom V-groove gripper to Panda wrist
- [ ] Generate tube models with correct dimensions and inertia
- [ ] Generate rack models with finalized hole spacing
- [ ] Create laboratory table and environment
- [ ] Set material properties (friction, restitution, stiffness)
- [ ] Configure contact parameters
- [ ] Implement scene reset and randomization
- [ ] Implement basic viewer for visualization
- [ ] Validate physics: gravity, contacts, friction
- [ ] Test tube dropping and rolling behavior
- [ ] Verify no interpenetration or instability
- [ ] Write physics validation tests

### Files to Create

**Source Code**:
- `src/tubesim/__init__.py`
- `src/tubesim/config.py`
- `src/tubesim/model/__init__.py`
- `src/tubesim/model/scene_builder.py`
- `src/tubesim/model/geometry.py`
- `src/tubesim/model/rack_builder.py`
- `src/tubesim/model/tube_builder.py`
- `src/tubesim/model/model_ids.py`
- `src/tubesim/simulation/__init__.py`
- `src/tubesim/simulation/runtime.py`
- `src/tubesim/simulation/reset.py`
- `src/tubesim/simulation/viewer.py`
- `src/tubesim/utils/__init__.py`
- `src/tubesim/utils/logging.py`
- `src/tubesim/utils/validation.py`

**Tests**:
- `tests/conftest.py`
- `tests/test_config.py`
- `tests/test_geometry.py`
- `tests/test_scene.py`
- `tests/test_physics_integrity.py`

**Scripts**:
- `scripts/build_robot.py`
- `scripts/inspect_model.py`

### Files to Modify

- Configuration files may need physics parameter tuning

### Dependencies

- Phase 0 complete (specification)
- Phase 1 complete (gripper geometry and rack spacing finalized)

### Expected Deliverables

- Working scene builder that assembles complete environment
- Compiled MuJoCo model with Panda + custom gripper
- Tube and rack models with correct geometry
- Physics validation confirming realistic behavior
- Visualization capability for debugging
- Passing physics integrity tests

### Testing Strategy

- Unit tests: Configuration loading, geometry calculations
- Integration tests: Scene compilation, model validation
- Physics tests: Drop tubes, check contact forces, friction behavior
- Visual inspection: Verify dimensions and appearance
- Regression tests: Ensure scene builds consistently

### Completion Criteria

- [ ] Scene builder compiles valid MuJoCo model
- [ ] Panda model loaded from Menagerie correctly
- [ ] Custom gripper attached with correct kinematics
- [ ] Tube models have correct dimensions (13mm body, 16.5mm cap, 81mm length)
- [ ] Rack models use finalized hole spacing
- [ ] All bodies, geoms, and joints have meaningful names
- [ ] Material properties set according to configuration
- [ ] Physics tests pass: gravity, contacts, friction, stability
- [ ] Viewer displays scene correctly
- [ ] No warnings or errors during model compilation
- [ ] All tests pass: test_config, test_geometry, test_scene, test_physics_integrity

### Gate Conditions

🚫 **Cannot proceed to Phase 3 until:**
- MuJoCo model compiles without errors
- Physics validation tests pass
- Scene visualization confirms correct geometry

---

## Phase 3: Robot Movement and Control

**Status**: COMPLETE — accepted 2026-12-31 after headless and interactive motion validation.

### Objective

Implement live-state Panda arm control using the existing Menagerie position servos and Mink differential IK. The `tube_00` demonstration follows a joint-space minimum-jerk reference; MuJoCo forward kinematics derives each world-frame TCP target for live-state IK. Demonstrate a smooth, collision-checked move from configured home to a reachable approach pose above `tube_00`, hold, and return home. Gripper actuation and tube manipulation are outside this phase.

### Engineering Tasks

- [x] Implement Panda arm state and original position-actuator mapping
- [x] Integrate Mink differential IK with configured DAQP backend
- [x] Freeze gripper and dynamic-object DOFs during arm IK
- [x] Implement smooth bounded approach, hold, and home-return execution
- [x] Check robot/table/rack/tube/self contacts over every simulated step
- [x] Measure TCP and home errors and tube pose changes
- [x] Write robot-state, IK, orientation, and motion acceptance tests

### Files to Create

**Source Code**:
- `src/tubesim/robot/__init__.py`
- `src/tubesim/robot/arm_controller.py`
- `src/tubesim/robot/robot_state.py`
- `src/tubesim/planning/__init__.py`
- `src/tubesim/planning/ik.py`
- `src/tubesim/planning/trajectory.py`
- `src/tubesim/simulation/motion.py`

**Tests**:
- `tests/test_robot.py`
- `tests/test_kinematics.py`
- `tests/test_motion.py`

**Scripts**:
- `python -m tubesim --motion-demo` (interactive motion demo)

### Files to Modify

- `configs/robot.yaml` — Mink, trajectory, and motion acceptance parameters

### Dependencies

- Phase 2 complete (scene with robot model)

### Expected Deliverables

- Live-state Mink controller integrated with original Panda position servos
- Non-arm DOF freezing and explicit joint/velocity limits
- Measured approach, hold, and home-return demonstration above `tube_00`
- Collision and tube-state validation through the complete path
- Passing robot, IK, and motion acceptance tests

### Testing Strategy

- Unit tests: FK accuracy, IK convergence
- Integration tests: Full trajectory execution
- Performance tests: IK solve time, tracking accuracy
- Stress tests: Joint limits, QP failure, and unintended contact handling
- Viewer test: Run the actual motion demonstration interactively

### Completion Criteria

- [x] Mink differential IK initializes and returns finite arm velocities
- [x] Both gripper DOFs and every tube free-joint DOF remain frozen in IK
- [x] Commands respect compiled joint ranges and configured velocity limits
- [x] TCP reaches the selected approach within 5 mm and 0.03 rad (measured: 3.620 mm, 0.02857 rad)
- [x] Panda returns home within 0.01 rad maximum joint error (measured: 0.009903 rad)
- [x] Every tube remains within 0.1 mm and 0.1° of its initial pose (measured maximum: 0.00673 mm, 0 rad)
- [x] No robot/table/rack/tube or robot self-contact occurs along the executed path (0 collision events)
- [x] Headless and interactive motion demonstrations complete
- [x] All automated tests pass (16 passed)

### Gate Conditions

**Gate satisfied:** IK, smooth trajectory execution, and end-effector control were validated for the Phase 3 approach, hold, and home-return milestone. Phase 4 remains pending and requires separate authorization.

---

## Phase 4: Physical Gripper Operation and Grasp Validation

**Status**: ⏸️ PENDING

### Objective

Implement gripper actuation control, develop contact monitoring system, validate grasp stability detection, tune grasping forces, and verify secure tube grasping without crushing.

### Engineering Tasks

- [ ] Implement gripper controller (open, close, hold commands)
- [ ] Implement contact monitor (detect gripper-tube contacts)
- [ ] Implement grasp monitor (validate grasp stability)
- [ ] Test gripper opening and closing
- [ ] Validate contact detection accuracy
- [ ] Test grasping tubes in various orientations
- [ ] Tune grasp force threshold
- [ ] Verify no tube crushing or deformation
- [ ] Test grasp stability during motion
- [ ] Implement grasp failure detection
- [ ] Write gripper and grasp tests

### Files to Create

**Source Code**:
- `src/tubesim/gripper/__init__.py`
- `src/tubesim/gripper/controller.py`
- `src/tubesim/gripper/contact_monitor.py`
- `src/tubesim/gripper/grasp_monitor.py`

**Tests**:
- `tests/test_gripper.py`
- `tests/test_grasp.py`

### Files to Modify

- `configs/gripper.yaml` — Tune grasp force thresholds and parameters

### Dependencies

- Phase 3 complete (robot control working)

### Expected Deliverables

- Working gripper controller with open/close/hold commands
- Contact monitoring system detecting gripper-tube contacts
- Grasp stability validation confirming secure grasps
- Tuned parameters achieving reliable grasping
- Passing gripper and grasp tests

### Testing Strategy

- Unit tests: Gripper actuation, contact detection
- Integration tests: Full grasp sequence
- Stability tests: Grasp maintains during motion
- Failure tests: Detect and report grasp failures
- Edge cases: Misaligned tubes, partial contacts

### Completion Criteria

- [ ] Gripper opens and closes on command
- [ ] Contact monitor detects gripper-tube contacts accurately
- [ ] Grasp monitor validates stable grasps
- [ ] Robot grasps tubes securely without crushing
- [ ] Grasp maintained during lifting and transport
- [ ] Grasp failures detected reliably
- [ ] Tuned force thresholds work across all tube categories
- [ ] All tests pass: test_gripper, test_grasp
- [ ] No tubes dropped during test sequences

### Gate Conditions

🚫 **Cannot proceed to Phase 5 until:**
- Gripper reliably grasps tubes
- Grasp stability validated
- No tube damage during grasping

---

## Phase 5: Tube Insertion, Release, and Placement Verification

**Status**: ⏸️ PENDING

### Objective

Implement precise tube insertion control into rack holes, develop force-feedback insertion monitoring, validate release mechanism, verify alignment tolerances, and confirm repeatable placement accuracy.

### Engineering Tasks

- [ ] Implement insertion controller with force feedback
- [ ] Develop pre-insertion alignment routine
- [ ] Implement controlled descent with contact detection
- [ ] Create gripper release sequence
- [ ] Test insertion into rack holes from various approaches
- [ ] Validate alignment tolerance requirements (±1° angular, ±0.5mm lateral)
- [ ] Test force monitoring during insertion
- [ ] Verify tube remains vertical after release
- [ ] Implement insertion failure detection
- [ ] Test recovery from misalignment
- [ ] Write insertion and verification tests

### Files to Create

**Source Code**:
- `src/tubesim/manipulation/__init__.py`
- `src/tubesim/manipulation/pick_place.py`
- `src/tubesim/manipulation/insertion.py`
- `src/tubesim/manipulation/verification.py`

**Tests**:
- `tests/test_insertion.py`

### Files to Modify

- `configs/task.yaml` — Tune insertion parameters and tolerances

### Dependencies

- Phase 4 complete (reliable grasping)

### Expected Deliverables

- Working insertion controller guiding tubes into rack holes
- Force feedback detecting insertion progress and failures
- Validated alignment requirements achieving successful insertion
- Release mechanism leaving tubes stable in racks
- Passing insertion tests

### Testing Strategy

- Unit tests: Alignment calculations, force monitoring
- Integration tests: Full pick-place-insert sequences
- Tolerance tests: Insertion succeeds within spec, fails outside
- Repeatability tests: Consistent placement across trials
- Edge cases: Partial insertion, jamming, misalignment recovery

### Completion Criteria

- [ ] Robot inserts tubes into rack holes successfully
- [ ] Pre-insertion alignment achieves required tolerances
- [ ] Force feedback detects insertion completion
- [ ] Gripper release leaves tubes stable and vertical
- [ ] Insertion succeeds consistently (>95% in nominal conditions)
- [ ] Insertion failures detected and reported
- [ ] Alignment errors trigger recovery or retry
- [ ] All tests pass: test_insertion
- [ ] Verification confirms tube in correct hole after placement

### Gate Conditions

🚫 **Cannot proceed to Phase 6 until:**
- Insertion mechanism reliably places tubes in racks
- Alignment tolerances validated experimentally
- Release mechanism confirmed stable

---

## Phase 6: Automated Multi-Tube Sorting, State Machine, and Recovery

**Status**: ⏸️ PENDING

### Objective

Implement complete sorting task state machine, integrate perception-planning-control pipeline, develop error detection and recovery strategies, execute full multi-tube sorting episodes, and validate task-level behavior.

### Engineering Tasks

- [ ] Implement ground truth perception system
- [ ] Implement task state machine with all states and transitions
- [ ] Develop sorting scheduler (determine tube order)
- [ ] Integrate perception → planning → control pipeline
- [ ] Implement error detection and recovery logic
- [ ] Create episode runner for full sorting tasks
- [ ] Test sorting single tube end-to-end
- [ ] Test sorting all 8 tubes in sequence
- [ ] Validate error recovery (grasp failures, insertion failures)
- [ ] Test randomized initial configurations
- [ ] Implement episode logging
- [ ] Write sorting and state machine tests

### Files to Create

**Source Code**:
- `src/tubesim/perception/__init__.py`
- `src/tubesim/perception/interface.py`
- `src/tubesim/perception/ground_truth.py`
- `src/tubesim/tasks/__init__.py`
- `src/tubesim/tasks/state_machine.py`
- `src/tubesim/tasks/sorter.py`
- `src/tubesim/tasks/scheduler.py`
- `src/tubesim/tasks/failures.py`
- `src/tubesim/evaluation/__init__.py`
- `src/tubesim/evaluation/episode_runner.py`
- `src/tubesim/evaluation/episode_logger.py`

**Tests**:
- `tests/test_sorting.py`

**Scripts**:
- `scripts/run_episode.py`

### Files to Modify

- `configs/task.yaml` — Tune task-level parameters and timeouts

### Dependencies

- Phase 5 complete (insertion working)

### Expected Deliverables

- Complete sorting task executing start to finish
- State machine managing task flow with error recovery
- Ground truth perception providing tube states
- Episode runner executing randomized sorting tasks
- Logging system recording episode data
- Passing sorting tests

### Testing Strategy

- Unit tests: State transitions, scheduling logic
- Integration tests: Full episode execution
- Failure injection: Trigger and recover from errors
- Randomization tests: Various initial configurations
- Stress tests: Back-to-back episodes

### Completion Criteria

- [ ] State machine transitions correctly through all states
- [ ] Perception identifies all tube positions and categories
- [ ] Scheduler determines efficient sorting order
- [ ] Robot sorts all 8 tubes correctly in nominal conditions
- [ ] Error recovery handles grasp and insertion failures
- [ ] Episodes complete within timeout (or fail gracefully)
- [ ] Episode logger records all relevant data
- [ ] All tests pass: test_sorting
- [ ] Demo script runs complete sorting episode successfully

### Gate Conditions

🚫 **Cannot proceed to Phase 7 until:**
- Complete sorting task executes reliably
- Error recovery functional
- Episode logging captures necessary data

---

## Phase 7: Randomized Benchmark and Performance Evaluation

**Status**: ⏸️ PENDING

### Objective

Design comprehensive benchmark suite with randomized initial conditions, execute 100-episode evaluation, compute performance metrics, analyze failure modes, compare to baseline targets, and document system capabilities.

### Engineering Tasks

- [ ] Implement metrics computation module
- [ ] Implement benchmark orchestration system
- [ ] Design randomization strategies for robust evaluation
- [ ] Execute 100-episode benchmark suite
- [ ] Compute primary metrics: success rate, completion time
- [ ] Compute secondary metrics: grasp/insertion rates, drops, collisions
- [ ] Analyze failure modes and root causes
- [ ] Generate performance distribution plots
- [ ] Compare to baseline targets (>95% success, <120s avg time)
- [ ] Document performance characteristics
- [ ] Identify improvement opportunities
- [ ] Write benchmark tests

### Files to Create

**Source Code**:
- `src/tubesim/evaluation/metrics.py`
- `src/tubesim/evaluation/benchmark.py`

**Scripts**:
- `scripts/run_benchmark.py`
- `scripts/render_results.py`

**Outputs** (generated):
- `outputs/logs/benchmark_YYYYMMDD_HHMMSS.json`
- `outputs/metrics/summary_statistics.json`
- `outputs/plots/completion_time_distribution.png`
- `outputs/plots/success_rate_by_category.png`

### Files to Modify

- `configs/benchmark.yaml` — Set final benchmark parameters

### Dependencies

- Phase 6 complete (sorting task working)

### Expected Deliverables

- Benchmark suite executing 100 randomized episodes
- Comprehensive performance metrics and statistics
- Failure mode analysis with root causes
- Performance plots and visualizations
- Documented system capabilities and limitations
- Comparison to baseline targets

### Testing Strategy

- Validation: Metric calculations correct
- Repeatability: Benchmark results reproducible with same seed
- Statistical: Sufficient episodes for statistical significance
- Regression: Track performance over development iterations

### Completion Criteria

- [ ] Benchmark suite runs 100 episodes without crashing
- [ ] All metrics computed and logged correctly
- [ ] Primary metrics: Success rate, mean/std completion time
- [ ] Secondary metrics: Grasp success, insertion success, drops, collisions
- [ ] Failure mode analysis identifies root causes
- [ ] Performance distribution plots generated
- [ ] Results compared to baseline targets
- [ ] Documentation updated with actual performance
- [ ] Limitations identified and documented
- [ ] Recommendations for improvements recorded

### Gate Conditions

🚫 **Cannot proceed to Phase 8 until:**
- Benchmark completes successfully
- Performance metrics documented
- System capabilities validated

---

## Phase 8: Camera-Based Tube Localization and Classification

**Status**: ⏸️ PENDING (Future Extension)

### Objective

Implement camera-based perception to replace ground truth, develop RGB-based tube detection and pose estimation, implement color-based classification, integrate with existing control pipeline, and validate performance degradation compared to ground truth.

### Engineering Tasks

- [ ] Configure camera(s) in MuJoCo scene
- [ ] Implement camera rendering and image capture
- [ ] Develop tube detection algorithm (segmentation or detection)
- [ ] Implement pose estimation from visual features
- [ ] Develop color-based tube classification
- [ ] Integrate camera perception with control pipeline
- [ ] Test detection accuracy under various lighting
- [ ] Validate classification accuracy for all categories
- [ ] Compare performance to ground truth baseline
- [ ] Analyze failure modes (occlusion, lighting, etc.)
- [ ] Write camera perception tests

### Files to Create

**Source Code**:
- `src/tubesim/perception/camera.py`
- `src/tubesim/perception/color_classifier.py`

**Configuration**:
- `configs/camera.yaml`

**Tests**:
- `tests/test_camera_perception.py`

### Files to Modify

- `src/tubesim/perception/interface.py` — Ensure camera impl follows interface
- `configs/simulation.yaml` — Add camera rendering parameters

### Dependencies

- Phase 7 complete (baseline performance established)

### Expected Deliverables

- Camera-based perception system integrated
- Tube detection and pose estimation working
- Color-based classification achieving acceptable accuracy
- Performance comparison showing degradation from ground truth
- Documented vision limitations and failure modes

### Testing Strategy

- Unit tests: Detection, pose estimation, classification
- Integration tests: Full pipeline with camera perception
- Accuracy tests: Compare detected vs. true poses
- Robustness tests: Vary lighting, occlusion, orientation
- Performance tests: Compare success rates to ground truth

### Completion Criteria

- [ ] Camera renders RGB images from scene
- [ ] Detection identifies all visible tubes
- [ ] Pose estimation achieves <5mm position error (nominal)
- [ ] Classification achieves >90% accuracy
- [ ] Camera perception integrates with existing pipeline
- [ ] Sorting task runs with camera-only perception
- [ ] Performance degradation quantified and documented
- [ ] All tests pass: test_camera_perception
- [ ] Failure modes analyzed (occlusion, lighting, etc.)

### Gate Conditions

🚫 **Cannot proceed to Phase 9 until:**
- Camera perception functional
- Performance with vision documented
- Integration validated

---

## Phase 9: Portfolio Documentation, Demonstration, and Reproducible Release

**Status**: ⏸️ PENDING (Future)

### Objective

Create comprehensive portfolio documentation, generate demonstration videos, prepare reproducible release package, write detailed tutorials, finalize all documentation, and prepare project for external distribution.

### Engineering Tasks

- [ ] Generate demonstration videos of sorting task
- [ ] Create tutorial documentation for new users
- [ ] Write comprehensive API reference documentation
- [ ] Prepare reproducible installation package
- [ ] Create Docker container (optional)
- [ ] Write troubleshooting guide
- [ ] Document known issues and workarounds
- [ ] Prepare release notes and changelog
- [ ] Generate project showcase materials
- [ ] Archive final benchmark results
- [ ] Review and polish all documentation
- [ ] Prepare GitHub repository for public release (if applicable)

### Files to Create

**Documentation**:
- `docs/tutorials/getting_started.md`
- `docs/tutorials/running_benchmark.md`
- `docs/tutorials/customizing_config.md`
- `docs/api_reference.md` (auto-generated)
- `docs/troubleshooting.md`
- `CHANGELOG.md`
- `CONTRIBUTING.md` (if open-sourcing)

**Media**:
- `docs/media/demo_video.mp4`
- `docs/media/architecture_diagram.png`
- `docs/media/results_plots/`

**Configuration** (optional):
- `Dockerfile`
- `docker-compose.yml`

### Files to Modify

- `README.md` — Final polish and release-ready content
- All documentation — Final review and editing

### Dependencies

- Phase 8 complete (camera perception validated)
- OR Phase 7 complete if skipping camera perception

### Expected Deliverables

- Professional demonstration video
- Complete tutorial documentation
- Reproducible release package
- Polished README and documentation
- Archived benchmark results
- Project ready for portfolio or publication

### Testing Strategy

- Fresh installation test on clean system
- Tutorial walkthrough by external tester
- Documentation review for completeness and clarity
- Video quality review

### Completion Criteria

- [ ] Demonstration video shows complete sorting task
- [ ] Tutorial guides new users through installation and usage
- [ ] API reference documentation complete
- [ ] Installation reproducible on fresh system
- [ ] All documentation reviewed and polished
- [ ] Known issues documented in troubleshooting guide
- [ ] Release notes and changelog finalized
- [ ] Project archive created with all results
- [ ] Repository ready for sharing/publication

### Gate Conditions

✅ **Phase 9 completion marks project release-ready**

---

## Phase Dependencies Graph

```
P0 (Foundation)
 ↓
P1 (Mechanical Design)
 ↓
P2 (Scene Construction)
 ↓
P3 (Kinematics & Control)
 ↓
P4 (Gripper & Grasp)
 ↓
P5 (Insertion)
 ↓
P6 (Full Sorting Task)
 ↓
P7 (Benchmark)
 ↓ (optional)
P8 (Camera Perception)
 ↓
P9 (Documentation & Release)
```

**Critical Path**: P0 → P1 → P2 → P3 → P4 → P5 → P6 → P7 → P9

**Optional Extension**: P8 (Camera Perception) can be skipped for initial release

---

## Development Principles

### Phase-Gate Discipline

- Complete each phase fully before starting the next
- Satisfy all completion criteria before advancing
- Do not implement features from future phases early
- Maintain focus on current phase objectives

### Iterative Refinement

- Within each phase, iterate until criteria satisfied
- Tune parameters empirically, document results
- Address issues as they arise, do not defer problems
- Test continuously throughout implementation

### Documentation Discipline

- Update documentation as implementation progresses
- Keep configuration files synchronized with code
- Document design decisions and tradeoffs
- Maintain honest progress tracking

### Quality Standards

- All tests must pass before phase completion
- Code reviewed for clarity and maintainability
- Performance meets or exceeds requirements
- Limitations honestly documented

---

**Current Phase**: Phase 1 COMPLETE - provisional simulation baseline accepted

**Next Phase**: Phase 2 (MuJoCo Scene Construction and Physics Validation)

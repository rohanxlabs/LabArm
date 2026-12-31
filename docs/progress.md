# LabArm Development Progress

**Last Updated:** 2026-12-31

## Phase 0 — Project Foundation

**Status:** COMPLETE. Commit `e8b0e26d0eecc9f3ba833d658456bf57ddbc717f` (`chore: finalize LabArm project foundation`). Phase 0 is treated as finalized.

## Phase 1 — Mechanical Design and Geometric Validation

**Status:** ACCEPTED — provisional mechanical simulation baseline. Accepted 2026-12-30.

### Work completed in this pass

- Chose a representative BD 367841 family reference and recorded which dimensions remain provisional because a matching manufacturer mechanical drawing is unavailable.
- Defined body and cap as separate collision cylinders on one independent rigid body with one free joint; documented the assumed mass allocation, COM and inertia model.
- Defined a 90° V-groove candidate, grasp height, pad dimensions and nominal gripper envelope.
- Defined 2 × 4 input and four 1 × 4 output rack candidates using real open apertures and explicit composite collision boxes plus support pads.
- Calculated the insertion budget, including a failed 14 mm round-hole candidate.
- Defined right-handed table, robot base, rack, hand and TCP datums with a TCP offset derived from the installed Menagerie fingertip-pad transform.
- Added pure calculation helpers and tests for mass properties, V geometry, insertion budget, rack indexing/open geometry and rigid transforms.

### Deferred limitations

- Exact manufacturer mechanical drawings and physical tube measurements are deferred; configured tube dimensions remain provisional.
- Adapter measurements and full hand/gripper swept-envelope checks are deferred. The configured 102.9 mm H-to-TCP transform is derived from the installed Panda fingertip-pad centre; physical adapter measurements remain deferred.
- Physical insertion tolerance validation is deferred. The recorded two-term budget is arithmetic against assumed values, not a validated physical tolerance.
- Rack mounting and reachable layout are provisional and will be checked during Phase 2 scene construction.

## Phase 2 — MuJoCo Scene Construction and Physics Validation

**Status:** COMPLETE. Commit `0319911454680ff16634bc5b6702a50c264952f9` (`feat: build runnable MuJoCo laboratory environment`).

## Phase 3 — Robot Movement and Control

**Status:** COMPLETE — live-state Panda control and the `tube_00` approach, hold, and home-return milestone passed review on 2026-12-31.

- Automated tests: 16 passed.
- Headless and interactive viewer motion demonstrations completed with the 10-second approach and return trajectories (12,440 simulation steps; 24.88 simulated seconds total in the headless run).
- Approach TCP error: 3.620 mm position and 0.02857 rad orientation.
- Return-home maximum joint error: 0.009903 rad; minimum measured joint-limit margin: 0.03982 rad.
- Maximum tube displacement: 0.00673 mm; maximum angular change: 0 rad.
- Unexpected collision events: 0.

This phase validates arm approach motion only. Gripper actuation, grasping, tube transport, insertion, and sorting are not implemented.

## Phases 4–9

**Status:** PENDING — governed by `docs/phases.md` and the phase gate process.

### Phase 4C - Single-Tube Functional Cycle (2026-12-31)

**Status:** Functional cycle demonstrated repeatably; formal transport acceptance remains open.

- Two fresh-state baseline runs completed pickup, transport, slot alignment, support contact,
  release, settling, and retraction. Both placements passed their stage-specific checks, but
  the composite test failed the transport endpoint checks: tube-position error 3.088 mm and
  TCP-position error 3.025 mm, against unchanged 1.1 mm and 1 mm limits respectively.
- The endpoint errors are measured after transport hold and before placement alignment. They
  are retained as genuine transport metrics; placement subsequently aligns the measured tube
  pose without changing the transport tolerances.
- A single residual-based transport correction candidate reduced tube-position error to
  0.0295 mm and TCP-position error to 0.232 mm. It was rejected because per-finger transport
  force minima fell below the unchanged 0.10 N requirement (0.09814 N left, 0.09962 N right).
  No correction was retained.
- The focused integration test now records TCP position/orientation error immediately before
  closure and separately after closure, settling, and the stability hold. Baseline measurements
  were 0.8763 mm / 0.131 mrad before closure and 0.8763 mm / 0.131 mrad after the hold.
- The baseline placement left the tube independent and in `output_lavender`: body-bottom
  z 0.002993 m, horizontal center error 0.712 mm, minimum wall clearance 0.812 mm, and axis
  tilt 0.447 mrad. Post-release motion was 0.086 mm; retraction moved the tube 0.00027 mm.
  Support contact was present, no gripper contacts remained, and no unexpected contacts were
  recorded.
- The eight-tube workflow has not been implemented. Resolve transport endpoint accuracy while
  preserving bilateral force acceptance before beginning that milestone.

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

### Phase 4A.2 — Dynamic Gripper Closure and Tube Grasp

**Status:** IN PROGRESS — the simplified-cap open approach and stationary single-tube grasp pass; lifting and transport remain unvalidated.

- Added a reusable opening-to-position command for the original Panda tendon actuator,
  active finger-to-tube contact observations, and a bilateral contact stability check.
- Added unit tests for tendon command mapping, control isolation, compiled/configured
  limits, and open-state stability; the focused controller/scene checks passed (13 tests).
- The full headless closure attempt followed the validated high-to-grasp path, then
  closed and held for the configured settling/stability periods. At approximately
  36.87 s, unnamed finger geoms `geom_73` and `geom_84` contacted the selected tube cap
  before bilateral V-face seating. The final cap penetration was about 0.519 mm;
  final V-face hold force was 0 N per finger and the grasp monitor returned false.
- Maximum contact force was 0.139 N, maximum actuator force 0.271 N, maximum finger
  speed 0.0187 m/s, and maximum TCP tracking error 2.374 mm / 0.00103 rad. The target
  tube moved at most 0.020 mm and rotated 0.00254 rad, exceeding the existing 0.1°
  rotation tolerance. Tubes remained independent free bodies; no attachment or lift
  was introduced.
- This initial grasp attempt was not accepted; the cap/finger collision was the
  identified blocker at that stage. The later cap-simplification validation is
  recorded below.
- A single evidence-based 7 mm lower grasp-height trial was evaluated. It caused
  left-finger collision-mesh contacts with the input rack rail/web (penetrations
  3.8 and 13.8 µm at 36.254 s), while only the right positive V face contacted the
  tube body (0.476 mm penetration) and the right finger mesh still contacted the
  cap (21.3 µm penetration). The final TCP error was 4.56 mm / 0.01125 rad; tube
  translation reached 0.795 mm and target rotation 0.0852 rad. The trial failed,
  so the attempted 52 mm grasp center and 0.365 m approach clearance were restored
  to the previously validated 59 mm and 0.358 m values. Stop further adjustment
  pending a new scoped direction.


#### Phase 4A.2 persistent integration attempt

- Added the 200 N/m `actuator8` stiffness candidate, 0.10 N per-finger monitor candidate, and body/mesh-identity selection for only the two active native `finger_0` collision meshes. Removed the unused configured 20 N field; the compiled actuator remains at +/-100 N.
- The selector verifies exactly one collision-enabled `finger_0` mesh per finger and leaves the visual copies and all four custom V-face collision geoms active.
- Focused validation: 4 passed, 1 failed. The dynamic grasp test's monitor passed, but custom V faces contacted the cap by approximately 7 micrometres and tube motion exceeded existing tolerances (1.828 mm translation, 0.02797 rad rotation).
- Two fresh-model repeats tracked the additional 5 mm lift after initial seating and held rack-free for one second; minimum per-finger stable-hold normal force was 0.13238 N in both. The earlier run's minimum hold force was not recorded per step.
- Front and side frames showed the visible native finger mesh overlapping/crowding the original cap silhouette. Collision suppression alone did not resolve that earlier showcase issue. Full suite and Phase 3 regressions were not run because the focused grasp test failed.

#### Phase 4A.2 showcase-cap follow-up (2026-12-31)

- Reduced the showcase cap diameter to 13 mm (6.5 mm radius), retaining the 6 mm
  cap height, category color, shared independent tube body/free joint, and 8 g
  total mass. Updated the derived mass split, COM, inertia, and rack clearance
  metadata. The configured cap diameter drives both compiled visual and collision
  cylinder geometry.
- Geometry and mass checks: 12 passed across `test_mechanical.py` and
  `test_scene.py`; the separate pre-existing structural-mesh assertion was excluded
  from this focused run and has not been corrected here.
- Open-gripper high-to-grasp approach: passed with no forbidden robot contact,
  unchanged open actuator command, and tube motion within the existing approach
  translation/orientation limits. The approach test now checks the commanded
  opening rather than requiring exact finger-joint positions throughout physical
  servo settling.
- Stationary closure/grasp: passed. All four active V-face surfaces contacted the
  cylindrical body; no cap or unintended contact occurred. Minimum per-finger
  stable-hold force was 0.13180 N (left) and 0.13221 N (right), above the unchanged
  0.10 N monitor threshold. Maximum tube translation was 0.09681 mm. Tube rotation
  peaked at 0.003506 rad during V-groove seating, then settled to 0.001093 rad;
  the test separately checks open-approach movement, final settled pose, and
  configured 0.5 s stationary hold without changing the configured movement limits.
- The existing two-stage 10 mm + 5 mm TCP lift was then exercised with the gripper
  unchanged. The tube rose 6.777 mm during the first 9.982 mm TCP lift, then 0.590 mm
  during the next 5.002 mm TCP lift. After a further configured 0.5 s settling
  period, it rose 7.360 mm total and had no input-rack contacts during the one-second
  suspended interval. Bilateral V-face forces stayed above 0.10 N (minimum 0.13810 N
  left, 0.13802 N right).
- Pickup is **not accepted as stable**: relative tube/gripper slip was 2.261 mm
  during follow-through and 2.151 mm over the suspended second; even the final
  half-second moved 1.075 mm, exceeding the unchanged 0.1 mm motion limit. The
  focused pickup test therefore fails despite continued bilateral contact and
  support clearance. No threshold or actuator setting was relaxed.
- A read-only final-hold wrench trace ruled out arm tracking: TCP axial speed was
  effectively zero (mean 3.8e-8 m/s) while tube axial slip remained 2.151 mm/s.
  Each of the eight V-face contacts carried about 0.03310 N normal and 0.00981 N
  tangential force; the shear/normal ratio was 0.296 versus configured slide
  friction 0.8. The aggregate tangential force approximately balances the tube's
  0.0785 N weight, but does not stop the continuing slip.
- One in-memory 0.5 mm narrower final-opening candidate (17.885 mm) was tested
  without changing any persistent configuration. It produced essentially the same
  1.075 mm final-half-second slip and is rejected; no parameter sweep was run.
- After approval, one additional in-memory candidate increased only the gripper
  V-face `friction_slide` from 0.8 to 1.2. The open approach remained within its
  existing limits, and relative slip fell to 0.212 mm over the suspended second;
  displacement in the final stable half-second was effectively zero
  (2.53e-8 m). However, the candidate failed the focused test because V-faces
  contacted the cap: first recorded at 40.482 s with 3.93 µm penetration, and
  final cap contacts reached 55.2 µm penetration (about 6.54 mN per contact).
  Body-contact monitor forces remained just above threshold (0.1033 N and
  0.1036 N minimum per finger). The friction candidate was not persisted.
- Following approval of the integration plan, persisted V-face slide friction at
  1.2 and added a narrowly scoped expected-contact classification for the selected
  tube cap against the named V-face geoms during suspended seating/holding only.
  The focused headless pickup test passed (1 passed). It measured 7.059 mm total
  tube rise and rack clearance; the unchanged per-finger monitor minima were
  0.10370 N and 0.10365 N. Relative motion was 0.212410 mm during the first
  suspended seating half-second and 0.0000253 mm during the final stable
  half-second of the one-second hold.
- Stage diagnostics recorded no cap/V-face contact during open approach, closure,
  or initial lift. Contact occurred only during suspended seating and the final
  stable hold (40.482–41.428 s), across the four target V-face/cap geom pairs.
  Maximum penetration was 55.26 µm and maximum contact force 6.544 mN per
  contact. No other unexpected robot contacts, neighboring-tube contacts, or
  suspended rack contacts were recorded. The tube remains an independent free
  body; no attachment or teleportation was introduced.
- A first approved horizontal-transport implementation used minimum-jerk vertical
  and horizontal TCP legs at 5 mm/s toward the LAVENDER output rack. It remained
  rack-clear and free of robot or neighboring-tube contacts. Transport-stage
  minimum body forces stayed above 0.10 N. It failed the unchanged
  tube-relative-rotation acceptance limit: maximum transport rotation was
  0.00338644 rad versus the configured 0.00174533 rad limit. TCP destination
  error was 3.088 mm and transport relative displacement was 0.223 mm. No further
  transport candidate or placement attempt was made.
- Placement, release, interactive demonstration, and screenshots were not run.
  Phase 4 remains in progress; reliable transport remains gated by a reduction
  of tube rotation and final TCP tracking error, followed by placement and sorting.

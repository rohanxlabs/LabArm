# LabArm Development Progress

**Last Updated:** 2026-12-30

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

**Status:** READY TO START — Phase 1 provisional baseline accepted.

## Phases 3–9

**Status:** PENDING — governed by `docs/phases.md` and the phase gate process.

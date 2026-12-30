# LabArm Unresolved Issues

**Last Updated:** 2026-12-30

Values labelled assumed, provisional, or tunable remain estimates. No unverified value in this list is a confirmed engineering specification.

## Deferred baseline limitations

### Tube product traceability — deferred, non-blocking

BD catalog 367841 is a representative product identity, but a manufacturer mechanical drawing matching the simulated cap and body envelope has not been obtained. The 16.5 mm capped diameter and 81 mm overall length remain secondary family references; wall, cap construction and 8 g mass are assumptions. Keep those values provisional. Exact manufacturer drawings and physical tube measurements are deferred and do not block Phase 2 simulation work.

### Adapter, TCP and gripper envelope — deferred, non-blocking

The 102.9 mm `H` to `P` transform is derived from the installed Menagerie finger pad. A physical adapter measurement is still deferred. Adapter measurements and a manufacturing CAD fit check are deferred. Phase 2 may use the stated transform and must check that the chosen collision geometry compiles and behaves in the scene; the absent physical adapter measurement is not a Phase 2 gate.

### Rack mounting and layout — provisional

Rack apertures and explicit composite collision dimensions are internally parameterized. Table dimensions, base mounting plane and rack locations are simulation assumptions. Phase 2 must establish a runnable reachable scene and inspect simulated collisions; manufacturing mounting hardware and physical swept-envelope validation are deferred.

### Combined insertion tolerance — arithmetic candidate; physical validation deferred

The two-term candidate `0.5 mm + 40 mm*tan(1°) = 1.1982 mm` is below the assumed 1.5 mm square-aperture inscribed clearance by 0.3018 mm. The 14 mm round-hole candidate fails by 0.6982 mm. This arithmetic is not physical tolerance validation. Tube straightness, aperture position/axis, rack fabrication, TCP calibration and compliance remain outside the budget; defer physical validation to Phase 5 and do not treat it as a Phase 2 blocker.

## Future phase items

### Contact calibration — Phases 2–4

Tube/gripper/rack friction and contact compliance values are initial simulation estimates. Calibrate sensitivity and document selected simulation values during physics and gripper validation. They are not material test results.

### Dynamic mass validation — Phase 2

The 8 g tube mass and collision-volume uniform-density split/inertia are assumptions. Weigh the chosen empty representative tube or retain the explicit approximation with sensitivity notes.

### Robot control/model validation — Phases 2–4

Confirm hand geometry integration, Panda actuator values, TCP mounting offset, reachability and collision behavior during their authorized implementation phases. No movement or scene work is included in Phase 1.

### Insertion controller evaluation — Phase 5

Test actual insertion with the selected opening and full combined tolerance budget. Do not call the Phase 1 arithmetic pass physical validation.

## Issue summary

| Issue | Current status | Target |
|---|---|---|
| Manufacturer tube drawing and exact SKU | Deferred; geometry remains provisional | Future physical refinement; non-blocking for P2 |
| Adapter/TCP measurements and complete physical gripper envelope | Explicit simulation assumption; measurements deferred | Sim collision checks in P2; physical measurements deferred |
| Rack mounting and swept clearance | Provisional simulation layout | Reachable scene and simulated checks in P2 |
| Combined insertion tolerances | Two-term arithmetic only; physical validation deferred | P5 insertion validation |
| Contact parameter calibration | Initial estimates | P2–P4 |
| Mass and inertia measurement | Collision-volume approximation | P2 |

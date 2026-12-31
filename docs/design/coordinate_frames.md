# Coordinate Frames and Mounting Datums

## Convention

Every frame is right-handed. Pose transforms map coordinates in a child frame into its parent; quaternions use `[w,x,y,z]`. Lengths are metres. `W` has its origin at the Panda base mounting-plane centre, +X forward into the work area, +Y to the robot's left, and +Z up. The Panda base frame `B` is coincident with `W` in the current nominal layout.

## Frames

| Frame | Parent | Origin / axes | Status |
|---|---|---|---|
| `W` | — | Panda base mounting-plane centre | Layout datum assumption |
| `B` | `W` | coincident, identity rotation | Nominal mounting assumption |
| `T` | `W` | table top centre; axes parallel to W; translation `[0.300,0,0]` | Assumed table location |
| `R_in`, `R_lav`, `R_blue`, `R_red`, `R_green` | `T` | rack bottom-centre mounting datum; +X along four-hole row, +Y along row count | Provisional layout |
| `H` | Panda kinematic tree | Menagerie `hand` body frame | Source body exists; no TCP site assumed |
| `P` | `H` | scene TCP at midpoint of the original Panda fingertip pads, +Z along tube toward cap | 102.9 mm is derived from Menagerie body/geom transforms; adapter measurements remain deferred |

Rack translations in T are respectively `[0.10,0,0]`, `[0.20,-0.15,0]`, `[0.20,0.15,0]`, `[0,-0.15,0]`, and `[0,0.15,0]`, all metres, with identity rotations. Thus their W origins are obtained by adding `[0.30,0,0]`. The table bottom-centre is `[0.30,0,-0.75]` in W and its assumed surface is z=0.

The Panda hand-to-TCP transform is translation `[0,0,0.1029] m` and quaternion `[0,1,0,0]` in `[w,x,y,z]` order, expressed in H. The translation is derived from the installed Menagerie finger-body offset plus the largest stock collision-pad centre. The 180-degree hand-local X rotation maps TCP +Z toward the tube cap and TCP +Y along the jaw-closing axis; it changes orientation without changing the contact-centre origin. The original model has no TCP site, so the scene adds `labarm_tcp` at this derived datum and uses the configured full transform. The custom adapter measurement remains deferred.

The Phase 3 motion-demo target retains identity world orientation. The separate Phase 4A.1 grasp target uses a 45-degree yaw about world +Z so the open V-groove clears adjacent input-rack tube caps. At the grasp pose, TCP +Z remains vertical along the tube and TCP +Y remains the horizontal jaw-closing axis.

## Mounting assumptions and limits

The table is modelled with its top plane at W z=0 and the Panda base datum at W origin. This describes a nominal layout only; it does not define a physical pedestal, bolt pattern, table stiffness, or site installation. Rack bottom frames sit on the table top. Rack entrance plane is 48 mm above each rack bottom datum, with guides extending 45 mm below that entrance and support pads at the bottom. The layout is not a reachability or collision-free motion result; those are Phase 2 checks.

The transform helper in `tubesim.mechanical.transform_point` and tests use unit quaternions in `[w,x,y,z]` order and verify known 90° rotations and translations.

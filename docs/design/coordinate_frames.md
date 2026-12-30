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
| `P` | `H` | designed TCP at midpoint of V contacts, +Z along tube toward cap | Offset is a design assumption pending adapter CAD |

Rack translations in T are respectively `[0.10,0,0]`, `[0.20,-0.15,0]`, `[0.20,0.15,0]`, `[0,-0.15,0]`, and `[0,0.15,0]`, all metres, with identity rotations. Thus their W origins are obtained by adding `[0.30,0,0]`. The table bottom-centre is `[0.30,0,-0.75]` in W and its assumed surface is z=0.

The selected nominal Panda hand-to-TCP transform is translation `[0,0,0.060] m` and identity rotation, expressed in H. This 60 mm stack is a **design assumption**, not a Menagerie site or verified adapter dimension. It locates the TCP at the midpoint of the nominal V contact geometry. The hand body origin and actual hand collision geometry must be checked against a custom adapter/fingertip CAD drawing before this transform can be called final. If a model site is later added, it must be defined from this datum rather than assumed to exist upstream.

## Mounting assumptions and limits

The table is modelled with its top plane at W z=0 and the Panda base datum at W origin. This describes a nominal layout only; it does not define a physical pedestal, bolt pattern, table stiffness, or site installation. Rack bottom frames sit on the table top. Rack entrance plane is 48 mm above each rack bottom datum, with guides extending 45 mm below that entrance and support pads at the bottom. The layout is not a reachability or collision-free motion result; those are Phase 2 checks.

The transform helper in `tubesim.mechanical.transform_point` and tests use unit quaternions in `[w,x,y,z]` order and verify known 90° rotations and translations.

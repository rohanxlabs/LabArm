# Environment Layout Assumptions

Phase 1 fixes coordinate datums for the mechanical specification, not a MuJoCo scene. See [`coordinate_frames.md`](coordinate_frames.md) and `configs/layout.yaml` for frame definitions and transforms.

The nominal world origin is the Panda base mounting-plane centre. The assumed table top centre is W `[0.300, 0, 0] m`, with tabletop z=0 and a 1.2 × 0.8 × 0.75 m furniture envelope. Rack bottom-centre mounting frames are defined relative to that table frame. Rack locations are provisional and have not been checked for Panda reachability, mounting hardware, collision-free trajectories, or installation clearance; those are Phase 2 tasks.

The hand-to-TCP transform is a 60 mm assumed custom fingertip/adapter stack along the Menagerie `hand` body's local +Z, with identity relative orientation. Menagerie has a `hand` body but this design does not assume an upstream TCP site. Validate the offset against adapter and fingertip CAD before scene integration.

Table material, contact values, lighting and camera settings remain simulation assumptions or later-phase concerns. No environment builder or robot behavior is part of this design phase.

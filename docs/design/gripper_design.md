# V-Groove Gripper Mechanical Design

## Candidate geometry

The gripper is a synchronized two-finger parallel jaw with a 90° included V on each tube-contacting fingertip. The tube body reference diameter is 13 mm (provisional). For tube radius `R=6.5 mm`, the V vertex-to-axis distance is `R/sin(45°)=9.192 mm`; mouth width is `2R=18.385 mm`. Each fingertip has 2.5 mm side margins, making the transverse pad envelope 23.385 mm. Pad height along the tube axis is 18 mm; grasp centre is 59 mm from body bottom, so the nominal pad span is 50–68 mm and lies 7 mm below the cap interface.

The opening reference in configuration is the distance between opposing V vertex planes. Nominal design opening is 18.385 mm; maximum is 25 mm. Symmetric finger stroke from max to design opening is 3.308 mm per finger. The max opening clears the 16.5 mm cap reference by 8.5 mm at that reference plane. Exact cap access and the fingertip swept envelope still need a dimensioned adapter/finger CAD model and geometric interference check.

## Contact and envelope

The ideal tangency points on a V side are at ±4.596 mm in transverse coordinates from the tube centre. Two faces per V provide geometric seating; friction must carry axial load during lifting. Contact friction and MuJoCo compliance remain initial simulation estimates, not measured or validated grasp performance. The 20 N actuator limit and 15 N warning threshold are tunable values and are not a tube crush guarantee.

The static transverse envelope is 23.385 mm, projection from V vertex through backing is 21.192 mm, and pad axial height is 18 mm. At 22 mm rack pitch, the simple projected clearance to a neighbouring 13 mm tube is 3.808 mm. Adjacent cap clearance is 5.5 mm, with the cap above the pad in the nominal grasp. These arithmetic checks do not include hand/adapter geometry or a full swept collision test.

## Geometry representation

The generated STL fingertip files are visual/design geometry. For collision, represent the V contact faces explicitly with planar primitives plus a backing body, or validate an explicitly concave decomposition. Do not use a convex hull of the notched STL as collision because it fills the V. The Phase 1 deliverable does not attach a model or alter robot behavior.

# Representative Tube Design

## Reference and traceability

Representative reference: BD Vacutainer catalog 367841, K2EDTA, nominal 13 × 75 mm family. The BD product page is the primary source for product identity and nominal family; it does not provide the capped mechanical drawing needed to certify all geometry here. A SEBIA MiniCap guide gives secondary family values of 13 mm body diameter, 75 mm body length, 16.5 mm capped diameter and 81 mm overall length. See [`geometric_analysis.md`](geometric_analysis.md) for direct links and derived calculations.

| Dimension | Model value | Provenance |
|---|---:|---|
| Body outer diameter | 13.0 mm | ASSUMED nominal family value, manufacturer drawing pending |
| Body length | 75.0 mm | ASSUMED nominal family value, manufacturer drawing pending |
| Cap outside diameter | 16.5 mm | PROVISIONAL secondary family reference |
| Capped overall length | 81.0 mm | PROVISIONAL secondary family reference |
| Cap height | 6.0 mm | DERIVED from 81−75 mm |
| Body wall | 1.0 mm | ASSUMED; not used to model hollow shell collision |

These dimensions do not assert that every simulated category maps to the same BD SKU. No manufacturer mechanical drawing was available in this pass, so the dimensions remain provisional rather than being presented as confirmed specifications.

## Rigid body and mass model

The body and cap are separate coaxial cylinder collision geometries on **one independent dynamic rigid body with one free joint**. No constraint attaches the tube to the gripper. The body frame origin is the body bottom centre; +Z points toward the cap. Collision geom centres are z=37.5 mm (body) and z=78 mm (cap).

Total empty mass 8 g is ASSUMED. It is allocated using one effective density over the two solid-cylinder collision volumes, yielding body 7.08670 g, cap 0.91330 g, COM z=42.1236 mm and diagonal inertia about COM `[4.74205e-6, 4.74205e-6, 1.80787e-7] kg m²`. These are DERIVED from the explicitly approximate collision-volume model, not measured material properties or manufacturer values. Formulae are in [`geometric_analysis.md`](geometric_analysis.md) and executable in `tubesim.mechanical`.

Material identity, mass split, tube wall construction, filled contents and contact coefficients remain simplified assumptions. The scope is empty-tube simulation geometry.

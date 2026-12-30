# Phase 1 Geometric Analysis

**Status:** Phase 1 design candidate; calculations reproducible with `src/tubesim/mechanical.py`.

## Inputs and provenance

The representative product reference is BD catalog 367841. BD's product page identifies a 13 × 75 mm K2EDTA tube, but the project has not obtained a manufacturer mechanical drawing for the capped envelope. The 13 mm body diameter and 75 mm body length are therefore nominal family values, while the 16.5 mm cap diameter and 81 mm overall length are secondary family reference values. The 6 mm cap height is derived as 81 − 75 mm. Sources: [BD 367841 product page](https://www.bd.com/en-us/products-and-solutions/products/product-page.367841) and [SEBIA MiniCap instrument guide, p.17](https://imda.moh.gov.vn/documents/10182/71456968/upload_00011849_1753956660230.pdf?fileId=71515670&version=1.0#page=17). This is not confirmation that every simulated category matches catalog 367841.

## Tube mass and inertia model

The total empty-tube mass of 8 g is assumed. For reproducibility, the model assigns a uniform effective density to two coaxial solid-cylinder collision volumes:

`V_body = π (d_body/2)² L_body`, `V_cap = π (d_cap/2)² h_cap`, `ρ_eff = m_total/(V_body+V_cap)`.

This gives `ρ_eff = 711.879 kg/m³`, `m_body = 7.08670 g`, `m_cap = 0.91330 g`. With the body-bottom centre as the tube frame origin, the centres are at z=37.5 mm and z=78 mm. The combined COM is z=42.124 mm. Cylinder centroid inertias plus the parallel-axis theorem give diagonal COM inertia `[4.74205e-6, 4.74205e-6, 1.80787e-7] kg·m²`. This is a collision-volume approximation, not a measured tube/cap mass split or manufacturer inertia. The tube remains one independent body with one free joint and two collision geoms.

## V-groove geometry

For a 13 mm cylindrical body and symmetric included angle `α=90°`, tube radius `R=6.5 mm`, vertex-to-axis depth `R/sin(α/2)=9.192 mm`, and mouth width `2 depth tan(α/2)=18.385 mm`. The nominal contact coordinates relative to tube centre are ±4.596 mm along each transverse direction. The selected fingertip adds 2.5 mm margin per side, giving 23.385 mm transverse envelope. The pad is 18 mm tall along the tube and its centre is 59 mm above the tube body-bottom datum (span 50–68 mm), leaving a 7 mm nominal gap to the 75 mm body/cap interface. These are design dimensions/assumptions, not a grasp-force or accessibility validation. The 25 mm max opening exceeds the 16.5 mm cap reference by 8.5 mm; with the 18.385 mm design opening, symmetric travel is 3.308 mm per finger.

The mesh is a visual/design aid only. Runtime collision should represent each V face and its backing with explicit primitives or validated concave collision decomposition; a convex hull would fill the notch.

## Rack geometry and indexing

The design candidate uses square 16 mm apertures on 22 mm pitch, 5 mm edge margins, 45 mm guide depth, 40 mm nominal insertion and 5 mm bottom clearance. The pitch web is 6 mm. The input footprint is 92 × 48 mm; each 1 × 4 output footprint is 92 × 26 mm. Contact collision is composed from perimeter rails, row/column webs between apertures and an individual 16 × 16 × 3 mm support pad under each opening. The aperture has no collision plate through its 45 mm guide depth.

The square aperture's conservative inscribed radial clearance around a 13 mm circular body is `(16−13)/2=1.5 mm`. Cap-to-cap clearance at the 22 mm pitch is `22−16.5=5.5 mm`. The simple adjacent-body projection gap from a centred 23.385 mm finger envelope to a neighbouring 13 mm body is `22−23.385/2−13/2=3.808 mm`. These are static nominal checks; they do not prove the full gripper/cap swept envelope is collision-free.

## Insertion tolerance candidate

For lateral error 0.5 mm, angular error 1°, and insertion depth 40 mm:

`0.5 mm + 40 mm × tan(1°) = 1.1982 mm`.

Against the 1.5 mm inscribed radial clearance, arithmetic margin is 0.3018 mm, so this candidate passes the stated two-term budget. The former 14 mm round-hole candidate has only 0.5 mm radial clearance and fails by 0.6982 mm. Neither result is a physically validated tolerance: tube straightness, hole position/axis, rack manufacturing, TCP calibration and compliance are not measured. Keep these candidate assumptions visible in configuration and resolve the combined stack in Phase 5.

## Acceptance status

- Calculations and row-major rack indexing: reproducible and unit-tested.
- Nominal dimensions and two-term insertion arithmetic: internally consistent under stated assumptions.
- Manufacturer-drawing traceability, fabricated geometry compatibility and physical insertion tolerance: unresolved; no claim of validated mechanical performance.

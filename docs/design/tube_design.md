# BD Vacutainer 13×75mm Tube Design

## 1. Reference Specifications

**Product**: BD Vacutainer blood collection tube, 13×75mm  
**Catalog Number**: TBD (identify specific variant)

## 2. Verified Dimensions

Based on BD product specifications:

| Parameter | Value | Unit | Provenance |
|-----------|-------|------|------------|
| Body outer diameter | 13.0 | mm | VERIFIED (BD spec) |
| Body length | 75.0 | mm | VERIFIED (BD spec) |
| Cap outer diameter | 16.5 | mm | VERIFIED (BD spec) |
| Overall capped length | 81.0 | mm | VERIFIED (BD spec) |
| Cap height | 6.0 | mm | DERIVED (81 - 75) |

## 3. Physical Properties (ASSUMED)

| Parameter | Value | Unit | Provenance |
|-----------|-------|------|------------|
| Total mass | 8.0 | g | ASSUMED (empty tube + cap) |
| Body material | Polypropylene | - | ASSUMED |
| Body wall thickness | 1.0 | mm | ASSUMED |
| Cap material | Rubber/elastomer | - | ASSUMED |
| Density | Computed | kg/m³ | DERIVED from mass/geometry |

**Note**: Mass and inertia are simulation estimates. Real tubes may differ.

## 4. Contact Properties (ASSUMED)

| Parameter | Value | Provenance |
|-----------|-------|------------|
| Static friction (plastic-plastic) | 0.6 | ASSUMED |
| Dynamic friction | 0.4 | ASSUMED |
| Rolling friction | 0.001 | ASSUMED |
| Restitution | 0.3 | ASSUMED |
| Contact stiffness | TBD | TUNABLE (MuJoCo solver) |
| Contact damping | TBD | TUNABLE (MuJoCo solver) |

## 5. Tube Categories (Simulated)

| Category | Cap Color | Additive | Use Case (Simulated) |
|----------|-----------|----------|----------------------|
| LAVENDER | Lavender/Purple | EDTA | General hematology |
| LIGHT_BLUE | Light Blue | Sodium Citrate | Coagulation studies |
| RED | Red | None | Serum chemistry |
| GREEN | Green | Lithium Heparin | Plasma chemistry |

**Visual Distinction**: Cap color only (body transparent or white)

## 6. MuJoCo Model Structure

### 6.1 Single Rigid Body (Version 1)

**Modeling Choice**: Cap and body as one rigid body
- Simplifies manipulation
- Avoids cap-body joint complexity
- Sufficient for Version 1 sorting task

### 6.2 Geometry

**Visual Geometry**:
- Body: Cylinder (13mm diameter, 75mm length)
- Cap: Cylinder (16.5mm diameter, 6mm height)
- Cap color distinguishes categories

**Collision Geometry**:
- Simplified cylinders or capsules
- May use single capsule for entire tube
- Balance accuracy vs. computational cost

### 6.3 Inertia Computation

**Body Inertia** (solid cylinder approximation):
```
Ixx = (1/12) * m * L² + (1/4) * m * r²
Iyy = Ixx
Izz = (1/2) * m * r²
```
Where:
- m = mass
- L = length (tube axis)
- r = radius

**Cap Contribution**: Included in total mass, uniform distribution assumed

## 7. Implementation Tasks (Phase 2)

- [ ] Create tube builder module (`tubesim.model.tube_builder`)
- [ ] Implement cylinder geometry generation
- [ ] Compute inertia from dimensions and mass
- [ ] Assign material properties from configuration
- [ ] Generate visual geometry with category-specific cap colors
- [ ] Generate collision geometry (simplified)
- [ ] Validate tube rolls and responds to gravity correctly

## 8. Validation Criteria

- [ ] Tube dimensions match specification (13mm body, 16.5mm cap, 81mm total)
- [ ] Mass and inertia reasonable (tube behaves naturally)
- [ ] Contact dynamics realistic (friction prevents sliding on table)
- [ ] Visual appearance correct (distinguishable categories)
- [ ] No interpenetration or instability

## 9. Future Extensions

**Version 2** (Post-Phase 9):
- Detailed cap closure mechanism (threads, rubber seal)
- Separate cap and body with joint
- Filled tubes with liquid dynamics
- Deformable cap model

---

**Status**: Phase 0 — Specification complete; implementation in Phase 2

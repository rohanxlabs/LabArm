# Laboratory Environment Design

## 1. Environment Components

- Laboratory table (workspace surface)
- Robot base mounting
- Input rack (2×4)
- Four output racks (1×4 each)
- Coordinate frame definitions
- Lighting (for rendering and future camera)

## 2. Laboratory Table

### 2.1 Dimensions (TUNABLE)

| Parameter | Value | Provenance |
|-----------|-------|------------|
| Length | 1200 mm | ASSUMED (standard lab bench) |
| Width | 800 mm | ASSUMED |
| Height | 750 mm | ASSUMED (standard) |
| Thickness | 50 mm | ASSUMED |

**Rationale**: Standard laboratory furniture dimensions

### 2.2 Material Properties (ASSUMED)

| Property | Value |
|----------|-------|
| Surface material | Laminate |
| Static friction | 0.4 |
| Dynamic friction | 0.3 |
| Rolling friction | 0.001 |
| Restitution | 0.2 |
| Color | Light gray or beige |

**Purpose**: Tubes placed on table should not slide excessively

## 3. Coordinate System

### 3.1 World Frame

**Origin**: Robot base center  
**Orientation**:
- **X-axis**: Forward (into workspace)
- **Y-axis**: Left (from robot's perspective)
- **Z-axis**: Up (vertical)

**Gravity**: [0, 0, -9.81] m/s²

### 3.2 Reference Positions

**Robot Base**:
- Position: [0, 0, 0] (origin)
- Mounted on table or separate pedestal

**Table Surface**:
- Z-coordinate: TBD (depends on base mounting)
- Table top at comfortable working height relative to robot reach

## 4. Component Layout

**Status**: TUNABLE — To be optimized in Phase 2

### 4.1 Layout Constraints

1. **Reachability**: All racks within Panda's ~855mm reach
2. **Collision-free**: Clear paths between all rack positions
3. **Efficiency**: Minimize transport distances
4. **Visibility**: Clear view for future camera placement (Phase 8)

### 4.2 Provisional Layout

```
         Y (left)
         ↑
         |
    [Out3] [Out4]        (Output racks: 1×4)
         |
    [Out1] [Out2]
         |
      [Input]           (Input rack: 2×4)
         |
         |
    [Robot Base] ----→ X (forward)
```

**Positions** (provisional, in meters):
- Robot base: [0, 0, 0]
- Input rack: [0.4, 0.0, table_height] (front center)
- Output rack 1 (Lavender): [0.3, -0.2, table_height] (left front)
- Output rack 2 (Light Blue): [0.3, 0.2, table_height] (right front)
- Output rack 3 (Red): [0.5, -0.2, table_height] (left back)
- Output rack 4 (Green): [0.5, 0.2, table_height] (right back)

**Note**: Final positions require workspace analysis in Phase 2

### 4.3 Layout Optimization Criteria

- Minimize maximum reach distance
- Avoid joint limit proximity
- Balance left/right, front/back positions
- Leave clearance for gripper approach angles

## 5. Lighting and Rendering

### 5.1 Ambient Light

**Purpose**: General scene visibility

**Parameters** (TUNABLE):
- Ambient: Moderate intensity
- Diffuse: Soft shadows
- Specular: Minimal highlights

### 5.2 Directional Light (Optional)

**Purpose**: Shadows for depth perception

**Parameters**:
- Direction: From above and side
- Intensity: Moderate

### 5.3 Camera Viewpoints

**Default View**:
- Position: Elevated, angled view of workspace
- Target: Center of workspace
- Purpose: Debugging and demonstration

**Future Camera (Phase 8)**:
- Position: TBD (above workspace, looking down)
- Orientation: Looking at input rack and robot
- Resolution: TBD (e.g., 640×480 or 1280×720)

## 6. Boundaries and Safety

### 6.1 Workspace Limits

**Table Edges**:
- Tubes falling off table considered failures
- Table large enough that normal operation avoids edges

**Robot Reach**:
- All rack positions within comfortable reach
- No singularities in nominal configurations

### 6.2 Collision Zones

**To Verify** (Phase 2):
- Robot does not collide with table
- Robot does not collide with racks during motion
- Gripper does not collide with racks during insertion

## 7. MuJoCo Scene Construction

### 7.1 Scene Hierarchy

```
worldbody
├── light (ambient)
├── light (directional, optional)
├── table (box geom, fixed)
├── robot_base (body)
│   └── panda (from Menagerie, includes gripper)
├── input_rack (body, fixed)
├── output_rack_1 (body, fixed)
├── output_rack_2 (body, fixed)
├── output_rack_3 (body, fixed)
├── output_rack_4 (body, fixed)
├── tube_1 (body, free joint)
├── tube_2 (body, free joint)
├── ...
└── tube_8 (body, free joint)
```

### 7.2 Fixed vs. Free Bodies

**Fixed**:
- Table
- Racks
- Robot base

**Free**:
- Tubes (6-DOF free joints)

**Actuated**:
- Robot arm joints
- Gripper fingers

## 8. Implementation Tasks (Phase 2)

- [ ] Implement environment builder
- [ ] Create table geometry
- [ ] Position robot base
- [ ] Place racks in workspace
- [ ] Configure lighting
- [ ] Verify reachability with FK queries
- [ ] Check collision-free motion
- [ ] Configure default camera viewpoint

## 9. Validation Criteria

- [ ] All rack positions within robot reach
- [ ] No collisions in nominal operation
- [ ] Table provides stable support
- [ ] Scene renders correctly
- [ ] Coordinate frames aligned as specified

---

**Status**: Phase 0 — Layout constraints defined; positions to be finalized Phase 2

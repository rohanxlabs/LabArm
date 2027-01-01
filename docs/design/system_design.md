# LabArm System Design

**Overall architecture, data flow, and control strategy**

## 1. System Overview

LabArm implements a classical robotics control pipeline for automated tube sorting:

```
Configuration → Model Construction → Simulation Runtime
                                            ↓
                        Perception → Planning → Control
                                            ↓
                                    Task State Machine
                                            ↓
                                  Evaluation & Logging
```

## 2. Architecture Layers

### Layer 1: Infrastructure
- **Configuration System**: YAML → Python dictionaries
- **Model Builder**: Programmatic MuJoCo scene construction
- **Simulation Runtime**: Physics stepping, control injection

### Layer 2: Control
- **Perception**: Ground truth (V1) or camera-based (V2) state observation
- **Planning**: IK solver (Mink), trajectory generation
- **Control**: Position control via velocity integration, gripper actuation

### Layer 3: Manipulation
- **Primitives**: Pick, place, insert operations
- **Verification**: Grasp stability, insertion success

### Layer 4: Task Management
- **State Machine**: Task flow control
- **Scheduler**: Action sequencing
- **Error Recovery**: Failure detection and retry logic

### Layer 5: Evaluation
- **Episode Runner**: Full episode execution
- **Metrics**: Performance measurement
- **Logging**: Data recording for analysis

## 3. Data Flow

**Initialization**:
1. Load configurations from YAML files
2. Build MuJoCo scene (Panda + gripper + tubes + racks + table)
3. Compile model and create data structure

**Episode Loop**:
1. **Reset**: Initialize random tube arrangement
2. **Observe**: Perceive tube positions and categories
3. **Plan**: Schedule sorting actions
4. **Execute**: State machine drives manipulation primitives
   - Approach target tube
   - Grasp tube
   - Transport to destination rack
   - Insert into hole
   - Release gripper
   - Verify success
5. **Log**: Record state and metrics
6. **Repeat**: Until all tubes sorted or timeout

**Teardown**:
1. Compute episode metrics
2. Save results
3. Clean up resources

## 4. Control Loop

**Frequency**: 500 Hz (0.002s timestep)

**Execution**:
```
while episode_active:
    # State machine step (may span multiple sim steps)
    action = state_machine.decide(perception_data)
    
    # Planning (if needed)
    if action requires motion:
        # Mink IK outputs joint velocities satisfying Cartesian constraints
        trajectory = trajectory_gen.plan(current, target)
    
    # Control loop for trajectory execution
    for waypoint in trajectory:
        # Integrate velocities to position targets
        q_target = q_current + v_mink * dt
        data.ctrl[:7] = q_target  # Actuators track position internally
        mujoco.mj_step(model, data)
        time.sleep(timestep)
    
    # Verification
    success = verify_action(perception_data)
    state_machine.update(success)
```

## 5. Module Dependencies

```
config ← [independent]
  ↓
model ← config
  ↓
simulation ← model
  ↓
robot ← simulation, planning
gripper ← simulation
perception ← simulation
  ↓
manipulation ← robot, gripper, planning, perception
  ↓
tasks ← manipulation, perception
  ↓
evaluation ← tasks
```

## 6. Key Design Decisions

**Decision**: Classical robotics methods (not learning-based)  
**Rationale**: Interpretable, debuggable, deterministic performance

**Decision**: Ground truth perception first (Phase 1-7)  
**Rationale**: Isolate manipulation challenges before adding vision uncertainty

**Decision**: Configuration-driven parameters  
**Rationale**: Easy tuning without code changes, reproducibility

**Decision**: Modular architecture with explicit interfaces  
**Rationale**: Independent testing, clear responsibilities, maintainability

**Decision**: State machine for task management  
**Rationale**: Explicit state tracking, error recovery, debuggability

## 7. Concurrency Model

**Single-threaded** operation:
- Simulation steps sequentially
- No parallel execution within episode
- Episodes can run in parallel for benchmarking (future)

## 8. Performance Considerations

- **Compile model once**: Reuse across episodes
- **Minimize copying**: Pass large arrays by reference
- **Cache computations**: FK/IK results when applicable
- **Profiling**: Identify bottlenecks during optimization phase

## 9. Extensibility Points

- **New perception modes**: Implement `PerceptionInterface`
- **New manipulation primitives**: Add to manipulation module
- **New control strategies**: Replace IK or trajectory generator
- **New tasks**: Implement new state machines

## 10. Testing Strategy

- **Unit**: Test each module independently
- **Integration**: Test pipelines (perception → planning → control)
- **System**: Complete episodes with known outcomes
- **Benchmark**: Statistical performance evaluation

---

**Status**: Phase 0 — Design documented, implementation pending

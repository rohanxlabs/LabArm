"""Inspect Franka Panda model from Menagerie."""
import mujoco
import mujoco_menagerie
import numpy as np

print('=' * 70)
print('Franka Panda Model Inspection')
print('=' * 70)

# Load model
model = mujoco_menagerie.load('franka_emika_panda')
data = mujoco.MjData(model)

print('\n## Model Dimensions:')
print(f'nq (position DOF): {model.nq}')
print(f'nv (velocity DOF): {model.nv}')
print(f'nu (actuator count): {model.nu}')

print('\n## Joints:')
for i in range(model.njnt):
    jnt = model.joint(i)
    print(f'{i}: {jnt.name} (type: {jnt.type})')

print('\n## Actuators:')
for i in range(model.nu):
    act = model.actuator(i)
    print(f'{i}: {act.name}')
    print(f'   Type: dyntype={act.dyntype}, gaintype={act.gaintype}, biastype={act.biastype}')
    print(f'   Control range: [{act.ctrlrange[0]:.4f}, {act.ctrlrange[1]:.4f}]')
    print(f'   Force range: [{act.forcerange[0]:.4f}, {act.forcerange[1]:.4f}]')
    print(f'   Gear: {act.gear}')

print('\n## Tendons:')
print(f'Tendon count: {model.ntendon}')
for i in range(model.ntendon):
    ten = model.tendon(i)
    print(f'{i}: {ten.name}')

print('\n## Equality Constraints:')
print(f'Equality count: {model.neq}')
for i in range(model.neq):
    eq = model.equality(i)
    eq_name = getattr(eq, 'name', 'unnamed')
    print(f'{i}: type={eq.type}, name={eq_name}')

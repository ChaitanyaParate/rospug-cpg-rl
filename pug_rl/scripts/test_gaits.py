import mujoco, numpy as np, math, ast, os

_REPO_ROOT = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..'))
_VIZ_PATH = os.path.join(_REPO_ROOT, 'src', 'pug_bringup', 'scripts', 'visualize_gaits.py')
src = open(_VIZ_PATH).read()
ast.parse(src)
exec(src.split('# -- Main')[0] if '# -- Main' in src else src.split('# \u2500\u2500 Main')[0])

model = mujoco.MjModel.from_xml_path(os.path.join(_REPO_ROOT, 'pug_rl', 'models', 'pug_scene.xml'))
data  = mujoco.MjData(model)
model.actuator_gainprm[:, 0] = 25.0
model.actuator_biasprm[:, 1] = -25.0
model.dof_damping[6:] = 0.8

print('Testing all 3 gaits (3s each after 0.5s settle):')
for g_idx, g_name in enumerate(['Trot','Amble','Walk']):
    reset_robot(model, data)
    for _ in range(250):
        for leg,(ji,ti,ci) in IDX.items():
            j,t,c = STAND[leg]
            data.ctrl[ji]=j; data.ctrl[ti]=t; data.ctrl[ci]=c
        mujoco.mj_step(model, data)

    viz = GaitVisualizer()
    viz.gait_idx = g_idx; viz.gait_t = 0.0
    min_z = 1.0
    for step in range(1500):
        data.ctrl[:] = viz.step(model, data, 0.002)
        mujoco.mj_step(model, data)
        min_z = min(min_z, data.qpos[2])

    qw,qx,qy,qz = data.qpos[3], data.qpos[4], data.qpos[5], data.qpos[6]
    roll  = math.degrees(math.atan2(2*(qw*qx+qy*qz), 1-2*(qx*qx+qy*qy)))
    pitch = math.degrees(math.asin(max(-1, min(1, 2*(qw*qy-qz*qx)))))
    fell  = viz.needs_reset(data)
    x_travel = data.qpos[0]
    status = 'OK' if not fell else 'FELL'
    print(f'  {g_name:5s}: min_z={min_z:.3f}m  x={x_travel:+.3f}m  roll={roll:+.1f}deg  pitch={pitch:+.1f}deg  {status}')

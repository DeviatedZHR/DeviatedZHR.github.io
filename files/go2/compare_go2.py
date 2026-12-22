"""Compare the original Go2 CPG-RL rollout with differential stride feedback.

python compare_go2.py /path/to/cpg_rl_go2 --out results
Load only trusted SB3 checkpoints and normalization files from your own project.
"""
import argparse
import csv
import sys
from pathlib import Path

import mujoco as mj
import numpy as np
import torch
from stable_baselines3 import PPO
from stable_baselines3.common.vec_env import DummyVecEnv, VecNormalize


def heading(q):
    w, x, y, z = q[3:7]
    return np.arctan2(2 * (w*z + x*y), 1 - 2 * (y*y + z*z))


class Steering:
    """Wrap the original oscillator, leaving PPO, IK and PD unchanged."""
    sides = np.array([1., -1., 1., -1.])  # FR FL RR RL

    def __init__(self, oscillator):
        self.oscillator = oscillator
        self.difference = 0.

    def __getattr__(self, key):
        return getattr(self.oscillator, key)

    def update(self, use_rl=False):
        x, z = self.oscillator.update(use_rl=use_rl)
        return x * (1 + self.difference * self.sides), z

    def feedback(self, data, y0):
        # World y, yaw, body z rate. Update at each 100 Hz policy tick.
        error = 1.5 * (data.qpos[1] - y0) + .8 * heading(data.qpos) + .03 * data.qvel[5]
        self.difference = -np.clip(error, -.30, .30)


def episode(env, policy, norm, mode, seed, angle, force):
    np.random.seed(seed)
    env.cpg.oscillator.des_step_len = .12 if mode == 'tuned' else .11
    env.cpg.difference = 0.
    env.reset(seed=seed)
    data = env.data
    origin = data.qpos[:2].copy()
    half = np.deg2rad(angle) / 2
    data.qpos[3:7] = np.cos(half), 0., 0., np.sin(half)
    mj.mj_forward(env.model, data)
    obs = env._get_obs()
    base = env.model.body('base').id
    states = [data.qpos.copy()]
    history = [[0., 0., 0., data.qpos[2], angle, 0.]]
    for i in range(600):
        data.xfrc_applied[base, 1] = force if 200 <= i < 215 else 0.
        if mode != 'original':
            env.cpg.feedback(data, origin[1])
        action, _ = policy.predict(norm.normalize_obs(obs), deterministic=True)
        obs, _, terminated, truncated, _ = env.step(action)
        states.append(data.qpos.copy())
        history.append([(i+1)/100, *(data.qpos[:2]-origin), data.qpos[2],
                        np.rad2deg(heading(data.qpos)), env.cpg.difference])
        if terminated or truncated:
            break
    return np.array(history), np.array(states), not (terminated or truncated)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('project', type=Path)
    ap.add_argument('--out', type=Path, default=Path('go2-results'))
    ap.add_argument('--nominal-only', action='store_true')
    args = ap.parse_args()
    torch.set_num_threads(1)
    root = args.project.resolve()
    sys.path.insert(0, str(root))
    from go2_mujoco_repro.env.go2_mujoco_env import Go2MujocoCPGEnv
    log = root / 'go2_mujoco_repro' / 'logs'
    env = Go2MujocoCPGEnv(str(root/'models'/'scene.xml'), dt=.002, frame_skip=5, episode_steps=1500)
    env.cpg = Steering(env.cpg)
    norm = VecNormalize.load(log/'vecnormalize.pkl', DummyVecEnv([lambda: env]))
    norm.training = norm.norm_reward = False
    policy = PPO.load(log/'ppo_go2_cpg.zip', device='cpu')
    args.out.mkdir(parents=True, exist_ok=True)
    scenarios = [(42, 0, 0)]
    if not args.nominal_only:
        scenarios += [(100+j, a, f) for j, (a, f) in enumerate(
            (a, f) for a in (-8, -4, 0, 4, 8) for f in (-16, 0, 16))]
    with (args.out/'go2.csv').open('w', newline='') as file:
        writer = csv.writer(file)
        writer.writerow(['mode','seed','yaw0_deg','push_N','completed','time_s','forward_m',
                         'lateral_m','rms_lateral_m','max_lateral_m','yaw_end_deg','min_height_m'])
        for seed, angle, force in scenarios:
            for mode in ('original','steered','tuned'):
                h, states, ok = episode(env, policy, norm, mode, seed, angle, force)
                rms = np.sqrt(np.mean(h[1:,2]**2))
                writer.writerow([mode,seed,angle,force,int(ok),*h[-1,:3],rms,
                                 abs(h[:,2]).max(),h[-1,4],h[:,3].min()])
                file.flush()
                if seed == 42:
                    np.save(args.out/(mode+'.npy'), states)
                    np.savetxt(args.out/(mode+'.csv'), h, fmt='%.8f', delimiter=',', comments='',
                               header='time_s,forward_m,lateral_m,height_m,yaw_deg,stride_difference')
                print(seed, mode, ok, np.round([h[-1,1], h[-1,2], rms], 4))
    norm.close()


if __name__ == '__main__':
    main()

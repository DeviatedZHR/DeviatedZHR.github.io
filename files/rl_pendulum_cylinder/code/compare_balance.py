"""Balance near upright. Compare the old demo, discrete LQR and a new PPO policy."""
import argparse
import csv
from pathlib import Path

import gymnasium as gym
import mujoco as mj
import numpy as np
import torch
from stable_baselines3 import PPO

from rl_balance import RotaryPendulumEnv

HERE = Path(__file__).resolve().parent
LIMIT = 12.
PERIOD = .05
STEPS = 120
SCALE = np.array([1., .35, 4., 3., 3.])


def exclude_mount(model):
    # Ignore only the virtual mounting contact. The rigid bodies and inertia stay intact.
    base = model.body("base").geomadr[0]
    model.geom_contype[base] = model.geom_conaffinity[base] = 0


def gain(model, penalty):
    """Linearize 5 substeps, augment by the previous torque, solve discrete Riccati."""
    state = mj.MjData(model)
    mj.mj_forward(model, state)
    a, b = np.zeros((4, 4)), np.zeros((4, 1))
    mj.mjd_transitionFD(model, state, 1e-6, True, a, b, None, None)
    A = np.linalg.matrix_power(a, 5)
    B = sum(np.linalg.matrix_power(a, j) @ b for j in range(5))
    A = np.block([[A, B], [np.zeros((1, 4)), np.ones((1, 1))]])
    B = np.vstack((B, [[1.]]))
    Q = np.diag([1., 70., .25, 1., .04])
    P = Q
    for _ in range(1500):
        K = np.linalg.solve(penalty + B.T @ P @ B, B.T @ P @ A)
        next_p = Q + A.T @ P @ (A - B @ K)
        if np.max(abs(next_p-P)) < 1e-8:
            return K.ravel()
        P = next_p
    raise RuntimeError("Riccati iteration did not converge")


class Balance(gym.Env):
    def __init__(self):
        self.model = mj.MjModel.from_xml_path(str(HERE/'rotary_pendulum.xml'))
        exclude_mount(self.model)
        self.data = mj.MjData(self.model)
        self.action_space = gym.spaces.Box(-1., 1., (1,), np.float32)
        self.observation_space = gym.spaces.Box(-np.inf, np.inf, (5,), np.float32)

    def observe(self):
        return (np.r_[self.data.qpos, self.data.qvel, self.data.ctrl[0]] / SCALE).astype(np.float32)

    def reset(self, *, seed=None, options=None):
        super().reset(seed=seed)
        mj.mj_resetData(self.model, self.data)
        self.data.qpos[:] = self.np_random.uniform([-.3,-.5],[.3,.5])
        self.count = 0
        return self.observe(), {}

    def step(self, action):
        self.count += 1
        d = self.data
        d.ctrl[0] = np.clip(d.ctrl[0] + float(action[0])*3., -LIMIT, LIMIT)
        mj.mj_step(self.model, d, nstep=5)
        arm, pole = d.qpos
        speed, rate = d.qvel
        cost = (arm**2 + 60*pole**2 + .08*speed**2 + .3*rate**2 +
                .02*d.ctrl[0]**2 + .1*float(action[0])**2)
        fallen = bool(abs(pole) > np.pi/2+.3)
        return self.observe(), float(1.-min(cost,40.)*.15-10*fallen), fallen, self.count >= STEPS, {}


def learn(path):
    """Warm-start the actor with offline LQR labels, then run PPO without the teacher."""
    env = Balance()
    K = gain(env.model, .25)
    policy = PPO('MlpPolicy', env, seed=23, device='cpu', n_steps=1024, batch_size=128,
                 learning_rate=1e-5, n_epochs=4, gamma=.985,
                 policy_kwargs={'net_arch':dict(pi=[64,64], vf=[64,64]), 'log_std_init':-3.8})
    actor = torch.nn.Sequential(policy.policy.mlp_extractor.policy_net, policy.policy.action_net)
    opt = torch.optim.Adam(actor.parameters(), lr=.002)
    W = torch.tensor(-K*SCALE/3., dtype=torch.float32)
    for j in range(3000):
        x = torch.randn(256,5) * torch.rand(256,1)**2
        y = (x @ W).clamp(-1,1)
        pred = actor(x).flatten().clamp(-1,1)
        loss = (((pred-y)**2) / (.04 + torch.abs(y))).mean()
        opt.zero_grad()
        loss.backward()
        opt.step()
    policy.learn(total_timesteps=49152)
    policy.save(str(path))


def test(mode, env, old, new, arm, pole, pulse):
    env.reset(seed=0)
    env.data.qpos[:] = arm, pole
    d = env.data
    mj.mj_forward(env.model, d)
    history = [[0., arm, pole, 0., 0., 0., 0.]]
    frames = [d.qpos.copy()]
    for i in range(STEPS):
        if pulse and i in (40, 80):
            d.qvel[1] += (1 if i == 40 else -1) * pulse
        if mode.startswith('old'):
            action, _ = old.predict(env.get_obs(), deterministic=True)
            if mode == 'old_fast':
                # Original actor requests an absolute torque, keep it that way.
                requested = LIMIT * float(action[0])
                d.ctrl[0] += np.clip(requested-d.ctrl[0], -3., 3.)
                env.prev_action = d.ctrl[0] / LIMIT
                mj.mj_step(env.model, d, nstep=5)
            else:
                env.step(action)
        elif mode in ('ppo','ppo_slow'):
            action, _ = new.predict(env.observe(), deterministic=True)
            if mode == 'ppo_slow':
                action = np.clip(action, -.288/3., .288/3.)
            env.step(action)
        else:
            bound = .288 if mode=='limited' else 3.
            du = -env.K @ np.r_[d.qpos, d.qvel, d.ctrl[0]]
            d.ctrl[0] = np.clip(d.ctrl[0]+np.clip(du,-bound,bound),-LIMIT,LIMIT)
            mj.mj_step(env.model, d, nstep=5)
        frames.append(d.qpos.copy())
        history.append([(i+1)*PERIOD, *d.qpos, *d.qvel, d.ctrl[0], float(abs(d.qpos[1]) > np.pi/2+.3)])
        if history[-1][-1]:
            break
    return np.array(history), np.array(frames)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--out',type=Path,default=Path('balance-results'))
    ap.add_argument('--train',action='store_true',help='Train a separate new checkpoint under --out')
    ap.add_argument('--policy',type=Path,default=HERE/'balance_ppo.zip')
    args = ap.parse_args()
    args.out.mkdir(parents=True,exist_ok=True)
    torch.set_num_threads(1)
    if args.train:
        args.policy = args.out/'balance_ppo.zip'
        if args.policy.exists():
            raise FileExistsError('Choose an unused --out directory for training')
        learn(args.policy)
    old = PPO.load(str(HERE/'rotary_rl_model.zip'),device='cpu')
    new = PPO.load(str(args.policy),device='cpu')
    envs = dict(old=RotaryPendulumEnv(), old_fixed=RotaryPendulumEnv(),
                old_fast=RotaryPendulumEnv(), limited=Balance(), lqr=Balance(), ppo_slow=Balance(), ppo=Balance())
    exclude_mount(envs['old_fixed'].model)
    exclude_mount(envs['old_fast'].model)
    envs['limited'].K = gain(envs['limited'].model,25.)
    envs['lqr'].K = gain(envs['lqr'].model,.25)
    rng = np.random.default_rng(20261222)
    suites = {label: [(a,p) for a in np.linspace(-x,x,5) for p in np.linspace(-y,y,11)]
              for label, x, y in [('demo',.1,.15),('wide',.3,.5)]}
    suites['random'] = rng.uniform([-.3,-.5],[.3,.5],(100,2))
    with (args.out/'balance.csv').open('w',newline='') as file:
        writer = csv.writer(file)
        writer.writerow(['mode','case','arm0_rad','pole0_rad','kick_rad_s','success','time_s',
                         'peak_arm_rad','peak_torque_Nm','final_second_pole_rms_deg','final_second_arm_rms_deg'])
        for mode, env in envs.items():
            for label, cases in suites.items():
                wins = 0
                for arm, pole in cases:
                    h, _ = test(mode,env,old,new,arm,pole,0.)
                    end = h[-20:,1:3]
                    full = len(h)==121 and not h[-1,-1]
                    ok = full and np.all(abs(np.rad2deg(end)) <= [5,1])
                    wins += int(ok)
                    rms = np.rad2deg(np.sqrt(np.mean(end**2,axis=0))) if full else [None,None]
                    writer.writerow([mode,label,arm,pole,0.,int(ok),h[-1,0],max(abs(h[:,1])),
                                     max(abs(h[:,5])),rms[1],rms[0]])
                print(mode,label,wins,'/',len(cases),flush=True)
            h, states = test(mode,env,old,new,0.,.35,1.2)
            print(mode,'pulse demo',len(h),h[-1],np.max(abs(h[:,5])),flush=True)
            np.save(args.out/(mode+'.npy'),states)
            np.savetxt(args.out/(mode+'.csv'),h,delimiter=',',fmt='%.9f',comments='',
                       header='time_s,arm_rad,pole_rad,arm_rad_s,pole_rad_s,torque_Nm,fallen')


if __name__ == '__main__':
    main()

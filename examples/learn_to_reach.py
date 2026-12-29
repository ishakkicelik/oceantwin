"""A vehicle learns to go to a point, with the method PPO of Stable-Baselines3.

    pip install gymnasium stable-baselines3          besides OceanTwin
    python learn_to_reach.py                         an Otter, 200 000 steps
    python learn_to_reach.py bluerov2_heavy 400000

It prints how often the vehicle reaches the point, in 40 seas that it has never seen, and writes a film of one trip for the browser.
"""
import sys

import numpy as np
from stable_baselines3 import PPO
from stable_baselines3.common.vec_env import SubprocVecEnv, VecMonitor

from oceantwin_core.learning import Reach
from oceantwin_core.view import export_html


def examine(env, act, trips=40):
    """How many trips reach the point, and the mean time of these."""
    times = []
    for seed in range(trips):
        observation, info = env.reset(seed=10_000 + seed)
        done = False
        while not done:
            observation, _, terminated, truncated, info = env.step(act(observation))
            done = terminated or truncated
        if info['success']:
            times.append(info['time'])
    return f'{len(times)} of {trips} trips reach the point' + (f', in {np.mean(times):.0f} s on average' if times else '')


if __name__ == '__main__':  # the environments run in their own processes
    model, steps = sys.argv[1] if len(sys.argv) > 1 else 'otter', int(sys.argv[2]) if len(sys.argv) > 2 else 200_000
    test = Reach(model, record=True)
    print('random commands:', examine(test, lambda _: test.action_space.sample()))
    seas = VecMonitor(SubprocVecEnv([lambda: Reach(model)] * 8))
    learner = PPO('MlpPolicy', seas, n_steps=512, batch_size=256, seed=0, device='cpu')
    for _ in range(4):
        learner.learn(steps // 4, reset_num_timesteps=False)
        print(f'after {learner.num_timesteps} steps:', examine(test, lambda o: learner.predict(o, deterministic=True)[0]))
    learner.save(f'reach_{model}')
    export_html(test.result(), f'reach_{model}.html')
    print(f'wrote reach_{model}.zip and the film reach_{model}.html')

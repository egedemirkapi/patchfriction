"""Train pushing policies with PPO on one contact layout, test them on others.

    pip install torch  (CPU is enough)
    python experiments/policy.py train <layout> <seed> <out.pt> [steps]
    python experiments/policy.py eval <out.pt> ...

``<layout>`` is corners, even, inset or random (a new 4-point radius each episode).
"""

import sys
import time
from multiprocessing import Pool
from pathlib import Path

import numpy as np
import torch
from torch import nn

sys.path.insert(0, str(Path(__file__).parents[1]))

from patchfriction import pushing

ENVS, ROLLOUT, EPOCHS, BATCH = 128, 128, 8, 1024
GAMMA, LAM = 0.99, 0.95


class Agent(nn.Module):
    def __init__(self, n=11):
        super().__init__()

        def net(out):
            return nn.Sequential(nn.Linear(n, 128), nn.Tanh(), nn.Linear(128, 128),
                                 nn.Tanh(), nn.Linear(128, out))

        self.pi, self.v = net(2), net(1)
        with torch.no_grad():
            self.pi[-1].weight *= 0.01
        self.log_std = nn.Parameter(torch.full((2,), -0.5))

    def dist(self, obs):
        return torch.distributions.Normal(self.pi(obs), self.log_std.exp())


def train(layout, seed, out, steps=10_000_000):
    torch.set_num_threads(1)
    torch.manual_seed(seed)
    supports = pushing.RANDOM if layout == "random" else [pushing.LAYOUTS[layout]]
    envs = [pushing.Push(supports, seed=1000 * seed + i) for i in range(ENVS)]
    obs = torch.from_numpy(np.stack([e.reset() for e in envs]))
    agent = Agent()
    opt = torch.optim.Adam(agent.parameters(), lr=3e-4)
    iterations = steps // (ENVS * ROLLOUT)
    done_ok, began = [], time.time()
    for it in range(iterations):
        for g in opt.param_groups:
            g["lr"] = 3e-4 * (1 - 0.9 * it / iterations)
        store = {k: [] for k in ("obs", "act", "logp", "value", "reward", "done")}
        for _ in range(ROLLOUT):
            with torch.no_grad():
                d = agent.dist(obs)
                act = d.sample()
                logp, value = d.log_prob(act).sum(-1), agent.v(obs)[:, 0]
            nxt, reward, done = [], [], []
            for e, a in zip(envs, act.numpy()):
                o, r, end = e.step(a)
                if end:
                    done_ok.append(e.success())
                    o = e.reset()
                nxt.append(o)
                reward.append(r)
                done.append(end)
            for k, x in zip(store, (obs, act, logp, value, torch.tensor(reward),
                                    torch.tensor(done, dtype=torch.float32))):
                store[k].append(x)
            obs = torch.from_numpy(np.stack(nxt))
        o, a, logp, value, reward, done = (torch.stack(store[k]) for k in store)
        with torch.no_grad():
            last = agent.v(obs)[:, 0]
        adv, running = torch.zeros_like(reward), 0
        for t in reversed(range(ROLLOUT)):
            following = last if t == ROLLOUT - 1 else value[t + 1]
            delta = reward[t] + GAMMA * following * (1 - done[t]) - value[t]
            running = delta + GAMMA * LAM * (1 - done[t]) * running
            adv[t] = running
        ret = adv + value
        o, a, logp, adv, ret = (x.flatten(0, 1) for x in (o, a, logp, adv, ret))
        adv = (adv - adv.mean()) / (adv.std() + 1e-6)
        for _ in range(EPOCHS):
            for i in torch.randperm(len(o)).split(BATCH):
                d = agent.dist(o[i])
                ratio = (d.log_prob(a[i]).sum(-1) - logp[i]).exp()
                loss = (-torch.min(ratio * adv[i], ratio.clamp(0.8, 1.2) * adv[i]).mean()
                        + 0.5 * (agent.v(o[i])[:, 0] - ret[i]).pow(2).mean()
                        - 0.008 * d.entropy().sum(-1).mean())
                opt.zero_grad()
                loss.backward()
                nn.utils.clip_grad_norm_(agent.parameters(), 0.5)
                opt.step()
        with torch.no_grad():
            agent.log_std.clamp_(-1.2, 0)
        if it % 20 == 0 or it == iterations - 1:
            torch.save(agent.state_dict(), out)
            recent = done_ok[-500:]
            print(f"it {it}/{iterations} success {np.mean(recent) if recent else 0:.3f} "
                  f"std {agent.log_std.exp().mean():.2f} {time.time() - began:.0f}s", flush=True)


def load(path):
    agent = Agent()
    agent.load_state_dict(torch.load(path, weights_only=True))
    return agent


def rollout(agent, env, state, actions=None):
    """One episode with the mean action. With ``actions``, replay them blind."""
    obs, used = env.reset(state), []
    for t in range(pushing.HORIZON):
        if actions is None:
            with torch.no_grad():
                a = agent.pi(torch.from_numpy(obs)).numpy()
        else:
            a = actions[t]
        used.append(a)
        obs, _, _ = env.step(a)
    return env.success(), *env.errors(), np.array(used)


def evaluate(agent, layout, episodes=500, blind_from=None, **friction):
    """(success rate, median position error mm, median yaw error deg).

    With ``blind_from`` (a layout), the policy acts on that layout and its actions
    are replayed without feedback on ``layout``.
    """
    env = pushing.Push([pushing.LAYOUTS[layout]], **friction)
    source = blind_from and pushing.Push([pushing.LAYOUTS[blind_from]])
    rng = np.random.default_rng(12345)  # the same starts for every policy
    out = []
    for _ in range(episodes):
        state = pushing.start(rng)
        actions = rollout(agent, source, state)[3] if blind_from else None
        out.append(rollout(agent, env, state, actions)[:3])
    out = np.array(out)
    return out[:, 0].mean(), 1000 * np.median(out[:, 1]), np.degrees(np.median(out[:, 2]))


def table(results):
    """Mean and range over seeds of files named ``<layout>-<seed>.pt``."""
    groups = {}
    for path, result in results.items():
        groups.setdefault(Path(path).stem.rsplit("-", 1)[0], []).append(result)
    lines = ["| trained on | tested on | success % (seeds) | position mm | yaw deg |",
             "|---|---|---|---|---|"]
    for trained, runs in groups.items():
        for test in runs[0]:
            values = np.array([r[test] for r in runs])
            seeds = ", ".join(f"{100 * v:.0f}" for v in values[:, 0])
            lines.append(f"| {trained} | {test} | {100 * values[:, 0].mean():.0f} ({seeds}) "
                         f"| {values[:, 1].mean():.1f} | {values[:, 2].mean():.1f} |")
    return "\n".join(lines)


def report(path):
    """Every test of one trained policy, as ``{test name: result}``."""
    torch.set_num_threads(1)
    agent = load(path)
    out = {name: evaluate(agent, name) for name in ("corners", "mid", "even")}
    for name in ("corners", "even"):
        out[f"blind corners->{name}"] = evaluate(agent, name, blind_from="corners")
    for mu in (0.1, 1.0):
        out[f"corners, floor mu {mu}"] = evaluate(agent, "corners", mu=mu)
    # control: a blind replay where only the floor friction differs
    out["blind, floor mu 1.0"] = evaluate(agent, "corners", blind_from="corners", mu=1.0)
    return out


if __name__ == "__main__":
    if sys.argv[1] == "train":
        train(sys.argv[2], int(sys.argv[3]), sys.argv[4], *map(int, sys.argv[5:]))
    else:
        with Pool(3) as pool:
            results = dict(zip(sys.argv[2:], pool.map(report, sys.argv[2:])))
        print(table(results))

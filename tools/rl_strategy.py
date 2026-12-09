"""Match strategy by reinforcement learning (PPO over macro-actions), with scripted baselines.

    .venv/bin/python tools/rl_strategy.py baseline <robot> [--seeds 16]
    .venv/bin/python tools/rl_strategy.py train    <robot> [--steps 40000] [--envs 20]
    .venv/bin/python tools/rl_strategy.py eval     <robot> [--seeds 16]

One episode = one match. AUTO is the built-in routine (28 points for every robot); TELEOP is driven by
frc_sim.strategy.MacroDriver, whose macro-actions (collect n / shoot from spot k / park) the policy picks.
Reward = change in red's score, so an episode's return is the points scored after AUTO.

Results go to sim/analysis/strategy_<robot>.json; the trained policy to sim/analysis/ppo_<robot>.zip.
"""
import argparse, json, math, multiprocessing as mp, os, pathlib, sys, time
import numpy as np

ROOT = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
OUT = ROOT / "sim" / "analysis"
IDLE_COST_S = 0.5           # a macro that has nothing to do still costs this much match time


class MatchEnv:
    """Gymnasium-style env (wrapped below) over one robot design."""

    def __init__(self, design):
        import mujoco
        import gymnasium as gym
        from frc_sim.model import load_model
        from frc_sim.strategy import SPOT_NAMES, N_COLLECT
        self.mj = mujoco
        self.design = design
        self.m = load_model(design=design)
        self.d = mujoco.MjData(self.m)
        self.n_actions = N_COLLECT + len(SPOT_NAMES) + 1
        self.action_space = gym.spaces.Discrete(self.n_actions)
        self.observation_space = gym.spaces.Box(-2, 2, (16,), np.float32)
        self.seed_ = 0

    def reset(self, seed=None):
        from frc_sim.game import Game
        from frc_sim.match import Match
        from frc_sim.strategy import MacroDriver, observe
        if seed is not None:
            self.seed_ = seed
        else:
            self.seed_ += 1
        self.mj.mj_resetData(self.m, self.d)
        g = self.g = Game(self.m, self.d)
        g.rng = np.random.default_rng(self.seed_)
        mt = self.mt = Match(g)
        mt.begin()
        while mt.period() != "TELEOP":
            g.cmd = mt.update(None); g.step()
        self.drv = MacroDriver(g, mt)
        self.auto_points = mt.score()["red"]["total"]
        self.last = self.auto_points
        self.trace = []
        return observe(g, mt, self.drv)

    def step(self, a):
        from frc_sim.strategy import observe
        g, mt, drv = self.g, self.mt, self.drv
        a = int(a)
        drv.set_action(a)
        t0 = g.d.time
        while mt.final is None:
            g.cmd = mt.update(drv.command() if mt.period() == "TELEOP" else None)
            g.step()
            if drv.done and g.d.time - t0 >= IDLE_COST_S and mt.period() == "TELEOP":
                break
        self.trace.append((round(t0 - mt.start, 1), a, len(g.stored)))
        total = (mt.final or mt.score())["red"]["total"]
        r = float(total - self.last)
        self.last = total
        done = mt.final is not None
        return observe(g, mt, drv), r, done, dict(total=total, tips=len(g.stats.tips["red"]))


def make_gym(design, seed):
    import gymnasium as gym

    class GymMatch(gym.Env):
        def __init__(self):
            self.e = MatchEnv(design)
            self.action_space, self.observation_space = self.e.action_space, self.e.observation_space
            self.e.seed_ = seed * 100000

        def reset(self, seed=None, options=None):
            return self.e.reset(), {}

        def step(self, a):
            o, r, done, info = self.e.step(a)
            return o, r, done, False, info
    return GymMatch


# ------------------------------------------------------------------ scripted policies
def script_policy(spot, load=4, park_at=12):
    """Scripted decisions: collect until `load` are stored (or nothing is left), shoot from candidate `spot`,
    park at the first decision point with fewer than `park_at` s left. (4, 12) is the scripted driver."""
    from frc_sim.strategy import N_COLLECT, SPOT_NAMES

    def pi(obs, env):
        rem = obs[0] * 120
        if rem < park_at + 0.5:
            return N_COLLECT + len(SPOT_NAMES)
        stored = round(obs[1] * 4)
        if stored >= load or (stored > 0 and (obs[7] == 0 or getattr(env, "_last_collect_empty", False))):
            return N_COLLECT + spot
        return load - 1
    return pi


def parse_policy(p):
    """'script:<spot>[:<load>[:<park_at>]]'"""
    parts = [int(x) for x in p.split(":")[1:]]
    return script_policy(*parts)


def run_demo(design, seed):
    """The original scripted driver (frc_sim/demo.py), unchanged, for reference."""
    import mujoco
    from frc_sim.model import load_model
    from frc_sim.game import Game
    from frc_sim.match import Match
    from frc_sim.demo import DemoDriver
    m = load_model(design=design); d = mujoco.MjData(m)
    g = Game(m, d); g.rng = np.random.default_rng(seed)
    mt = Match(g); mt.begin(); drv = DemoDriver(g, mt)
    while mt.final is None:
        teleop = mt.period() == "TELEOP"
        g.cmd = mt.update(drv.command() if teleop else None); g.step()
    return dict(seed=seed, total=mt.final["red"]["total"], auto=None, tips=len(g.stats.tips["red"]), trace=[])


def run_episode(args):
    design, policy, seed = args
    if policy == "demo":
        return run_demo(design, seed)
    env = MatchEnv(design)
    o = env.reset(seed)
    pi = None
    if policy.startswith("script"):
        pi = parse_policy(policy)
    else:
        from stable_baselines3 import PPO
        model = PPO.load(str(OUT / f"ppo_{design}.zip"), device="cpu")
    done, stored_before = False, 0
    while not done:
        if pi:
            a = pi(o, env)
        else:
            a = int(model.predict(o, deterministic=True)[0])
        stored_before = len(env.g.stored)
        o, r, done, info = env.step(a)
        env._last_collect_empty = a < 4 and len(env.g.stored) == stored_before
    return dict(seed=seed, total=info["total"], auto=env.auto_points, tips=info["tips"], trace=env.trace)


def evaluate(design, policies, seeds, workers):
    jobs = [(design, p, s) for p in policies for s in seeds]
    with mp.get_context("fork").Pool(workers) as pool:
        res = pool.map(run_episode, jobs, chunksize=1)
    out = {}
    for p in policies:
        rs = [r for r, (_, pp, _) in zip(res, jobs) if pp == p]
        t = np.array([r["total"] for r in rs])
        out[p] = dict(mean=float(t.mean()), sd=float(t.std()), min=int(t.min()), max=int(t.max()),
                      tips=float(np.mean([r["tips"] for r in rs])), runs=rs)
        print(f"  {design:9s} {p:12s} {t.mean():5.1f} ± {t.std():4.1f}  (min {t.min()}, max {t.max()}, tips {out[p]['tips']:.1f})", flush=True)
    return out


def save(design, key, val):
    f = OUT / f"strategy_{design}.json"
    d = json.loads(f.read_text()) if f.exists() else {}
    d[key] = val
    f.write_text(json.dumps(d, indent=1))


def train(design, steps, envs):
    import torch
    from stable_baselines3 import PPO
    from stable_baselines3.common.vec_env import SubprocVecEnv, VecMonitor
    torch.set_num_threads(1)
    venv = VecMonitor(SubprocVecEnv([make_gym(design, i) for i in range(envs)], start_method="fork"))
    model = PPO("MlpPolicy", venv, n_steps=32, batch_size=min(128, 32 * envs), n_epochs=8, gamma=0.995, gae_lambda=0.95,
                learning_rate=3e-4, ent_coef=0.01, clip_range=0.2, policy_kwargs=dict(net_arch=[64, 64]),
                verbose=0, seed=0, device="cpu")
    t0, log = time.time(), []

    from stable_baselines3.common.callbacks import BaseCallback

    class Log(BaseCallback):
        def _on_rollout_end(self):
            ep = list(self.model.ep_info_buffer)
            if ep:
                m = float(np.mean([e["r"] for e in ep[-40:]]))
                log.append((self.num_timesteps, round(time.time() - t0), m))
                print(f"  {design} {self.num_timesteps:6d} steps  {time.time() - t0:5.0f}s  TELEOP return (last 40 matches) {m:5.1f}", flush=True)
                model.save(str(OUT / f"ppo_{design}.zip"))

        def _on_step(self):
            return True
    model.learn(total_timesteps=steps, callback=Log())
    model.save(str(OUT / f"ppo_{design}.zip"))
    venv.close()
    save(design, "training_log", log)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("cmd", choices=["baseline", "train", "eval"])
    ap.add_argument("robot")
    ap.add_argument("--seeds", type=int, default=16)
    ap.add_argument("--steps", type=int, default=40000)
    ap.add_argument("--envs", type=int, default=20)
    ap.add_argument("--workers", type=int, default=max(1, (os.cpu_count() or 2) - 2))
    a = ap.parse_args()
    OUT.mkdir(parents=True, exist_ok=True)
    seeds = list(range(1000, 1000 + a.seeds))       # evaluation seeds, never used in training
    if a.cmd == "baseline":
        grid = ["demo"] + [f"script:{k}:{n}:{p}" for k in range(4) for n in (2, 3, 4) for p in (12, 7)]
        save(a.robot, "baseline", evaluate(a.robot, grid, seeds, a.workers))
    elif a.cmd == "train":
        train(a.robot, a.steps, a.envs)
    else:
        save(a.robot, "ppo", evaluate(a.robot, ["ppo"], seeds, a.workers)["ppo"])


if __name__ == "__main__":
    main()

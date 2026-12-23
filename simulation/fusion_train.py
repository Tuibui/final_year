"""Train the confirmation policy with rsl_rl PPO and compare it with the AND rule."""

import argparse
import contextlib
import io
import itertools
import json
import time

import torch
from fusion_env import (DT, NOMINAL, SCENARIOS, SHIFTED, STEPS, WIDE, Episodes, FusionEnv, allowed, observe,
                        rule, utility)
from rack import OUT
from tensordict import TensorDict

LOGS = OUT / "fusion"
EQUAL = (0.2,) * 5


def config(seed):
    model = {"class_name": "rsl_rl.models:MLPModel", "hidden_dims": [256, 128, 64], "activation": "elu",
             "obs_normalization": True}
    return {
        "seed": seed, "num_steps_per_env": 32, "save_interval": 1000, "multi_gpu": None,
        "obs_groups": {"actor": ["policy"], "critic": ["critic"]},
        "actor": {**model, "distribution_cfg": {
            "class_name": "rsl_rl.modules.distribution:GaussianDistribution", "init_std": 0.5}},
        "critic": dict(model),
        "algorithm": {"class_name": "rsl_rl.algorithms:PPO", "entropy_coef": 0.002, "gamma": 0.998,
                      "learning_rate": 1e-3, "num_learning_epochs": 4, "num_mini_batches": 4},
    }


@torch.inference_mode()
def policy_steps(policy, data):
    """Run the deterministic policy. Returns the confirmation step, or STEPS if withheld."""
    count = len(data["target"])
    result, permitted = torch.full((count,), STEPS, device=data["target"].device), allowed(data)
    for step in range(STEPS):
        rows = ((result == STEPS) & permitted[:, step]).nonzero()[:, 0]
        if len(rows):
            view = {k: data[k][rows] for k in ("features", "target")}
            observation = observe(view, torch.full((len(rows),), step, device=rows.device))
            value = policy(TensorDict({"policy": observation}, [len(rows)]))[:, 0]
            result[rows[value > 1]] = step
    return result


def metrics(data, steps):
    confirmed, good = steps < STEPS, data["should_confirm"]
    delay = 1000 * (steps * DT - data["start"])[confirmed & good]
    gain = utility(good, confirmed, steps * DT - data["start"])
    result = {"utility": round(float(gain.mean()), 4),
              "FCR_%": round(100 * float(confirmed[~good].float().mean()), 2),
              "FRR_%": round(100 * float((~confirmed)[good].float().mean()), 2),
              "median_ms": round(float(delay.median())) if len(delay) else None,
              "p95_ms": round(float(delay.quantile(0.95))) if len(delay) else None}
    for i, name in enumerate(SCENARIOS):
        rows = data["scenario"] == i
        result[name] = round(100 * float((confirmed == good)[rows].float().mean()), 2)
    return result


def tune(data):
    """Choose rule parameters on tuning data only, with the outcome costs the policy uses."""
    windows, scores = [0, .05, .1, .15, .2, .25, .3, .4, .5, .7, 1.0], (0.3, 0.5, 0.7)
    best = {}
    for name, radii in (("AND rule", (torch.inf,)), ("AND rule + box position", (.04, .06, .08, .1, .14, .2))):
        options = itertools.product(windows, scores, radii)
        best[name] = max(options, key=lambda p: metrics(data, rule(data, *p))["utility"])
    return best


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--seed", type=int, default=0)
    parser.add_argument("--iterations", type=int, default=200)
    parser.add_argument("--wide", action="store_true", help="Train and tune on the wider sensor ranges")
    parser.add_argument("--envs", type=int, default=4096)
    parser.add_argument("--episodes", type=int, default=20000)
    args = parser.parse_args()
    from rsl_rl.runners import OnPolicyRunner

    torch.manual_seed(args.seed)
    device = "cuda:0"
    sensors_used = WIDE if args.wide else NOMINAL
    label = ("wide" if args.wide else "nominal") + f"_seed{args.seed}"
    env = FusionEnv(args.envs, device, sensors_used, seed=1000 + args.seed)
    LOGS.mkdir(parents=True, exist_ok=True)
    validation = Episodes(device, sensors_used, seed=500).make(args.episodes, EQUAL)
    tuned = tune(validation)
    start, curve, best, path = time.perf_counter(), [], -torch.inf, LOGS / f"policy_{label}.pt"
    with contextlib.redirect_stdout(io.StringIO()):
        runner = OnPolicyRunner(env, config(args.seed), None, device)
        for _ in range(args.iterations // 25):
            runner.learn(25)
            curve.append(metrics(validation, policy_steps(runner.get_inference_policy(device), validation))["utility"])
            if curve[-1] > best:
                best = curve[-1]
                runner.save(str(path))
    seconds = time.perf_counter() - start
    runner.load(str(path))
    policy = runner.get_inference_policy(device)
    report = {"seed": args.seed, "trained_on": label.split("_")[0], "train_seconds": round(seconds), "validation_curve": curve, "tuned": {k: list(map(str, v)) for k, v in tuned.items()}}
    for name, sensors, seed in (("nominal", NOMINAL, 910), ("shifted", SHIFTED, 911)):
        data = Episodes(device, sensors, seed).make(args.episodes, EQUAL)
        report[name] = {key: metrics(data, rule(data, *values)) for key, values in tuned.items()}
        report[name]["RL"] = metrics(data, policy_steps(policy, data))
    (LOGS / f"report_{label}.json").write_text(json.dumps(report, indent=2) + "\n")
    print(json.dumps(report))


if __name__ == "__main__":
    main()

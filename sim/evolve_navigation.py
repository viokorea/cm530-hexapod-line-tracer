"""Evolve the output layer of two frozen FSM-free PPO actors in MuJoCo."""

from argparse import ArgumentParser
from concurrent.futures import ProcessPoolExecutor
from functools import partial
from hashlib import sha256
from itertools import product
import json
from pathlib import Path

import cma
import numpy as np

from frozen_ppo import DOMAINS, make_env, summarize
from learning import policy_cases
from navigation import VISIBLE
from physics_study import dump


PARENTS = ("e9-43", "e15-42")
DEVELOPMENT = [(condition, track, seed, bool(seed % 2)) for condition, track in (
    ("nominal", "straight"), ("nominal", "corner"), ("rf-noise", "curve"),
    ("low-grip", "straight"), ("pad", "s-bend"), ("forced-loss", "corner"))
    for seed in (811, 812)]
VALIDATION = [(condition, track, seed, bool(seed % 2)) for condition, track, seed in
              product(DOMAINS, ("straight", "corner", "hairpin", "mixed"), (823, 824))]
DEV_SCALE = (.72, .69)
VALIDATION_SCALE = (.77, .67)


def score(actor, cases, scale, models):
    predict = lambda obs: np.zeros(1, dtype=np.float32)
    if actor is not None:
        layers = [(np.asarray(layer["weight"], dtype=np.float32),
                   np.asarray(layer["bias"], dtype=np.float32)) for layer in actor["layers"]]

        def predict(obs):
            value = obs[:VISIBLE]
            for weight, bias in layers[:-1]:
                value = np.tanh(weight @ value + bias)
            weight, bias = layers[-1]
            return np.clip(weight @ value + bias, -1, 1)

    rows = []
    method = "e9" if actor is not None else "v16"
    for condition in dict.fromkeys(case[0] for case in cases):
        env = make_env(method, models, condition)
        try:
            group = [case[1:] for case in cases if case[0] == condition]
            rows.extend({"condition": condition, **row} for row in policy_cases(env, predict, group, scale))
        finally:
            env.close()
    return {"summary": summarize(rows), "trials": rows}


def rank(summary):
    return (summary["feedback_stops"] + summary["falls"], -summary["finished"],
            -summary["mean_completed_fraction"], summary["penalized_time_s"])


def mutate(actor, delta):
    hidden, second, output = actor["layers"]
    offset = np.asarray(delta).reshape(2, -1)
    return {**{key: value for key, value in actor.items() if key != "checked_max_actor_error"},
            "layers": [hidden, second, {
                "weight": (np.asarray(output["weight"]) + offset[:, :-1]).tolist(),
                "bias": (np.asarray(output["bias"]) + offset[:, -1]).tolist()}]}


def main():
    parser = ArgumentParser(description=__doc__)
    parser.add_argument("--source", type=Path, required=True, help="Frozen PPO output with actors and model variants")
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--generations", type=int, default=5)
    parser.add_argument("--workers", type=int, default=8)
    args = parser.parse_args()
    if min(args.generations, args.workers) < 1:
        parser.error("generations and workers must be positive")
    models = args.source / "models"
    plan = json.loads((args.source / "plan.json").read_text())
    for name, expected in plan["model_sha256"].items():
        if sha256((models / name).read_bytes()).hexdigest() != expected:
            parser.error(f"Frozen PPO model hash mismatch for {name}")
    actors = {parent: json.loads((args.source / parent / "actor.json").read_text()) for parent in PARENTS}
    args.output.mkdir(parents=True)
    development = partial(score, cases=DEVELOPMENT, scale=DEV_SCALE, models=models)
    validate = partial(score, cases=VALIDATION, scale=VALIDATION_SCALE, models=models)
    finalists = {"v16": None}
    with ProcessPoolExecutor(max_workers=args.workers) as pool:
        for seed, (name, actor) in enumerate(actors.items(), 101):
            finalists[name] = best_actor = actor
            best = development(actor)["summary"]
            baseline = best
            search = cma.CMAEvolutionStrategy(np.zeros(66), .022,
                                              {"seed": seed, "popsize": 8, "verbose": -9})
            for generation in range(1, args.generations + 1):
                deltas = search.ask()
                children = [mutate(actor, delta) for delta in deltas]
                scores = list(pool.map(development, children))
                ordering = sorted(range(len(scores)), key=lambda i: rank(scores[i]["summary"]))
                search.tell(deltas, np.argsort(ordering).tolist())
                winner = ordering[0]
                if rank(scores[winner]["summary"]) < rank(best):
                    best = scores[winner]["summary"]
                    best_actor = children[winner]
                dump(args.output / f"{name}-generation-{generation}.json",
                     [{"delta": delta.tolist(), **result} for delta, result in zip(deltas, scores)])
                print(name, "generation", generation, "best", best["finished"], "/", best["trials"], flush=True)
            finalists[f"{name}-evolved"] = best_actor
            dump(args.output / f"{name}-evolved-actor.json", best_actor)
            dump(args.output / f"{name}-development.json", {"parent": baseline, "selected": best})
        validation = dict(zip(finalists, pool.map(validate, finalists.values())))
    dump(args.output / "validation.json", validation)
    for name, result in validation.items():
        print(name, result["summary"], flush=True)


if __name__ == "__main__":
    main()

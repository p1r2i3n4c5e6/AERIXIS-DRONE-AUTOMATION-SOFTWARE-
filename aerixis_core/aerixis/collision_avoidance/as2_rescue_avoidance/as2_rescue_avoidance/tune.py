"""Tune the coordinated avoidance (coordinate.Tuning) on the encounter simulator (laptop only).

  python3 -m as2_rescue_avoidance.tune --iterations 8 --population 16 --out models/coordinated

Cross-entropy policy search: every iteration samples `population` parameter sets around the current
mean, flies each one over the same encounters (every family incl. the 4-square lane ends, every mesh
link, RTK 3 m and GNSS 10 m), keeps the best quarter and moves the mean and spread towards them.
Score per episode (lower is better), safety first:
  1000 per collision, 200 if the pair came inside the separation, 100 if a mission did not finish,
  5 per leg ended short (goal blocked), then 20 x (time / ideal - 1), the widest detour from the
  lane (m) and 2 per sideways reversal ("weave": the wobble the operator saw in SITL).
Training seeds 20 000 000+; the report re-checks the result on unseen seeds 100 000+ (evaluate.py).
"""
import argparse
from dataclasses import asdict, fields
import json
from multiprocessing import Pool
import os
import random
import statistics
import time

from . import coordinate, links, scenarios, sim

BOUNDS = dict(horizon_s=(8.0, 30.0), clear_factor=(1.0, 1.4), curve_extra_m=(0.0, 3.0),
              ramp_min_m=(5.0, 20.0), ramp_per_m=(1.0, 4.0), curve_speed=(0.6, 1.0), decel_mps2=(0.5, 2.0))


def score(r):
    return (1000.0 * r['collisions'] + 200.0 * (r['violation_s'] > 0) + 100.0 * (not r['completed'])
            + 5.0 * r.get('legs_cut', 0) + 20.0 * max(0.0, r['time'] / max(r['ideal_time'], 1.0) - 1.0)
            + r['max_path_error'] + 2.0 * r.get('weaves', 0))


def _episode(job):
    values, family, link, seed, rules = job
    policy = coordinate.CoordinatedPolicy(coordinate.with_values(**values))
    r = sim.run_episode(scenarios.make(family, seed), policy, links.PROFILES[link], seed, rules=sim.RULES[rules])
    return score(r), r


def evaluate(pool, values, seeds, rules=('rtk', 'gnss')):
    jobs = [(values, f, l, s, ru) for f in scenarios.FAMILIES for l in links.PROFILES for ru in rules for s in seeds]
    out = pool.map(_episode, jobs, chunksize=4)
    return statistics.fmean(s for s, _ in out), [r for _, r in out]


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    parser.add_argument('--iterations', type=int, default=8)
    parser.add_argument('--population', type=int, default=16)
    parser.add_argument('--seeds', type=int, default=3, help='seeds per family, link and rule')
    parser.add_argument('--workers', type=int, default=max(1, (os.cpu_count() or 2) - 2))
    parser.add_argument('--out', default='models/coordinated')
    parser.add_argument('--rules', default='rtk,gnss', help='separation rules to tune on (sim.RULES names)')
    parser.add_argument('--init', default='', help='start from this result file (models/coordinated.json)')
    args = parser.parse_args(argv)
    rules = tuple(args.rules.split(','))
    rng = random.Random(1)
    default = asdict(coordinate.DEFAULT)
    mean = {k: default[k] for k in BOUNDS}
    if args.init:
        with open(args.init) as f:
            mean.update({k: v for k, v in json.load(f).get('tuning', {}).items() if k in BOUNDS})
    spread = {k: (hi - lo) / 4.0 for k, (lo, hi) in BOUNDS.items()}
    history = []
    start = time.time()
    with Pool(args.workers) as pool:
        base_score, _ = evaluate(pool, mean, range(20_000_000, 20_000_000 + args.seeds), rules)
        best = (base_score, dict(mean))
        print('defaults: %.2f' % base_score, flush=True)
        for it in range(args.iterations):
            seeds = range(20_000_000 + 1000 * (it + 1), 20_000_000 + 1000 * (it + 1) + args.seeds)
            candidates = [dict(mean)]
            while len(candidates) < args.population:
                candidates.append({k: min(hi, max(lo, rng.gauss(mean[k], spread[k]))) for k, (lo, hi) in BOUNDS.items()})
            scored = sorted(((evaluate(pool, c, seeds, rules)[0], c) for c in candidates), key=lambda x: x[0])
            elite = [c for _, c in scored[:max(2, args.population // 4)]]
            for k in BOUNDS:
                values = [c[k] for c in elite]
                mean[k] = statistics.fmean(values)
                spread[k] = max(0.02 * (BOUNDS[k][1] - BOUNDS[k][0]), statistics.pstdev(values))
            # The iteration's winner is re-checked on the fixed first seeds (fair comparison with best).
            check, _ = evaluate(pool, scored[0][1], range(20_000_000, 20_000_000 + args.seeds), rules)
            if check < best[0]:
                best = (check, dict(scored[0][1]))
            history.append(dict(iteration=it, best_this=round(scored[0][0], 2), recheck=round(check, 2),
                                best=round(best[0], 2), mean={k: round(v, 3) for k, v in mean.items()}))
            print(json.dumps(history[-1]), '%.0f s' % (time.time() - start), flush=True)
    os.makedirs(os.path.dirname(os.path.abspath(args.out)) or '.', exist_ok=True)
    with open(args.out + '.json', 'w') as f:
        json.dump(dict(best_score=best[0], default_score=base_score, tuning={k: round(v, 3) for k, v in best[1].items()},
                       history=history, seconds=round(time.time() - start)), f, indent=1)
    print('best %.2f (defaults %.2f): %s' % (best[0], base_score, best[1]))


if __name__ == '__main__':
    main()

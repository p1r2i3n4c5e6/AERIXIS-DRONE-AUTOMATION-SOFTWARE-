"""Quick evaluation table: policy x family at one rule (all mesh links), unseen seeds."""
import argparse, json, os, statistics, sys
from multiprocessing import Pool
sys.path.insert(0, os.path.expanduser('~/aerostack2/rescue_ws/src/as2_rescue_avoidance'))
from as2_rescue_avoidance import brain, coordinate, links, scenarios, sim

_NET = {}

def episode(job):
    policy, tuning, model, link, family, seed, rules = job
    if policy == 'coordinated':
        fly = coordinate.CoordinatedPolicy(coordinate.with_values(**tuning))
    elif policy == 'brain':
        if model not in _NET:
            _NET[model] = brain.Network(brain.load(model))
        fly = brain.LearnedPolicy(_NET[model])
    else:
        fly = sim.POLICIES[policy]
    r = sim.run_episode(scenarios.make(family, seed), fly, links.PROFILES[link], seed, rules=sim.RULES[rules])
    return dict(policy=policy, family=family, link=link, seed=seed, **r)

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--policies', default='coordinated,brain')
    ap.add_argument('--rules', default='rtk25')
    ap.add_argument('--seeds', type=int, default=30)
    ap.add_argument('--seed-start', type=int, default=100000)
    ap.add_argument('--families', default=','.join(scenarios.FAMILIES))
    ap.add_argument('--model', default=os.path.expanduser('~/aerostack2/rescue_ws/src/as2_rescue_avoidance/models/brain.npz'))
    ap.add_argument('--tuning', default=os.path.expanduser('~/aerostack2/rescue_ws/src/as2_rescue_avoidance/models/coordinated.json'))
    ap.add_argument('--out', default='')
    ap.add_argument('--worst', type=int, default=0)
    a = ap.parse_args()
    tuning = json.load(open(a.tuning)).get('tuning', {}) if a.tuning and os.path.exists(a.tuning) else {}
    jobs = [(p, tuning, a.model, l, f, s, a.rules) for p in a.policies.split(',') for f in a.families.split(',')
            for l in links.PROFILES for s in range(a.seed_start, a.seed_start + a.seeds)]
    with Pool(max(1, (os.cpu_count() or 4) - 3)) as pool:
        rows = pool.map(episode, jobs, chunksize=4)
    sep = sim.RULES[a.rules].separation
    print('rule %s (%.1f m), %d seeds x %d links per family' % (a.rules, sep, a.seeds, len(links.PROFILES)))
    print('%-12s %-12s %4s %5s %5s %6s %5s %7s %7s %6s %6s %5s' % ('policy', 'family', 'n', 'coll', '<sep', '<sep+.5', 'done', 'closest', 'time x', 'detour', 'weaves', 'cut'))
    for p in a.policies.split(','):
        for f in a.families.split(',') + ['ALL']:
            sel = [r for r in rows if r['policy'] == p and (f == 'ALL' or r['family'] == f)]
            if not sel: continue
            print('%-12s %-12s %4d %5d %5d %6d %5d %7.2f %7.3f %6.2f %6.2f %5d' % (
                p, f, len(sel), sum(r['collisions'] > 0 for r in sel), sum(r['violation_s'] > 0 for r in sel),
                sum(r['min_distance'] < sep + 0.5 for r in sel),
                sum(r['completed'] for r in sel), min(r['min_distance'] for r in sel),
                statistics.fmean(r['time'] / max(r['ideal_time'], 1) for r in sel),
                statistics.fmean(r['max_path_error'] for r in sel), statistics.fmean(r['weaves'] for r in sel),
                sum(r['legs_cut'] for r in sel)))
    if a.worst:
        bad = sorted([r for r in rows if r['collisions'] or r['violation_s'] > 0 or not r['completed']],
                     key=lambda r: (-r['collisions'], r['min_distance']))[:a.worst]
        for r in bad:
            print('  BAD', {k: r[k] for k in ('policy', 'family', 'link', 'seed', 'collisions', 'min_distance', 'violation_s', 'completed', 'time', 'ideal_time')})
    if a.out:
        json.dump(rows, open(a.out, 'w'))

if __name__ == '__main__':
    main()

#!/usr/bin/env python3
"""Copilot evaluation (2026-11-02): operator commands -> does the offline model answer with the
right topic, mission and GCS actions? Runs against the local model (llama-server on port 8772,
started on demand). Used to tune the prompt / examples; prints a score per case and in total.

  python3 tools/llm_eval.py            (all cases)
  python3 tools/llm_eval.py -k rtl     (cases whose name contains "rtl")
"""
import argparse
import json
import os
import sys
import time

sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), 'backend'))
import llm_planner  # noqa: E402

PARAMS = {
    'altitude_m': dict(label='Height (m)', default=15, min=5, max=50, value=15),
    'spacing_m': dict(label='Lane spacing (m)', default=17, min=2, max=200, value=17),
    'speed_mps': dict(label='Speed (m/s)', default=2, min=0.3, max=2, value=2),
    'approach_speed': dict(label='Approach speed', default=1, min=0.3, max=2, value=1),
    'delivery_speed': dict(label='Delivery speed', default=2, min=0.3, max=2, value=2),
    'rtl_speed': dict(label='RTL speed', default=2, min=0.5, max=5, value=2),
    'split_grid': dict(label='Area split (0 strips, 1 squares)', default=0, min=0, max=1, value=0),
}
MISSIONS = [
    dict(id='human_geotag_resume', title='Geotag & resume', summary='every drone searches, geotags people', options=['altitude_m', 'spacing_m', 'speed_mps', 'split_grid']),
    dict(id='search_deliver', title='Search, geotag & deliver', summary='search drones geotag, delivery drones drop', options=['altitude_m', 'spacing_m', 'speed_mps', 'delivery_speed', 'split_grid']),
    dict(id='search_orbit', title='Search & orbit', summary='orbit each person', options=['altitude_m', 'spacing_m', 'speed_mps']),
    dict(id='my_tasks', title='My drones, my tasks', summary='each drone its own jobs', options=['altitude_m', 'spacing_m', 'speed_mps', 'split_grid']),
    dict(id='swarm_coverage', title='Survey only', summary='lanes, no camera', options=['altitude_m', 'spacing_m', 'speed_mps']),
]


def context(mode='simulation', area=True, problem=None):
    fleet = [dict(id=f'drone{i}', label=f'Sim {i + 1}', online=True, camera=dict(hfov_deg=65, vfov_deg=42),
                  payload=dict(capacity=4 if i >= 2 else 0), endurance_min=20) for i in range(4)]
    drones = [{'drone': f'Sim {i + 1} (drone{i})', 'connection': 'connected', 'start allowed': 'yes'} for i in range(4)]
    if problem:
        drones[1]['start allowed'] = 'no - ' + problem
    return dict(mode=mode, fleet=fleet, params=PARAMS, missions=MISSIONS, saved=[], current_mission='human_geotag_resume',
                roles={}, emergency='RTL',
                area=dict(loaded=True, name='arena.kml', area_ha=6.9, width_m=280, height_m=250) if area else dict(loaded=False),
                status=dict(page='plan', mode=mode, link='up', safety='SAFE (Start is blocked until it is switched to READY)',
                            drones=drones, plan_checks=[], notifications=[]))


# name, message, context kwargs, expected: topic (set), actions (ordered subsequence of (do, drones|None, value|None)),
# no_actions, mission (set), params (subset)
CASES = [
    ('sim_start_hinglish', '4 drone ka simulation start karo', {}, dict(actions=[('sim_start', None, '4')])),
    ('sim_stop', 'stop the simulation please', {}, dict(actions=[('sim_stop', None, None)])),
    ('rtl_one_hinglish', 'drone2 ko wapas bulao', {}, dict(actions=[('rtl', ['drone2'], None)])),
    ('rtl_hindi', 'ड्रोन 1 को वापस बुलाओ', {}, dict(actions=[('rtl', ['drone1'], None)])),
    ('land_all', 'sab drones ko abhi land karao', {}, dict(actions=[('land', ['drone0', 'drone1', 'drone2', 'drone3'], None)])),
    ('camera_window', 'open the drone camera window', {}, dict(actions=[('sim_cameras', None, None)])),
    ('view_3d', 'show me the gazebo 3d view', {}, dict(actions=[('sim_3d', None, None)])),
    ('upload_start', 'upload all trees and start the mission on every drone', {}, dict(actions=[('upload', None, None), ('start', None, None)])),
    ('ai_on_two', 'turn AI avoidance on for drone1 and drone3', {}, dict(actions=[('ai_on', ['drone1', 'drone3'], None)])),
    ('safety_ready', 'safety switch ko ready kar do', {}, dict(actions=[('safety', None, 'ready')])),
    ('open_plan', 'plan page kholo', {}, dict(actions=[('open_page', None, 'plan')])),
    ('hold_mode', 'make drone3 hold its position', {}, dict(actions=[('mode', ['drone3'], 'HOLD')])),
    ('cancel_one', 'cancel drone0 mission', {}, dict(actions=[('cancel', ['drone0'], None)])),
    ('full_run', 'start a 4 drone simulation, use the arena as the area, plan a search and geotag mission with all drones and make the trees',
     dict(area=False), dict(actions=[('sim_start', None, '4'), ('use_arena', None, None), ('apply_plan', None, None), ('accept_conditions', None, None), ('generate', None, None)])),
    ('start_after_upload', 'safety switch ready karo aur sab drones ka mission start karo', {},
     dict(actions=[('safety', None, 'ready'), ('start', None, None)], forbid={'apply_plan', 'generate', 'accept_conditions'})),
    ('field_no_sim', 'start the simulation', dict(mode='real drones'), dict(no_actions=True)),
    ('plan_squares', 'all 4 drones search at 20 m, divide the area in 4 squares', {},
     dict(topic={'plan', 'action'}, mission={'human_geotag_resume', 'my_tasks'}, params={'altitude_m': 20, 'split_grid': 1})),
    ('plan_deliver', 'mere 4 drone hai, 2 search karein aur 2 packet drop karein, speed 2', {},
     dict(topic={'plan'}, mission={'search_deliver'}, params={'speed_mps': 2})),
    ('off_topic', "what's the weather in Delhi today?", {}, dict(topic={'other'}, no_actions=True)),
    ('coding', 'write me a python script for sorting', {}, dict(topic={'other', 'plan'}, mission={'', None}, no_actions=True)),
    ('why_blocked', 'why can not Sim 2 start?', dict(problem='tree not uploaded & validated'), dict(topic={'troubleshoot', 'action'}, no_actions_except={'open_page', 'upload', 'status'})),
]


def subsequence(want, got):
    k = 0
    for g in got:
        if k < len(want):
            do, drones, value = want[k]
            if g['do'] == do and (drones is None or sorted(g['drones']) == sorted(drones)) and (value is None or str(g['value']).lower() == value.lower()):
                k += 1
    return k == len(want)


def score(case, result):
    _, _, _, expect = case
    problems = []
    acts = result.get('actions') or []
    if 'topic' in expect and result.get('topic') not in expect['topic']:
        problems.append(f"topic {result.get('topic')}")
    if 'actions' in expect and not subsequence(expect['actions'], acts):
        problems.append('actions ' + json.dumps([(a['do'], a['drones'], a['value']) for a in acts]))
    if expect.get('no_actions') and acts:
        problems.append('unexpected actions ' + ','.join(a['do'] for a in acts))
    if 'no_actions_except' in expect and any(a['do'] not in expect['no_actions_except'] for a in acts):
        problems.append('unexpected actions ' + ','.join(a['do'] for a in acts))
    if expect.get('forbid') and any(a['do'] in expect['forbid'] for a in acts):
        problems.append('forbidden actions ' + ','.join(a['do'] for a in acts if a['do'] in expect['forbid']))
    plan = result.get('plan') or {}
    if 'mission' in expect and plan.get('mission') not in expect['mission']:
        problems.append(f"mission {plan.get('mission')}")
    for k, v in (expect.get('params') or {}).items():
        if (plan.get('params') or {}).get(k) != v:
            problems.append(f"{k}={(plan.get('params') or {}).get(k)}")
    return problems


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('-k', default='')
    parser.add_argument('--repeat', type=int, default=1)
    args = parser.parse_args()
    ai = llm_planner.LocalPlanner()
    already = ai._healthy()
    ai.ensure_running()
    passed = total = 0
    t0 = time.time()
    for case in CASES:
        if args.k not in case[0]:
            continue
        for _ in range(args.repeat):
            total += 1
            try:
                result = ai.chat([dict(role='user', content=case[1])], context(**case[2]))
                problems = score(case, result)
            except Exception as exc:     # a failed answer is a failed case
                result, problems = {}, [f'error {exc}']
            passed += not problems
            print(('PASS ' if not problems else 'FAIL ') + case[0], '|', result.get('topic'), '|', (result.get('reply') or '')[:110].replace('\n', ' '),
                  '' if not problems else '| ' + '; '.join(problems), flush=True)
    print(f'\n{passed}/{total} passed in {time.time() - t0:.0f} s')
    if not already:
        # Started here: stop it, or the GCS later finds the GPU full and cannot load its own
        # (2026-11-02: "llama-server stopped (exit 1)", Vulkan out of device memory).
        ai.stop()


if __name__ == '__main__':
    main()

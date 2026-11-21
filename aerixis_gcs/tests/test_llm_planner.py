"""Offline AI planner (2026-11-01): the model's form is clamped and checked against the real drones
before the Plan page may apply it; the prompt carries the fleet, area and parameter limits."""
import unittest

from llm_planner import LocalPlanner, check_plan, footprint_table

CONTEXT = dict(
    mode='simulation',
    fleet=[dict(id='drone0', label='Sim 1', online=True, camera=dict(hfov_deg=65, vfov_deg=42), payload=dict(capacity=0)),
           dict(id='drone2', label='Sim 3', online=True, camera=None, payload=dict(capacity=10))],
    area=dict(loaded=True, name='arena.kml', area_ha=8.4, width_m=296, height_m=284),
    missions=[dict(id='search_deliver', title='Search, geotag & deliver', summary='...', options=['altitude_m', 'speed_mps'])],
    params=dict(altitude_m=dict(label='Altitude above take-off (m)', default=15, min=1, max=50, value=15),
                speed_mps=dict(label='Survey speed (m/s)', default=1.5, min=0.1, max=2, value=2)))


class PlannerChecks(unittest.TestCase):
    def test_values_are_clamped_and_unknown_keys_dropped(self):
        plan, warnings = check_plan(dict(mission='search_deliver', params=dict(speed_mps=5, altitude_m=20, bogus=3),
                                         roles=dict(drone0='search', drone2='delivery'), emergency='RTL'), CONTEXT)
        self.assertEqual(plan['params'], dict(speed_mps=2.0, altitude_m=20.0))
        self.assertTrue(any('outside' in w for w in warnings))

    def test_a_drone_without_packages_cannot_deliver(self):
        plan, warnings = check_plan(dict(mission='search_deliver', params={}, roles=dict(drone0='delivery', drone2='delivery'),
                                         emergency='RTL'), CONTEXT)
        self.assertEqual(plan['roles']['drone0'], 'search')
        self.assertTrue(any('no packages' in w for w in warnings))

    def test_unknown_mission_and_unknown_drone(self):
        plan, warnings = check_plan(dict(mission='fly_to_moon', params={}, roles=dict(drone9='search'), emergency='X'), CONTEXT)
        self.assertEqual(plan['mission'], '')
        self.assertEqual(plan['roles'], {})
        self.assertEqual(plan['emergency'], 'RTL')

    def test_custom_mission_features_are_made_consistent(self):
        plan, warnings = check_plan(dict(mission='custom', custom_name='Bridge watch', params={}, roles={}, emergency='LAND',
                                         features=dict(type='watch', detect=False, geotag=True, orbit=False, drop=False,
                                                       resume=True, finish='RTL', delivery_drones=True)), CONTEXT)
        self.assertTrue(plan['features']['detect'])          # geotag needs the camera
        self.assertFalse(plan['delivery_drones'])            # delivery needs coverage lanes
        self.assertEqual(plan['features']['emergency'], 'LAND')
        self.assertEqual(len(warnings), 2)

    def test_deliver_asked_but_every_drone_searches_becomes_my_tasks(self):
        fleet = [dict(id='drone%d' % i, label='Sim %d' % i, camera=dict(hfov_deg=65, vfov_deg=42), payload=dict(capacity=10)) for i in range(2)]
        ctx = dict(CONTEXT, fleet=fleet, missions=CONTEXT['missions'] + [dict(id='my_tasks', title='', summary='', options=[])])
        for roles in (dict(drone0='search', drone1='search'), dict(drone0='delivery', drone1='delivery')):
            plan, warnings = check_plan(dict(mission='search_deliver', params={}, roles=roles, emergency='RTL'), ctx)
            self.assertEqual(plan['mission'], 'my_tasks')
        self.assertTrue(all(t['search'] and t['geotag'] and t['drop'] for t in plan['tasks'].values()))
        self.assertEqual(sorted(plan['ai_drones']), ['drone0', 'drone1'])

    def test_search_deliver_without_a_delivery_drone_becomes_geotag(self):
        plan, warnings = check_plan(dict(mission='search_deliver', params={}, roles=dict(drone0='search'), emergency='RTL'), CONTEXT)
        self.assertEqual(plan['mission'], 'human_geotag_resume')
        self.assertTrue(any('No drone delivers' in w for w in warnings))

    def test_lane_spacing_is_checked_against_the_camera(self):
        ctx = dict(CONTEXT, params=dict(CONTEXT['params'], spacing_m=dict(label='Lane spacing (m)', default=15, min=2, max=200, value=15)))
        _, warnings = check_plan(dict(mission='search_deliver', params=dict(altitude_m=20, spacing_m=17),
                                      roles=dict(drone0='search', drone2='delivery'), emergency='RTL'), ctx)
        self.assertTrue(any('up to 23 m apart' in w for w in warnings))          # 2*20*tan(32.5)/1.1 = 23.3
        _, warnings = check_plan(dict(mission='search_deliver', params=dict(altitude_m=15, spacing_m=30),
                                      roles=dict(drone0='search', drone2='delivery'), emergency='RTL'), ctx)
        self.assertTrue(any('sweep sideways' in w for w in warnings))

    def test_ai_avoidance_defaults_to_the_delivery_drones(self):
        plan, _ = check_plan(dict(mission='search_deliver', params={}, roles=dict(drone0='search', drone2='delivery'),
                                  emergency='RTL'), CONTEXT)
        self.assertEqual(plan['ai_drones'], ['drone2'])
        plan, _ = check_plan(dict(mission='search_deliver', params={}, roles=dict(drone0='search', drone2='delivery'),
                                  emergency='RTL', ai_drones=['drone0', 'drone9']), CONTEXT)
        self.assertEqual(plan['ai_drones'], ['drone0'])           # unknown drone dropped

    def test_per_drone_tasks_follow_the_real_sensors(self):
        ctx = dict(CONTEXT, missions=CONTEXT['missions'] + [dict(id='my_tasks', title='My drones, my tasks', summary='', options=[])])
        plan, warnings = check_plan(dict(mission='my_tasks', params={}, roles={}, emergency='RTL', tasks=dict(
            drone0=dict(search=True, geotag=True, drop=True, orbit=False, deliver=False),      # camera, no packages
            drone2=dict(search=True, geotag=True, drop=True, orbit=False, deliver=False))), ctx)  # packages, no camera
        self.assertEqual(plan['tasks']['drone0']['drop'], False)                 # no packages
        self.assertEqual(plan['tasks']['drone2']['camera'], False)               # no camera: lanes only
        self.assertEqual(plan['tasks']['drone2']['geotag'], False)
        self.assertEqual(plan['ai_drones'], [])
        self.assertTrue(any('no packages' in w for w in warnings))

    def test_state_note_says_whether_the_area_is_loaded(self):
        from llm_planner import state_note
        self.assertIn('search area LOADED (arena.kml', state_note(CONTEXT))
        self.assertIn('no search area loaded', state_note(dict(CONTEXT, area=dict(loaded=False))))

    def test_prompt_carries_fleet_area_limits_and_footprint(self):
        prompt = LocalPlanner.system_prompt(CONTEXT)
        self.assertIn('drone2 "Sim 3": camera none, packages 10', prompt)
        self.assertIn('loaded "arena.kml", 8.4 ha', prompt)
        self.assertIn('speed_mps: Survey speed (m/s), default 1.5, 0.1..2', prompt)
        self.assertIn('15 m -> 17 m', footprint_table(CONTEXT['fleet']))   # 2*15*tan(32.5)/1.1


if __name__ == '__main__':
    unittest.main()


class HistoryTrimTests(unittest.TestCase):
    """2026-11-02: a long chat overflowed the model's window (4127 > 4096 tokens, HTTP 400)."""
    def run_chat(self, messages, fail_first=False):
        import urllib.error
        p = LocalPlanner()
        p.ensure_running = lambda: None
        sent = []
        def complete(system, history):
            sent.append(history)
            if fail_first and len(sent) == 1:
                raise urllib.error.HTTPError('u', 400, 'too long', {}, None)
            return dict(choices=[dict(message=dict(content='{"reply": "ok", "status": "need_info", "plan": {"mission": "", "params": {}, "roles": {}, "emergency": "RTL", "ai_drones": []}}'))])
        p._complete = complete
        p.chat(messages, CONTEXT)
        return sent

    def test_a_long_chat_is_trimmed_oldest_first(self):
        import llm_planner
        long = [dict(role='user' if i % 2 == 0 else 'assistant', content='x' * 1400) for i in range(40)] + [dict(role='user', content='plan now')]
        sent = self.run_chat(long)
        history = sent[0]
        total = sum(len(m['content']) for m in history)
        system = len(LocalPlanner.system_prompt(CONTEXT))
        self.assertLessEqual(total + system, (llm_planner.CONTEXT_TOKENS - llm_planner.MAX_REPLY_TOKENS - 200) * llm_planner.CHARS_PER_TOKEN)
        self.assertTrue(history[-1]['content'].startswith('plan now'))
        self.assertEqual(history[0]['role'], 'user')

    def test_an_overflow_is_retried_with_the_question_alone(self):
        sent = self.run_chat([dict(role='user', content='hi'), dict(role='assistant', content='hello'), dict(role='user', content='plan now')], fail_first=True)
        self.assertEqual(len(sent), 2)
        self.assertEqual(len(sent[1]), 1)


class IntentTests(unittest.TestCase):
    """2026-11-02: "divide the area in 4 parts, square form" -> squares, 4 search drones."""
    def test_four_squares_make_four_search_drones(self):
        from llm_planner import apply_intent
        fleet = [dict(id='drone%d' % i, label='Sim %d' % i, camera=dict(hfov_deg=65), payload=dict(capacity=10)) for i in range(4)]
        ctx = dict(CONTEXT, fleet=fleet, params=dict(CONTEXT['params'], split_grid=dict(label='Area split', default=0, min=0, max=1, value=0)))
        plan = dict(mission='search_deliver', params={}, roles=dict(drone0='search', drone1='search', drone2='delivery', drone3='delivery'))
        # Packages were asked for earlier in the chat (history); the last message only splits the area.
        notes = apply_intent(plan, 'i want divide the area in 4 part then assign the mission in square form', ctx,
                             history='2 drones search and 2 drop packages')
        self.assertEqual(plan['params']['split_grid'], 1)
        self.assertEqual(plan['mission'], 'my_tasks')
        self.assertTrue(all(t['search'] and t['drop'] for t in plan['tasks'].values()))
        self.assertEqual(len(notes), 2)

    def test_no_split_words_no_change(self):
        from llm_planner import apply_intent
        plan = dict(mission='human_geotag_resume', params={})
        self.assertEqual(apply_intent(plan, 'speed 2 rakho', CONTEXT), [])
        self.assertNotIn('split_grid', plan['params'])


class NoKmlMissionTests(unittest.TestCase):
    """2026-11-12: "make only an orbit mission" / "track a person continuously at 8 m and record"
    need no KML: the Copilot plans them with an area around the drones and acts without asking."""
    CTX = dict(CONTEXT, mode='real drones', area=dict(loaded=False),
               missions=[dict(id=i, title=i, summary='', options=[]) for i in ('human_orbit', 'human_track_rtl', 'human_geotag_resume')],
               params=dict(CONTEXT['params'], **{k: dict(label=k, default=0, min=0, max=v, value=0) for k, v in
                           (('track_distance_m', 40), ('track_record', 1), ('lost_timeout_s', 30), ('track_duration_s', 1700),
                            ('track_wait_s', 1740), ('orbit_radius_m', 100))}))

    def run_chat(self, text, model_plan, actions=None):
        import json
        p = LocalPlanner()
        p.ensure_running = lambda: None
        answer = dict(reply='ok', topic='plan', status='need_info',
                      plan=dict(dict(params={}, roles={}, emergency='RTL', ai_drones=[]), **model_plan), actions=actions or [])
        p._complete = lambda system, history: dict(choices=[dict(message=dict(content=json.dumps(answer)))])
        return p.chat([dict(role='user', content=text)], self.CTX)

    def test_orbit_only_needs_no_kml(self):
        out = self.run_chat('make only a drone orbit mission', dict(mission='human_orbit'))
        self.assertEqual(out['plan']['mission'], 'human_orbit')
        steps = [a['do'] for a in out['actions']]
        self.assertEqual(steps[:2], ['around_drones', 'apply_plan'])
        self.assertEqual(out['status'], 'ready')
        self.assertFalse(any('search area' in w for w in out['warnings']))

    def test_a_survey_picked_for_an_orbit_request_is_corrected(self):
        out = self.run_chat('sirf orbit wala mission banao', dict(mission='human_geotag_resume'))
        self.assertEqual(out['plan']['mission'], 'human_orbit')

    def test_track_continuously_at_a_distance_and_record(self):
        out = self.run_chat('track a human continuously at 8 m distance and record video', dict(mission='human_track_rtl'))
        params = out['plan']['params']
        self.assertEqual(params['track_distance_m'], 8)
        self.assertEqual(params['track_record'], 1)
        self.assertEqual(params['lost_timeout_s'], 10)
        self.assertEqual([a['do'] for a in out['actions']][:2], ['around_drones', 'apply_plan'])

    def test_the_models_own_area_step_keeps_the_plan_step(self):
        # 2026-11-12 browser test: the model sent apply_plan, the start/upload guard removed it.
        out = self.run_chat('track a human continuously at 8 m distance and record video', dict(mission='human_track_rtl'),
                            actions=[dict(do='around_drones', value='150'), dict(do='apply_plan')])
        self.assertEqual([a['do'] for a in out['actions']], ['around_drones', 'apply_plan'])
        # Already planned (area loaded): a plain "start" never re-plans.
        self.CTX = dict(self.CTX, area=dict(loaded=True, name='around the drones'))
        out = self.run_chat('mission start karo', dict(mission='human_track_rtl'), actions=[dict(do='apply_plan'), dict(do='start')])
        self.assertEqual([a['do'] for a in out['actions']], ['start'])

    def test_a_survey_without_area_still_says_so(self):
        out = self.run_chat('search the area and geotag people', dict(mission='human_geotag_resume'))
        self.assertEqual(out['status'], 'need_info')
        self.assertTrue(any('No search area' in w for w in out['warnings']))
        self.assertNotIn('around_drones', [a['do'] for a in out['actions']])

    def test_arm_and_disarm_all_need_a_confirm(self):
        from llm_planner import intent_actions, check_actions
        arm, _ = check_actions(intent_actions('arm all drones', self.CTX), self.CTX)
        self.assertEqual([(a['do'], a['confirm']) for a in arm], [('arm', True)])
        self.assertEqual(arm[0]['drones'], ['drone0', 'drone2'])
        disarm, _ = check_actions(intent_actions('disarm all', self.CTX), self.CTX)
        self.assertEqual([a['do'] for a in disarm], ['disarm'])

    def test_area_size_is_clamped(self):
        from llm_planner import check_actions
        out, _ = check_actions([dict(do='around_drones', value='5000 m')], self.CTX)
        self.assertEqual(out[0]['value'], '400')

    def test_a_problem_question_opens_the_diagnosis_page(self):
        p = LocalPlanner()
        p.ensure_running = lambda: None
        import json
        answer = dict(reply='drone0 has no GPS fix', topic='troubleshoot', status='need_info',
                      plan=dict(mission='', params={}, roles={}, emergency='RTL', ai_drones=[]), actions=[])
        p._complete = lambda system, history: dict(choices=[dict(message=dict(content=json.dumps(answer)))])
        out = p.chat([dict(role='user', content='what is wrong with my drones?')], self.CTX)
        self.assertEqual([(a['do'], a['value']) for a in out['actions']], [('open_page', 'diagnosis')])

    def test_the_prompt_has_no_canned_example_replies(self):
        prompt = LocalPlanner.system_prompt(self.CTX)
        self.assertNotIn('EXAMPLE', prompt)
        self.assertNotIn('Theek hai', prompt)
        self.assertIn('around_drones', prompt)


class HonestAnswerTests(unittest.TestCase):
    """2026-11-12 operator report: answers looked like a demo - internal names in the reply, a
    delivery nobody asked for, and "can you only plan?" answered with a re-plan."""
    CTX = dict(NoKmlMissionTests.CTX, area=dict(loaded=True, name='field.kml'),
               missions=[dict(id=i, title=t, summary='', options=[]) for i, t in (
                   ('human_track_rtl', 'Track & target'), ('human_orbit', 'Orbit person'), ('human_geotag_resume', 'Geotag & resume'),
                   ('human_geotag_drop_resume', 'Geotag + drop'), ('search_deliver', 'Search, geotag & deliver'),
                   ('my_tasks', 'My drones, my tasks'))],
               params=dict(NoKmlMissionTests.CTX['params'], track_distance_m=dict(label='Follow distance (m)', default=0, min=0, max=40, value=0),
                           track_record=dict(label='Record video while tracking', default=0, min=0, max=1, value=0)),
               status=dict(drones=[{'drone': 'Sim 1 (drone0)', 'gnss': '3D fix · 10 sat', 'start allowed': 'yes'}]))

    def run_chat(self, text, model_plan, reply='ok', actions=None):
        import json
        p = LocalPlanner()
        p.ensure_running = lambda: None
        answer = dict(reply=reply, topic='plan', status='ready',
                      plan=dict(dict(params={}, roles={}, emergency='RTL', ai_drones=[]), **model_plan), actions=actions or [])
        p._complete = lambda system, history: dict(choices=[dict(message=dict(content=json.dumps(answer)))])
        return p.chat([dict(role='user', content=text)], self.CTX)

    def test_a_question_about_the_copilot_gets_the_true_answer(self):
        out = self.run_chat('can you plan mission only you can not run my software', dict(mission='human_track_rtl'),
                            actions=[dict(do='around_drones', value='150'), dict(do='apply_plan')])
        self.assertEqual(out['actions'], [])
        self.assertEqual(out['plan']['mission'], '')
        self.assertIn('run the GCS steps', out['reply'])
        self.assertIn('Sim 1', out['reply'])

    def test_internal_names_never_reach_the_operator(self):
        out = self.run_chat('track a person at 8 m and record', dict(mission='human_track_rtl'),
                            reply='Planned mission: human_track_rtl with track_distance_m=8, track_record=1.')
        self.assertNotIn('human_track_rtl', out['reply'])
        self.assertNotIn('track_distance_m', out['reply'])
        self.assertIn('Track & target', out['reply'])
        self.assertIn('follow distance 8', out['reply'])

    def test_no_delivery_unless_asked(self):
        out = self.run_chat('can you plan the mission of single drone', dict(mission='search_deliver', roles=dict(drone0='delivery')),
                            reply='Planning a delivery mission: drone0 will deliver a package.')
        self.assertEqual(out['plan']['mission'], 'human_geotag_resume')
        self.assertNotIn('deliver', out['reply'].lower())
        kept = self.run_chat('search and drop a package to each person', dict(mission='human_geotag_drop_resume'))
        self.assertEqual(kept['plan']['mission'], 'human_geotag_drop_resume')


class SmallTalkTests(unittest.TestCase):
    """2026-11-12: "hi" / "thanks" were answered with an orbit mission and an area around the drones."""
    def test_greetings_plan_nothing(self):
        for text in ('hi', 'hello', 'namaste', 'thanks', 'ok', 'good morning'):
            out = HonestAnswerTests.run_chat(HonestAnswerTests(), text, dict(mission='human_orbit'),
                                             actions=[dict(do='around_drones', value='150'), dict(do='apply_plan')])
            self.assertEqual(out['actions'], [], text)
            self.assertEqual(out['plan']['mission'], '', text)

    def test_a_mission_request_still_plans(self):
        out = HonestAnswerTests.run_chat(HonestAnswerTests(), 'hi, orbit a person please', dict(mission='human_orbit'))
        self.assertEqual(out['plan']['mission'], 'human_orbit')


class NoSimulatorTests(unittest.TestCase):
    """2026-11-12: a GCS installed without a simulator never offers simulation steps."""
    def test_sim_steps_are_refused_without_a_simulator(self):
        from llm_planner import check_actions
        ctx = dict(CONTEXT, simulation_installed=False)
        out, notes = check_actions([dict(do='sim_start', value='2'), dict(do='open_page', value='plan')], ctx)
        self.assertEqual([a['do'] for a in out], ['open_page'])
        self.assertTrue(any('no simulator' in n for n in notes))
        self.assertIn('SIMULATION: not installed', LocalPlanner.system_prompt(ctx))

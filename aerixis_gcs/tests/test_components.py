"""Optional parts (2026-11-12): installed + switched on = active; the switch is stored per user."""
import importlib
import json
import os
import tempfile
import unittest
from types import SimpleNamespace


class Components(unittest.TestCase):
    def load(self, tmp):
        os.environ['AERIXIS_CONFIG_DIR'] = tmp
        import components
        return importlib.reload(components)

    def tearDown(self):
        os.environ.pop('AERIXIS_CONFIG_DIR', None)

    def test_active_needs_installed_and_enabled(self):
        with tempfile.TemporaryDirectory() as tmp:
            c = self.load(tmp)
            sim = SimpleNamespace(engines=lambda: dict(sih=True, gazebo=False), launcher_found=lambda: True)
            planner = SimpleNamespace(find_server=lambda: (None, None), find_model=lambda: None)
            st = c.status(sim, planner, max_age_s=0)['components']
            self.assertEqual({k: v['active'] for k, v in st.items()}, dict(copilot=False, sim_light=True, sim_3d=False))
            c.set_enabled('sim_light', False)
            full = c.status(sim, planner, max_age_s=0)
            self.assertFalse(full['components']['sim_light']['active'])
            self.assertFalse(full['simulation'])
            self.assertTrue(full['components']['sim_light']['installed'])
            self.assertEqual(json.load(open(os.path.join(tmp, 'components.json')))['components'], dict(sim_light=False))

    def test_unknown_component_is_refused(self):
        with tempfile.TemporaryDirectory() as tmp:
            c = self.load(tmp)
            with self.assertRaises(ValueError):
                c.set_enabled('rocket', True)


if __name__ == '__main__':
    unittest.main()

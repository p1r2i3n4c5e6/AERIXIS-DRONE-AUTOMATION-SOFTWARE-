"""BT Studio trees on the GCS (2026-12-03): drafts may be saved, each save stores the safety verdict."""
import tempfile
import unittest
from pathlib import Path

from tree_store import TreeStore

FIXTURES = Path(__file__).resolve().parent / 'fixtures' / 'shell'


class TreeStoreTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.store = TreeStore(Path(self.tmp.name) / 'trees')

    def tearDown(self):
        self.tmp.cleanup()

    def test_save_load_rename_delete(self):
        good = (FIXTURES / 'good_handbuilt_cooperative.xml').read_text()
        rec = self.store.save(dict(name='Search then deliver', xml=good, notes='mine'))
        self.assertTrue(rec['id'].startswith('t_'))
        self.assertTrue(rec['safe'])
        self.assertEqual(rec['recovery'], 'RTL')
        draft = self.store.save(dict(name='Unfinished', xml=(FIXTURES / 'bad_S1_no_shell.xml').read_text()))
        self.assertFalse(draft['safe'])
        self.assertEqual(draft['problems'], 1)
        self.assertEqual([t['name'] for t in self.store.trees()], ['Unfinished', 'Search then deliver'])
        again = self.store.save(dict(id=rec['id'], name='Search, then deliver', xml=good))
        self.assertEqual(again['created'], rec['created'])
        with self.assertRaisesRegex(ValueError, 'already has this name'):
            self.store.save(dict(name='unfinished', xml=good))
        self.assertTrue(self.store.delete(dict(id=draft['id']))['ok'])
        self.assertEqual(len(self.store.trees()), 1)

    def test_refuses_unreadable_trees_and_unknown_ids(self):
        with self.assertRaisesRegex(ValueError, 'name'):
            self.store.save(dict(name='', xml='<root/>'))
        with self.assertRaisesRegex(ValueError, 'Invalid XML'):
            self.store.save(dict(name='x', xml='<root><BehaviorTree>'))
        with self.assertRaisesRegex(ValueError, 'not found'):
            self.store.save(dict(id='t_000000000000', name='x', xml=(FIXTURES / 'good_bench_sleep.xml').read_text()))
        with self.assertRaisesRegex(ValueError, 'Unknown tree'):
            self.store.delete(dict(id='../fleet'))


if __name__ == '__main__':
    unittest.main()

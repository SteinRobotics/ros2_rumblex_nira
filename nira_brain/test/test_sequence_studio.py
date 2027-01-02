"""Sequence project round trips and optional Tk playback checks."""
import os
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch

import yaml

BRAIN = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(BRAIN / 'tools'))
from sequence_project import Project


class ProjectTest(unittest.TestCase):
    def setUp(self):
        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.root = Path(directory.name)
        self.path = self.root / 'demo.yaml'
        self.snippet = self.root / 'part.yaml'
        self.snippet.write_text('actions:\n  - hold_pose_s: 0.5  # seconds\n')
        self.path.write_text("""name: demo
imports: [values.yaml]
variables:
  kTimes: &count "${repeats}"
actions:
  - loop:
      times: *count
      actions:
        - include: part.yaml
        - loop:
            times: 2
            actions:
              - hold_pose_s: 1
  - include: part.yaml
""")
        (self.root / 'values.yaml').write_text('variables: {repeats: 2}\n')
        self.p = Project(self.path)

    def test_catalog(self):
        for path in (BRAIN / 'config/sequences').glob('*.yaml'):
            with self.subTest(path=path):
                project = Project(path)
                self.assertTrue(project.steps)
                self.assertFalse(project.dirty())

    def test_locations(self):
        p = self.p
        self.assertEqual(len(p.steps), 7)
        self.assertEqual(p.steps[5][1], ('2/2', '2/2'))
        self.assertEqual(p.rows[p.steps[5][0]].line, 13)
        first = p.rows[p.steps[0][0]]
        self.assertEqual((first.path, first.line, first.last), (self.snippet, 2, 2))
        self.assertNotEqual(p.steps[0][0], p.steps[-1][0])
        self.assertEqual(p.steps[0][0], p.steps[3][0])

    def test_preserve_source(self):
        p = self.p
        original = self.path.read_text()
        p.edit([p.steps[0][0]], 'duplicate')
        self.assertEqual(len(p.steps), 10)
        p.save()
        self.assertEqual(self.path.read_text(), original)
        self.assertEqual(self.snippet.read_text().count('# seconds'), 2)
        p.edit([p.steps[0][0]], 'delete')
        self.snippet.write_text('external change')
        with self.assertRaises(ValueError):
            p.save()
        self.assertEqual(self.snippet.read_text(), 'external change')

    def test_extract_and_loop(self):
        p = Project(self.path, 'name: test\nactions:\n- hold_pose_s: 1\n- hold_pose_s: 2\n')
        p.edit(['0'], 'down')
        p.edit(['0', '1'], 'loop', 3)
        p.edit(['1', '2'], 'extract', self.root / 'nested.yaml')
        self.assertEqual(len(p.steps), 6)
        self.assertIn('hold_pose_s: 2\n- hold_pose_s: 1', p.files[self.root / 'nested.yaml'])
        self.assertIn('include: nested.yaml', p.files[self.path])
        self.assertFalse((self.root / 'nested.yaml').exists())

    def test_failure_leaves_project_intact(self):
        p = self.p
        original = p.files.copy()
        for bad in ['include: demo.yaml', 'include: missing.yaml', 'hold_pose_s: "${missing}"',
                    'loop: {times: 1001, actions: [{hold_pose_s: 1}]}',
                    'loop: {times: 1000, actions: [{loop: {times: 11, actions: [{hold_pose_s: 1}]}}]}',
                    'hold_pose_s: *count', 'hold_pose_s: 1, hold_pose_s: 2']:
            with self.subTest(bad=bad), self.assertRaises((ValueError, OSError, yaml.YAMLError)):
                p.update(self.snippet, 'actions: [{' + bad + '}]')
            self.assertEqual(p.files, original)
            self.assertEqual(len(p.steps), 7)

    @unittest.skipUnless(os.environ.get('NIRA_TEST_GUI') == '1', 'Desktop required')
    def test_live_editor(self):
        import tkinter as tk
        from sequence_studio import Studio
        root = tk.Tk()
        self.addCleanup(root.destroy)
        ui = Studio(root, self.p)
        root.update()
        ui.steps, ui.rows = self.p.steps, self.p.rows
        ui.mark(5)
        root.update()
        self.assertEqual(ui.path, self.path)
        self.assertEqual(str(ui.source.tag_ranges('running')[0]), '13.0')
        ui.mark(6)
        root.update()
        self.assertEqual(ui.path, self.snippet)
        self.assertEqual(str(ui.source.tag_ranges('running')[0]), '2.0')
        ui.clear_mark()
        with patch('sequence_studio.simpledialog.askstring', return_value='0.8'):
            ui.edit_field(None)
        root.update()
        self.assertIn('0.8  # seconds', self.p.files[self.snippet])
        ui.undo()
        self.assertFalse(self.p.dirty())
        ui.redo()
        self.assertTrue(ui.save())
        self.assertIn('0.8  # seconds', self.snippet.read_text())


if __name__ == '__main__':
    unittest.main()

"""Reject process drift without mistaking an ordinary SMPL-X tail block for OOM."""
import copy
import unittest
from tempfile import TemporaryDirectory
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

from measure_production_parallel import audit_source_batches, backend_observed, trial

PREFIX = '[SurfaceRetarget][SMPLXBatch] '


def fixture(frames=3945, requested=120, maximum=120):
    effective = min(frames, requested)
    begin = (f'begin device=cuda:0 frames={frames} requested={requested} max={maximum} '
             f'base=32 effective_initial={effective} cached_limit=0 '
             'probe_used=0 probe_maximum=0 probe_tested_limit=0 probe_limit_oom=0')
    end = (f'end batch_count={(frames + effective - 1) // effective} '
           f'min={frames % effective or effective} max={effective} final={effective} oom_count=0')
    return {'source_batch_audit': [{'motion': '/data/motion.npz',
                                    'lines': [PREFIX + begin, PREFIX + end]}]}


class SourceBatchAuditTests(unittest.TestCase):
    def audit(self, value, frames=3945):
        return audit_source_batches(value, {'/data/motion.npz': frames}, 120, 120)

    def test_accept_full_tail_and_short(self):
        for frames in (3945, 120, 240, 4, 1):
            with self.subTest(frames=frames):
                report = self.audit(fixture(frames), frames)
                self.assertTrue(report['exact'], report)

    def test_reject_missing_or_duplicate(self):
        source = fixture()
        cases = [{}, {'source_batch_audit': []}, {'source_batch_audit': [None]},
                 {'source_batch_audit': source['source_batch_audit'] * 2}]
        for value in cases:
            self.assertFalse(self.audit(value)['exact'])

    def test_reject_process_drift(self):
        changes = [('requested=120', 'requested=60'), ('max=120', 'max=60'),
                   ('base=32', 'base=16'), ('frames=3945', 'frames=3944'),
                   ('device=cuda:0', 'device=cpu'), ('effective_initial=120', 'effective_initial=60'),
                   ('cached_limit=0', 'cached_limit=60'), ('probe_used=0', 'probe_used=1'),
                   ('probe_limit_oom=0', 'probe_limit_oom=1'), ('oom_count=0', 'oom_count=1'),
                   ('batch_count=33', 'batch_count=66'), ('min=105', 'min=60'),
                   ('final=120', 'final=60')]
        for old, new in changes:
            value = fixture()
            value['source_batch_audit'][0]['lines'] = [line.replace(old, new) for line in value['source_batch_audit'][0]['lines']]
            with self.subTest(old=old):
                self.assertFalse(self.audit(value)['exact'])

    def test_reject_malformed_and_oom(self):
        baseline = fixture()
        values = []
        for lines in ([PREFIX + 'end'], list(reversed(baseline['source_batch_audit'][0]['lines'])),
                      [*baseline['source_batch_audit'][0]['lines'], PREFIX + 'oom frame_start=0'],
                      [None, 'bad'], [PREFIX + 'begin requested=120 requested=120', PREFIX + 'end']):
            value = fixture()
            value['source_batch_audit'][0]['lines'] = lines
            values.append(value)
        failure = fixture()
        failure['source_batch_audit'][0]['error'] = 'read failed'
        values.append(failure)
        renamed = fixture()
        renamed['source_batch_audit'][0]['motion'] = '/data/other.npz'
        values.append(renamed)
        for value in values:
            self.assertFalse(self.audit(value)['exact'])

    def test_cpu_backend_cannot_inherit_gpu(self):
        cpu = dict(name='cpu', backend='cpu', executor='thread', workers=1)
        gpu = dict(cpu, backend='gpu')
        observed = {'gpu_normal_jacobian': {'requests': 4, 'batches': 2,
                    'per_stream_requests': [4], 'per_stream_batches': [2]}}
        self.assertTrue(backend_observed(cpu, {}))
        self.assertFalse(backend_observed(cpu, observed))
        self.assertFalse(backend_observed(gpu, {}))
        self.assertTrue(backend_observed(gpu, observed))
        with TemporaryDirectory() as tmp:
            root = Path(tmp)
            args = SimpleNamespace(native='unused', root=root, work=root, timeout=1)
            base = {'batch': {'normal_jacobian_backend': 'gpu'}}
            with patch('measure_production_parallel.run_owned', side_effect=RuntimeError('stop-before-spawn')):
                with self.assertRaisesRegex(RuntimeError, 'stop-before-spawn'):
                    trial(args, cpu, root / 'trial', [], base)
            import json
            emitted = json.loads((root / 'trial/batch.json').read_text())
            self.assertEqual(emitted['batch']['normal_jacobian_backend'], 'cpu')

    def test_every_motion_required(self):
        value = fixture()
        entry = copy.deepcopy(value['source_batch_audit'][0])
        entry['motion'] = '/data/second.npz'
        value['source_batch_audit'].append(entry)
        expected = {'/data/motion.npz': 3945, '/data/second.npz': 3945}
        self.assertTrue(audit_source_batches(value, expected, 120, 120)['exact'])
        value['source_batch_audit'][1]['motion'] = '/data/motion.npz'
        self.assertFalse(audit_source_batches(value, expected, 120, 120)['exact'])


if __name__ == '__main__':
    unittest.main()

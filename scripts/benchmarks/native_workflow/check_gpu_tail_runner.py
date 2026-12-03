"""Local-only lifecycle gates for the queued GPU validation runner; no CUDA."""
import json
from pathlib import Path
import sys
import tempfile
import unittest
from unittest import mock
import run_gpu_tail_validation as runner


class Lifecycle(unittest.TestCase):
    def test_failed_predecessor_never_loads_artifacts_or_launches(self):
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            predecessor = root / 'matrix.json'
            predecessor.write_text('{"status":"failed"}')
            config = {'machine_lock': str(root / 'machine.lock'), 'matrix_progress': str(predecessor)}
            with mock.patch.object(runner.subprocess, 'Popen', side_effect=AssertionError('must not launch')):
                self.assertEqual(runner.run(config, root / 'out'), 2)
            self.assertEqual(json.loads((root / 'out/progress.json').read_text())['status'], 'predecessor_not_complete')

    def test_complete_predecessor_freezes_and_retains_reports(self):
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            predecessor = root / 'matrix.json'
            predecessor.write_text('{"status":"complete"}')
            checker = root / 'checker.py'
            checker.write_text('''import json,sys\nfrom pathlib import Path\nout=Path(sys.argv[sys.argv.index('--out')+1]);out.mkdir()\n(out/'report.json').write_text(json.dumps({'artifacts_unchanged':True,'frames':38793,'result':{'exact':True,'gpu_execution_verified':True}}))\n''')
            artifact = root / 'artifact'
            artifact.write_text('frozen')
            config = {'machine_lock': str(root / 'machine.lock'), 'matrix_progress': str(predecessor),
                      'cpu_affinity': [0], 'gpu_uuid': 'test-not-used', 'python': sys.executable,
                      'native_binary': str(artifact), 'harness': str(artifact), 'manifest': str(artifact),
                      'root': str(root), 'expected_frames': 38793,
                      'variants': [{'name': 'fake', 'runtime': str(artifact), 'cubin': str(artifact),
                                    'probe': str(artifact), 'full_script': str(checker)}]}
            with mock.patch.object(runner.os, 'sched_setaffinity', create=True):
                self.assertEqual(runner.run(config, root / 'out'), 0)
            evidence = json.loads((root / 'out/progress.json').read_text())
            self.assertTrue(evidence['all_accepted'])
            self.assertEqual(evidence['stages'][0]['name'], 'fake_full8')
            with self.assertRaisesRegex(RuntimeError, 'Existing run evidence'):
                runner.run(config, root / 'out')
            class TimedOut:
                pid = 99999999
                returncode = -15
                calls = 0
                def wait(self, timeout=None):
                    self.calls += 1
                    if self.calls == 1:
                        raise runner.subprocess.TimeoutExpired('fake', timeout)
                    return self.returncode
            with mock.patch.object(runner.os, 'sched_setaffinity', create=True), \
                    mock.patch.object(runner.os, 'killpg') as kill, \
                    mock.patch.object(runner.subprocess, 'Popen', return_value=TimedOut()):
                self.assertEqual(runner.run(config, root / 'timeout'), 1)
            failed = json.loads((root / 'timeout/progress.json').read_text())
            self.assertTrue(failed['stages'][0]['timed_out'])
            self.assertFalse(failed['all_accepted'])
            self.assertTrue((root / 'timeout/fake_full8/runner_failure.json').exists())
            self.assertEqual([call.args[1] for call in kill.call_args_list],
                             [runner.signal.SIGTERM, runner.signal.SIGKILL])


if __name__ == '__main__':
    unittest.main()

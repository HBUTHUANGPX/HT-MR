"""Dataset-free checks for the Linux sampler and owned process-group cleanup."""
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import time
import unittest
from unittest import mock

import measure_parallel_resources as monitor


def write_stat(proc_root, pid, parent, session, start, cpu, rss, state='S'):
    directory = proc_root / str(pid)
    directory.mkdir(exist_ok=True)
    fields = ['0'] * 22
    for idx, value in {
        0: state, 1: parent, 2: session, 3: session, 11: cpu, 19: start, 21: rss,
    }.items():
        fields[idx] = str(value)
    (directory / 'stat').write_text(f"{pid} (name with ) parentheses) {' '.join(fields)}\n")
    (directory / 'smaps_rollup').write_text('Pss: 4 kB\n')
    (directory / 'io').write_text('rchar: 50\nread_bytes: 20\n')


class MonitorTest(unittest.TestCase):
    def test_descendants_pss_and_pid_reuse(self):
        with tempfile.TemporaryDirectory() as tmp:
            proc_root = Path(tmp)
            write_stat(proc_root, 100, 1, 100, 500, 10, 2)
            write_stat(proc_root, 101, 100, 900, 600, 5, 3)
            write_stat(proc_root, 102, 1, 100, 700, 8, 1)
            write_stat(proc_root, 103, 1, 103, 800, 100, 100)
            seen = {}

            def sample():
                return monitor.take_sample(
                    proc_root, 100, seen, 4096, 100, None, set(), time.monotonic(),
                )

            first = sample()
            self.assertEqual([row['pid'] for row in first['processes']], [100, 101, 102])
            self.assertEqual(first['rss_bytes'], 6 * 4096)
            self.assertEqual(first['pss_bytes'], 3 * 4096)
            self.assertEqual(first['cpu_seconds_observed'], 0.23)
            self.assertEqual(first['processes'][0]['io_bytes'], {'rchar': 50, 'read_bytes': 20})

            write_stat(proc_root, 100, 1, 100, 500, 15, 2)
            write_stat(proc_root, 101, 100, 100, 900, 3, 4)
            write_stat(proc_root, 102, 1, 100, 700, 10, 0, state='Z')
            (proc_root / '101' / 'smaps_rollup').unlink()
            second = sample()
            self.assertEqual(second['cpu_seconds_observed'], 0.33)
            self.assertIsNone(second['pss_bytes'])
            self.assertEqual(second['pss_available_processes'], 2)
            self.assertEqual(len(seen), 4)

    def test_gpu_filter_and_missing_data(self):
        output = 'GPU-A, 2, 100\nGPU-B, 2, 300\nGPU-B, 3, 50\nGPU-B, 4, [N/A]\n'
        with mock.patch.object(monitor.subprocess, 'run', return_value=mock.Mock(stdout=output)):
            report = monitor.query_gpu('nvidia-smi', {2}, {3})
            self.assertEqual(report['observed_total_mib'], 450)
            self.assertEqual([row['pid'] for row in report['rows']], [2, 2, 3])
            self.assertTrue(report['rows'][-1]['mps_server'])
            self.assertIsNone(monitor.query_gpu('nvidia-smi', {4}, set())['observed_total_mib'])

    def test_cleanup_terminates_only_owned_group(self):
        child = subprocess.Popen(
            [sys.executable, '-c', 'import time; time.sleep(60)'],
            start_new_session=True,
        )
        self.addCleanup(child.wait)
        self.assertNotEqual(os.getpgrp(), child.pid)
        with mock.patch.object(monitor, 'group_is_active', side_effect=[True, False]):
            self.assertLess(monitor.cleanup_group(child), 0)

    @unittest.skipUnless(sys.platform.startswith('linux'), 'requires real Linux /proc')
    def test_live_run(self):
        result = monitor.run(
            [sys.executable, '-c',
             'from subprocess import Popen; import sys; '
             'Popen([sys.executable, "-c", "import time; time.sleep(0.4)"]).wait()'],
            0.05, set(), None,
        )
        self.assertEqual(result['status'], 'completed')
        self.assertEqual(result['command_returncode'], 0)
        self.assertGreaterEqual(result['summary']['process_lifetimes_observed'], 2)
        self.assertGreater(result['summary']['sampled_peak_rss_bytes'], 0)


if __name__ == '__main__':
    unittest.main()

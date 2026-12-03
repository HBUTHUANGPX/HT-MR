"""Dataset-free checks that failed benchmark trials cannot leave workers running."""
import os
from pathlib import Path
import signal
import subprocess
import sys
from tempfile import TemporaryDirectory
import time
import unittest

from measure_production_parallel import run_owned


class OwnedProcessChecks(unittest.TestCase):
    def test_success_and_failed_spawn_restore_handler(self):
        original = signal.getsignal(signal.SIGTERM)
        with open(os.devnull, 'w') as output:
            self.assertEqual(run_owned([sys.executable, '-c', 'pass'], output, 5), (0, None))
            with self.assertRaises(FileNotFoundError):
                run_owned(['/nonexistent/umr-test-command'], output, 1)
        self.assertEqual(signal.getsignal(signal.SIGTERM), original)

    def test_timeout_kills_grandchild(self):
        with TemporaryDirectory() as directory, open(os.devnull, 'w') as output:
            marker = Path(directory) / 'late-write'
            worker = f'import time,pathlib; time.sleep(1); pathlib.Path({str(marker)!r}).touch()'
            parent = f'import subprocess,sys,time; subprocess.Popen([sys.executable,"-c",{worker!r}]); time.sleep(10)'
            code, failure = run_owned([sys.executable, '-c', parent], output, .2)
            self.assertEqual(code, 124)
            self.assertIsNotNone(failure)
            time.sleep(1)
            self.assertFalse(marker.exists(), 'worker survived failed benchmark')

    def test_sigterm_cleans_owned_group(self):
        with TemporaryDirectory() as directory, open(os.devnull, 'w') as output:
            ready = Path(directory) / 'ready'
            marker = Path(directory) / 'late-write'
            worker = f'import time,pathlib; pathlib.Path({str(ready)!r}).touch(); time.sleep(1); pathlib.Path({str(marker)!r}).touch()'
            wrapper = ('from measure_production_parallel import run_owned; import sys; '
                       f'run_owned([sys.executable,"-c",{worker!r}],sys.stdout,10)')
            process = subprocess.Popen([sys.executable, '-c', wrapper], cwd=Path(__file__).parent,
                                       stdout=output, stderr=output)
            try:
                deadline = time.monotonic() + 10
                while not ready.exists() and time.monotonic() < deadline:
                    time.sleep(.01)
                self.assertTrue(ready.exists())
                process.send_signal(signal.SIGTERM)
                self.assertNotEqual(process.wait(timeout=5), 0)
                time.sleep(1)
                self.assertFalse(marker.exists(), 'worker survived interrupted benchmark')
            finally:
                if process.poll() is None:
                    process.kill()
                    process.wait()


if __name__ == '__main__':
    unittest.main()

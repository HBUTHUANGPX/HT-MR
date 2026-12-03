"""A disconnected progress reader must not discard completed workload metadata."""
from pathlib import Path
import subprocess
import sys
from tempfile import TemporaryDirectory
import unittest


class WorkloadProgressChecks(unittest.TestCase):
    def test_connected_reader(self):
        result = subprocess.run(
            [sys.executable, '-c', 'from prepare_parallel_workload import progress; progress("ready")'],
            cwd=Path(__file__).parent, capture_output=True, text=True, timeout=10, check=True,
        )
        self.assertEqual(result.stdout, 'ready\n')
        self.assertEqual(result.stderr, '')

    def test_disconnected_reader_preserves_publication(self):
        with TemporaryDirectory() as directory:
            marker = Path(directory) / 'published.json'
            code = (
                'from prepare_parallel_workload import progress; '
                'from measure_parallel_backends import publish_json; '
                'progress("first"); progress("second"); '
                f'publish_json({str(marker)!r}, {{"published": True}})'
            )
            process = subprocess.Popen(
                [sys.executable, '-c', code], cwd=Path(__file__).parent,
                stdout=subprocess.PIPE, stderr=subprocess.PIPE,
            )
            process.stdout.close()
            try:
                self.assertEqual(process.wait(timeout=10), 0)
                self.assertTrue(marker.is_file())
                self.assertEqual(process.stderr.read(), b'')
            finally:
                if process.poll() is None:
                    process.kill()
                    process.wait()
                process.stderr.close()


if __name__ == '__main__':
    unittest.main()

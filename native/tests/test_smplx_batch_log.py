import unittest
from smplx_batch_log import parse_batch_log

P = '[SurfaceRetarget][SMPLXBatch] '
BEGIN = P + 'begin device=cuda:0 frames=250 requested=120 max=10000 base=32 effective_initial=120 cached_limit=0 probe_used=0 probe_maximum=0 probe_tested_limit=0 probe_limit_oom=0\n'


class BatchLogTest(unittest.TestCase):
    def test_normal_last_short_batch_is_not_fallback(self):
        record, = parse_batch_log(BEGIN + P + 'end batch_count=3 min=10 max=120 final=120 oom_count=0\n')
        self.assertEqual(record['oom'], [])
        self.assertEqual(record['end']['min'], 10)

    def test_explicit_oom_fallback(self):
        record, = parse_batch_log(BEGIN + P + 'oom frame_start=0 attempted_count=120 previous_batch=120 next_batch=60\n' + P + 'end batch_count=5 min=10 max=60 final=60 oom_count=1\n')
        self.assertEqual(record['oom'][0]['next_batch'], 60)

    def test_silent_fallback_rejected(self):
        with self.assertRaisesRegex(ValueError, 'without an OOM'):
            parse_batch_log(BEGIN + P + 'end batch_count=5 min=10 max=60 final=60 oom_count=0\n')

    def test_incomplete_call_rejected(self):
        with self.assertRaisesRegex(ValueError, 'Incomplete'):
            parse_batch_log(BEGIN)


if __name__ == '__main__':
    unittest.main()

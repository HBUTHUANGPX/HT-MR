"""Host-only negative checks for the MPS cleanup evidence gate (no CUDA claims)."""
import copy
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

import check_mps_cleanup as gate


class EvidenceChecks(unittest.TestCase):
    def setUp(self):
        self.temp = TemporaryDirectory()
        self.directory = Path(self.temp.name)
        self.meta = {'cleaned_up': True, 'server_pids': [22], 'daemon_pid': 21, 'wrapper_pid': 20,
                     'clients_after': {'22': []}, 'private_directory': str(self.directory / 'removed'),
                     'warm_clients': [{'clients_by_server': {'22': [24, 25]}}]}
        job = {'frames': 2, 'parity': {'exact': True, 'fields': {str(i): {} for i in range(12)}},
               'gpu': {'requests': 4, 'batches': 4, 'slots': 100}, 'injected_mismatch': {'exact': False}}
        self.client = {'client_pid': 23, 'driver_pids': [24, 25], 'jobs': [job, copy.deepcopy(job)]}

    def tearDown(self):
        self.temp.cleanup()

    def check(self, phase='failure', code=17, alive=False):
        gate.publish(self.directory / 'metadata.json', self.meta)
        gate.publish(self.directory / 'client_evidence.json', self.client)
        with patch.object(gate, 'alive', return_value=alive):
            return gate.check_evidence(phase, code, self.directory)

    def test_both_expected_exit_contracts(self):
        self.assertTrue(self.check()['accepted'])
        self.assertTrue(self.check('interrupt', 143)['accepted'])

    def test_reject_wrong_exit_or_surviving_owned_process(self):
        with self.assertRaises(AssertionError):
            self.check(code=0)
        with self.assertRaises(AssertionError):
            self.check(alive=True)

    def test_reject_missing_mps_membership_and_cleanup(self):
        self.meta['warm_clients'][0]['clients_by_server']['22'] = [24]
        with self.assertRaises(AssertionError):
            self.check()
        self.meta['warm_clients'][0]['clients_by_server']['22'] = [24, 25]
        self.meta['cleaned_up'] = False
        with self.assertRaises(AssertionError):
            self.check()

    def test_reject_fake_cuda_work_and_missing_mismatch(self):
        self.client['jobs'][0]['gpu']['requests'] = 0
        with self.assertRaises(AssertionError):
            self.check()
        self.client['jobs'][0]['gpu']['requests'] = 4
        self.client['jobs'][0]['injected_mismatch']['exact'] = True
        with self.assertRaises(AssertionError):
            self.check()

    def test_reject_remaining_client_or_private_pipe(self):
        self.meta['clients_after']['22'] = [24]
        with self.assertRaises(AssertionError):
            self.check()
        self.meta['clients_after']['22'] = []
        Path(self.meta['private_directory']).mkdir()
        with self.assertRaises(AssertionError):
            self.check()


if __name__ == '__main__':
    unittest.main()

"""Offline protocol checks; no native runtime or GPU needed."""
import copy
import unittest
from measure_independent_pipelines import independent_config, audit_ownership, validate_cases


class IndependentProtocolTest(unittest.TestCase):
    def test_config_removes_stage_settings_preserves_source_math(self):
        base = {'batch': {'source_executor': 'thread', 'reference_source_cache': True,
                         'max_inflight_tasks': 12, 'normal_jacobian_backend': 'gpu',
                         'gpu_batch_size': 8, 'retarget_gpus': '0'},
                'retarget': {'decoupled_source_preprocess': True,
                             'source_feature_cache_format': 'npy',
                             'source_feature_workers_per_gpu': 4, 'smplx_batch_size': 120,
                             'smplx_batch_size_max': 120, 'smplx_device': 'cuda'}}
        untouched = copy.deepcopy(base)
        config = independent_config(base, {'executor': 'thread', 'workers': 8})
        self.assertEqual(base, untouched)
        self.assertEqual(config['batch']['execution_architecture'], 'independent')
        self.assertEqual(config['batch']['cpu_executor'], 'thread')
        self.assertFalse(config['retarget']['decoupled_source_preprocess'])
        self.assertEqual(config['retarget']['smplx_batch_size'], 120)
        self.assertEqual(config['retarget']['smplx_device'], 'cuda')
        for key in ('source_executor', 'max_inflight_tasks', 'gpu_batch_size'):
            self.assertNotIn(key, config['batch'])
        self.assertFalse(config['batch']['reference_source_cache'])
        self.assertEqual(config['batch']['normal_jacobian_backend'], 'cpu')
        self.assertNotIn('source_feature_workers_per_gpu', config['retarget'])

    def observation(self):
        return {'execution_architecture': 'independent', 'cpu_executor': 'thread',
                'workers': 2, 'source_feature_feeders': 0,
                'decoupled_source_preprocess': False,
                'worker_results': [{'worker_id': 0, 'task_ids': [1, 2]},
                                {'worker_id': 1, 'task_ids': [3]}],
                'results': [{'task_id': i, 'worker_id': w, 'worker_task_order': o,
                             'motion': f'/motion/{i}', 'status': 'ok',
                             'supervisor_pid': 100,
                             'worker_identity': [f'[PipelineWorker] pid=100 thread={w+10} task={i} start']}
                            for i, w, o in [(1, 0, 0), (2, 0, 1), (3, 1, 0)]]}

    def audit(self, observed):
        return audit_ownership(observed, {'executor': 'thread', 'workers': 2},
                               ['/motion/1', '/motion/2', '/motion/3'])

    def test_static_ownership(self):
        self.assertTrue(self.audit(self.observation())['exact'])

    def test_worker_cannot_steal(self):
        observed = self.observation()
        observed['results'][1]['worker_id'] = 1
        self.assertFalse(self.audit(observed)['exact'])

    def test_duplicate_or_missing_results_rejected(self):
        observed = self.observation()
        observed['results'][1] = copy.deepcopy(observed['results'][0])
        self.assertFalse(self.audit(observed)['exact'])

    def test_unbalanced_or_noncontiguous_assignment_rejected(self):
        observed = self.observation()
        observed['worker_results'][0]['task_ids'] = [1, 3]
        observed['worker_results'][1]['task_ids'] = [2]
        self.assertFalse(self.audit(observed)['exact'])

    def test_staged_execution_rejected(self):
        observed = self.observation()
        observed['source_feature_feeders'] = 4
        self.assertFalse(self.audit(observed)['exact'])

    def test_missing_identity_is_not_execution_evidence(self):
        observed = self.observation()
        observed['results'][0]['worker_identity'] = []
        self.assertFalse(self.audit(observed)['exact'])

    def test_threads_must_stay_in_parent(self):
        observed = self.observation()
        observed['results'][0]['worker_identity'] = ['[PipelineWorker] pid=101 thread=10 task=1 start']
        self.assertFalse(self.audit(observed)['exact'])

    def test_more_workers_than_tasks_keeps_empty_static_slots(self):
        observed = self.observation()
        observed['workers'] = 4
        observed['worker_results'] = [
            {'worker_id': i, 'task_ids': [i + 1] if i < 3 else []} for i in range(4)]
        for i, row in enumerate(observed['results']):
            row['worker_id'], row['worker_task_order'] = i, 0
            row['worker_identity'] = [f'[PipelineWorker] pid=100 thread={10+i} task={i+1} start']
        self.assertTrue(audit_ownership(observed, {'executor': 'thread', 'workers': 4},
                                       ['/motion/1', '/motion/2', '/motion/3'])['exact'])

    def test_invalid_cases(self):
        with self.assertRaises(ValueError):
            validate_cases([{'name': 'bad', 'executor': 'thread', 'workers': True}], 'bad')
        with self.assertRaises(ValueError):
            validate_cases([{'name': '../bad', 'executor': 'thread', 'workers': 2}], '../bad')


if __name__ == '__main__':
    unittest.main()

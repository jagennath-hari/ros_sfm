import copy
from pathlib import Path
import tempfile
import unittest
import yaml
from sfm_bringup.profile import component_plan, load_profile, resolve_name

BASE = {'schema_version': 1, 'topics': {'rgb': '/rig/rgb'}, 'static_transforms': [
    {'name': 'camera', 'parent': 'body', 'child': 'optical',
     'translation': [0.25, 0, 0], 'quaternion': [0, 0, 0, 1]}]}


class ProfileChecks(unittest.TestCase):
    def load(self, data):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory, 'profile.yaml')
            path.write_text(yaml.safe_dump(data))
            return load_profile(path)

    def test_routes_and_calibration_are_separate_from_mapper(self):
        profile = self.load(BASE)
        plan = component_plan(profile, overrides={'device': 'cuda'}, use_sim_time=True)
        self.assertEqual(plan[0]['plugin'], 'sfm_frames::StaticTree')
        self.assertEqual(plan[0]['parameters']['camera.translation'], [0.25, 0., 0.])
        self.assertEqual(plan[-1]['plugin'], 'sfm::SemanticSfm')
        self.assertIn(['rgb/image', '/rig/rgb'], plan[-1]['remappings'])
        self.assertEqual(plan[-1]['parameters'], {'device': 'cuda', 'use_sim_time': True})

    def test_existing_tf_tree_needs_no_invented_transforms(self):
        profile = self.load({'schema_version': 1})
        self.assertEqual(component_plan(profile)[0]['parameters'], {'use_sim_time': False})

    def test_cycles_conflicting_parents_and_missing_calibration_are_rejected(self):
        variants = []
        data = copy.deepcopy(BASE)
        data['static_transforms'][0].pop('translation')
        variants.append(data)
        data = copy.deepcopy(BASE)
        data['static_transforms'][0]['quaternion'] = [0, 0, 0, 0]
        variants.append(data)
        for parent, child in [('other', 'optical'), ('optical', 'body')]:
            data = copy.deepcopy(BASE)
            data['static_transforms'].append({'name': 'extra', 'parent': parent, 'child': child,
                                              'translation': [0, 0, 0], 'quaternion': [0, 0, 0, 1]})
            variants.append(data)
        for data in variants:
            with self.subTest(data=data), self.assertRaises(ValueError):
                self.load(data)

    def test_adapter_and_mapper_use_same_namespace_and_parameter_precedence(self):
        data = copy.deepcopy(BASE)
        data['namespace'] = '/robot'
        data['mapper'] = {'leaf_size': 0.2}
        data['adapters'] = [{'package': 'my_adapter', 'plugin': 'adapters::Depth',
                             'name': 'depth_adapter', 'parameters': {'factor': 1.0},
                             'remappings': [['input', '/sensor/depth']]}]
        profile = self.load(data)
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory, 'params.yaml')
            path.write_text('structure_from_motion:\n  ros__parameters:\n    leaf_size: 0.1\n')
            plan = component_plan(profile, str(path), {'leaf_size': 0.3})
        self.assertEqual(plan[1]['plugin'], 'adapters::Depth')
        self.assertTrue(all(c['namespace'] == '/robot' for c in plan))
        self.assertEqual(plan[-1]['parameters']['leaf_size'], 0.3)
        self.assertEqual(resolve_name(profile, 'sfm/save_map'), '/robot/sfm/save_map')
        self.assertEqual(resolve_name(profile, '/custom/save'), '/custom/save')

    def test_rejects_misspelled_or_ambiguous_settings(self):
        for data in ({'schema_version': True}, {'schema_version': 1, 'topic': {}},
                     {'schema_version': 1, 'mapper': {'rgb_topic': '/sensor'}},
                     {'schema_version': 1, 'topics': {'rgb': ''}}):
            with self.subTest(data=data), self.assertRaises(ValueError):
                self.load(data)

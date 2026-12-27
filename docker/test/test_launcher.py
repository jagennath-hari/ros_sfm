"""Check quoting, mounts, CPU/GPU selection and failure propagation without Docker."""
import json
import os
from pathlib import Path
import subprocess
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[2]


class LauncherTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory(prefix='sfm launcher ')
        self.directory = Path(self.temp.name)
        self.log = self.directory / 'docker.jsonl'
        binary = self.directory / 'docker'
        binary.write_text('''#!/usr/bin/env python3
import json, os, sys
with open(os.environ['SFM_TEST_LOG'], 'a') as f:
    f.write(json.dumps({'cwd': os.getcwd(), 'args': sys.argv[1:]}) + '\\n')
if sys.argv[1] == 'run':
    if sys.argv[-3:-1] == ['python', '-c']:
        sys.exit(int(os.environ.get('SFM_TEST_GPU_STATUS', '0')))
    sys.exit(int(os.environ.get('SFM_TEST_RUN_STATUS', '0')))
if sys.argv[1:3] == ['image', 'inspect']:
    sys.exit(int(os.environ.get('SFM_TEST_IMAGE_STATUS', '0')))
if sys.argv[1:3] == ['buildx', 'version']:
    sys.exit(int(os.environ.get('SFM_TEST_BUILDX_STATUS', '0')))
''')
        binary.chmod(0o755)
        self.env = dict(os.environ, PATH=f'{self.directory}:{os.environ["PATH"]}',
                        SFM_TEST_LOG=str(self.log), SFM_IMAGE='sfm:test', DISPLAY='', XAUTHORITY='')

    def tearDown(self):
        self.temp.cleanup()

    def run_script(self, *args):
        return subprocess.run([str(ROOT / 'run.sh'), *args], cwd=self.directory,
                              env=self.env, text=True, capture_output=True)

    def calls(self):
        return [json.loads(line) for line in self.log.read_text().splitlines()]

    def test_build_resolves_repository_from_other_directory(self):
        result = self.run_script('build')
        self.assertEqual(result.returncode, 0, result.stderr)
        bake = next(call for call in self.calls() if call['args'][:2] == ['buildx', 'bake'])
        self.assertEqual(bake['cwd'], str(ROOT))
        self.assertIn('--load', bake['args'])
        self.assertFalse(any(call['args'][0] == 'run' for call in self.calls()))

    def test_readonly_mounts_spaces_output_and_cpu(self):
        bag = self.directory / 'a bag'
        bag.mkdir()
        model = self.directory / 'my model.pt'
        model.touch()
        params = self.directory / 'my params.yaml'
        params.touch()
        profile = self.directory / 'dataset profile.yaml'
        profile.touch()
        output = self.directory / 'results' / 'my run'
        result = self.run_script('--cpu', '--no-build', '--bag', str(bag),
                                 '--model', str(model), '--params', str(params),
                                 '--profile', str(profile), '--output', str(output))
        self.assertEqual(result.returncode, 0, result.stderr)
        args = self.calls()[-1]['args']
        self.assertNotIn('--gpus', args)
        for path, target in [(bag, '/input/bag'), (model, '/models/segmentation.pt'),
                             (params, '/config/params.yaml'), (profile, '/config/profile.yaml')]:
            self.assertIn(f'type=bind,source={path},target={target},readonly', args)
        self.assertIn('/output/my run', args)
        self.assertIn('--profile', args)
        self.assertIn('/config/profile.yaml', args)
        self.assertIn(f'{os.getuid()}:{os.getgid()}', args)
        self.assertTrue(output.parent.is_dir())
        self.assertFalse(output.exists())

    def test_gpu_smoke_uses_real_cuda_inference(self):
        result = self.run_script('smoke', '--no-build')
        self.assertEqual(result.returncode, 0, result.stderr)
        args = self.calls()[-1]['args']
        self.assertIn('--gpus', args)
        self.assertIn('--with-model', args)
        self.assertEqual(args[-2:], ['--device', 'cuda'])

    def test_missing_image_fails_before_dataset_download(self):
        self.env['SFM_TEST_IMAGE_STATUS'] = '1'
        data = self.directory/'dataset'
        result = self.run_script('--no-build', '--data-dir', str(data))
        self.assertEqual(result.returncode, 2, result.stderr)
        self.assertIn('omit --no-build', result.stderr)
        self.assertFalse(data.exists())
        self.assertFalse(any(call['args'][0] == 'run' for call in self.calls()))

    def test_missing_buildx_fails_before_dataset_download(self):
        self.env['SFM_TEST_BUILDX_STATUS'] = '1'
        data = self.directory/'dataset'
        result = self.run_script('--data-dir', str(data))
        self.assertEqual(result.returncode, 2, result.stderr)
        self.assertIn('docker-buildx-plugin', result.stderr)
        self.assertFalse(data.exists())
        self.assertFalse(any(call['args'][0] == 'run' for call in self.calls()))

    def test_gpu_failure_fails_before_dataset_download(self):
        self.env['SFM_TEST_GPU_STATUS'] = '1'
        data = self.directory/'dataset'
        result = self.run_script('--no-build', '--data-dir', str(data))
        self.assertEqual(result.returncode, 2, result.stderr)
        self.assertIn('GPU preflight failed', result.stderr)
        self.assertFalse(data.exists())
        self.assertEqual(sum(call['args'][0] == 'run' for call in self.calls()), 1)

    def test_dry_run_has_no_docker_calls_or_output_directories(self):
        output = self.directory / 'missing parent' / 'run'
        result = self.run_script('--cpu', '--dry-run', '--output', str(output))
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertIn('buildx bake', result.stdout)
        self.assertFalse(self.log.exists())
        self.assertFalse(output.parent.exists())

    def test_invalid_rate_and_existing_output_are_refused(self):
        for rate in ('0', '-1', 'nan', '0.00'):
            result = self.run_script('--no-build', '--rate', rate)
            self.assertEqual(result.returncode, 2)
        result = self.run_script('--no-build', '--output', str(self.directory))
        self.assertEqual(result.returncode, 2)
        self.assertFalse(self.log.exists())

    def test_custom_command_is_literal_and_failure_propagates(self):
        value = 'a; $(touch should-not-exist)'
        self.env['SFM_TEST_RUN_STATUS'] = '23'
        output = self.directory/'custom output'/'unused'
        result = self.run_script('--cpu', '--no-build', '--output', str(output), '--', 'printf', '%s', value)
        self.assertEqual(result.returncode, 23)
        self.assertEqual(self.calls()[-1]['args'][-3:], ['printf', '%s', value])
        self.assertIn(f'type=bind,source={output.parent},target=/output', self.calls()[-1]['args'])
        self.assertFalse((self.directory / 'should-not-exist').exists())


if __name__ == '__main__':
    unittest.main()

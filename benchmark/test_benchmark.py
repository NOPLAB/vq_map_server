# SPDX-License-Identifier: Apache-2.0
"""Exercise the runner with standalone CLI fixtures (no ROS installation)."""

import json
import os
import runpy
from pathlib import Path
import subprocess
import sys
import tempfile
import time
import unittest


RUNNER = Path(__file__).with_name('benchmark.py')
NATIVE = r'''
import json
import os
from pathlib import Path
import sys

name = Path(sys.argv[0]).name
args = sys.argv[1:]

def value(flag, default=None):
    return args[args.index(flag) + 1] if flag in args else default

if 'convert' in name:
    output = Path(value('--output'))
    assert not output.exists(), 'reused an output path'
    assert Path(value('--input')).read_text() == 'fixture'
    with open(os.environ['VQ_TEST_LOG'], 'a') as log:
        print(output, file=log)
        n = log.tell()
    block = value('--block-size', '24' if name.endswith('2d') else '13')
    data = f'{block:>2s}'
    output.write_text(data + 'x' * 14)
    print(f'output: {output}\nmemory_bytes: 7\npeak_rss_kib: 10\nelapsed_ms: {n}')
else:
    assert Path(args[0]).is_file()
    block = int(Path(args[0]).read_text()[:2])
    overrides = json.loads(os.environ.get('VQ_TEST_SWEEP_OVERRIDES', '{}')) if block == 8 else {}

    def report(fields):
        for line in fields.splitlines():
            field, _, original = line.partition(': ')
            print(f'{field}: {overrides.get(field, original)}')

    report(f'block_size: {block}\nmemory_bytes: 7\npeak_rss_kib: 8\nelapsed_ms: 3')
    report('frame_id: map\nblocks: 1\ndictionary_patterns: 1')
    if name.endswith('2d'):
        report('dimensions: 2 4\nresolution: 0.1\norigin: 0 0\nyaw: 0')
        report('cell_count: 8\nquery_unknown: 1\ncell_encoding: ternary\nindex_bit_width: 8')
    else:
        report('dimensions: 2 4 3\nvoxel_size: 0.2\norigin: 0 0 0\nvoxel_count: 24')
    occupied = len(Path(os.environ['VQ_TEST_LOG']).read_text().splitlines()) if (
        os.environ.get('VQ_TEST_VARY_OCCUPIED')) else 2
    report(f'queries: {value("--queries")}\nquery_occupied: {occupied}\nquery_elapsed_ms: 2')
'''


class BenchmarkTest(unittest.TestCase):
    def setUp(self):
        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.root = Path(directory.name)
        self.bin_dir = self.root / 'bin'
        self.bin_dir.mkdir()
        self.source = self.root / 'input map.yaml'
        self.source.write_text('fixture')
        self.log = self.root / 'invocations'
        self.env = dict(os.environ, VQ_TEST_LOG=str(self.log), AMENT_PREFIX_PATH='')
        self.install()

    def install(self, directory=None, source=NATIVE):
        directory = directory or self.bin_dir
        directory.mkdir(parents=True, exist_ok=True)
        for dim in ('2d', '3d'):
            for role in ('convert', 'inspect'):
                file = directory / f'vq_map_{role}_{dim}'
                file.write_text('#!/usr/bin/env python3\n' + source)
                file.chmod(0o755)

    def run_benchmark(self, *args, explicit=True, dimension='2d'):
        command = [sys.executable, str(RUNNER), '--dimension', dimension,
                   '--input', str(self.source), '--queries', '10',
                   '--repetitions', '2', '--warmups', '1']
        if explicit:
            command += ['--bin-dir', str(self.bin_dir)]
        return subprocess.run(command + list(args), env=self.env, capture_output=True,
                              text=True, timeout=15)

    def test_2d_sweep_reports_native_metrics_and_excludes_warmups(self):
        result = self.run_benchmark('--block-sizes', '4', '8')
        self.assertEqual(result.returncode, 0, result.stderr)
        report = json.loads(result.stdout)
        self.assertEqual(report['schema_version'], 1)
        self.assertEqual(report['settings']['dimension'], '2d')
        self.assertEqual([r['block_size'] for r in report['results']], [4, 8])
        paths = [Path(line) for line in self.log.read_text().splitlines()]
        self.assertEqual(len(paths), 6)
        self.assertEqual(len(set(paths)), 6)
        self.assertTrue(all(not path.parent.exists() for path in paths))
        for index, row in enumerate(report['results']):
            self.assertEqual(row['invariants']['dimensions'], [2, 4])
            self.assertEqual(row['invariants']['query_occupied'], 2)
            self.assertEqual(row['invariants']['query_unknown'], 1)
            self.assertEqual(row['invariants']['dense_bytes'], 8)
            self.assertEqual(len(row['samples']), 2)
            for sample in row['samples']:
                self.assertEqual(sample['load_ms'], 3)
                self.assertEqual(sample['query_elapsed_ms'], 2)
                self.assertEqual(sample['lookup_queries_per_second'], 5000)
                self.assertEqual(sample['convert_peak_rss_kib'], 10)
                self.assertEqual(sample['inspect_peak_rss_kib'], 8)
                self.assertEqual(sample['memory_bytes'], 7)
                self.assertEqual(sample['hdf5_bytes'], 16)
                self.assertEqual(sample['hdf5_to_dense_ratio'], 2)
            # The fixture encodes cumulative log bytes in the conversion timing.
            expected = [sum(len(str(path)) + 1 for path in paths[:i + 1])
                        for i in (index * 3 + 1, index * 3 + 2)]
            self.assertEqual([s['convert_ms'] for s in row['samples']], expected)
            self.assertEqual(row['summary']['convert_ms'], {
                'median': sum(expected) / 2,
                'p95': expected[1],
                'stddev': (expected[1] - expected[0]) / 2,
            })

    def test_sweep_rejects_map_or_lookup_changes_between_block_sizes(self):
        cases = [('2d', 'frame_id', 'other'), ('2d', 'dimensions', '4 2'),
                 ('2d', 'origin', '1 0'), ('2d', 'resolution', '0.2'), ('2d', 'yaw', '0.1'),
                 ('2d', 'cell_encoding', 'binary'), ('2d', 'query_occupied', '3'),
                 ('2d', 'query_unknown', '2'), ('3d', 'voxel_size', '0.3'),
                 ('3d', 'query_occupied', '3')]
        for dimension, field, value in cases:
            with self.subTest(dimension=dimension, field=field):
                self.env['VQ_TEST_SWEEP_OVERRIDES'] = json.dumps({field: value})
                result = self.run_benchmark('--block-sizes', '4', '8', '--repetitions', '1',
                                            dimension=dimension)
                self.assertEqual(result.returncode, 1, result.stderr)
                self.assertEqual(result.stdout, '')
                self.assertIn(f'block size 8, warmup 1: sweep invariant changed: {field}:',
                              result.stderr)

    def test_sweep_keeps_block_specific_storage_metrics(self):
        self.env['VQ_TEST_SWEEP_OVERRIDES'] = json.dumps({
            'blocks': 2, 'dictionary_patterns': 3, 'memory_bytes': 17, 'index_bit_width': 16,
        })
        self.install(source=NATIVE.replace("'x' * 14", "'x' * (14 + int(block))"))
        result = self.run_benchmark('--block-sizes', '4', '8')
        self.assertEqual(result.returncode, 0, result.stderr)
        rows = json.loads(result.stdout)['results']
        self.assertEqual([row['block_size'] for row in rows], [4, 8])
        for field, expected in [('blocks', [1, 2]), ('dictionary_patterns', [1, 3]),
                                ('memory_bytes', [7, 17]), ('index_bit_width', [8, 16]),
                                ('hdf5_bytes', [20, 24])]:
            self.assertEqual([row['invariants'][field] for row in rows], expected)

    def test_3d_uses_complete_ament_install_and_forwards_options(self):
        incomplete = self.root / 'incomplete'
        complete = self.root / 'complete'
        subdir = Path('lib/vq_map_server')
        (incomplete / subdir).mkdir(parents=True)
        shadow = incomplete / subdir / 'vq_map_convert_3d'
        shadow.write_text('#!/bin/sh\nexit 99\n')
        shadow.chmod(0o755)
        expectations = '''
assert value('--max-map-bytes') == '1234'
if 'convert' in name:
    assert value('--voxel-size') == '0.2'
    assert value('--block-size') is None
'''
        self.install(complete / subdir, source=NATIVE + expectations)
        self.env['AMENT_PREFIX_PATH'] = os.pathsep.join(map(str, (incomplete, complete)))
        result = self.run_benchmark('--max-map-bytes', '1234', '--voxel-size', '0.2',
                                    explicit=False, dimension='3d')
        self.assertEqual(result.returncode, 0, result.stderr)
        report = json.loads(result.stdout)
        self.assertEqual(report['settings']['bin_dir'], str(complete / subdir))
        row, = report['results']
        self.assertEqual(row['block_size'], 13)
        self.assertEqual(row['invariants']['dense_bytes'], 24)
        self.assertEqual(row['invariants']['voxel_size'], 0.2)
        self.assertNotIn('query_unknown', row['invariants'])
        self.assertEqual(row['samples'][0]['hdf5_to_dense_ratio'], 16 / 24)

    def test_rejects_encoding_different_from_requested(self):
        result = self.run_benchmark('--cell-encoding', 'binary')
        self.assertEqual(result.returncode, 1, result.stderr)
        self.assertEqual(result.stdout, '')
        self.assertIn("vq_map_inspect_2d: expected cell_encoding='binary', got 'ternary'",
                      result.stderr)

    def test_rejects_voxel_size_different_from_requested(self):
        result = self.run_benchmark('--voxel-size', '0.25', dimension='3d')
        self.assertEqual(result.returncode, 1, result.stderr)
        self.assertEqual(result.stdout, '')
        self.assertIn('vq_map_inspect_3d: expected voxel_size=0.25, got 0.2', result.stderr)

    def test_accepts_voxel_size_rounded_to_six_significant_digits(self):
        self.install(source=NATIVE.replace('voxel_size: 0.2', 'voxel_size: 0.1'))
        result = self.run_benchmark('--voxel-size', '0.10000049', dimension='3d')
        self.assertEqual(result.returncode, 0, result.stderr)
        row, = json.loads(result.stdout)['results']
        self.assertEqual(row['invariants']['voxel_size'], 0.1)

    def test_preserves_symlink_input_name_for_native_format_detection(self):
        target = self.source.rename(self.root / 'extensionless')
        self.source.symlink_to(target)
        self.install(source=NATIVE + '''
if 'convert' in name:
    assert Path(value('--input')).suffix == '.yaml'
''')
        result = self.run_benchmark()
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertEqual(json.loads(result.stdout)['settings']['input'], str(self.source))

    def test_detects_changed_query_occupied_across_warmup_and_measurement(self):
        self.env['VQ_TEST_VARY_OCCUPIED'] = '1'
        result = self.run_benchmark('--block-sizes', '4')
        self.assertNotEqual(result.returncode, 0)
        self.assertEqual(result.stdout, '')
        self.assertIn('block size 4, repetition 1: invariant changed: query_occupied: 1 -> 2',
                      result.stderr)
        path = Path(self.log.read_text().splitlines()[-1])
        self.assertFalse(path.parent.exists())

    @unittest.skipUnless(sys.platform == 'linux', 'Linux ru_maxrss is in KiB')
    def test_native_rss_excludes_large_python_parent(self):
        run_native = runpy.run_path(str(RUNNER))['run_native']
        parent = bytearray(128 * 1024 * 1024)
        parent[::4096] = b'x' * (len(parent) // 4096)
        argument = 'a literal argument; $(exit 99)'
        fields = run_native([
            Path(sys.executable), '-c',
            'import resource, sys; print("argument:", sys.argv[1]); '
            'print("peak_rss_kib:", resource.getrusage(resource.RUSAGE_SELF).ru_maxrss)',
            argument,
        ], 5)
        self.assertEqual(fields['argument'], argument)
        self.assertLess(int(fields['peak_rss_kib']), 64 * 1024)

    def test_keyboard_interrupt_kills_native_process(self):
        run_native = runpy.run_path(str(RUNNER))['run_native']
        marker = self.root / 'interrupted-native-survived'
        with self.assertRaises(KeyboardInterrupt):
            run_native([
                Path(sys.executable), '-c',
                'import os, signal, sys, time; from pathlib import Path; '
                'os.kill(int(sys.argv[1]), signal.SIGINT); time.sleep(1); '
                'Path(sys.argv[2]).touch()',
                str(os.getpid()), str(marker),
            ], 5)
        time.sleep(1.2)
        self.assertFalse(marker.exists())

    def test_timeout_kills_native_process_group(self):
        marker = self.root / 'survived'
        self.env['VQ_TEST_MARKER'] = str(marker)
        self.install(source=NATIVE + """
if 'inspect' in name:
    import subprocess
    import time
    subprocess.Popen([sys.executable, '-c',
                      'import sys, time; from pathlib import Path; time.sleep(2); '
                      'Path(sys.argv[1]).touch()', os.environ['VQ_TEST_MARKER']],
                     stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    time.sleep(5)
""")
        result = self.run_benchmark('--timeout', '1')
        self.assertIn('vq_map_inspect_2d timed out', result.stderr)
        # The descendant should not outlive the timed-out invocation.
        time.sleep(2)
        self.assertFalse(marker.exists())

    def test_timeout_names_invocation_and_removes_scratch(self):
        self.install(source=NATIVE + '''
if 'inspect' in name:
    import time
    time.sleep(5)
''')
        result = self.run_benchmark('--timeout', '1')
        self.assertNotEqual(result.returncode, 0)
        self.assertEqual(result.stdout, '')
        self.assertIn('warmup 1: vq_map_inspect_2d timed out after 1 s', result.stderr)
        path = Path(self.log.read_text().strip())
        self.assertFalse(path.parent.exists())

    def test_conversion_capacity_can_exceed_reloaded_capacity(self):
        self.install(source=NATIVE.replace('memory_bytes: 7\\npeak_rss_kib: 10',
                                           'memory_bytes: 12\\npeak_rss_kib: 10'))
        result = self.run_benchmark()
        self.assertEqual(result.returncode, 0, result.stderr)
        row, = json.loads(result.stdout)['results']
        self.assertEqual(row['samples'][0]['convert_memory_bytes'], 12)
        self.assertEqual(row['samples'][0]['memory_bytes'], 7)

    def test_malformed_output_fails_without_json(self):
        self.install(source=NATIVE.replace('query_elapsed_ms: 2', 'query_elapsed_ms: nan'))
        result = self.run_benchmark()
        self.assertNotEqual(result.returncode, 0)
        self.assertEqual(result.stdout, '')
        self.assertIn("vq_map_inspect_2d: invalid query_elapsed_ms: 'nan'", result.stderr)

    def test_rejects_dimension_specific_options_and_invalid_block_sizes(self):
        for flags, diagnostic in [
            (('--voxel-size', '0.1'), '--voxel-size requires --dimension 3d'),
            (('--block-sizes', '4', '4'), '--block-sizes must contain distinct integers'),
            (('--block-sizes', '65'), '--block-sizes must contain distinct integers'),
        ]:
            with self.subTest(flags=flags):
                result = self.run_benchmark(*flags)
                self.assertEqual(result.returncode, 2, result.stderr)
                self.assertEqual(result.stdout, '')
                self.assertIn(diagnostic, result.stderr)
        self.assertFalse(self.log.exists())


if __name__ == '__main__':
    unittest.main()

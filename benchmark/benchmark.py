#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Benchmark the installed vq_map_server CLIs and emit a JSON report."""

import argparse
import json
import math
import os
from pathlib import Path
import signal
import statistics
import subprocess
import sys
import tempfile


class BenchmarkError(Exception):
    """Benchmark could not produce valid measurements."""


def find_binaries(dimension, bin_dir):
    names = [f'vq_map_{role}_{dimension}' for role in ('convert', 'inspect')]
    directories = ([bin_dir] if bin_dir is not None else [
        Path(prefix) / 'lib' / 'vq_map_server'
        for prefix in os.environ.get('AMENT_PREFIX_PATH', '').split(os.pathsep) if prefix
    ])
    for directory in directories:
        paths = [directory.resolve() / name for name in names]
        if all(path.is_file() and os.access(path, os.X_OK) for path in paths):
            return paths
    searched = ', '.join(str(directory) for directory in directories) or '(none)'
    raise BenchmarkError(f'need both {" and ".join(names)} in one directory; searched '
                         f'{searched}. Source the ROS workspace or set --bin-dir.')


def run_native(command, timeout):
    name = command[0].name
    # On Linux an exec can inherit the pre-exec RSS high-water mark. Fork the
    # native CLI from a small shell, which must wait rather than tail-exec it.
    # The script is constant; paths and option values are positional arguments.
    trampoline = ['/bin/sh', '-c', '"$@"; exit "$?"', 'vq-map-benchmark', *command]
    try:
        with subprocess.Popen(trampoline, stdout=subprocess.PIPE, stderr=subprocess.PIPE,
                              text=True, encoding='utf-8', errors='replace',
                              env=dict(os.environ, LC_ALL='C'), start_new_session=True) as process:
            try:
                stdout, stderr = process.communicate(timeout=timeout)
            except (subprocess.TimeoutExpired, KeyboardInterrupt) as error:
                try:
                    os.killpg(process.pid, signal.SIGKILL)
                except ProcessLookupError:
                    pass  # The group already exited.
                process.wait()
                if isinstance(error, KeyboardInterrupt):
                    raise
                raise BenchmarkError(f'{name} timed out after {timeout:g} s') from error
    except OSError as error:
        raise BenchmarkError(f'{name} could not start: {error}') from error
    if process.returncode:
        detail = stderr.strip() or stdout.strip() or 'no diagnostics'
        raise BenchmarkError(f'{name} exited {process.returncode}: {detail}')
    fields = {}
    for line in stdout.splitlines():
        key, separator, value = line.partition(':')
        if separator:
            if key in fields:
                raise BenchmarkError(f'{name}: duplicate output field {key!r}')
            fields[key] = value.strip()
    return fields


def read_field(fields, name, convert, source):
    try:
        return convert(fields[name])
    except KeyError:
        raise BenchmarkError(f'{source}: missing output field {name!r}') from None
    except ValueError:
        raise BenchmarkError(f'{source}: invalid {name}: {fields[name]!r}') from None


def nonnegative(value):
    number = int(value)
    if number < 0:
        raise ValueError(value)
    return number


def positive_int(value):
    number = nonnegative(value)
    if not number:
        raise ValueError(value)
    return number


def finite(value):
    number = float(value)
    if not math.isfinite(number):
        raise ValueError(value)
    return number


def positive_float(value):
    number = finite(value)
    if number <= 0:
        raise ValueError(value)
    return number


def elapsed(value):
    number = finite(value)
    if number < 0:
        raise ValueError(value)
    return number


def measure(args, binaries, block_size, output):
    convert, inspect = binaries
    command = [convert, '--input', args.input, '--output', output]
    if block_size is not None:
        command += ['--block-size', str(block_size)]
    for name in ('voxel_size', 'cell_encoding', 'unknown_policy', 'max_map_bytes'):
        value = getattr(args, name)
        if value is not None:
            command += ['--' + name.replace('_', '-'), str(value)]
    converted = run_native(command, args.timeout)
    if not output.is_file() or not (hdf5_bytes := output.stat().st_size):
        raise BenchmarkError(f'{convert.name} did not create a nonempty HDF5 file')

    command = [inspect, output, '--queries', str(args.queries)]
    if args.max_map_bytes is not None:
        command += ['--max-map-bytes', str(args.max_map_bytes)]
    loaded = run_native(command, args.timeout)

    def conversion(name, cast):
        return read_field(converted, name, cast, convert.name)

    def inspection(name, cast):
        return read_field(loaded, name, cast, inspect.name)

    is_2d = args.dimension == '2d'
    rank = 2 if is_2d else 3
    dims = inspection('dimensions', lambda value: list(map(positive_int, value.split())))
    origin = inspection('origin', lambda value: list(map(finite, value.split())))
    count = inspection('cell_count' if is_2d else 'voxel_count', positive_int)
    # Native memoryBytes counts capacity, which can differ after HDF5 reload.
    converted_memory = conversion('memory_bytes', positive_int)
    loaded_memory = inspection('memory_bytes', positive_int)
    if len(dims) != rank or len(origin) != rank or math.prod(dims) != count:
        raise BenchmarkError(f'{inspect.name}: dimensions, origin or cell/voxel count inconsistent')

    actual_block = inspection('block_size', positive_int)
    if block_size is not None and actual_block != block_size:
        raise BenchmarkError(f'{inspect.name}: expected block_size={block_size}, got {actual_block}')
    queries = inspection('queries', positive_int)
    occupied = inspection('query_occupied', nonnegative)
    unknown = inspection('query_unknown', nonnegative) if is_2d else None
    if queries != args.queries or occupied + (unknown or 0) > queries:
        raise BenchmarkError(f'{inspect.name}: inconsistent query counts')
    query_ms = inspection('query_elapsed_ms', positive_float)
    throughput = queries * 1000 / query_ms
    if not math.isfinite(throughput):
        raise BenchmarkError(f'{inspect.name}: nonfinite lookup throughput')
    sample = {
        'convert_ms': conversion('elapsed_ms', elapsed),
        'load_ms': inspection('elapsed_ms', elapsed),
        'query_elapsed_ms': query_ms,
        'lookup_queries_per_second': throughput,
        'convert_peak_rss_kib': conversion('peak_rss_kib', nonnegative),
        'inspect_peak_rss_kib': inspection('peak_rss_kib', nonnegative),
        'convert_memory_bytes': converted_memory,
        'memory_bytes': loaded_memory,
        'hdf5_bytes': hdf5_bytes,
        'hdf5_to_dense_ratio': hdf5_bytes / count,
    }
    invariants = {
        'block_size': actual_block,
        'frame_id': inspection('frame_id', str),
        'dimensions': dims,
        'origin': origin,
        'blocks': inspection('blocks', positive_int),
        'dictionary_patterns': inspection('dictionary_patterns', positive_int),
        'dense_bytes': count,
        'convert_memory_bytes': converted_memory,
        'memory_bytes': loaded_memory,
        'hdf5_bytes': hdf5_bytes,
        'queries': queries,
        'query_occupied': occupied,
    }
    if is_2d:
        encoding = inspection('cell_encoding', str)
        if args.cell_encoding is not None and encoding != args.cell_encoding:
            raise BenchmarkError(f'{inspect.name}: expected cell_encoding={args.cell_encoding!r}, '
                                 f'got {encoding!r}')
        invariants.update(resolution=inspection('resolution', positive_float),
                          yaw=inspection('yaw', finite),
                          cell_encoding=encoding,
                          index_bit_width=inspection('index_bit_width', positive_int),
                          query_unknown=unknown)
    else:
        voxel_size = inspection('voxel_size', positive_float)
        # Native metadata stores a float32; the inspector prints six significant digits.
        if args.voxel_size is not None and not math.isclose(voxel_size, args.voxel_size, rel_tol=6e-6):
            raise BenchmarkError(f'{inspect.name}: expected voxel_size={args.voxel_size}, '
                                 f'got {voxel_size}')
        invariants['voxel_size'] = voxel_size
    return sample, invariants


def summarize(values):
    ordered = sorted(values)
    # Nearest-rank percentile, with integer arithmetic for ceil(0.95 * n).
    return {'median': statistics.median(ordered),
            'p95': ordered[(95 * len(ordered) + 99) // 100 - 1],
            'stddev': statistics.pstdev(ordered)}


def benchmark(args):
    binaries = find_binaries(args.dimension, args.bin_dir)
    settings = {key: value for key, value in vars(args).items() if key != 'bin_dir'}
    settings.update(input=str(args.input), bin_dir=str(binaries[0].parent))
    # Block layout and storage may vary, but the decoded map and lookups must not.
    sweep_fields = ('frame_id', 'dimensions', 'origin', 'dense_bytes', 'queries', 'query_occupied')
    if args.dimension == '2d':
        sweep_fields += ('resolution', 'yaw', 'cell_encoding', 'query_unknown')
    else:
        sweep_fields += ('voxel_size',)
    results = []
    with tempfile.TemporaryDirectory(prefix='vq-map-bench-') as scratch:
        for block_index, block_size in enumerate(args.block_sizes or [None]):
            samples = []
            baseline = None
            for run in range(args.warmups + args.repetitions):
                output = Path(scratch) / f'map-{block_index}-{run}.h5'
                try:
                    sample, invariants = measure(args, binaries, block_size, output)
                    if baseline is None:
                        if results:
                            reference = results[0]['invariants']
                            differences = ', '.join(
                                f'{key}: {reference[key]!r} -> {invariants[key]!r}'
                                for key in sweep_fields if reference[key] != invariants[key])
                            if differences:
                                raise BenchmarkError(f'sweep invariant changed: {differences}')
                        baseline = invariants
                    elif invariants != baseline:
                        differences = ', '.join(
                            f'{key}: {baseline[key]!r} -> {value!r}'
                            for key, value in invariants.items() if baseline[key] != value)
                        raise BenchmarkError(f'invariant changed: {differences}')
                    output.unlink()
                except (BenchmarkError, OSError) as error:
                    phase = (f'warmup {run + 1}' if run < args.warmups
                             else f'repetition {run - args.warmups + 1}')
                    block = 'native default' if block_size is None else str(block_size)
                    raise BenchmarkError(f'block size {block}, {phase}: {error}') from error
                if run >= args.warmups:
                    samples.append(sample)
            results.append({'block_size': baseline['block_size'], 'invariants': baseline,
                            'samples': samples,
                            'summary': {key: summarize([sample[key] for sample in samples])
                                        for key in samples[0]}})
    return {'schema_version': 1, 'settings': settings, 'results': results}


def arguments(argv):
    parser = argparse.ArgumentParser(
        description=__doc__,
        epilog='Report: JSON on stdout; errors on stderr. Timings and peak RSS are from '
               'the native CLIs (lookup includes RNG). Ratio is HDF5 bytes divided by '
               'dense bytes (one byte per cell/voxel). Summaries use nearest-rank p95 '
               'and population standard deviation. Set TMPDIR to choose scratch storage.',
    )
    parser.add_argument('--dimension', required=True, choices=['2d', '3d'])
    parser.add_argument('--input', type=Path, required=True, help='2D map YAML or 3D point cloud')
    parser.add_argument('--bin-dir', type=Path, help='default: AMENT_PREFIX_PATH/lib/vq_map_server')
    parser.add_argument('--block-sizes', nargs='+', type=positive_int, metavar='N',
                        help='space-separated block sizes (1–64); omit for native default')
    parser.add_argument('--voxel-size', type=positive_float, help='3D only, metres')
    parser.add_argument('--cell-encoding', choices=['ternary', 'binary'], help='2D only')
    parser.add_argument('--unknown-policy', choices=['reject', 'free', 'occupied'], help='2D only')
    parser.add_argument('--max-map-bytes', type=positive_int, help='native conversion and load limit')
    parser.add_argument('--queries', type=positive_int, default=100_000,
                        help='lookups per run, including coordinate generation (default: %(default)s)')
    parser.add_argument('--repetitions', type=positive_int, default=10,
                        help='measured runs per block size (default: %(default)s)')
    parser.add_argument('--warmups', type=nonnegative, default=1,
                        help='unmeasured runs per block size (default: %(default)s)')
    parser.add_argument('--timeout', type=positive_float, default=300.0,
                        help='seconds per native CLI invocation (default: %(default)s)')
    args = parser.parse_args(argv)
    if args.block_sizes and (max(args.block_sizes) > 64
                             or len(set(args.block_sizes)) != len(args.block_sizes)):
        parser.error('--block-sizes must contain distinct integers from 1 to 64')
    if args.dimension == '2d' and args.voxel_size is not None:
        parser.error('--voxel-size requires --dimension 3d')
    if args.dimension == '3d' and (args.cell_encoding or args.unknown_policy):
        parser.error('--cell-encoding and --unknown-policy require --dimension 2d')
    # Keep the spelling (extension and parent) used by native format detection.
    args.input = args.input.absolute()
    if not args.input.is_file():
        parser.error(f'--input is not a file: {args.input}')
    return args


def main(argv=None):
    try:
        report = benchmark(arguments(argv))
        print(json.dumps(report, indent=2, allow_nan=False))
    except (BenchmarkError, OSError, ValueError, OverflowError) as error:
        print(f'benchmark: {error}', file=sys.stderr)
        return 1
    return 0


if __name__ == '__main__':
    sys.exit(main())

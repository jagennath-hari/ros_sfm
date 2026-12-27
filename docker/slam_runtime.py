#!/usr/bin/env python3
"""Adapt upstream's apt collector to libraries bundled in NVIDIA base images.

The upstream source remains unchanged. Non-Debian ELF libraries are recorded
with their resolved paths and SHA-256 digests, then checked in the actual final
runtime stage. They are never silently assumed to exist there.
"""
import argparse
import hashlib
import importlib.util
import json
from pathlib import Path


def digest(path):
    checksum = hashlib.sha256()
    with path.open('rb') as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b''):
            checksum.update(chunk)
    return checksum.hexdigest()


def load_collector(path):
    spec = importlib.util.spec_from_file_location('upstream_runtime_packages', path)
    collector = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(collector)
    return collector


def collect(collector, install_root, apt_output, report_output):
    package_owners = collector.package_owners
    bundled = {}

    def owners_or_bundled(path):
        try:
            return package_owners(path)
        except collector.RuntimePackageError as error:
            # Preserve all other collector errors, including malformed dpkg
            # output. Only an unowned, existing ELF file can enter this list.
            if str(error) != f'no installed Debian package owns {path}':
                raise
            resolved = path.resolve(strict=True)
            with resolved.open('rb') as stream:
                if stream.read(4) != b'\x7fELF':
                    raise RuntimeError(f'Unowned dependency is not an ELF file: {path}') from error
            bundled[str(path)] = {'resolved_path': str(resolved), 'sha256': digest(resolved)}
            return set()

    # collect_packages resolves this function dynamically. This changes only
    # the loaded Python module in our adapter, never the pinned source file.
    collector.package_owners = owners_or_bundled
    try:
        packages, report = collector.collect_packages(
            install_root, 'jazzy', commands=(), modules=(), explicit_packages=())
    finally:
        collector.package_owners = package_owners
    apt_output.write_text('\n'.join(packages) + '\n')
    report['bundled_libraries'] = dict(sorted(bundled.items()))
    report_output.parent.mkdir(parents=True, exist_ok=True)
    report_output.write_text(json.dumps(report, indent=2) + '\n')
    print(f'Runtime closure: {len(packages)} apt packages, '
          f'{len(bundled)} bundled libraries to verify in the runtime image.', flush=True)


def verify(collector, install_root, report_path):
    report = json.loads(report_path.read_text())
    bundled = report['bundled_libraries']
    for name, expected in bundled.items():
        resolved = Path(name).resolve(strict=True)
        if str(resolved) != expected['resolved_path'] or digest(resolved) != expected['sha256']:
            raise RuntimeError(f'Runtime image has a different bundled library: {name}')
    # Check the actual runtime loader closure too, rather than only checking
    # whether files happen to exist. Missing .so files remain build failures.
    libraries = collector.linked_libraries(collector.elf_files(install_root))
    internal_root = install_root.resolve(strict=True)
    expected_paths = {row['resolved_path'] for row in bundled.values()}
    for library in libraries:
        resolved = library.resolve(strict=True)
        if resolved.is_relative_to(internal_root) or str(resolved) in expected_paths:
            continue
        collector.package_owners(library)
    print(f'Runtime verified: {len(libraries)} linked libraries resolved; '
          f'{len(bundled)} bundled libraries match the builder.', flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('action', choices=('collect', 'verify'))
    parser.add_argument('--collector', type=Path, required=True)
    parser.add_argument('--install-root', type=Path, default=Path('/opt/lidar_slam'))
    parser.add_argument('--apt-output', type=Path, default=Path('/tmp/slam-runtime-apt.txt'))
    parser.add_argument('--report', type=Path, default=Path(
        '/opt/lidar_slam/share/integration/runtime-libraries.json'))
    args = parser.parse_args()
    collector = load_collector(args.collector)
    if args.action == 'collect':
        collect(collector, args.install_root, args.apt_output, args.report)
    else:
        verify(collector, args.install_root, args.report)


if __name__ == '__main__':
    main()

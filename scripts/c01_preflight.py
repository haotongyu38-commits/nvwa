#!/usr/bin/env python3
"""Read-only C01 source-layout audit; does not start ROS or authorize motion."""
import argparse
from collections import Counter, defaultdict
from pathlib import Path
import re
import subprocess
import sys
import tempfile
import xml.etree.ElementTree as ET


def audit(root, tracked):
    paths = set(tracked)
    issues = []
    packages = defaultdict(list)
    manifests = sorted(p for p in paths if Path(p).name == 'package.xml')
    manifest_dirs = {Path(p).parent for p in manifests}
    for path in manifests:
        try:
            name = ET.parse(root / path).getroot().findtext('name', '').strip()
            if not name:
                raise ValueError('missing package name')
        except (ET.ParseError, OSError, ValueError) as exc:
            issues.append(f'INVALID_MANIFEST {path}: {exc}')
            continue
        packages[name].append(path)
        for parent in Path(path).parent.parents:
            if parent in manifest_dirs:
                issues.append(f'NESTED_PACKAGE {path} under {parent}/package.xml')
    for name, files in sorted(packages.items()):
        if len(files) > 1:
            issues.append(f'DUPLICATE_PACKAGE {name}: {", ".join(files)}')
    for name in ('nvwa_common', 'nvwa_interfaces'):
        if len(packages[name]) != 1:
            issues.append(f'CANONICAL_PACKAGE {name}: expected one, found {len(packages[name])}')
    prefix = 'nvwa_interfaces/'
    actual = {p[len(prefix):] for p in paths if p.startswith(prefix) and Path(p).suffix in ('.msg', '.srv', '.action')}
    cmake = root / prefix / 'CMakeLists.txt'
    try:
        content = '\n'.join(line.split('#', 1)[0] for line in cmake.read_text().splitlines())
        registered = re.findall(r'"((?:msg|srv|action)/[^"\n]+\.(?:msg|srv|action))"', content)
        for path in sorted(actual - set(registered)):
            issues.append(f'UNREGISTERED_INTERFACE {path}')
        for path in sorted(set(registered) - actual):
            issues.append(f'MISSING_INTERFACE {path}')
        for path, count in sorted(Counter(registered).items()):
            if count > 1:
                issues.append(f'DUPLICATE_INTERFACE {path}')
    except OSError as exc:
        issues.append(f'INTERFACE_CMAKE {exc}')
    return issues


def self_test():
    with tempfile.TemporaryDirectory() as directory:
        root = Path(directory)
        files = {
            'nvwa_common/package.xml': '<package><name>nvwa_common</name></package>',
            'nvwa_interfaces/package.xml': '<package><name>nvwa_interfaces</name></package>',
            'nvwa_interfaces/CMakeLists.txt': 'rosidl_generate_interfaces(${PROJECT_NAME} "msg/Example.msg")',
            'nvwa_interfaces/msg/Example.msg': 'bool valid',
        }
        def write(path, content):
            file = root / path
            file.parent.mkdir(parents=True, exist_ok=True)
            file.write_text(content)
        for path, content in files.items():
            write(path, content)
        assert audit(root, files) == []
        duplicate = 'nvwa_common/legacy/package.xml'
        write(duplicate, files['nvwa_common/package.xml'])
        result = audit(root, [*files, duplicate])
        assert any(x.startswith('DUPLICATE_PACKAGE') for x in result)
        assert any(x.startswith('NESTED_PACKAGE') for x in result)
        write('nvwa_interfaces/CMakeLists.txt', '"msg/Missing.msg" "msg/Missing.msg"')
        result = audit(root, files)
        for kind in ('UNREGISTERED_INTERFACE', 'MISSING_INTERFACE', 'DUPLICATE_INTERFACE'):
            assert any(x.startswith(kind) for x in result), result
    print('C01 self-test PASS: clean layout, nested/duplicate package, interface registration errors')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--root', type=Path, default=Path(__file__).resolve().parents[1])
    parser.add_argument('--self-test', action='store_true')
    args = parser.parse_args()
    if args.self_test:
        self_test()
        return 0
    root = args.root.resolve()
    status = subprocess.run(['git', '-C', str(root), 'ls-files', '-u'], check=True, capture_output=True)
    if status.stdout:
        print('FAIL: unresolved merge entries', file=sys.stderr)
        return 2
    result = subprocess.run(['git', '-C', str(root), 'ls-files', '-z'], check=True, capture_output=True)
    paths = [p for p in result.stdout.decode('utf-8', errors='surrogateescape').split('\0') if p]
    issues = audit(root, paths)
    for issue in issues:
        print(issue)
    print(f'C01 static layout: {"FAIL" if issues else "PASS"} ({len(issues)} findings); not a ROS or hardware acceptance test')
    return int(bool(issues))


if __name__ == '__main__':
    sys.exit(main())

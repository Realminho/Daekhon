"""Validate/rebuild this checkout's Windows venv using a working local Python.

No robot, SQL, package installer, or WebUI is started by this module.
An invalid environment is renamed inside the project; user data is untouched.
"""
from __future__ import annotations

import argparse
from datetime import datetime
import json
import os
from pathlib import Path
import subprocess
import sys

PROBE = ('import json,struct,sys;print(json.dumps(dict(prefix=sys.prefix,'
         'base_prefix=sys.base_prefix,base_executable=getattr(sys,"_base_executable",sys.executable),'
         'version=list(sys.version_info[:2]),bits=struct.calcsize("P")*8)))')


def _environment():
    env = os.environ.copy()
    for key in ('PYTHONHOME', 'PYTHONPATH', 'VIRTUAL_ENV'):
        env.pop(key, None)
    return env


def _probe(executable, *, runner=None):
    runner = subprocess.run if runner is None else runner
    executable = Path(executable)
    if not executable.is_file():
        return dict(valid=False, reason=f'Python executable missing: {executable}')
    try:
        result = runner([str(executable), '-I', '-c', PROBE], capture_output=True,
                        text=True, encoding='utf-8', errors='replace', timeout=8., env=_environment())
        if result.returncode != 0:
            return dict(valid=False, reason=f'Python probe exit {result.returncode}: '
                        + str(result.stderr or result.stdout or '').strip()[-1800:])
        info = json.loads(result.stdout.strip())
        if info['bits'] != 64 or not (3, 11) <= tuple(info['version']) <= (3, 14):
            return dict(valid=False, reason='Python 3.11..3.14 x64 is required')
        if not Path(info['base_executable']).is_file():
            return dict(valid=False, reason=f'Base Python missing: {info["base_executable"]}')
        return dict(valid=True, reason='Python executable works', **info)
    except (OSError, subprocess.TimeoutExpired, ValueError, KeyError, TypeError) as exc:
        return dict(valid=False, reason=f'{type(exc).__name__}: {exc}')


def probe_venv(repo_root, *, runner=None):
    repo = Path(repo_root).resolve()
    expected = repo / '.venv'
    result = _probe(expected / 'Scripts/python.exe', runner=runner)
    if result['valid']:
        if Path(result['prefix']).resolve() != expected.resolve():
            return dict(valid=False, reason='Python resolved to another environment; activation fallback is forbidden')
        if Path(result['base_prefix']).resolve() == expected.resolve():
            return dict(valid=False, reason='Expected an isolated project venv')
    return result


def ensure_venv(repo_root, *, base_python=None, runner=None):
    repo = Path(repo_root).resolve()
    venv = repo / '.venv'
    runner = subprocess.run if runner is None else runner
    status = probe_venv(repo, runner=runner)
    if status['valid']:
        return dict(status, changed=False, backup='')
    print('[RUNTIME] Invalid/missing .venv: ' + status['reason'], flush=True)
    base = Path(base_python or getattr(sys, '_base_executable', sys.executable)).resolve()
    base_status = _probe(base, runner=runner)
    if not base_status['valid']:
        raise RuntimeError('A working local base Python is required: ' + base_status['reason'])
    if base.is_relative_to(venv):
        raise RuntimeError('Cannot rebuild the environment using its own Python executable')
    backup = None
    if venv.exists() or venv.is_symlink():
        # Resolve and check both sides before moving a whole directory.
        if venv.resolve() != venv.absolute() or not venv.is_dir():
            raise RuntimeError('Refusing to move a linked/non-directory .venv; check the project path')
        if venv.parent.resolve() != repo:
            raise RuntimeError('Environment path escaped the project')
        stem = '.venv.invalid-' + datetime.now().strftime('%Y%m%d-%H%M%S')
        backup = repo / stem
        index = 1
        while backup.exists():
            backup = repo / f'{stem}-{index}'
            index += 1
        if backup.parent.resolve() != repo or backup.resolve().parent != repo:
            raise RuntimeError('Backup path escaped the project')
        venv.rename(backup)
        print(f'[RUNTIME] Previous environment preserved at: {backup}', flush=True)
    result = runner([str(base), '-I', '-m', 'venv', str(venv)], cwd=str(repo),
                    env=_environment(), capture_output=True, text=True,
                    encoding='utf-8', errors='replace', timeout=120.)
    if result.returncode != 0:
        raise RuntimeError(f'Venv creation failed ({result.returncode}): '
                           + str(result.stderr or result.stdout or '')[-2400:])
    created = probe_venv(repo, runner=runner)
    if not created['valid']:
        raise RuntimeError('Created .venv could not run: ' + created['reason'])
    return dict(created, changed=True, backup=str(backup or ''))


def main(argv=None):
    parser = argparse.ArgumentParser()
    parser.add_argument('--check', action='store_true')
    parser.add_argument('--repo-root', type=Path, default=Path(__file__).resolve().parent)
    args = parser.parse_args(argv)
    try:
        result = probe_venv(args.repo_root) if args.check else ensure_venv(args.repo_root)
        if not result['valid']:
            print('[RUNTIME ERROR] ' + result['reason'], file=sys.stderr)
            return 1
        print('[RUNTIME] Validated Python: ' + str(args.repo_root.resolve() / '.venv/Scripts/python.exe'))
        return 0
    except Exception as exc:
        print(f'[RUNTIME ERROR] {type(exc).__name__}: {exc}', file=sys.stderr)
        return 1


if __name__ == '__main__':
    raise SystemExit(main())

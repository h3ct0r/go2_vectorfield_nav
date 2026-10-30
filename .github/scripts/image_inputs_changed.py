#!/usr/bin/env python3
"""Print true if a commit range touches the image's inputs, else false (ci.yml).

The inputs are image.yml's push path filter, read from that file so the two lists cannot drift.
Without a usable range (a new branch, a force push) the answer is true: build rather than test
against a possibly stale image.

    .github/scripts/image_inputs_changed.py <base-sha> <head-sha>
"""

import fnmatch
import pathlib
import subprocess
import sys

import yaml

WORKFLOW = pathlib.Path(__file__).resolve().parents[1] / 'workflows' / 'image.yml'


def patterns():
    """Return image.yml's on.push.paths (PyYAML reads the key `on` as True)."""
    spec = yaml.safe_load(WORKFLOW.read_text())
    triggers = spec.get('on', spec.get(True))
    return triggers['push']['paths']


def changed(base, head):
    """Return the files changed between base and head, or None when the range is unusable."""
    if not base or set(base) == {'0'}:
        return None
    result = subprocess.run(['git', 'diff', '--name-only', base, head], capture_output=True, text=True)
    return result.stdout.split() if result.returncode == 0 else None


def main(argv):
    """Print the answer for argv's range."""
    if len(argv) != 3:
        sys.exit(__doc__)
    files = changed(argv[1], argv[2])
    hit = files is None or any(fnmatch.fnmatch(f, p) for f in files for p in patterns())
    print('true' if hit else 'false')


if __name__ == '__main__':
    main(sys.argv)

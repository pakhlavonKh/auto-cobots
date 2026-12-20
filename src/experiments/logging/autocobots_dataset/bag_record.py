"""Record a run bag (issue #57): `ros2 bag record` with the run topic profile, plus a sidecar.

  ros2 run autocobots_dataset bag_record --output data/rosbags/my_run --profile light \
      --meta scenario=crossing_person --meta localizer=slam_toolbox

- The bag (MCAP, zstd chunks, simulation-time stamps) goes to --output, which must not exist.
- `autocobots_run.json` is written into the bag directory as soon as it exists: profile,
  topics, git commit and the --meta key=value pairs (the launch arguments of the run).
- SIGINT / SIGTERM stop the recorder cleanly (metadata.yaml is written). If the recorder was
  killed before that, the bag is reindexed on exit so it still plays.
"""

from __future__ import annotations

import argparse
import datetime
import json
import os
import signal
import subprocess
import sys
import time
from typing import Dict, List, Optional, Sequence

from autocobots_dataset.bag_topics import PROFILES, SIDECAR, STORAGE, record_command


def parse_meta(items: Sequence[str]) -> Dict[str, str]:
    meta = {}
    for item in items:
        key, sep, value = item.partition('=')
        if not sep or not key.strip():
            raise ValueError(f'--meta expects key=value, got {item!r}')
        meta[key.strip()] = value.strip()
    return meta


def git_commit(repo_root: str) -> str:
    try:
        return subprocess.run(['git', '-C', repo_root, 'rev-parse', '--short', 'HEAD'],
                              capture_output=True, text=True, timeout=5).stdout.strip()
    except (OSError, subprocess.SubprocessError):
        return ''


def sidecar(profile: str, command: List[str], meta: Dict[str, str], commit: str,
            started: Optional[datetime.datetime] = None) -> Dict:
    topics = command[command.index('--topics') + 1:]
    out = {'format': 'autocobots_run/1', 'profile': profile, 'storage': STORAGE,
           'started': (started or datetime.datetime.now()).isoformat(timespec='seconds'),
           'git_commit': commit, 'topics': topics, 'run_info': dict(meta)}
    for k in ('demo', 'scenario', 'localizer', 'baseline'):
        if meta.get(k):
            out[k] = meta[k]
    return out


def _write_sidecar_when_ready(output: str, data: Dict, child: subprocess.Popen,
                              timeout_s: float = 30.0) -> bool:
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline and child.poll() is None:
        if os.path.isdir(output):
            path = os.path.join(output, SIDECAR)
            with open(path + '.tmp', 'w', encoding='utf-8') as fh:
                json.dump(data, fh, indent=2)
            os.replace(path + '.tmp', path)
            return True
        time.sleep(0.1)
    return False


def _reindex_if_needed(output: str) -> None:
    if not os.path.isdir(output) or os.path.isfile(os.path.join(output, 'metadata.yaml')):
        return
    print(f'[bag_record] metadata.yaml missing (recorder killed?); reindexing {output}',
          flush=True)
    subprocess.run(['ros2', 'bag', 'reindex', output, '-s', STORAGE], check=False)


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('--output', required=True, help='bag directory (must not exist)')
    parser.add_argument('--profile', default='light', choices=sorted(PROFILES))
    parser.add_argument('--topic', action='append', default=[], help='extra topic to record')
    parser.add_argument('--meta', action='append', default=[], help='key=value for the sidecar')
    parser.add_argument('--repo-root', default=os.getcwd())
    args = parser.parse_args(argv)

    output = os.path.abspath(args.output)
    if os.path.exists(output):
        print(f'[bag_record] {output} exists; choose a new --output', file=sys.stderr)
        return 2
    os.makedirs(os.path.dirname(output), exist_ok=True)
    meta = parse_meta(args.meta)
    cmd = record_command(output, args.profile, args.topic)
    data = sidecar(args.profile, cmd, meta, git_commit(args.repo_root))

    print(f'[bag_record] recording {len(data["topics"])} topics ({args.profile}) -> {output}',
          flush=True)
    child = subprocess.Popen(cmd)
    stopping = False

    def _stop(_signum, _frame):
        nonlocal stopping
        if not stopping and child.poll() is None:
            stopping = True
            child.send_signal(signal.SIGINT)   # rosbag2 finalizes the bag on SIGINT

    signal.signal(signal.SIGINT, _stop)
    signal.signal(signal.SIGTERM, _stop)
    if not _write_sidecar_when_ready(output, data, child):
        print('[bag_record] WARN: bag directory did not appear; no sidecar written',
              file=sys.stderr, flush=True)
    rc = child.wait()
    _reindex_if_needed(output)
    print(f'[bag_record] stopped (exit {rc}): {output}', flush=True)
    return 0 if stopping or rc == 0 else rc


if __name__ == '__main__':
    sys.exit(main())

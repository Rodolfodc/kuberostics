"""Run recording (008-R11): one directory per run under `rl/runs/` and a registry line in `rl/runs/index.csv`.

Toolbox (D-19): creates and fills files, never trains. Each run directory holds a copy of every config, the config
hash, the git sha and the package versions, the seeds, the TensorBoard logs, `episodes.csv`, `eval.csv`, the
checkpoints, the exported weights and `summary.json`. `rl/runs/` is gitignored: nothing here is committed.
"""
import csv
import hashlib
import json
import os
import platform
import shutil
import sys
import time
from datetime import datetime
from pathlib import Path
from typing import Dict, List, Optional

RL_DIR = Path(__file__).resolve().parents[1]
RUNS_DIR = Path(os.environ.get('RL_RUNS_DIR', RL_DIR / 'runs'))
INDEX_COLUMNS = ['run_id', 'date', 'status', 'name', 'algo', 'seed', 'config_hash', 'git_sha', 'git_dirty_files',
                 'steps', 'final_val_success', 'final_val_corner', 'final_val_leg', 'final_val_gap', 'final_val_wall',
                 'best_val_success', 'best_step', 'wall_time_s', 'steps_per_s']
CLASS_COLUMNS = {'corner': 'final_val_corner', 'leg': 'final_val_leg', 'gap': 'final_val_gap', 'wall': 'final_val_wall'}


def sha256_file(path) -> str:
    h = hashlib.sha256()
    with open(path, 'rb') as f:
        for chunk in iter(lambda: f.read(1 << 20), b''):
            h.update(chunk)
    return h.hexdigest()


def package_versions() -> Dict[str, str]:
    out = {'python': sys.version.split()[0], 'platform': platform.platform()}
    for mod in ('torch', 'stable_baselines3', 'gymnasium', 'numpy', 'yaml', 'tensorboard'):
        try:
            m = __import__(mod)
            out[mod] = getattr(m, '__version__', 'unknown')
        except ImportError:
            out[mod] = 'missing'
    return out


def git_info() -> Dict[str, str]:
    """The container has no git; `rl/run.sh` passes the commit and the number of modified files of rl/ and the shared modules."""
    return {'git_sha': os.environ.get('RL_GIT_SHA', 'unknown'),
            'git_dirty_files': os.environ.get('RL_GIT_DIRTY_FILES', 'unknown')}


def make_run_id(name: str, seed: int, config_hash: str, now: Optional[datetime] = None) -> str:
    now = now or datetime.now()
    return '%s_%s_s%d_%s' % (now.strftime('%Y%m%d-%H%M%S'), name, seed, config_hash[:6])


class RunDir:
    """The directory of one run and the files in it."""

    def __init__(self, run_id: str, runs_dir: Path = RUNS_DIR):
        self.run_id = run_id
        self.path = Path(runs_dir) / run_id
        self.path.mkdir(parents=True, exist_ok=False)
        for sub in ('tensorboard', 'checkpoints', 'configs'):
            (self.path / sub).mkdir()
        self._csv_files: Dict[str, object] = {}
        self.t0 = time.time()

    def copy_config(self, src: Path) -> None:
        shutil.copy(src, self.path / 'configs' / Path(src).name)

    def write_json(self, name: str, data: dict) -> None:
        with open(self.path / name, 'w') as f:
            json.dump(data, f, indent=2, sort_keys=True)

    def append_csv(self, name: str, columns: List[str], row: dict) -> None:
        p = self.path / name
        new = not p.exists()
        with open(p, 'a', newline='') as f:
            w = csv.DictWriter(f, fieldnames=columns, extrasaction='ignore')
            if new:
                w.writeheader()
            w.writerow(row)


def append_index(row: dict, runs_dir: Path = RUNS_DIR) -> None:
    """Appends one line to `runs/index.csv`, writing the header the first time."""
    p = Path(runs_dir) / 'index.csv'
    new = not p.exists()
    with open(p, 'a', newline='') as f:
        w = csv.DictWriter(f, fieldnames=INDEX_COLUMNS, extrasaction='ignore')
        if new:
            w.writeheader()
        w.writerow(row)


def read_index(runs_dir: Path = RUNS_DIR) -> List[dict]:
    p = Path(runs_dir) / 'index.csv'
    if not p.exists():
        return []
    with open(p, newline='') as f:
        return list(csv.DictReader(f))

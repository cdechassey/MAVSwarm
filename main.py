#!/usr/bin/env python3
"""Point d'entrée orchestrateur."""
import argparse
import os
import sys
from pathlib import Path

_root = Path(__file__).resolve().parent
_venv = _root / ".venv"
_venv_py = _venv / "bin" / "python"
if _venv_py.is_file() and Path(sys.prefix).resolve() != _venv.resolve():
    os.execv(_venv_py, [_venv_py, str(Path(__file__).resolve()), *sys.argv[1:]])

from fleet.orchestrator import load_config, run_server


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--mock", action="store_true", help="Sans SITL — UI et états simulés")
    p.add_argument("--dev", action="store_true", help="Mode dev (no-cache, revision HMR)")
    args = p.parse_args()
    run_server(load_config(), mock=args.mock, dev=args.dev)


if __name__ == "__main__":
    main()

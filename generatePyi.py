"""Generate stubs for the Python extensions in a build or SDK bin directory."""
import argparse
from importlib.machinery import EXTENSION_SUFFIXES
import os
from pathlib import Path
import subprocess
import sys


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("bin", type=Path)
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()
    directory = args.bin.resolve()
    env = os.environ.copy()
    env["PYTHONPATH"] = os.pathsep.join(filter(None, (str(directory), env.get("PYTHONPATH"))))
    modules = ["SLAM_LYJ_Py", "QT_LYJ_Py", "example_Py"]
    for name in modules:
        if not any((directory / (name + suffix)).is_file() for suffix in EXTENSION_SUFFIXES):
            if name == "SLAM_LYJ_Py":
                parser.error(f"No compatible {name} extension in {directory}")
            continue
        subprocess.run(
            [sys.executable, "-m", "pybind11_stubgen", name, "-o", str(args.output or directory)],
            env=env, check=True,
        )


if __name__ == "__main__":
    main()

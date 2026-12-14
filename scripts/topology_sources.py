"""Fetch pinned graph exploration sources and stage per-run compatibility copies."""

import argparse
import subprocess
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1] / ".deps/research"
SOURCES = {
    "ir2": (
        "IR2-Multi-Robot-RL-Exploration",
        "1ef6d224ae18503f4763c3cec20e05a737f95783",
    ),
    "ariadne": ("ARiADNE", "ea8bc6adb967dff29438dae3df089f4ec9b42920"),
    "large": (
        "large-scale-DRL-exploration",
        "94c7f375adfecf1a06f22b5a93344a5f7bb76cc1",
    ),
    "marvel": ("MARVEL", "318c2a6016d0f2d1dbb0dd08b3f8f8224b361e4c"),
}


def source(method, fetch=False):
    name, revision = SOURCES[method]
    path = ROOT / name
    if fetch and not (path / ".git").exists():
        path.mkdir(parents=True, exist_ok=True)
        subprocess.run(["git", "init", "-q", str(path)], check=True)
    if not (path / ".git").exists():
        raise RuntimeError("Run python3 scripts/topology_sources.py first")
    git = ["git", "-C", str(path)]
    if (
        fetch
        and subprocess.run(
            git + ["rev-parse", "--verify", "--quiet", "HEAD"],
            check=False,
            stdout=subprocess.DEVNULL,
        ).returncode
    ):
        subprocess.run(
            git
            + [
                "fetch",
                "--depth=1",
                f"https://github.com/marmotlab/{name}.git",
                revision,
            ],
            check=True,
        )
        subprocess.run(git + ["checkout", "--detach", "FETCH_HEAD"], check=True)
    if (
        subprocess.check_output(git + ["rev-parse", "HEAD"], text=True).strip()
        != revision
    ):
        raise RuntimeError(f"Unexpected revision in {path}, expected {revision}")
    subprocess.run(
        git
        + [
            "diff",
            "--exit-code",
            "HEAD",
            "--",
            "maps",
            "maps_medium",
            "DungeonMaps/train",
        ],
        check=True,
    )
    return path


def stage(method, out, difficulty="easy"):
    path = source(method)
    revision = SOURCES[method][1]
    folder = "maps_medium" if method == "marvel" else "maps"
    if method == "ir2":
        folder = f"DungeonMaps/train/{difficulty}"
    dest = out / "source"
    dest.mkdir()
    git = ["git", "-C", str(path)]
    for file in subprocess.check_output(
        git + ["ls-tree", "-r", "--name-only", revision], text=True
    ).splitlines():
        if not file.endswith(".py"):
            continue
        target = dest / file
        target.parent.mkdir(exist_ok=True, parents=True)
        target.write_bytes(
            subprocess.check_output(git + ["show", f"{revision}:{file}"])
        )
    base = dest / "utils" if method == "marvel" else dest
    patches = [
        ("sensor.py", "robot_belief.itemset((y, x), k)", "robot_belief[y, x] = k"),
        ("utils.py", "np.lib.pad", "np.pad"),
        ("env.py", "os.listdir(map_dir)", "sorted(os.listdir(map_dir))"),
    ]
    if method == "ir2":
        patches = [
            patches[0],
            ("env.py", "np.lib.pad", "np.pad"),
            (
                "parameter.py",
                'TRAIN_SET_NAME = "easy"',
                f'TRAIN_SET_NAME = "{difficulty}"',
            ),
        ]
    for file, old, new in patches:
        target = base / file
        code = target.read_text()
        if code.count(old) != 1:
            raise RuntimeError(f"Unexpected patch anchor in {target}: {old}")
        target.write_text(code.replace(old, new))
    maps = dest / folder
    maps.parent.mkdir(parents=True, exist_ok=True)
    names = subprocess.check_output(
        git + ["ls-tree", "--name-only", revision, folder + "/"], text=True
    ).splitlines()
    files = sorted((Path(n).name for n in names), reverse=method == "ir2")
    if not files or set(files) != {f.name for f in (path / folder).iterdir()}:
        raise RuntimeError(f"Unexpected maps in {path / folder}")
    maps.symlink_to(path / folder)
    return dest, files


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("methods", nargs="*")
    args = parser.parse_args()
    for method in args.methods or SOURCES:
        if method not in SOURCES:
            parser.error(f"Choose from {list(SOURCES)}")
        print(source(method, fetch=True))

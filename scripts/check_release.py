"""Check tracked release assets and bilingual documentation from repository root."""

import argparse
import re
import subprocess
from pathlib import Path


def git(*args):
    return subprocess.check_output(["git", *args], text=True).splitlines()


def check(files, changed):
    errors = []
    root = Path.cwd()
    for item in files:
        path = Path(item)
        if not path.is_file():
            errors.append(f"Missing file {item}")
            continue
        if (
            path.parts[0] in {".cpu", ".gpu", ".deps", ".rl", ".rt", "runs", "release"}
            or path.stat().st_size > 5 * 1024**2
            or path.suffix in {".so", ".a", ".bag", ".db3", ".pyc", ".pt", ".onnx"}
        ):
            errors.append(f"Generated or oversized asset {item}")
        if path.suffix == ".md":
            text = path.read_text()
            prose = re.sub(r"```.*?```", "", text, flags=re.DOTALL)
            if not re.search(r"[\u4e00-\u9fff]", prose) or not re.search(
                r"[A-Za-z]{3,}", prose
            ):
                errors.append(f"Missing language in {item}")
            for link in re.findall(r"\]\(([^)]+)\)", text):
                if link.startswith(("https://", "http://", "#")):
                    continue
                target = (path.parent / link.split("#")[0]).resolve()
                if not target.is_relative_to(root) or (
                    target.relative_to(root).as_posix() not in files
                    and not target.is_dir()
                ):
                    errors.append(f"Unpublished link {item} -> {link}")
        if path.name in {"rviz.lock", "jazzy.lock", "ros2plan.lock", "noetic.lock"}:
            lines = path.read_text().splitlines()
            if (
                lines[:1] != ["@EXPLICIT"]
                or len(lines) < 2
                or any(
                    not re.fullmatch(
                        r"https://conda\.anaconda\.org/[^#]+#[0-9a-f]{64}", line
                    )
                    for line in lines[1:]
                )
            ):
                errors.append(f"Invalid lock {item}")
    if (
        any(
            p.startswith(("scripts/", "examples/", "config/", "integrations/ros2/"))
            or p.endswith(".lock")
            for p in changed
        )
        and "docs/SOP.md" not in changed
    ):
        errors.append(
            "Update docs/SOP.md with the workflow or record why the procedure is unchanged"
        )
    return errors


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--base", help="Compare operational changes and SOP against a base commit"
    )
    args = parser.parse_args()
    errors = check(
        set(git("ls-files")), git("diff", "--name-only", args.base) if args.base else []
    )
    if errors:
        raise SystemExit("\n".join(errors))
    print("Release checks passed / 发布检查通过")

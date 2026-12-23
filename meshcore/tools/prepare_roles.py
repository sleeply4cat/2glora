"""Apply reviewed patches in a temporary tree, never in the upstream checkout."""
from pathlib import Path
import argparse
import shutil
import subprocess
import tempfile

PORT = Path(__file__).resolve().parents[1]


def check_revision(source):
    entry = subprocess.check_output(
        ["git", "ls-files", "--stage", "--", "upstream"], cwd=PORT, text=True
    ).split()
    if len(entry) != 4 or entry[0] != "160000" or entry[2] != "0":
        raise SystemExit("Missing or conflicted meshcore/upstream gitlink")
    revision = entry[1]
    if not (Path(source) / ".git").exists():
        raise SystemExit("Run meshcore/tools/bootstrap.sh to initialize MeshCore")
    head = subprocess.check_output(["git", "rev-parse", "HEAD"], cwd=source, text=True).strip()
    if head != revision or subprocess.run(["git", "diff", "--quiet", "HEAD", "--"], cwd=source).returncode:
        raise SystemExit(f"Expected clean MeshCore {revision}. See meshcore/tools/bootstrap.sh")


def prepare(source, output, esp8266, sources=(), *, s3=False):
    check_revision(source)
    patches = [PORT / "patches/roles.patch"]
    if s3:
        patches.append(PORT / "patches/s3_schedule.patch")
    if esp8266:
        patches.append(PORT / "patches/esp8266.patch")
    with tempfile.TemporaryDirectory() as tmp:
        stage = Path(tmp)
        for patch in patches:
            for line in patch.read_text().splitlines():
                if line.startswith("--- a/"):
                    path = Path(line[6:])
                    if path.is_absolute() or ".." in path.parts:
                        raise ValueError(path)
                    dest = stage / path
                    if not dest.exists():
                        dest.parent.mkdir(parents=True, exist_ok=True)
                        shutil.copyfile(source / path, dest)
            subprocess.run(["git", "apply", "--whitespace=nowarn", patch], cwd=stage, check=True)
        # Rebuild the selected role with its own headers and the upstream layout.
        if sources:
            folders = {Path(name).parent for name in sources} | {Path("src/helpers/sensors")}
            paths = set(map(Path, sources))
            for folder in folders:
                paths.update(p.relative_to(source) for p in (source / folder).glob("*.h"))
            for path in paths:
                if path.is_absolute() or ".." in path.parts:
                    raise ValueError(path)
                if not (stage / path).exists():
                    (stage / path).parent.mkdir(parents=True, exist_ok=True)
                    shutil.copyfile(source / path, stage / path)
        for src in stage.rglob("*"):
            if src.is_file():
                dest = output / src.relative_to(stage)
                dest.parent.mkdir(parents=True, exist_ok=True)
                if not dest.exists() or src.read_bytes() != dest.read_bytes():
                    shutil.copyfile(src, dest)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", type=Path)
    parser.add_argument("output", type=Path)
    target = parser.add_mutually_exclusive_group()
    target.add_argument("--esp8266", action="store_true")
    target.add_argument("--s3", action="store_true")
    parser.add_argument("--sources", nargs="+", default=[])
    args = parser.parse_args()
    prepare(args.source, args.output, args.esp8266, args.sources, s3=args.s3)

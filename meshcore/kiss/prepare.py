"""Apply the device overlay to the same pinned checkout as the two MeshCore roles."""
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile

here = Path(__file__).resolve().parent
sys.path.insert(0, str(here.parent / "tools"))
from prepare_roles import check_revision

upstream = here.parent / "upstream"
out = Path(sys.argv[1]).resolve()
out.mkdir(parents=True, exist_ok=True)
check_revision(upstream)
with tempfile.TemporaryDirectory() as tmp:
    stage = Path(tmp)
    for name in ('KissModem.cpp', 'KissModem.h'):
        shutil.copyfile(upstream/'examples/kiss_modem'/name, stage/name)
    subprocess.run(['patch','--batch','--fuzz=0','-p0','-i',here.parent/'patches/kiss.patch'], cwd=stage, check=True)
    for name in ('Identity.cpp','Utils.cpp'):
        shutil.copyfile(upstream/'src'/name, stage/name)
    for src in (upstream/'lib/ed25519').iterdir():
        if src.suffix in ('.c','.h') and src.name not in ('add_scalar.c','seed.c'):
            shutil.copyfile(src, stage/src.name)
    if '--esp8266' in sys.argv:
        subprocess.run(["git", "apply", "-p0", here.parent / "patches/esp8266-flash.patch"],
                       cwd=stage, check=True)
    for src in stage.iterdir():
        dest = out/src.name
        if not dest.exists() or src.read_bytes() != dest.read_bytes():
            shutil.copyfile(src,dest)

"""PlatformIO can reuse the IDF CMake cache without evaluating CMAKE_CONFIGURE_DEPENDS."""

import subprocess
import sys
from pathlib import Path

Import("env")  # provided by PlatformIO's SCons runtime

# ESP-IDF also resolves SDKCONFIG in its bootloader subproject. A relative
# path there silently picks up different defaults, including USB boot logs.
root = Path(env.subst("$PROJECT_DIR"))
env.BoardConfig().update("build.esp-idf.sdkconfig_path", str(root / "sdkconfig.mc"))

if env.subst("$PIOENV") in {"mc-companion", "mc-repeater"}:
    overlay = Path(env.subst("$BUILD_DIR")) / "esp-idf/main/meshcore"
    subprocess.run([sys.executable, root / "tools/prepare_roles.py", root / "upstream", overlay],
                   check=True)

if env.subst("$PIOENV") == "mc-kiss":
    overlay = Path(env.subst("$BUILD_DIR")) / "esp-idf/main/kiss"
    subprocess.run([sys.executable, root / "kiss/prepare.py", overlay], check=True)

"""PlatformIO can reuse the IDF CMake cache without evaluating CMAKE_CONFIGURE_DEPENDS."""

import subprocess
import sys
from pathlib import Path

Import("env")  # provided by PlatformIO's SCons runtime

# ESP-IDF also resolves SDKCONFIG in its bootloader subproject. A relative
# path there silently picks up different defaults, including USB boot logs.
root = Path(env.subst("$PROJECT_DIR"))
name = env.subst("$PIOENV")
config = "sdkconfig.mc-c3" if name.startswith("c3-") else "sdkconfig.mc"
if name.startswith(("air14-", "mc-")):
    config = "sdkconfig.mc-air14"
env.BoardConfig().update("build.esp-idf.sdkconfig_path", str(root / config))

if name.endswith(("-companion", "-repeater")):
    overlay = Path(env.subst("$BUILD_DIR")) / "esp-idf/main/meshcore"
    subprocess.run([sys.executable, root / "tools/prepare_roles.py", root / "upstream", overlay],
                   check=True)

if name.endswith("-kiss"):
    overlay = Path(env.subst("$BUILD_DIR")) / "esp-idf/main/kiss"
    subprocess.run([sys.executable, root / "kiss/prepare.py", overlay], check=True)

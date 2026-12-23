from pathlib import Path
import subprocess
import sys

Import("env")
variant = Path(env.subst("$PROJECT_DIR")).resolve()
mc = variant.parents[1]
kiss = mc / "kiss"
lib = mc / "deps/Crypto"
overlay = Path(env.subst("$BUILD_DIR")).resolve() / "meshcore"
subprocess.run([sys.executable, kiss / "prepare.py", overlay, "--esp8266"], check=True)
env.Append(LINKFLAGS=["-Wl,-Map,$BUILD_DIR/kiss.map"],
           CPPPATH=list(map(str, [variant, kiss / "compat", overlay, mc / "upstream/src", lib])))
# The ESP8266 linker script selects *.cpp.o and *.c.o for flash.
suffix = env["OBJSUFFIX"]
env.Replace(OBJSUFFIX=".cpp.o")
env.BuildSources("$BUILD_DIR/clock", str(mc.parent / "core/lora"), src_filter=["+<freqcal.c>"])
units = "BigNumberUtil Crypto Curve25519 Ed25519 Hash SHA512 SHA256 AES128 AESCommon BlockCipher Cipher"
env.BuildSources("$BUILD_DIR/crypto", str(lib), src_filter=["+<%s.cpp>" % f for f in units.split()])
filters = ["+<*.c>", "+<*.cpp>", "-<verify.c>"]
if env["PIOENV"].startswith("mc-"):
    filters.append("-<KissModem.cpp>")
    companion = env["PIOENV"] == "mc-companion"
    role = "examples/" + ("companion_radio" if companion else "simple_repeater")
    stage = overlay.parent / "roles"
    upstream = mc / "upstream"
    helpers = """AdvertDataHelpers BaseChatMesh ClientACL CommonGpsPrefs ConfigSerializer
        DynamicConfigSerializer IdentityStore RegionMap StaticPoolPacketManager TransportKeyStore TxtDataHelpers"""
    sources = ["src/Mesh.cpp", "src/Dispatcher.cpp", "src/Packet.cpp", role + "/MyMesh.cpp"]
    sources += ["src/helpers/" + f + ".cpp" for f in helpers.split() + ["CommonCLI", "CommonRadioPrefs"]]
    if companion:
        sources.append(role + "/DataStore.cpp")
    subprocess.run([sys.executable, mc / "tools/prepare_roles.py", upstream, stage,
                    "--esp8266", "--sources", *sources], check=True)
    for name in ["RTClib.h", "CayenneLPP.h"]:
        (stage/name).write_bytes((mc/"compat"/name).read_bytes())
    env.Prepend(CPPPATH=list(map(str, [stage, stage/role, stage/"src", stage/"src/helpers", variant, Path(env.PioPlatform().get_package_dir("framework-arduinoespressif8266"))/"libraries/LittleFS/src"])))
    env.Append(CPPDEFINES=dict(LORA_FREQ=2447.0, LORA_BW=125.0, LORA_SF=7, LORA_CR=5,
        LORA_TX_POWER=0, MAX_LORA_TX_POWER=12, MAX_GROUP_CHANNELS=8, MAX_CONTACTS=10, MAX_CONNECTIONS=4,
        MAX_NEIGHBOURS=12, MAX_CLIENTS=6, MAX_REGION_ENTRIES=8, OFFLINE_QUEUE_SIZE=3, MESH_PACKET_LOGGING=0))
    env.BuildSources("$BUILD_DIR/roleobj", str(stage), src_filter=["+<%s>" % f for f in sources])
else:
    env.BuildSources("$BUILD_DIR/kiss", str(kiss), src_filter=["+<adapter.cpp>"])
env.BuildSources("$BUILD_DIR/mc", str(overlay), src_filter=filters)
env.Replace(OBJSUFFIX=suffix)

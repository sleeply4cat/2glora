# Build from source

Use Linux, Git, GNU patch, Bash and Python 3.13 with venv. Run these commands in the repository root. PlatformIO downloads the board packages on the first build. The ESP32-S3 and ESP32-C3 builds use a separate PlatformIO installation directory.

```sh
python3.13 -m venv .venv
.venv/bin/python -m pip install -r requirements.txt
bash meshcore/tools/bootstrap.sh
meshcore/pio.sh run -e mc-companion -e mc-repeater -e mc-kiss
meshcore/pio.sh run -e c3-companion -e c3-repeater -e c3-kiss
.venv/bin/pio run -d meshcore/variants/2glora_8266 -e mc-companion -e mc-repeater -e kiss-iq
```

The bootstrap script initializes the pinned MeshCore submodule and installs Crypto 0.4.0. Patches are applied to build copies. To restore the pinned upstream version after updating the parent checkout, run `git submodule update --init -- meshcore/upstream` with a clean submodule.

CI also checks two development targets without publishing them. The ESP32-S3 SDK firmware uses its own command protocol and partition layout. The ESP8266 relay forwards raw packets under serial control. Neither runs MeshCore.

```sh
core/esp32s3/pio.sh run -e esp32-s3
.venv/bin/pio run -d core/esp8266/modem -e relay
```

Images are written under the corresponding project's `.pio/build/<environment>/`. On ESP32-S3 and ESP32-C3, the application image requires the matching bootloader and partition table. Use PlatformIO's upload target with the appropriate project, environment and explicit serial port. Building alone does not flash a board.

## Checks and packaging

After bootstrap, run `tests/check.sh` with a host C/C++ compiler to verify airtime, apply the patches for the supported boards and run the upstream KISS tests before and after patching. For the ESP32-S3 receiver, run the [AIR14 regression and length sweeps](core/esp32s3/AIR14.md#release-matrix) with GCC and Python 3. The [receiver measurements](core/esp32s3/RESULTS.md) separate host decoding tests from radio and processor measurements.

To package all nine board and role combinations after building them, use the same script as CI.

```sh
.venv/bin/python -m pip install esptool==5.7.0
for board in s3 c3 esp8266; do
    for role in companion repeater kiss; do
        meshcore/tools/images.sh "$board" "$role" build/images
    done
done
meshcore/tools/images.sh verify build/images
```

### ESP32-S3 first boot

Check each packaged role on a dedicated S3 with 2 MiB quad PSRAM. A full erase destroys the identity and settings. Start each test with erased flash and install the matching merged image at 0x0. Run the following command with the role name and USB port, then reset the board and run it again.

```sh
.venv/bin/python tests/s3_role_boot.py companion /dev/ttyACM0
```

Use `repeater` or `kiss` for the other roles. The probe allows 15 seconds for storage initialization and checks the application protocol. USB enumeration alone cannot confirm that AIR14 initialized.

### ESP32-S3 radio exchange

Connect a second S3 running the packaged KISS image. After the first-boot check, test the role on the first board against the second one. Use dedicated bench boards. The commands set the radio profile on both boards and leave them at 2447 MHz, 125 kHz, SF7, CR 4/5 after a successful run. Companion saves radio settings.

```sh
.venv/bin/python tests/s3_exchange.py companion /dev/ttyACM0 /dev/ttyACM1 47 123 173
.venv/bin/python tests/s3_exchange.py kiss /dev/ttyACM0 /dev/ttyACM1 47 161 255
.venv/bin/python tests/s3_exchange.py repeater /dev/ttyACM0 /dev/ttyACM1 47 161 250
```

Each command exercises all 36 SF/BW/CR combinations at a common nominal frequency. KISS checks the entire PHY payload and metadata in both directions. Companion checks the USB raw log, received payload and outbound data. Its 176-byte USB frame leaves room for a 173-byte radio packet in the raw log. Repeater checks a tagged Discovery response and direct forwarding with one hop removed. The 250-byte direct packet uses 64 bytes of path and 184 bytes of payload.

For a controlled test with the C3 raw console as the second device, append `--c3-test-hz HZ` with the chosen fixed test frequency in Hz. This option does not use received packets to change any setting. Keep compensated tests separate from ordinary release results. KISS defaults to 18 dBm. Append `--kiss-power 7` to select 7 dBm on every KISS endpoint, including during profile reset. Companion and Repeater retain their configured power. The C3 raw test console uses 7 dBm. It returns the console to 2447 MHz, 125 kHz, SF7, CR 4/5 on exit.

### Companion band edges after calibration

Use a dedicated Companion with a successful automatic LTE calibration on this boot. Check the status with `get freqcal.auto`. The test applies both nominal endpoints, checks that a request 1 kHz outside each endpoint is rejected without changing the active profile, and restores the original profile. It does not request packet transmission.

```sh
.venv/bin/python tests/companion_limits.py /dev/ttyACM0
.venv/bin/python tests/companion_limits.py --ch340 /dev/ttyUSB0
```

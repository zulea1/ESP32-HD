# Copyright (C) 2026 Henzulea Daniel email: <zulea1@gmail.com>. SPDX-License-Identifier: GPL-3.0-or-later (see LICENSE).
#
# Custom PlatformIO target for [env:flash_full]: erase the ENTIRE ESP32 flash chip, build
# BOTH firmwares fresh (the safe-boot/recovery image and the main diagnostic app), then write
# bootloader + partition table + boot_app0 + the safe-boot firmware (factory slot) + the main
# app (ota_0 slot) all in one command.
#
# This is for a brand-new/blank board, or to force a totally clean re-flash. It is NOT the
# same as a normal `pio run -e esp32_hd -t upload`:
#   - it fully erases the chip first (esptool erase_flash) - this WIPES NVS too, so all saved
#     settings (Wi-Fi SSID/password, CAN bitrate, etc.) are reset to firmware defaults.
#   - it ALSO flashes the safe-boot/recovery firmware into the factory slot (0x10000), which a
#     normal `-t upload` of esp32_hd never touches.
#
# Usage:
#     pio run -e flash_full -t fullflash
#     pio run -e flash_full -t fullflash --upload-port /dev/ttyUSB0   (if autodetection fails)
#
# What gets written, and where (see partitions_4mb.csv for the layout):
#     0x1000    bootloader.bin    (from the esp32_hd build - shared by both firmwares)
#     0x8000    partitions.bin    (partition table, from partitions_4mb.csv)
#     0xe000    boot_app0.bin     (selects the ota_0 slot as bootable on first boot - a static
#                                  resource from the framework-arduinoespressif32 package, NOT
#                                  something the project itself builds)
#     0xE0000   firmware.bin      (main diagnostic app, esp32_hd build -> ota_0 partition)
#     0x10000   firmware.bin      (safe-boot/recovery app, safeboot_hd build -> factory partition)
#
# If this custom target ever fails to run on your PlatformIO Core version, the same result can
# always be reproduced by hand - see the "MANUAL EQUIVALENT" block at the bottom of this file.

Import("env")
import os
import re
import subprocess
import sys


def full_flash(source, target, env):
    project_dir = env.subst("$PROJECT_DIR")
    port = env.subst("$UPLOAD_PORT") or ""
    speed = env.subst("$UPLOAD_SPEED") or "921600"
    python = sys.executable
    port_args = ["--port", port] if port else []

    def run(cmd):
        print("[flash_full] $ " + " ".join(str(c) for c in cmd))
        subprocess.check_call(cmd, cwd=project_dir)

    # 1) Build BOTH firmware images fresh (each env's own pre-build hook, include paths and
    #    source filters apply normally - this is a plain `pio run` per environment).
    #    The safe-boot image is taken from prebuilt_firmware/safeboot_hd_v<ver>b<safeboot build>.bin
    #    when that file exists for the SAFEBOOT_BUILD_NUM_STR currently in config.h, so the slow
    #    safeboot_hd source build (and the framework swap it forces on the next esp32_hd build) is
    #    skipped. The file is refreshed by save_safeboot_prebuilt.py on every successful
    #    `pio run -e safeboot_hd`. Set the environment variable HD_REBUILD_SAFEBOOT=1 to force a
    #    fresh safeboot_hd build here regardless.
    build_main = os.path.join(project_dir, ".pio", "build", "esp32_hd")
    build_safe = os.path.join(project_dir, ".pio", "build", "safeboot_hd")

    def config_define(name):
        with open(os.path.join(project_dir, "src", "common", "config.h"), encoding="utf-8") as config_file:
            match = re.search(r'#define\s+%s\s+"([^"]+)"' % name, config_file.read())
        return match.group(1) if match else ""

    prebuilt_safe = os.path.join(project_dir, "prebuilt_firmware", "safeboot_hd_v%sb%s.bin" % (
        config_define("FIRMWARE_VERSION_STR"), config_define("SAFEBOOT_BUILD_NUM_STR")))
    force_safeboot_build = os.environ.get("HD_REBUILD_SAFEBOOT", "") == "1"

    if os.path.isfile(prebuilt_safe) and not force_safeboot_build:
        safeboot_image = prebuilt_safe
        print("[flash_full] Using prebuilt safe-boot image: " + prebuilt_safe)
    else:
        # Build safeboot_hd FIRST: it replaces the shared framework libraries with its own trimmed
        # build, and the esp32_hd build that follows restores the stock ones.
        run([python, "-m", "platformio", "run", "-e", "safeboot_hd"])
        safeboot_image = os.path.join(build_safe, "firmware.bin")
    run([python, "-m", "platformio", "run", "-e", "esp32_hd"])

    # boot_app0.bin is NOT a per-project build artifact - PlatformIO never copies it into
    # .pio/build/<env>/ for a plain `pio run` (only esp32_create_combined_bin reads it, straight
    # from the framework package, to build firmware.factory.bin). It is a static resource that
    # ships inside the framework-arduinoespressif32 package itself, so it has to be located
    # there instead - this previously pointed at a .pio/build/esp32_hd/boot_app0.bin that never
    # existed, which is exactly the "No such file or directory" failure a real hardware flash hit.
    platform = env.PioPlatform()
    boot_app0 = os.path.join(
        platform.get_package_dir("framework-arduinoespressif32"),
        "tools", "partitions", "boot_app0.bin")

    # 2) Fully erase the chip. This wipes NVS (saved settings) too - that is intentional for a
    #    clean/first flash, not a side effect to work around.
    run([python, "-m", "esptool", "--chip", "esp32"] + port_args + ["erase_flash"])

    # 3) Write everything: bootloader + partition table + boot_app0 (shared layout, built once
    #    from the esp32_hd env since both environments use the same board/partitions_4mb.csv),
    #    the main app at ota_0, and the safe-boot firmware at the factory slot. The five
    #    regions never overlap, so write order does not matter.
    run([python, "-m", "esptool", "--chip", "esp32"] + port_args + ["--baud", speed, "write_flash",
         "0x1000",   os.path.join(build_main, "bootloader.bin"),
         "0x8000",   os.path.join(build_main, "partitions.bin"),
         "0xe000",   boot_app0,
         "0xE0000",  os.path.join(build_main, "firmware.bin"),
         "0x10000",  safeboot_image])

    print("[flash_full] Done: chip erased; bootloader + partition table + boot_app0 written; "
          "safe-boot firmware in the factory slot (0x10000); main app in ota_0 (0xE0000).")


env.AddCustomTarget(
    name="fullflash",
    dependencies=None,
    actions=[full_flash],
    title="Full erase + flash everything",
    description="Erase the whole chip, build both firmwares, and write bootloader+partitions+safeboot+app",
)

# -----------------------------------------------------------------------------------------
# MANUAL EQUIVALENT (run these yourself if the custom target above does not work for you):
#
#   pio run -e esp32_hd
#   (only if prebuilt_firmware/safeboot_hd_v<ver>b<nn>.bin is missing/outdated: pio run -e safeboot_hd,
#    then use .pio/build/safeboot_hd/firmware.bin for 0x10000 below)
#   python -m esptool --chip esp32 --port <PORT> erase_flash
#   python -m esptool --chip esp32 --port <PORT> --baud 921600 write_flash ^
#       0x1000   .pio/build/esp32_hd/bootloader.bin ^
#       0x8000   .pio/build/esp32_hd/partitions.bin ^
#       0xe000   %USERPROFILE%\.platformio\packages\framework-arduinoespressif32\tools\partitions\boot_app0.bin ^
#       0xE0000  .pio/build/esp32_hd/firmware.bin ^
#       0x10000  prebuilt_firmware/safeboot_hd_v<ver>b<nn>.bin
#
# (use \ instead of ^ as the line-continuation character on macOS/Linux; on Linux/macOS the
#  boot_app0.bin path above is ~/.platformio/packages/framework-arduinoespressif32/tools/partitions/boot_app0.bin)
# -----------------------------------------------------------------------------------------

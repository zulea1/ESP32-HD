# Copyright (C) 2026 Henzulea Daniel email: <zulea1@gmail.com>. SPDX-License-Identifier: GPL-3.0-or-later (see LICENSE).
#
# Post-build script for [env:safeboot_hd] only.
#
# Building safeboot_hd is slow: its custom_sdkconfig makes the platform compile the ESP-IDF
# libraries from source and swap them into the shared Arduino framework package, and the next
# esp32_hd build then has to reinstall the stock framework again. The safe-boot firmware itself
# changes very rarely, so after every successful safeboot_hd build this script keeps a copy of the
# image in prebuilt_firmware/safeboot_hd_v<version>b<safeboot build>.bin. flash_full.py flashes
# that copy instead of rebuilding safeboot_hd, so the slow build is needed only when the safe-boot
# sources change (bump SAFEBOOT_BUILD_NUM_STR in src/common/config.h, then build safeboot_hd once).

import os
import re
import shutil

Import("env")  # noqa: F821  (provided by SCons)


def read_define(config_text, name):
    match = re.search(r'#define\s+%s\s+"([^"]+)"' % name, config_text)
    return match.group(1) if match else None


def save_prebuilt(source, target, env):
    project_dir = env.subst("$PROJECT_DIR")
    with open(os.path.join(project_dir, "src", "common", "config.h"), encoding="utf-8") as config_file:
        config_text = config_file.read()
    version = read_define(config_text, "FIRMWARE_VERSION_STR")
    safeboot_build = read_define(config_text, "SAFEBOOT_BUILD_NUM_STR")
    if not version or not safeboot_build:
        print("[save_safeboot_prebuilt] version defines not found in config.h - prebuilt copy skipped")
        return
    prebuilt_dir = os.path.join(project_dir, "prebuilt_firmware")
    os.makedirs(prebuilt_dir, exist_ok=True)
    destination = os.path.join(prebuilt_dir, "safeboot_hd_v%sb%s.bin" % (version, safeboot_build))
    shutil.copyfile(str(target[0]), destination)
    print("[save_safeboot_prebuilt] saved %s" % destination)


env.AddPostAction("$BUILD_DIR/${PROGNAME}.bin", save_prebuilt)  # noqa: F821

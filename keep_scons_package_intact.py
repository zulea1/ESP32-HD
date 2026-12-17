# Pre-build script (all environments).
#
# Problem it fixes (pioarduino platform 55.03.39 + current PlatformIO Core):
#   PlatformIO Core installs tool-scons 4.11.1 (package.json version 4.41101.0), but the
#   platform's platform.json pins tool-scons "package-version" 4.40801.0. When an env uses
#   custom_sdkconfig (here: [env:safeboot_hd], which rebuilds the Arduino-ESP32 core from
#   ESP-IDF source) the platform adds ESP-IDF and checks tool-scons; on the version mismatch
#   it DELETES ~/.platformio/packages/tool-scons - also inside the SCons process that is
#   running from it. That process then fails at link time with
#   "ModuleNotFoundError: No module named 'SCons.Tool.FortranCommon'".
#   (This is why `pio run -e safeboot_hd` failed on Windows with the tool-scons folder gone,
#   while `pio run -e esp32_hd` - which has no custom_sdkconfig - was unaffected.)
#
# Fix:
#   1. If tool-scons was already deleted in this run, unpack it again right away from
#      PlatformIO's own download cache, so the running build finds its modules.
#   2. Make tool-scons/package.json report the version the platform expects, so the platform
#      never sees a mismatch again and stops deleting the package. The SCons code (4.11.1,
#      the version PlatformIO Core needs) is left as it is.

import hashlib
import json
import os
import tarfile

Import("env")  # noqa: F821  (provided by SCons)

CORE_SCONS_ARCHIVE_URL = (
    "https://github.com/pioarduino/scons/releases/download/4.11.1/scons-local-4.11.1.tar.gz"
)
CORE_SCONS_PACKAGE_VERSION = "4.41101.0"


def read_platform_required_scons_version():
    platform_directory = env.PioPlatform().get_dir()  # noqa: F821
    try:
        with open(os.path.join(platform_directory, "platform.json"), encoding="utf-8") as platform_file:
            return json.load(platform_file)["packages"]["tool-scons"]["package-version"]
    except (OSError, KeyError, ValueError):
        return None


def core_scons_archive_url():
    try:
        from platformio.dependencies import get_core_dependencies
        return get_core_dependencies().get("tool-scons", CORE_SCONS_ARCHIVE_URL)
    except Exception:
        return CORE_SCONS_ARCHIVE_URL


def cached_download_path(archive_url):
    # Same file naming PlatformIO uses for ~/.platformio/.cache/downloads
    core_directory = env.subst("$PROJECT_CORE_DIR")  # noqa: F821
    digest = hashlib.sha1()
    for part in (archive_url, ""):
        digest.update(part.encode("utf-8"))
    return os.path.join(core_directory, ".cache", "downloads", digest.hexdigest())


def scons_package_is_complete(scons_package_directory):
    if not os.path.isfile(os.path.join(scons_package_directory, "scons.py")):
        return False
    for entry in os.listdir(scons_package_directory):
        if entry.startswith("scons-local-") and os.path.isfile(
                os.path.join(scons_package_directory, entry, "SCons", "Tool", "FortranCommon.py")):
            return True
    return False


def restore_scons_package(scons_package_directory, archive_url):
    archive_path = cached_download_path(archive_url)
    if not os.path.isfile(archive_path):
        print("keep_scons_package_intact: tool-scons is missing and %s is not in the download "
              "cache - run the build once more." % archive_url)
        return False
    os.makedirs(scons_package_directory, exist_ok=True)
    with tarfile.open(archive_path, "r:gz") as archive:
        archive.extractall(scons_package_directory)
    with open(os.path.join(scons_package_directory, ".piopm"), "w", encoding="utf-8") as metadata_file:
        json.dump({"type": "tool", "name": "tool-scons", "version": CORE_SCONS_PACKAGE_VERSION,
                   "spec": {"owner": None, "id": None, "name": "tool-scons",
                            "requirements": None, "uri": archive_url}}, metadata_file)
    print("keep_scons_package_intact: tool-scons was deleted by the platform - restored from cache")
    return True


def align_scons_package_version(scons_package_directory, required_version):
    manifest_path = os.path.join(scons_package_directory, "package.json")
    try:
        with open(manifest_path, encoding="utf-8") as manifest_file:
            manifest = json.load(manifest_file)
    except (OSError, ValueError):
        manifest = {"name": "tool-scons", "description": "SCons software construction tool"}
    if manifest.get("version") == required_version:
        return
    manifest["version"] = required_version
    with open(manifest_path, "w", encoding="utf-8") as manifest_file:
        json.dump(manifest, manifest_file, indent=2)
    print("keep_scons_package_intact: tool-scons package.json version set to %s" % required_version)


def keep_scons_package_intact():
    required_version = read_platform_required_scons_version()
    if not required_version:
        return
    scons_package_directory = os.path.join(env.subst("$PROJECT_PACKAGES_DIR"), "tool-scons")  # noqa: F821
    if not scons_package_is_complete(scons_package_directory):
        if not restore_scons_package(scons_package_directory, core_scons_archive_url()):
            return
    align_scons_package_version(scons_package_directory, required_version)


keep_scons_package_intact()

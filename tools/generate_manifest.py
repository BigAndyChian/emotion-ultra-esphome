#!/usr/bin/env python3
"""Build eMotion Ultra firmware locally and package firmware/manifest.json + .bin."""

import argparse
import datetime
import hashlib
import json
import os
import shlex
import shutil
import subprocess
import sys

ROOT_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
DEFAULT_BUILD_DIR = os.path.join(ROOT_DIR, "build")
DEFAULT_OUTPUT_DIR = os.path.join(ROOT_DIR, "firmware")
DEFAULT_RELEASE_URL = "https://github.com/BigAndyChian/emotion-ultra-esphome/releases"
BIN_FILENAME = "emotion_ultra_esphome.bin"


def get_default_version() -> str:
    now = datetime.datetime.now()
    return f"v{now.strftime('%Y.%m.%d.%H%M')}"


def find_idf_export() -> str | None:
    candidates = []
    if env_idf := os.environ.get("IDF_PATH"):
        candidates.append(os.path.join(env_idf, "export.sh"))
    candidates.extend([
        os.path.expanduser("~/dev/esp-idf/export.sh"),
        os.path.expanduser("~/esp/esp-idf/export.sh"),
    ])
    for path in candidates:
        if os.path.isfile(path):
            return path
    return None


def clean_stale_build_dir(build_dir: str) -> None:
    """Remove CMake cache if build_dir was configured from a different repo path."""
    cache_path = os.path.join(build_dir, "CMakeCache.txt")
    if not os.path.isfile(cache_path):
        return
    expected = os.path.realpath(ROOT_DIR)
    with open(cache_path, "r", encoding="utf-8", errors="ignore") as f:
        for line in f:
            if line.startswith("CMAKE_HOME_DIRECTORY:INTERNAL="):
                cached = os.path.realpath(line.split("=", 1)[1].strip())
                if cached != expected:
                    print(f"[prep] Cleaning stale build directory ({cached} -> {expected})")
                    shutil.rmtree(build_dir)
                return


def run_idf_build(build_dir: str, version_str: str) -> None:
    clean_stale_build_dir(build_dir)

    idf_args = ["-B", build_dir]
    if not os.path.isfile(os.path.join(ROOT_DIR, "sdkconfig")):
        idf_args_target = idf_args + ["set-target", "esp32s3"]
        _exec_idf(idf_args_target)

    build_cmd = idf_args + [f"-DLINKNLINK_ZG={version_str}", "build"]
    print(f"[build] Running idf.py {' '.join(build_cmd)}")
    _exec_idf(build_cmd)


def _exec_idf(idf_args: list[str]) -> None:
    if shutil.which("idf.py"):
        res = subprocess.run(["idf.py"] + idf_args, cwd=ROOT_DIR)
        if res.returncode != 0:
            sys.exit(res.returncode)
        return

    export_sh = find_idf_export()
    if not export_sh:
        print("Error: idf.py not in PATH and ESP-IDF export.sh not found.", file=sys.stderr)
        sys.exit(1)

    quoted = " ".join(shlex.quote(a) for a in ["idf.py"] + idf_args)
    shell_cmd = f". {shlex.quote(export_sh)} >/dev/null 2>&1 && {quoted}"
    res = subprocess.run(["bash", "-lc", shell_cmd], cwd=ROOT_DIR)
    if res.returncode != 0:
        sys.exit(res.returncode)


def compute_md5(file_path: str) -> str:
    digest = hashlib.md5()
    with open(file_path, "rb") as f:
        for chunk in iter(lambda: f.read(65536), b""):
            digest.update(chunk)
    return digest.hexdigest()


def build_manifest(
    *,
    name: str,
    version: str,
    firmware_url: str,
    md5: str,
    size: int,
    summary: str,
    release_url: str,
) -> dict:
    return {
        "name": name,
        "version": version,
        "home_assistant_domain": "esphome",
        "builds": [
            {
                "chipFamily": "ESP32-S3",
                "ota": {
                    "path": firmware_url,
                    "md5": md5,
                    "size": size,
                    "summary": summary,
                    "release_url": release_url,
                },
            }
        ],
    }


def main() -> None:
    parser = argparse.ArgumentParser(
        description="Build eMotion Ultra firmware and update firmware/manifest.json + firmware/emotion_ultra_esphome.bin"
    )
    parser.add_argument(
        "--version",
        default=None,
        help="Firmware version string (<=30 chars; default: vYYYY.MM.DD.HHMM)",
    )
    parser.add_argument("--summary", default=None, help="Release notes summary")
    parser.add_argument("--build-dir", default=DEFAULT_BUILD_DIR, help="ESP-IDF build directory")
    parser.add_argument("--output-dir", default=DEFAULT_OUTPUT_DIR, help="Output directory for manifest & .bin")
    parser.add_argument("--firmware-url", default=BIN_FILENAME, help="OTA path/URL in manifest (default: emotion_ultra_esphome.bin)")
    parser.add_argument("--release-url", default=DEFAULT_RELEASE_URL, help="Release page URL")
    parser.add_argument("--name", default="eMotion Ultra", help="Device title in manifest")
    parser.add_argument("--skip-build", action="store_true", help="Package existing build binary without running idf.py build")
    parser.add_argument("--push", action="store_true", help="Commit and push firmware/ changes to origin main")
    args = parser.parse_args()

    version = args.version or get_default_version()
    if len(version) > 30:
        print(f"Error: version '{version}' exceeds ESPHOME_PROJECT_VERSION_30 30-char limit.", file=sys.stderr)
        sys.exit(1)

    summary = (args.summary or "").strip() or f"Release {version}"

    if not args.skip_build:
        run_idf_build(args.build_dir, version)

    src_bin = os.path.join(args.build_dir, BIN_FILENAME)
    if not os.path.isfile(src_bin):
        print(f"Error: Built firmware binary not found: {src_bin}", file=sys.stderr)
        sys.exit(1)

    os.makedirs(args.output_dir, exist_ok=True)
    dest_bin = os.path.join(args.output_dir, BIN_FILENAME)
    if os.path.abspath(src_bin) != os.path.abspath(dest_bin):
        shutil.copy2(src_bin, dest_bin)

    md5_hex = compute_md5(dest_bin)
    size_bytes = os.path.getsize(dest_bin)
    manifest = build_manifest(
        name=args.name,
        version=version,
        firmware_url=args.firmware_url,
        md5=md5_hex,
        size=size_bytes,
        summary=summary,
        release_url=args.release_url,
    )

    dest_manifest = os.path.join(args.output_dir, "manifest.json")
    with open(dest_manifest, "w", encoding="utf-8") as f:
        json.dump(manifest, f, indent=2, ensure_ascii=False)
        f.write("\n")

    print(f"[done] Binary:   {dest_bin} ({size_bytes} bytes, md5={md5_hex})")
    print(f"[done] Manifest: {dest_manifest} (version={version}, path={args.firmware_url})")

    rel_bin = os.path.relpath(dest_bin, ROOT_DIR)
    rel_manifest = os.path.relpath(dest_manifest, ROOT_DIR)
    if args.push:
        subprocess.run(["git", "add", rel_bin, rel_manifest], cwd=ROOT_DIR, check=True)
        subprocess.run(["git", "commit", "-m", f"release: {version}"], cwd=ROOT_DIR, check=True)
        subprocess.run(["git", "push", "origin", "main"], cwd=ROOT_DIR, check=True)
    else:
        print("\nTo publish online, run:")
        print(f'  git add {rel_bin} {rel_manifest} && git commit -m "release: {version}" && git push origin main')


if __name__ == "__main__":
    main()

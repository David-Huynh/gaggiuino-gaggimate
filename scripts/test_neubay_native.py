"""Compile and run all native C++17 EspressoRL Unity test suites on Windows/macOS/Linux.

Runs:
  1. test_neubay_runtime  (H3R1 + ACT1 v6_deepsets golden parity, Ed25519/CRC32 tamper, 4 Hz safety)
  2. test_espressorl_core (HydraulicControlEnvelope, Shot-1 monotonic prior, CPBO golden parity, Ed25519, Crypto, 2D/3D pipeline)
  3. test_onboard_safety  (LiveBrewLease corridor + full-envelope + deadman, Router isolation, StateCodec V4, Grinder rebase, 2D/3D modes)

Uses CXX / g++ / clang++, or `uv run --offline --with ziglang python scripts/test_neubay_native.py`.
Zero ESP32/Arduino/WiFi/TFLite dependencies required.
"""
from __future__ import annotations

import importlib.util
import os
from pathlib import Path
import shutil
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[1]

SUITES: list[tuple[str, Path, list[str]]] = [
    ("test_neubay_runtime", ROOT / "test" / "test_neubay_runtime" / "test_neubay_runtime.cpp", []),
    ("test_espressorl_core", ROOT / "test" / "test_espressorl_core" / "test_espressorl_core.cpp", []),
    (
        "test_onboard_safety_onboard_enabled",
        ROOT / "test" / "test_onboard_safety" / "test_onboard_safety.cpp",
        ["-DGAGGIMATE_ENABLE_ONBOARD_ESPRESSORL=1"],
    ),
    (
        "test_onboard_safety_onboard_disabled",
        ROOT / "test" / "test_onboard_safety" / "test_onboard_safety.cpp",
        [],
    ),
]


def main() -> int:
    build = ROOT / ".pio" / "host-neubay"
    build.mkdir(parents=True, exist_ok=True)
    zig_cache = ROOT / ".pio" / "zig-cache"
    zig_cache.mkdir(parents=True, exist_ok=True)
    env = os.environ.copy()
    env.setdefault("ZIG_GLOBAL_CACHE_DIR", str(zig_cache))
    env.setdefault("ZIG_LOCAL_CACHE_DIR", str(zig_cache))

    cxx = os.environ.get("CXX") or shutil.which("g++") or shutil.which("clang++")
    compiler = [cxx] if cxx else [sys.executable, "-m", "ziglang", "c++"]
    if not cxx and not importlib.util.find_spec("ziglang"):
        raise SystemExit("Use: uv run --with ziglang python scripts/test_neubay_native.py")

    unity = next((ROOT / ".pio" / "libdeps").glob("*/Unity/src/unity.c"), None)
    if unity is None:
        raise SystemExit("Unity library not found under .pio/libdeps (install PlatformIO deps first).")

    unity_obj = build / "unity.o"
    c_compiler = [shutil.which("gcc") or shutil.which("clang")] if (shutil.which("gcc") or shutil.which("clang")) else [
        sys.executable, "-m", "ziglang", "cc"
    ]
    subprocess.run(
        c_compiler + ["-O2", "-DUNITY_INCLUDE_DOUBLE", "-I", str(unity.parent), "-c", str(unity), "-o", str(unity_obj)],
        cwd=ROOT,
        env=env,
        check=True,
    )

    selected = set(sys.argv[1:])
    for name, src_path, extra_flags in SUITES:
        if selected and name not in selected:
            continue
        print(f"\n=== Building & running {name} ===", flush=True)
        binary = build / (name + (".exe" if os.name == "nt" else ""))
        cmd = (
            compiler
            + [
                "-std=c++17",
                "-O2",
                "-Wall",
                "-Wextra",
                "-Wno-unused-function",
                "-DUNITY_INCLUDE_DOUBLE",
                "-I",
                str(ROOT / "src"),
                "-I",
                str(ROOT / "lib" / "EspressoRLCore" / "src"),
                "-I",
                str(ROOT / "test" / "test_puckflow_latch" / "native_stubs"),
                "-I",
                str(unity.parent),
            ]
            + extra_flags
            + [str(src_path), str(unity_obj), "-o", str(binary)]
        )
        subprocess.run(cmd, cwd=ROOT, env=env, check=True)
        subprocess.run([str(binary)], cwd=ROOT, env=env, check=True, timeout=120)

    print("\nALL NATIVE C++17 ESPRESSORL SUITES PASSED.", flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

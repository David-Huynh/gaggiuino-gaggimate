# PlatformIO pre-build hook (N16R8 on-board EspressoRL builds only).
#
# Validates and embeds models/rl/actor.bin + models/rl/h3.bin into .rodata.embedded
# (memory-mapped Flash) so release/OTA firmware works out of the box without LittleFS
# reflashing. LittleFS /rll/*.bin overrides remain supported at runtime.
import os
import subprocess
import sys

Import("env")  # noqa: F821 -- provided by PlatformIO/SCons

project_dir = env["PROJECT_DIR"]  # noqa: F821
models_dir = os.path.join(project_dir, "models", "rl")
out_dir = os.path.join(project_dir, "src", "display", "rlmodels")

subprocess.check_call(
    [
        sys.executable,
        os.path.join(project_dir, "scripts", "embed_rl_models.py"),
        "--src",
        models_dir,
        "--out",
        out_dir,
    ]
)

blob_obj = os.path.join(env.subst("$BUILD_DIR"), "src", "display", "rlmodels", "rl_models_blob.S.o")
for fname in ("actor.bin", "h3.bin", "fv.bin"):
    fpath = os.path.join(models_dir, fname)
    if os.path.isfile(fpath):
        env.Depends(blob_obj, fpath)

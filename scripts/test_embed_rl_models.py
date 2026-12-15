"""Unit tests for scripts/embed_rl_models.py build-time validation and stub generation."""
from __future__ import annotations

from pathlib import Path
import shutil
import struct
import tempfile
import unittest
import zlib

from embed_rl_models import (
    A3E1_MAGIC,
    ACT1_MAGIC,
    ACTOR_FLAG_ENCODER_SEQUENCE_A3,
    BIN_HEADER_SIZE,
    FVS1_MAGIC,
    H3R1_MAGIC,
    MAX_ACTOR_BYTES,
    MAX_FV_BYTES,
    MAX_H3_BYTES,
    generate_embedded_rl_models,
    validate_rl_binary,
)

ROOT = Path(__file__).resolve().parents[1]
MODELS_DIR = ROOT / "models" / "rl"


class EmbedRlModelsTest(unittest.TestCase):
    def test_validates_committed_release_binaries_and_generates_manifest(self) -> None:
        actor_bytes = (MODELS_DIR / "actor.bin").read_bytes()
        h3_bytes = (MODELS_DIR / "h3.bin").read_bytes()
        fv_bytes = (MODELS_DIR / "fv.bin").read_bytes()
        act_meta = validate_rl_binary(actor_bytes, ACT1_MAGIC, MAX_ACTOR_BYTES, "actor.bin")
        h3_meta = validate_rl_binary(h3_bytes, (H3R1_MAGIC, A3E1_MAGIC), MAX_H3_BYTES, "h3.bin")
        fv_meta = validate_rl_binary(fv_bytes, FVS1_MAGIC, MAX_FV_BYTES, "fv.bin")
        self.assertEqual(act_meta["bytes"], len(actor_bytes))
        self.assertEqual(h3_meta["bytes"], len(h3_bytes))
        self.assertEqual(fv_meta["bytes"], len(fv_bytes))
        self.assertEqual(h3_meta["magic"], A3E1_MAGIC)
        self.assertEqual(fv_meta["magic"], FVS1_MAGIC)
        self.assertTrue(bool(int(act_meta["flags"]) & ACTOR_FLAG_ENCODER_SEQUENCE_A3))

        with tempfile.TemporaryDirectory() as tmp:
            out_dir = Path(tmp) / "rlmodels"
            bundled, summary = generate_embedded_rl_models(MODELS_DIR, out_dir)
            self.assertTrue(bundled)
            self.assertIn("actor.bin", summary)
            self.assertIn("fv.bin", summary)
            asm = (out_dir / "rl_models_blob.S").read_text(encoding="utf-8")
            hdr = (out_dir / "rl_models_manifest.h").read_text(encoding="utf-8")
            self.assertIn(".rodata.embedded", asm)
            self.assertIn("gRlActorBlobStart", asm)
            self.assertIn("gRlH3BlobStart", asm)
            self.assertIn("gRlFvBlobStart", asm)
            self.assertIn("inline constexpr bool BUNDLED = true;", hdr)
            self.assertIn("inline constexpr bool FV_BUNDLED = true;", hdr)
            # Second run should be idempotent ("unchanged").
            bundled2, summary2 = generate_embedded_rl_models(MODELS_DIR, out_dir)
            self.assertTrue(bundled2)
            self.assertIn("unchanged", summary2)

    def test_rejects_corrupted_crc_partial_bundle_and_encoder_mismatch(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            tmp_dir = Path(tmp)
            models = tmp_dir / "models"
            models.mkdir()
            shutil.copy2(MODELS_DIR / "actor.bin", models / "actor.bin")
            # Partial bundle (missing h3.bin) MUST fail cleanly.
            with self.assertRaises(ValueError):
                generate_embedded_rl_models(models, tmp_dir / "out")

            # Tampered 1-bit flip inside h3.bin payload MUST fail CRC32 check at build time.
            bad_h3 = bytearray((MODELS_DIR / "h3.bin").read_bytes())
            bad_h3[len(bad_h3) // 2] ^= 0x01
            (models / "h3.bin").write_bytes(bytes(bad_h3))
            with self.assertRaises(ValueError):
                generate_embedded_rl_models(models, tmp_dir / "out")

            # Tampered 1-bit flip inside fv.bin payload MUST fail CRC32 check at build time.
            shutil.copy2(MODELS_DIR / "h3.bin", models / "h3.bin")
            bad_fv = bytearray((MODELS_DIR / "fv.bin").read_bytes())
            bad_fv[len(bad_fv) // 2] ^= 0x01
            (models / "fv.bin").write_bytes(bytes(bad_fv))
            with self.assertRaises(ValueError):
                generate_embedded_rl_models(models, tmp_dir / "out")
            (models / "fv.bin").unlink()

            # Actor/Encoder type mismatch (even with valid CRC32) MUST fail at build time.
            mismatched_actor = bytearray((MODELS_DIR / "actor.bin").read_bytes())
            magic, ver, flags, plen, _crc = struct.unpack_from("<IIIII", mismatched_actor, 0)
            new_flags = flags ^ ACTOR_FLAG_ENCODER_SEQUENCE_A3
            new_crc = zlib.crc32(mismatched_actor[BIN_HEADER_SIZE : BIN_HEADER_SIZE + plen]) & 0xFFFFFFFF
            struct.pack_into("<IIIII", mismatched_actor, 0, magic, ver, new_flags, plen, new_crc)
            (models / "actor.bin").write_bytes(bytes(mismatched_actor))
            with self.assertRaises(ValueError):
                generate_embedded_rl_models(models, tmp_dir / "out")

    def test_stub_mode_emits_disabled_manifest(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            out_dir = Path(tmp) / "out"
            bundled, _ = generate_embedded_rl_models(MODELS_DIR, out_dir, stub_only=True)
            self.assertFalse(bundled)
            hdr = (out_dir / "rl_models_manifest.h").read_text(encoding="utf-8")
            self.assertIn("inline constexpr bool BUNDLED = false;", hdr)
            self.assertIn("inline constexpr bool FV_BUNDLED = false;", hdr)


if __name__ == "__main__":
    unittest.main()

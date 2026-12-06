"""Frozen 2026-12-06 holdouts retain residual tilt under both configured mounts."""
import json
from pathlib import Path
import re
import unittest

from test_imu_calibration import decoder_module


class StandingReferenceTests(unittest.TestCase):
    def test_direct_and_runtime_mounts_replay_frozen_holdouts(self):
        root = Path(__file__).resolve().parents[1]
        fixture = json.loads((root / "tools/standing-reference-20261206.json").read_text(encoding="utf-8"))
        module = decoder_module()
        rust = (root / "duck-control/src/imu.rs").read_text(encoding="utf-8")
        rust_mount = [float(value) for value in re.search(
            r"pub const DEFAULT_MOUNT: \[f64; 4\] = \[([^]]+)\]", rust, re.S
        ).group(1).split(",") if value.strip()]
        for name, mount in [("direct", module["MOUNTS"]["default"]), ("runtime", rust_mount)]:
            for row in fixture["fixtures"]:
                with self.subTest(reader=name, trial=row["trial"]):
                    decoded = module["decode_block"](bytes.fromhex(row["raw_hex"]), mount)
                    for field, expected in [("gravity", row["expected_gravity"]),
                                            ("gyro", row["expected_gyro_rad_s"])]:
                        for got, want in zip(decoded[field], expected):
                            self.assertAlmostEqual(got, want, places=9)


if __name__ == "__main__":
    unittest.main()

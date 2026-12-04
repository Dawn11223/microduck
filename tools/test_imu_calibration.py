"""Hardware-free contracts: offset removal must preserve true rates and raw data."""
import ast
import contextlib
import functools
import json
import math
from pathlib import Path
import struct
import tempfile
import unittest
from unittest.mock import patch

import imu_live_agent as agent


def decoder_module():
    path = Path(__file__).with_name("duckimu")
    tree = ast.parse(path.read_text(encoding="utf-8"), filename=str(path))
    # Windows has no termios. No Bus methods run in these pure decoding tests.
    tree.body = [node for node in tree.body if not (
        isinstance(node, ast.Import) and any(n.name == "termios" for n in node.names))]
    module = {"__name__": "duckimu_test", "__file__": str(path)}
    exec(compile(tree, str(path), "exec"), module)
    return module


CONFIG = {"version": 1, "board": "zero3", "sensor": "lsm6dsv16x",
          "gyro_bias_sensor_rad_s": [0.001, -0.002, 0.003]}


class GyroCalibrationTests(unittest.TestCase):
    def setUp(self):
        self.module = decoder_module()

    def test_bias_subtraction_keeps_signed_rates_and_original_measurements(self):
        lsb = 0.0175 * math.pi / 180
        h = math.sqrt(0.5)
        mount = [h, 0, 0, h]
        bias = [10 * lsb, -20 * lsb, 30 * lsb]
        for rates, want in [([0, 0, 0], [0, 0, 0]),
                            ([200, -300, 400], [300, 200, 400]),
                            ([-200, 300, -400], [-300, -200, -400])]:
            counts = [10 + rates[0], -20 + rates[1], 30 + rates[2]]
            raw = struct.pack("<3h3e", *counts, .125, 0, 0)
            original = self.module["decode_block"](raw, mount)
            fixed = self.module["decode_block"](
                raw, mount, gyro_bias_sensor_rad_s=bias)
            for got, expected in zip(fixed["gyro"], want):
                self.assertAlmostEqual(got, expected * lsb, places=12)
            self.assertEqual(fixed["gyro_counts"], tuple(counts))
            self.assertEqual(fixed["raw"], raw)
            self.assertEqual(fixed["quat"], original["quat"])
            self.assertEqual(fixed["gravity"], original["gravity"])

    def test_schema_rejects_bad_coefficients_and_cross_board_use(self):
        parse = self.module["parse_gyro_calibration"]
        self.assertEqual(parse(json.dumps(CONFIG)), [.001, -.002, .003])
        for board in ("beta", "face-board-v1"):
            with self.assertRaises(ValueError):
                parse(json.dumps(CONFIG), board=board)
        invalid = []
        for key, value in [("version", 2), ("version", True), ("version", 1.0),
                           ("board", "beta"), ("sensor", "other"),
                           ("gyro_bias_sensor_rad_s", [0, 0]),
                           ("gyro_bias_sensor_rad_s", [0, 0, 0, 0]),
                           ("gyro_bias_sensor_rad_s", [True, 0, 0]),
                           ("gyro_bias_sensor_rad_s", [None, 0, 0]),
                           ("gyro_bias_sensor_rad_s", [float("nan"), 0, 0]),
                           ("gyro_bias_sensor_rad_s", [float("inf"), 0, 0]),
                           ("gyro_bias_sensor_rad_s", [10**400, 0, 0]),
                           ("gyro_bias_sensor_rad_s", [.10001, 0, 0]),
                           ("gyro_bias_sensor_rad_s", [-.10001, 0, 0])]:
            invalid.append(json.dumps(dict(CONFIG, **{key: value})))
        invalid += [json.dumps(dict(CONFIG, typo=1)), "[]", "{bad",
                    json.dumps(CONFIG).replace('"version": 1', '"version": 1, "version": 1'),
                    json.dumps({k: v for k, v in CONFIG.items() if k != "version"})]
        for text in invalid:
            with self.subTest(text=text), self.assertRaises(ValueError):
                parse(text)

    def test_missing_invalid_and_other_board_calibration_are_visible_zero_fallbacks(self):
        load = self.module["load_gyro_calibration"]
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "imu.json"
            missing = load(path)
            self.assertEqual(missing["status"], "missing")
            self.assertEqual(missing["gyro_bias_sensor_rad_s"], [0., 0., 0.])
            path.write_text(json.dumps(CONFIG), encoding="utf-8")
            loaded = load(path)
            self.assertEqual(loaded["status"], "loaded")
            self.assertEqual(loaded["gyro_bias_sensor_rad_s"], [.001, -.002, .003])
            self.assertEqual(load(path, board="beta")["status"], "skipped")
            path.write_text("{broken", encoding="utf-8")
            for bad in (path, Path(tmp)):
                invalid = load(bad)
                self.assertEqual(invalid["status"], "invalid")
                self.assertEqual(invalid["gyro_bias_sensor_rad_s"], [0., 0., 0.])
                self.assertTrue(invalid["error"])

    def test_excessively_nested_file_is_visible_invalid_zero_fallback(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "imu.json"
            path.write_text("[" * 10000 + "0" + "]" * 10000, encoding="utf-8")
            result = self.module["load_gyro_calibration"](path)
            self.assertEqual(result["status"], "invalid")
            self.assertEqual(result["gyro_bias_sensor_rad_s"], [0., 0., 0.])
            self.assertTrue(result["error"])

    def test_direct_loop_freezes_loaded_bias_and_decodes_real_packet(self):
        module = self.module
        load = module["load_gyro_calibration"]
        lsb = .0175 * math.pi / 180
        raw = struct.pack("<3h3e3B", 10, -20, 30, .125, 0, 0, 7, 0, 0)
        class Bus:
            fd = -1
            def read_block(self, **kwargs):
                return raw
        @contextlib.contextmanager
        def direct_bus():
            yield Bus(), module
        class StopAfterFrame(Exception):
            pass
        frames = []
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "imu.json"
            config = dict(CONFIG, gyro_bias_sensor_rad_s=[10*lsb, -20*lsb, 30*lsb])
            path.write_text(json.dumps(config), encoding="utf-8")
            module["load_gyro_calibration"] = functools.partial(load, path)
            def emit(message):
                frames.append(message)
                if message.get("kind") == "source":
                    # Editing after session startup cannot alter a running decoder.
                    path.write_text("{broken", encoding="utf-8")
                if message.get("method") == "robot.state":
                    raise StopAfterFrame
            with patch.object(agent, "direct_bus", direct_bus), \
                 patch.object(agent, "no_daemon_process"), \
                 patch.object(agent, "ServoReader"), \
                 patch.object(agent, "emit", emit), \
                 patch.object(agent, "DECODER", str(Path(__file__).with_name("duckimu"))):
                with self.assertRaises(StopAfterFrame):
                    agent.direct_loop(50)
        self.assertEqual(frames[0]["gyro_calibration"]["status"], "loaded")
        state = frames[-1]["params"]
        for value in state["imu"]["gyro"]:
            self.assertAlmostEqual(value, 0., places=12)
        self.assertEqual(state["imu_diagnostics"]["raw_hex"], raw.hex())


if __name__ == "__main__":
    unittest.main()

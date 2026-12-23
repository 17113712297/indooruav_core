#!/usr/bin/env python3
"""Offline persistence tests. No ROS, hardware or project YAML is opened."""
import importlib.util
import types
import os
import stat
import sys
import tempfile
import unittest
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
from unittest.mock import patch
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
try:
    import cruise_speed_config as store
except ModuleNotFoundError as error:
    if error.name != "cruise_speed_config": raise
    store = None

SAMPLE = ("# unrelated: 中文\r\nindooruav_waypoint:\r\n  waypoint_tracker:\r\n"
          "    parameters:\r\n      xy_speed_mps: 0.5 # XY\r\n"
          "      z_speed_mps: 0.2 # Z\r\n      yaw_speed_dps: 10.0 # yaw\r\n"
          "    waypoints_file_path: waypoints/sample.yaml\r\nother: {xy_speed_mps: 23}\r\n")
ID = "abcd1234face5678"

class ConfigTest(unittest.TestCase):
    def setUp(self):
        self.assertIsNotNone(store, "isolated configuration handler is missing")
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.path = Path(temp.name) / "synthetic.yaml"
        self.path.write_bytes(SAMPLE.encode())
        self.path.chmod(0o640)

    def ask(self, body):
        ok, reply = store.handle(self.path, ID + "|" + body)
        self.assertTrue(reply.startswith("cruise_speeds=" + ID + "|"))
        return ok, reply.split("|", 1)[1]

    def test_read_uses_file_without_writes(self):
        before = self.path.stat()
        self.assertEqual(self.ask("read"), (True, "ok|0.5|0.2|10"))
        self.assertEqual(self.path.stat().st_mtime_ns, before.st_mtime_ns)
        self.assertEqual(list(self.path.parent.iterdir()), [self.path])

    def test_changes_one_scalar_preserving_comments_crlf_and_mode(self):
        self.assertEqual(self.ask("set|z_speed_mps|0.05"), (True, "ok|0.5|0.05|10"))
        self.assertEqual(self.path.read_bytes(), SAMPLE.replace("0.2 # Z", "0.05 # Z").encode())
        self.assertEqual(stat.S_IMODE(self.path.stat().st_mode), 0o640)
        self.assertEqual(self.ask("read"), (True, "ok|0.5|0.05|10"))

    def test_bounds_grid_and_unknown_fields(self):
        for key, val in (("xy_speed_mps","0.1"),("xy_speed_mps","2"),("z_speed_mps","1"),
                         ("yaw_speed_dps","2"),("yaw_speed_dps","40")):
            self.assertTrue(self.ask("set|%s|%s" % (key, val))[0])
        original = self.path.read_bytes()
        for bad in ("set|xy_speed_mps|2.1","set|z_speed_mps|0.075","set|yaw_speed_dps|3",
                    "set|z_speed_mps|NaN","set|xy_speed_mps|Inf","set|yaw_speed_dps|-2",
                    "set|/tmp/file|1","set|xy_speed_mps|0","set|xy_speed_mps|1|wrong",
                    "set|bad|0.2","read|path"):
            self.assertEqual(self.ask(bad), (False, "error"))
        self.assertEqual(self.path.read_bytes(), original)

    def test_ambiguous_or_invalid_input_is_not_touched(self):
        for contents in (SAMPLE.replace("0.5 # XY","false # XY"), SAMPLE.replace("0.2 # Z","0.222 # Z"),
                   SAMPLE.replace("0.5 # XY","0.5\n      xy_speed_mps: 0.4"), SAMPLE.replace("parameters:", "other:")):
            self.path.write_bytes(contents.encode())
            self.assertEqual(self.ask("set|xy_speed_mps|1.1"), (False,"error"))
            self.assertEqual(self.path.read_bytes(), contents.encode())

    def test_locked_edits_do_not_lose_other_fields(self):
        for i in range(4):
            with ThreadPoolExecutor(3) as ex:
                fs = [ex.submit(self.ask, "set|xy_speed_mps|1.5"), ex.submit(self.ask, "set|yaw_speed_dps|4"),
                    ex.submit(store.edit_text, self.path, lambda s: s.replace("sample.yaml", "next.yaml"))]
                [f.result() for f in fs]
        self.assertEqual(self.ask("read"), (True,"ok|1.5|0.2|4"))
        self.assertIn(b"next.yaml", self.path.read_bytes())

    def test_actual_manager_service_dispatch_without_ros_or_hardware(self):
        # Only the imported ROS boundary is substituted; command dispatch and filesystem are real.
        srv = types.SimpleNamespace(ModeCommand=object, ModeCommandResponse=lambda ok, msg: (ok, msg))
        stubs = {"rospy": types.SimpleNamespace(loginfo=lambda *args: None, logerr=lambda *args: None),
                 "rospkg": types.SimpleNamespace(), "indooruav_msgs": types.ModuleType("indooruav_msgs"),
                 "indooruav_msgs.srv": srv}
        filename = Path(__file__).resolve().parents[1] / "scripts/mode_manager.py"
        spec = importlib.util.spec_from_file_location("offline_mode_manager", filename)
        module = importlib.util.module_from_spec(spec)
        with patch.dict(sys.modules, stubs):
            spec.loader.exec_module(module)
        service = module.ModeManager.__new__(module.ModeManager)
        module.WAYPOINT_YAML = str(self.path)
        def call(cmd, payload):
            return service.handle_command(types.SimpleNamespace(command=cmd, payload=payload))
        self.assertEqual(call("cruise_speed_config", ID + "|read"), (True, "cruise_speeds=" + ID + "|ok|0.5|0.2|10"))
        self.assertTrue(call("cruise_set_wp", "another.yaml")[0])
        self.assertTrue(call("cruise_speed_config", ID + "|set|z_speed_mps|0.15")[0])
        self.assertIn(b"another.yaml", self.path.read_bytes())
        self.assertIn(b"z_speed_mps: 0.15 # Z", self.path.read_bytes())

    def test_failed_replace_keeps_original(self):
        with patch.object(os, "replace", side_effect=OSError("disk failure")):
            self.assertEqual(self.ask("set|z_speed_mps|0.1"), (False, "error"))
        self.assertEqual(self.path.read_bytes(), SAMPLE.encode())

if __name__ == "__main__":
    unittest.main()

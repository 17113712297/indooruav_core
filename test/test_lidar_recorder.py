from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
from mode_manager import LidarRecorder


class RecorderTest(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)
        self.rec = LidarRecorder(self.root)

    def test_invalid_names(self):
        for name in ("../evil", "/tmp/foo", ".", ".bag", "a|b", "a\nb", "测" * 41):
            self.assertFalse(self.rec.handle("1|start|" + name)[0])

    def test_default_name(self):
        self.assertRegex(self.rec.output_path("").name, r"^\d{8}_\d{6}\.bag$")

    def test_existing_and_unfinished_files_are_preserved(self):
        (self.root / "测试.bag").write_text("old")
        (self.root / "测试_1.bag.active").touch()
        self.assertEqual(self.rec.output_path("测试.bag").name, "测试_2.bag")

    @patch("subprocess.Popen")
    def test_lifecycle(self, launch):
        process = launch.return_value
        process.poll.return_value = None
        self.assertEqual(self.rec.handle("1|start|demo")[1], "bag=1|starting|demo.bag")
        active = self.root / "demo.bag.active"
        active.touch()
        self.assertEqual(self.rec.handle("2|status")[1], "bag=2|recording|demo.bag")
        self.rec.handle("3|start|other")
        self.assertEqual(launch.call_count, 1)
        self.assertEqual(self.rec.handle("4|stop")[1], "bag=4|stopping|demo.bag")
        active.write_bytes(b"#ROSBAG V2.0\n")
        active.rename(self.root / "demo.bag")
        process.poll.return_value = 0
        self.assertEqual(self.rec.handle("5|status")[1], "bag=5|saved|demo.bag")

    @patch("subprocess.Popen")
    def test_failed_process_never_reports_saved(self, launch):
        launch.return_value.poll.return_value = 1
        self.rec.handle("1|start|demo")
        self.assertIn("|error|", self.rec.handle("2|status")[1])


if __name__ == "__main__":
    unittest.main()

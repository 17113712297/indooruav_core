import os
from pathlib import Path
import shutil
import sys
import tempfile
import unittest
from unittest.mock import patch

import yaml

SRC = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(SRC / "indooruav_core/scripts"))
import mode_manager as mm


class GenerationTest(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        root = Path(tmp.name)
        self.local = root / "src/indooruav_localize"
        self.scripts = self.local / "scripts"
        self.scripts.mkdir(parents=True)
        for name in ("odometry_to_pixel_offline.py", "pcd_to_2d.py"):
            shutil.copy(SRC / "indooruav_localize/scripts" / name, self.scripts)
        self.wp = root / "src/indooruav_waypoint/waypoints/demo.yaml"
        self.wp.parent.mkdir(parents=True)
        self.wp.write_text("map3d_name: demo\nwaypoints: [{x: 1, y: 2, stop: true}]\n")
        self.out = self.wp.parents[1] / "waypoints_pixel/demo_pixel.yaml"
        self.out.parent.mkdir()
        config = root / "config.yaml"
        config.write_text("indooruav_waypoint: {waypoint_recorder: {waypoints_file_path: waypoints/demo.yaml}}")
        context = patch.multiple(mm, WORKSPACE=str(root), WAYPOINT_YAML=str(config))
        context.start()
        self.addCleanup(context.stop)
        self.manager = mm.ModeManager.__new__(mm.ModeManager)
        self.manager._env_cache = os.environ.copy()
        self.manager.processes = {}

    def test_missing_parameters_do_not_accept_old_pixels(self):
        self.out.write_text("previous")
        self.assertFalse(self.manager._handle_collect_gen_pixel("")[0])
        self.assertEqual(self.out.read_text(), "previous")

    def test_no_output_even_with_zero_exit(self):
        (self.scripts / "pcd_to_2d.py").write_text("pass")
        self.assertFalse(self.manager._handle_collect_gen_2d("")[0])

    def test_empty_pixels_preserve_previous_file(self):
        self.wp.write_text(self.wp.read_text().replace("true", "false"))
        self.out.write_text("previous")
        self.assertFalse(self.manager._handle_collect_gen_pixel("")[0])
        self.assertEqual(self.out.read_text(), "previous")

    def test_corrupt_pixel_output_is_rejected(self):
        (self.scripts / "odometry_to_pixel_offline.py").write_text(
            "import sys; open(sys.argv[-1], 'w').write('{px: .nan, py: 2}')")
        self.assertFalse(self.manager._handle_collect_gen_pixel("")[0])
        self.assertFalse(self.out.exists())

    def test_pixels_ready_on_success(self):
        self.wp.write_text(self.wp.read_text() +
                           "map2d_scale_x: 1\nmap2d_scale_y: 1\nmap2d_origin_px_x: 10\nmap2d_origin_px_y: 20\n")
        self.assertTrue(self.manager._handle_collect_gen_pixel("")[0])
        self.assertEqual(yaml.safe_load(self.out.read_text()), {"px": 11, "py": 18})


if __name__ == "__main__":
    unittest.main()

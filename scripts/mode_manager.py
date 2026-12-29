#!/usr/bin/env python3
"""
mode_manager.py — ROS 模式管理器节点

处理来自 Android/MSDK 端的模式指令，管理对应进程生命周期和配置文件修改。
通过 /indooruav_core/mode_manager/command 服务响应指令。

指令列表:
  建图模式:  mapping_set_name, mapping_start, mapping_save_map, mapping_stop
  采点模式:  collect_set_map, collect_set_wp_name, collect_start,
            collect_gen_2d, collect_gen_pixel, collect_stop
  巡航模式:  cruise_set_map, cruise_set_wp, cruise_start
  文件查询:  list_maps, list_waypoints
"""

import glob
import json
import os
import re
import signal
import subprocess
import tempfile
import threading
import time
import traceback
from pathlib import Path
from stat import S_IMODE
import sys

# devel/lib/indooruav_core/mode_manager.py 是 catkin 生成的转发脚本，运行时的
# sys.path[0] 是 devel 目录而不是本脚本所在目录；显式加入脚本目录，
# 确保同目录下的 cruise_speed_config.py 在源码/安装空间中都能被导入。
sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))

import rospy
import cruise_speed_config
from indooruav_msgs.srv import ModeCommand, ModeCommandResponse

# ============================================================
# Configuration — 自动检测 workspace 路径，兼容不同 Jetson 部署环境
# ============================================================

# 通过 rospkg 自动获取 indooruav_core 包路径，反推 workspace 根目录
_WS_FALLBACK = os.path.expanduser("~/Project/IndoorUavInspection2/catkin_ws")
try:
    import rospkg
    _rospack = rospkg.RosPack()
    _core_path = _rospack.get_path('indooruav_core')
    # _core_path = .../catkin_ws/src/indooruav_core → 上两级得 workspace
    WORKSPACE = os.path.dirname(os.path.dirname(_core_path))
except Exception:
    WORKSPACE = _WS_FALLBACK

THREE_D_WORKSPACE = os.path.expanduser("~/Project/3D/catkin_ws")
SHELL_DIR = os.path.join(WORKSPACE, "src", "indooruav_core" , "shell")
SETUP_BASH = os.path.join(WORKSPACE, "devel", "setup.bash")
THREE_D_SETUP_BASH = os.path.join(THREE_D_WORKSPACE, "devel", "setup.bash")

MAP_DIR = os.path.join(WORKSPACE, "src", "indooruav_localize", "map3d")
WAYPOINT_DIR = os.path.join(WORKSPACE, "src", "indooruav_waypoint", "waypoints")
LOCALIZE_YAML = os.path.join(WORKSPACE, "src", "indooruav_localize", "config", "localize.yaml")
WAYPOINT_YAML = os.path.join(WORKSPACE, "src", "indooruav_waypoint", "config", "config.yaml")
GIMBAL_ANGLE_YAML = os.path.join(WORKSPACE, "src", "indooruav_core", "config", "gimbal_angle_after_takeoff.yaml")

# HTTP 配置路径 — 优先通过 rospkg 获取包路径，更可靠
try:
    _http_path = _rospack.get_path('indooruav_http')
    HTTP_CLIENT_YAML = os.path.join(_http_path, "config", "http_client.yaml")
    HTTP_SERVER_YAML = os.path.join(_http_path, "config", "http_server.yaml")
except Exception:
    HTTP_CLIENT_YAML = os.path.join(WORKSPACE, "src", "indooruav_http", "config", "http_client.yaml")
    HTTP_SERVER_YAML = os.path.join(WORKSPACE, "src", "indooruav_http", "config", "http_server.yaml")


AVOIDANCE_MODE_KEY = "forward_pause_modes"
AVOIDANCE_STAGES = ("climb", "roof_cruise", "descend")
AVOIDANCE_MODES = ("off", "hover_only", "stage_avoidance")


def _replace_avoidance_modes(contents, modes, yaml):
    root = yaml.compose(contents, Loader=yaml.SafeLoader)
    blocks = [] if root is None else [value for key, value in root.value
                                      if key.value == AVOIDANCE_MODE_KEY]
    if not blocks:
        newline = "\r\n" if "\r\n" in contents else "\n"
        entries = [f'{AVOIDANCE_MODE_KEY}:']
        entries.extend(f'  {stage}: "{mode}"' for stage, mode in modes.items())
        separator = '' if not contents or contents.endswith(('\n', '\r')) else newline
        return contents + separator + newline.join(entries) + newline
    if len(blocks) != 1:
        raise ValueError(f"配置中有多个 {AVOIDANCE_MODE_KEY}")
    entries = blocks[0].value
    if len(entries) != len(AVOIDANCE_STAGES):
        raise ValueError(f"{AVOIDANCE_MODE_KEY} 需要三个阶段")
    replacements = [
        (value.start_mark.index, value.end_mark.index, f'"{modes[key.value]}"')
        for key, value in entries
    ]
    for start, end, value in sorted(replacements, reverse=True):
        contents = contents[:start] + value + contents[end:]
    return contents


class LidarRecorder:
    def __init__(self, directory):
        self.directory = directory
        self.lock = threading.Lock()
        self.proc = None
        self.state = "idle"
        self.name = ""

    def output_path(self, name):
        name = name.strip()
        if not name:
            name = time.strftime("%Y%m%d_%H%M%S")
        if name.lower().endswith(".bag"):
            name = name[:-4].strip()
        if (not re.fullmatch(r"[\w-][\w .-]*", name) or len(name.encode()) > 120):
            raise ValueError("文件名须以字母、数字、中文、下划线或短横线开头，最多120字节")
        path = self.directory / (name + ".bag")
        index = 1
        while os.path.lexists(path) or os.path.lexists(str(path) + ".active"):
            path = self.directory / f"{name}_{index}.bag"
            index += 1
        return path

    def refresh(self):
        if self.proc is None:
            return
        path = self.directory / self.name
        code = self.proc.poll()
        if code is None:
            if self.state == "starting" and Path(str(path) + ".active").is_file():
                self.state = "recording"
            return
        self.proc = None
        if (self.state == "stopping" and code == 0 and path.is_file()
                and path.stat().st_size > 0 and not Path(str(path) + ".active").exists()):
            self.state = "saved"
        else:
            rospy.logerr("rosbag exited: code=%s path=%s", code, path)
            self.state = "error"

    def stop(self):
        if self.proc is not None and self.state != "stopping":
            self.proc.send_signal(signal.SIGINT)
            self.state = "stopping"

    def shutdown(self):
        with self.lock:
            self.stop()
            if self.proc is not None:
                try:
                    self.proc.wait(timeout=15)
                except subprocess.TimeoutExpired:
                    rospy.logwarn("rosbag still flushing: %s", self.name)

    def handle(self, payload):
        request, _, action = payload.partition("|")
        if not re.fullmatch(r"[0-9]{1,19}", request):
            return False, "invalid request id"
        with self.lock:
            try:
                self.refresh()
                if action.startswith("start|"):
                    if self.proc is None:
                        import roslib.packages
                        path = self.output_path(action[6:])
                        self.directory.mkdir(parents=True, exist_ok=True)
                        # 直接启动 rosbag record 使用的可执行文件，避免中间进程掩盖退出码。
                        record = roslib.packages.find_node("rosbag", "record")[0]
                        self.proc = subprocess.Popen(
                            [record, "-O", str(path), "/livox/lidar", "/livox/imu"],
                            start_new_session=True)
                        self.name = path.name
                        self.state = "starting"
                elif action == "stop":
                    self.stop()
                elif action != "status":
                    raise ValueError("未知录制指令")
                return self.state != "error", f"bag={request}|{self.state}|{self.name}"
            except ValueError as exc:
                return False, f"bag={request}|error|{exc}"
            except Exception:
                rospy.logerr("rosbag command failed: %s", traceback.format_exc())
                return False, f"bag={request}|error|请检查机载录制进程和保存目录"


class ModeManager:
    def __init__(self):
        # Track launched processes: {launch_key: Popen}
        self.processes = {}
        self._env_cache = None
        self._avoidance_modes_lock = threading.Lock()

        self.lidar_recorder = LidarRecorder(Path(WORKSPACE) / 'bags')
        rospy.on_shutdown(self.lidar_recorder.shutdown)

        # Service server
        self.service = rospy.Service(
            "/indooruav_core/mode_manager/command",
            ModeCommand,
            self.handle_command
        )

        # ensure log dirs exist
        for d in ["log/bringup_mapping", "log/bringup_localize",
                  "log/bringup_waypoint_recorder"]:
            os.makedirs(os.path.join(WORKSPACE, d), exist_ok=True)

        rospy.loginfo("[ModeManager] ready")

    # ── env sourcing (same as ros_launcher_gui.py) ────────────
    def _get_env(self):
        if self._env_cache is not None:
            return dict(self._env_cache)
        try:
            cmd = (f'source "{THREE_D_SETUP_BASH}" && '
                   f'source "{SETUP_BASH}" --extend && env')
            output = subprocess.check_output(
                cmd, shell=True, executable="/bin/bash",
                stderr=subprocess.PIPE, timeout=30)
            env = dict(os.environ)
            for line in output.decode("utf-8").splitlines():
                if "=" in line:
                    k, _, v = line.partition("=")
                    env[k] = v
            env["ROSCONSOLE_STDOUT_LINE_BUFFERED"] = "1"
            env["PYTHONUNBUFFERED"] = "1"
            self._env_cache = env
            return dict(env)
        except subprocess.TimeoutExpired:
            return os.environ.copy()
        except Exception:
            traceback.print_exc()
            return os.environ.copy()

    # ── process lifecycle helpers ─────────────────────────────
    def _launch_bash(self, key, script_path, args=None, timeout=3.0):
        """Launch a shell script via bash, tracking it by key."""
        if key in self.processes and self.processes[key].poll() is None:
            rospy.logwarn("[ModeManager] '%s' already running, skip", key)
            return True
        cmd = ["bash", script_path]
        if args:
            cmd.extend(args)
        try:
            env = self._get_env()
            proc = subprocess.Popen(
                cmd, env=env,
                stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
                start_new_session=True)
            self.processes[key] = proc
            time.sleep(0.3)
            if proc.poll() is not None:
                rospy.logerr("[ModeManager] '%s' exited immediately (rc=%d)", key, proc.returncode)
                self.processes.pop(key, None)
                return False
            rospy.loginfo("[ModeManager] '%s' started (pid=%d)", key, proc.pid)
            return True
        except Exception as e:
            rospy.logerr("[ModeManager] failed to start '%s': %s", key, e)
            return False

    def _launch_roslaunch(self, key, pkg, launch_file, extra_args=None):
        """Launch a roslaunch directly, tracking by key."""
        if key in self.processes and self.processes[key].poll() is None:
            return True
        env = self._get_env()
        cmd = ["roslaunch", "--screen", pkg, launch_file]
        if extra_args:
            cmd.extend(extra_args)
        try:
            proc = subprocess.Popen(
                cmd, env=env,
                stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
                start_new_session=True)
            self.processes[key] = proc
            time.sleep(1.0)
            if proc.poll() is not None:
                rospy.logerr("[ModeManager] roslaunch '%s' exited immediately (rc=%d)", key, proc.returncode)
                self.processes.pop(key, None)
                return False
            rospy.loginfo("[ModeManager] roslaunch '%s' started (pid=%d)", key, proc.pid)
            return True
        except Exception as e:
            rospy.logerr("[ModeManager] failed to roslaunch '%s': %s", key, e)
            return False

    def _kill_process(self, key):
        """Stop a tracked process by key."""
        proc = self.processes.get(key)
        if proc and proc.poll() is None:
            try:
                os.killpg(os.getpgid(proc.pid), signal.SIGINT)
                proc.wait(timeout=5)
            except subprocess.TimeoutExpired:
                try:
                    os.killpg(os.getpgid(proc.pid), signal.SIGKILL)
                    proc.wait()
                except ProcessLookupError:
                    pass
            except ProcessLookupError:
                pass
            self.processes.pop(key, None)
            rospy.loginfo("[ModeManager] killed '%s'", key)
            return True
        self.processes.pop(key, None)
        return False

    def _kill_group(self, key_prefix):
        """Stop all processes whose key starts with prefix."""
        for key in list(self.processes.keys()):
            if key.startswith(key_prefix):
                self._kill_process(key)

    def _run_rosservice(self, service_name, args="{}", timeout_s=15):
        """Run rosservice call."""
        try:
            env = self._get_env()
            result = subprocess.run(
                ["rosservice", "call", service_name, args],
                env=env, capture_output=True, text=True, timeout=timeout_s)
            out = (result.stdout + result.stderr).strip()
            success = (
                "success: True" in out or "success: true" in out
                or result.returncode == 0)
            rospy.loginfo("[ModeManager] rosservice %s → %s", service_name, out[:200])
            return success, out
        except subprocess.TimeoutExpired:
            rospy.logerr("[ModeManager] rosservice %s timed out", service_name)
            return False, "timeout"
        except Exception as e:
            rospy.logerr("[ModeManager] rosservice %s failed: %s", service_name, e)
            return False, str(e)

    def _modify_yaml(self, yaml_path, pattern, replacement):
        """Edit a YAML file's first matching line."""
        try:
            if yaml_path == WAYPOINT_YAML:
                # Share the lock/atomic replace with speed edits; route changes must not overwrite them.
                def change(text):
                    updated, count = re.subn(pattern, replacement, text, count=1)
                    if count != 1:
                        raise ValueError(f"no match found for {pattern}")
                    return updated
                cruise_speed_config.edit_text(Path(WAYPOINT_YAML), change)
                return ""
            with open(yaml_path, "r") as f:
                content = f.read()
            new_content, count = re.subn(pattern, replacement, content, count=1)
            if count == 0:
                return f"no match found for {pattern}"
            if new_content == content:
                # 目标值本来就是要写入的值，视为已设置成功
                return ""
            with open(yaml_path, "w") as f:
                f.write(new_content)
            rospy.loginfo("[ModeManager] updated %s", yaml_path)
            return ""
        except Exception as e:
            return str(e)

    def _scan_pcd_files(self):
        """Return sorted list of PCD filenames."""
        try:
            def sort_key(f):
                name = os.path.splitext(os.path.basename(f))[0]
                return (0, int(name)) if name.isdigit() else (1, name)
            files = sorted(glob.glob(os.path.join(MAP_DIR, "*.pcd")), key=sort_key)
            return [os.path.basename(f) for f in files]
        except Exception as e:
            rospy.logerr("[ModeManager] scan map dir: %s", e)
            return []

    def _scan_waypoint_files(self):
        """Return sorted list of waypoints*.yaml filenames."""
        try:
            files = sorted(glob.glob(os.path.join(WAYPOINT_DIR, "*.yaml")))
            return [os.path.basename(f) for f in files]
        except Exception as e:
            rospy.logerr("[ModeManager] scan waypoint dir: %s", e)
            return []

    # ── command handlers ──────────────────────────────────────
    def _handle_mapping_set_name(self, payload):
        """Store map name — no YAML change needed for mapping."""
        self._current_map_name = payload.strip() or "my_map"
        return True, "ok"

    def _handle_mapping_start(self, payload):
        """Start MID360 LiDAR + mapping node."""
        self._kill_group("mapping_")
        ok1 = self._launch_roslaunch("mapping_lidar", "livox_ros_driver2",
                                     "msg_MID360.launch")
        ok2 = self._launch_bash("mapping_node", os.path.join(SHELL_DIR, "bringup_mapping.sh"))
        if ok1 or ok2:
            return True, "mapping started"
        return False, "failed to start mapping"

    def _handle_mapping_save_map(self, payload):
        """Save map via /save_map service."""
        map_name = payload.strip() or getattr(self, "_current_map_name", "my_map")
        if not map_name.endswith(".pcd"):
            map_name += ".pcd"
        success, out = self._run_rosservice("/save_map", f"save_path: '{map_name}'")
        return success, out

    def _handle_mapping_stop(self, payload):
        """Stop LiDAR + mapping."""
        self._kill_group("mapping_")
        return True, "mapping stopped"

    def _handle_list_maps(self, payload):
        """Return comma-separated list of PCD files."""
        files = self._scan_pcd_files()
        return True, ",".join(files)

    def _handle_list_waypoints(self, payload):
        """Return comma-separated list of waypoint files."""
        files = self._scan_waypoint_files()
        return True, ",".join(files)

    # ── 采点模式 handlers ───────────────────────────────────
    def _handle_collect_set_map(self, payload):
        """Set localization map PCD file by modifying localize.yaml."""
        selected = payload.strip()
        if not selected:
            return False, "地图名为空"
        err = self._modify_yaml(
            LOCALIZE_YAML,
            r'(pcd_name:\s*)(?:"[^"]*"|\S+)',
            r'\g<1>"{}"'.format(selected)
        )
        if err:
            return False, err
        return True, f"定位地图已设置为: {selected}"

    def _handle_collect_set_wp_name(self, payload):
        """Set waypoint recorder filename by modifying config.yaml."""
        filename = payload.strip()
        if not filename:
            return False, "文件名为空"
        err = self._modify_yaml(
            WAYPOINT_YAML,
            r'(?s)(waypoint_recorder:.*?waypoints_file_path:\s*)[^\n]+',
            r'\g<1>waypoints/{}'.format(filename),
        )
        if err:
            return False, err
        return True, f"航点文件名已设置为: waypoints/{filename}"

    def _wait_for_topic(self, topic, timeout_s=30):
        """Wait for a topic to receive its first message. Returns True if received."""
        try:
            env = self._get_env()
            result = subprocess.run(
                ["timeout", str(timeout_s), "rostopic", "echo", topic, "-n", "1"],
                env=env, capture_output=True, text=True, timeout=timeout_s + 5)
            ok = result.returncode == 0
            if ok:
                rospy.loginfo("[ModeManager] topic '%s' is ready", topic)
            else:
                rospy.logwarn("[ModeManager] topic '%s' not received within %ds", topic, timeout_s)
            return ok
        except Exception as e:
            rospy.logwarn("[ModeManager] wait_for_topic '%s' exception: %s", topic, e)
            return False

    def _handle_collect_start(self, payload):
        """Start LiDAR + localization + waypoint recorder, async auto-record."""
        self._kill_group("collect_")
        ok1 = self._launch_roslaunch("collect_lidar", "livox_ros_driver2",
                                     "msg_MID360.launch")
        ok2 = self._launch_bash("collect_localize", os.path.join(SHELL_DIR, "bringup_localize.sh"))
        ok3 = self._launch_bash("collect_recorder", os.path.join(SHELL_DIR, "bringup_waypoint_recorder.sh"),
                                ["direct"])
        if ok1 or ok2 or ok3:
            # 异步等待里程计就绪后自动开始录制（不阻塞 service 返回）
            import threading
            def _delayed_auto_record():
                if self._wait_for_topic("/Odometry_global", timeout_s=60):
                    self._run_rosservice("indooruav_controller/waypoint_recorder/auto_record_start")
                    rospy.loginfo("[ModeManager] 自动录制已启动")
                else:
                    rospy.logwarn("[ModeManager] 未收到里程计，请手动录制")
            t = threading.Thread(target=_delayed_auto_record, daemon=True)
            t.start()
            return True, "采点模式已启动"
        return False, "启动采点模式失败"

    def _handle_collect_gen_2d(self, payload):
        return self._generate_collect_file(pixel=False)

    def _handle_collect_gen_pixel(self, payload):
        return self._generate_collect_file(pixel=True)

    def _generate_collect_file(self, pixel):
        import math
        import yaml

        label = "像素坐标" if pixel else "2D地图"
        try:
            cfg = yaml.safe_load(Path(WAYPOINT_YAML).read_text())
            src = Path(WORKSPACE) / "src"
            local = src / "indooruav_localize"
            routes = src / "indooruav_waypoint"
            wp = routes / cfg["indooruav_waypoint"]["waypoint_recorder"]["waypoints_file_path"]
            original = wp.read_bytes()
            data = yaml.safe_load(original)
            count = sum(point.get("stop") is True for point in data["waypoints"])
            if not count:
                raise ValueError("航线没有 stop=true 的航点")
            if pixel:
                script = "odometry_to_pixel_offline.py"
                target = routes / "waypoints_pixel" / (wp.stem + "_pixel.yaml")
            else:
                script = "pcd_to_2d.py"
                target = local / "map2d" / (wp.stem + ".png")
            target.parent.mkdir(parents=True, exist_ok=True)

            # 在独立目录生成，避免旧文件误报成功，失败时保留原文件。
            with tempfile.TemporaryDirectory(dir=target.parent) as tmp, \
                    tempfile.TemporaryDirectory(dir=wp.parent) as inputs:
                staged = Path(inputs) / wp.name
                staged.write_bytes(original)
                staged.chmod(S_IMODE(wp.stat().st_mode))
                output = Path(tmp) / target.name
                result = subprocess.run(
                    ["python3", "-u", str(local / "scripts" / script), str(staged),
                     "--output", str(output)], env=self._get_env(), timeout=120,
                    stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
                if result.returncode or not output.is_file():
                    raise RuntimeError(f"退出码 {result.returncode}，{result.stdout[-1500:]}")
                if pixel:
                    rows = output.read_text().splitlines()
                    if len(rows) != count or not all(
                            all(math.isfinite(point[k]) for k in ("px", "py"))
                            for point in map(yaml.safe_load, rows)):
                        raise ValueError("像素坐标数量或内容无效")
                else:
                    from PIL import Image
                    with Image.open(output, formats=["PNG"]) as image:
                        image.verify()
                    data = yaml.safe_load(staged.read_bytes())
                for axis in ("x", "y"):
                    scale = data["map2d_scale_" + axis]
                    origin = data["map2d_origin_px_" + axis]
                    if not (math.isfinite(scale) and scale > 0 and math.isfinite(origin)):
                        raise ValueError("2D地图参数无效")
                if wp.read_bytes() != original:
                    raise ValueError("生成期间航线已更改，请重试")
                output.replace(target)
                if not pixel:
                    staged.replace(wp)
            rospy.loginfo("[ModeManager] %s 已保存: %s", label, target)
            return True, f"{label}已生成"
        except Exception as e:
            rospy.logerr("[ModeManager] %s生成失败: %s", label, e)
            return False, f"{label}生成失败: {e}"

    def _handle_collect_stop(self, payload):
        """Stop all collect-related processes."""
        self._kill_group("collect_")
        return True, "采点模式已停止"

    # ── 巡航模式 handlers ───────────────────────────────────
    def _handle_cruise_set_server(self, payload):
        """Store cruise server address."""
        addr = payload.strip()
        if not addr:
            return False, "服务器地址为空"
        self._cruise_server = addr
        rospy.loginfo("[ModeManager] cruise server set to: %s", addr)
        return True, f"服务器地址已设置为: {addr}"

    def _handle_cruise_set_gimbal_pitch(self, payload):
        """Set gimbal pitch angle in gimbal_angle_after_takeoff.yaml."""
        pitch_str = payload.strip()
        if not pitch_str:
            return False, "pitch 值为空"
        try:
            pitch_val = float(pitch_str)
        except ValueError:
            return False, f"无效的 pitch 值: {pitch_str}"
        err = self._modify_yaml(
            GIMBAL_ANGLE_YAML,
            r'(pitch:\s*)[^\n]+',
            r'\g<1>{}'.format(pitch_val),
        )
        if err:
            return False, err
        rospy.set_param("/indooruav_core/action/gimbal_angle_after_takeoff/pitch", pitch_val)
        return True, f"云台俯仰角已设置为: {pitch_val}°"

    def _handle_cruise_set_map(self, payload):
        """Set localization map by modifying localize.yaml."""
        selected = payload.strip()
        if not selected:
            return False, "地图名为空"
        err = self._modify_yaml(
            LOCALIZE_YAML,
            r'(pcd_name:\s*)(?:"[^"]*"|\S+)',
            r'\g<1>"{}"'.format(selected)
        )
        if err:
            return False, err
        return True, f"定位地图已设置为: {selected}"

    def _handle_cruise_set_wp(self, payload):
        """Set tracker waypoint file by modifying config.yaml (first waypoints_file_path under waypoint_tracker)."""
        filename = payload.strip()
        if not filename:
            return False, "文件名为空"
        # 匹配 waypoint_tracker 下的 waypoints_file_path（第一个）
        err = self._modify_yaml(
            WAYPOINT_YAML,
            r'(?s)(waypoint_tracker:.*?waypoints_file_path:\s*)[^\n]+',
            r'\g<1>{}'.format(filename),
        )
        if err:
            return False, err
        return True, f"航线文件已设置为: {filename}"

    def _handle_cruise_select_wp(self, payload):
        """Select waypoint via airlineInfo HTTP API."""
        import urllib.request
        import urllib.parse
        filename = payload.strip()
        if not filename:
            return False, "文件名为空"
        server = getattr(self, "_cruise_server", "127.0.0.1:21234")
        airline_key = filename.replace(".yaml", "")
        timestamp = time.strftime("%Y%m%d_%H%M%S")
        try:
            url = f"http://{server}/airlineInfo?siteId=1&deviceId=1&airlineKey={urllib.parse.quote(airline_key)}&detectTimeCur={timestamp}"
            rospy.loginfo("[ModeManager] cruise_select_wp GET: %s", url)
            resp = urllib.request.urlopen(url, timeout=10)
            body = resp.read().decode("utf-8")
            rospy.loginfo("[ModeManager] cruise_select_wp response: %s", body[:200])
            if '"resultCode": 0' in body or '"resultCode":0' in body:
                return True, f"航线已选择: {airline_key}"
            else:
                return True, f"选择航线完成: {body[:100]}"
        except Exception as e:
            rospy.logerr("[ModeManager] cruise_select_wp failed: %s", e)
            return False, f"选择航线失败: {e}"

    def _handle_cruise_start(self, payload):
        """Send takeoff command via sendCommand HTTP API."""
        import urllib.request
        server = getattr(self, "_cruise_server", "127.0.0.1:21234")
        try:
            url = f"http://{server}/sendCommand?siteId=1&deviceId=1&commandMode=1"
            rospy.loginfo("[ModeManager] cruise_start GET: %s", url)
            resp = urllib.request.urlopen(url, timeout=10)
            body = resp.read().decode("utf-8")
            rospy.loginfo("[ModeManager] cruise_start response: %s", body[:200])
            if '"resultCode": 0' in body or '"resultCode":0' in body:
                return True, "起飞指令已发送"
            else:
                return True, f"起飞指令发送完成: {body[:100]}"
        except Exception as e:
            rospy.logerr("[ModeManager] cruise_start failed: %s", e)
            return False, f"起飞指令发送失败: {e}"
            if '"resultCode": 0' in body or '"resultCode":0' in body:
                return True, "起飞指令已发送"
            else:
                return False, f"HTTP 返回值异常: {body}"
        except Exception as e:
            rospy.logerr("[ModeManager] cruise_start HTTP failed: %s", e)
            return False, f"HTTP 请求失败: {e}"

    def _handle_avoidance_modes(self, payload):
        """Read or update the three next-patrol modes in one request."""
        import yaml

        try:
            if payload and not re.fullmatch(r"[012]{2}[01]", payload):
                raise ValueError("避障模式必须为爬升、车顶巡检、下降各一位，下降只接受 0 或 1")
            try:
                package = _rospack.get_path("indooruav_avoidance")
            except Exception as error:
                raise ValueError("无法找到避障功能包") from error
            path = (Path(package) / "config/spatial_observation.yaml").resolve(strict=True)
            with self._avoidance_modes_lock:
                contents = path.read_bytes().decode("utf-8")
                config = yaml.safe_load(contents)
                if config is None:
                    config = {}
                if not isinstance(config, dict):
                    raise ValueError("避障配置需要一个 YAML 映射")
                current = config.get(AVOIDANCE_MODE_KEY, dict.fromkeys(AVOIDANCE_STAGES, "off"))
                if not isinstance(current, dict) or current.keys() != set(AVOIDANCE_STAGES):
                    raise ValueError(f"{AVOIDANCE_MODE_KEY} 需要三个阶段")
                code = ''.join(str(AVOIDANCE_MODES.index(current[stage])) for stage in AVOIDANCE_STAGES)
                if code[2] == "2":
                    raise ValueError("下降阶段不支持绕行")
                if not payload:
                    return True, f"avoidance_modes={code}"

                modes = dict(zip(AVOIDANCE_STAGES, (AVOIDANCE_MODES[int(mode)] for mode in payload)))
                if modes != current or AVOIDANCE_MODE_KEY not in config:
                    updated = _replace_avoidance_modes(contents, modes, yaml)
                    config[AVOIDANCE_MODE_KEY] = modes
                    if yaml.safe_load(updated) != config:
                        raise ValueError("无法单独更新避障模式")
                    mode = S_IMODE(path.stat().st_mode)
                    temp_path = None
                    try:
                        with tempfile.NamedTemporaryFile(dir=path.parent, delete=False) as temporary:
                            temp_path = Path(temporary.name)
                            os.fchmod(temporary.fileno(), mode)
                            temporary.write(updated.encode("utf-8"))
                            temporary.flush()
                            os.fsync(temporary.fileno())
                        os.replace(temp_path, path)
                    finally:
                        if temp_path is not None:
                            temp_path.unlink(missing_ok=True)
                return True, f"avoidance_modes={payload}"
        except (KeyError, OSError, TypeError, ValueError, yaml.YAMLError) as error:
            rospy.logerr("[ModeManager] avoidance_modes: %s", error)
            return False, "avoidance_modes=error"

    # ── 设置模式 handlers ─────────────────────────────────────
    def _handle_settings_update(self, payload):
        """
        修改 HTTP 配置参数。
        payload 格式为 JSON: {"key": "server_ip", "value": "10.29.3.171"}
        支持修改的参数:
          http_client: server_ip, server_port, remote_controller_ip,
                       remote_controller_port, ftp_server_ip, ftp_server_port
          http_server: local_port
        """
        try:
            params = json.loads(payload.strip())
        except (json.JSONDecodeError, AttributeError):
            return False, "payload 格式错误，需要 JSON: {\"key\":\"...\", \"value\":\"...\"}"

        key = params.get("key", "")
        value = params.get("value", "")

        # 定义参数到 YAML 的映射
        config_map = {
            "server_ip": (HTTP_CLIENT_YAML, r'(server_ip:\s*).*', r'\g<1>"{}"'),
            "server_port": (HTTP_CLIENT_YAML, r'(server_port:\s*)\S+', r'\g<1>{}'),
            "remote_controller_ip": (HTTP_CLIENT_YAML, r'(remote_controller_ip:\s*).*', r'\g<1>"{}"'),
            "remote_controller_port": (HTTP_CLIENT_YAML, r'(remote_controller_port:\s*)\S+', r'\g<1>{}'),
            "ftp_server_ip": (HTTP_CLIENT_YAML, r'(ftp_server_ip:\s*).*', r'\g<1>"{}"'),
            "ftp_server_port": (HTTP_CLIENT_YAML, r'(ftp_server_port:\s*)\S+', r'\g<1>{}'),
            "local_port": (HTTP_SERVER_YAML, r'(local_port:\s*)\S+', r'\g<1>{}'),
        }

        if key not in config_map:
            return False, f"不支持的参数: {key}"

        yaml_path, pattern, replacement_template = config_map[key]
        replacement = replacement_template.format(value)

        err = self._modify_yaml(yaml_path, pattern, replacement)
        if err:
            return False, err

        rospy.loginfo("[ModeManager] settings_update: %s = %s", key, value)
        return True, f"{key} 已设置为: {value}"

    def _handle_settings_get(self, payload):
        """
        读取当前 HTTP 配置参数，返回 JSON 字符串。
        """
        config = {}
        try:
            import yaml
            if os.path.exists(HTTP_CLIENT_YAML):
                with open(HTTP_CLIENT_YAML, "r") as f:
                    client_cfg = yaml.safe_load(f) or {}
                config["server_ip"] = client_cfg.get("server_ip", "")
                config["server_port"] = client_cfg.get("server_port", "")
                config["remote_controller_ip"] = client_cfg.get("remote_controller_ip", "")
                config["remote_controller_port"] = client_cfg.get("remote_controller_port", "")
                config["ftp_server_ip"] = client_cfg.get("ftp_server_ip", "")
                config["ftp_server_port"] = client_cfg.get("ftp_server_port", "")

            if os.path.exists(HTTP_SERVER_YAML):
                with open(HTTP_SERVER_YAML, "r") as f:
                    server_cfg = yaml.safe_load(f) or {}
                config["local_port"] = server_cfg.get("local_port", "")

            return True, json.dumps(config)
        except Exception as e:
            rospy.logerr("[ModeManager] settings_get error: %s", e)
            return False, f"读取配置失败: {e}"

    def _handle_settings_restart_http(self, payload):
        """
        重启 indooruav_http 节点（server + client）。
        通过 rosnode kill + roslaunch 重新启动。
        """
        self._kill_group("http_")
        try:
            # 先杀掉现有的 http 节点
            env = self._get_env()
            subprocess.run(
                ["rosnode", "kill", "/indooruav_http_server", "/indooruav_http_client"],
                env=env, capture_output=True, timeout=10)
            time.sleep(1)
        except Exception:
            pass

        try:
            ok = self._launch_roslaunch(
                "http_server",
                "indooruav_http",
                "bringup_indooruav_http.launch")
            if ok:
                return True, "HTTP 服务已重启"
            else:
                return False, "重启 HTTP 服务失败"
        except Exception as e:
            rospy.logerr("[ModeManager] restart_http error: %s", e)
            return False, f"重启 HTTP 失败: {e}"

    # ── main dispatcher ──────────────────────────────────────
    def handle_command(self, req):
        command = req.command
        payload = req.payload

        rospy.loginfo("[ModeManager] command='%s' payload='%s'", command, payload)

        handlers = {
            "mapping_set_name": self._handle_mapping_set_name,
            "mapping_start": self._handle_mapping_start,
            "mapping_save_map": self._handle_mapping_save_map,
            "mapping_stop": self._handle_mapping_stop,
            "list_maps": self._handle_list_maps,
            "list_waypoints": self._handle_list_waypoints,
            # 采点模式
            "collect_set_map": self._handle_collect_set_map,
            "collect_set_wp_name": self._handle_collect_set_wp_name,
            "collect_start": self._handle_collect_start,
            "collect_gen_2d": self._handle_collect_gen_2d,
            "collect_gen_pixel": self._handle_collect_gen_pixel,
            "collect_stop": self._handle_collect_stop,
            # 巡航模式
            "cruise_set_server": self._handle_cruise_set_server,
            "cruise_set_gimbal_pitch": self._handle_cruise_set_gimbal_pitch,
            "cruise_set_map": self._handle_cruise_set_map,
            "cruise_set_wp": self._handle_cruise_set_wp,
            "cruise_select_wp": self._handle_cruise_select_wp,
            "lidar_record": lambda payload: self.lidar_recorder.handle(payload),
            "cruise_start": self._handle_cruise_start,
            "avoidance_modes": self._handle_avoidance_modes,
            "cruise_speed_config": lambda payload: cruise_speed_config.handle(Path(WAYPOINT_YAML), payload),
            # 设置模式
            "settings_update": self._handle_settings_update,
            "settings_get": self._handle_settings_get,
            "settings_restart_http": self._handle_settings_restart_http,
        }

        handler = handlers.get(command)
        if handler is None:
            return ModeCommandResponse(False, f"unknown command: {command}")

        try:
            success, message = handler(payload)
            return ModeCommandResponse(success, message)
        except Exception as e:
            rospy.logerr("[ModeManager] command '%s' exception: %s", command, e)
            traceback.print_exc()
            return ModeCommandResponse(False, str(e))


if __name__ == "__main__":
    rospy.init_node("mode_manager_node", anonymous=True)
    mm = ModeManager()
    rospy.spin()

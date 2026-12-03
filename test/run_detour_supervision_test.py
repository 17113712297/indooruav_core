#!/usr/bin/env python3
"""Compile actual Core sources outside catkin, then test against an isolated ROS master.
Source the workspace's devel/setup.bash before running. No flight nodes are started.
"""
from pathlib import Path
import os
import socket
import subprocess
import tempfile
import time
import xmlrpc.client

core = Path(__file__).resolve().parents[1]
workspace = core.parent.parent
ros_prefix = Path(subprocess.check_output(['rospack', 'find', 'roscpp'], text=True).strip()).parents[1]
with tempfile.TemporaryDirectory(prefix='core-detour-test-') as tmp:
    binary = Path(tmp) / 'detour_supervision_test'
    subprocess.run(['g++', '-std=c++14', str(core/'test/detour_supervision_test.cpp'),
                    *map(str, (core/'src'/name for name in ['event_response.cpp', 'state_machine.cpp', 'action_request.cpp'])),
                    '-I'+str(core/'include'), '-I'+str(workspace/'devel/include'), '-I'+str(ros_prefix/'include'),
                    '-L'+str(ros_prefix/'lib'), '-lroscpp', '-lroscpp_serialization', '-lrostime',
                    '-lrosconsole', '-lboost_system', '-o', str(binary)], check=True)
    with socket.socket() as sock:
        sock.bind(('127.0.0.1', 0))
        port = sock.getsockname()[1]
    env = dict(os.environ, ROS_MASTER_URI='http://localhost:'+str(port))
    with open(Path(tmp)/'roscore.log', 'w') as log:
        master = subprocess.Popen(['roscore', '-p', str(port)], env=env, stdout=log, stderr=subprocess.STDOUT)
        try:
            deadline = time.monotonic()+15
            while True:
                try:
                    xmlrpc.client.ServerProxy(env['ROS_MASTER_URI']).getPid('/core_test_runner')
                    break
                except OSError:
                    if master.poll() is not None or time.monotonic() >= deadline:
                        raise RuntimeError('isolated ROS master failed to start')
                    time.sleep(.1)
            subprocess.run([str(binary)], env=env, check=True, timeout=30)
        finally:
            master.terminate()
            try:
                master.wait(timeout=10)
            except subprocess.TimeoutExpired:
                master.kill()
                master.wait()

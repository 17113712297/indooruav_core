# Detour supervision test

After the workspace has been built once, source its `devel/setup.bash` and run:

```sh
python3 src/indooruav_core/test/run_detour_supervision_test.py
```

The runner compiles the current Core sources into a temporary directory and uses a dedicated ROS master and pause service. It does not start flight nodes or rebuild catkin. The assertions cover the launch switch, hover/off isolation, task/publisher/direction/stage freshness, scan/heartbeat failures, planner failures, and tracker terminal holds during Return with public stage NONE.

# TF2 demo

The broadcaster publishes a moving `moving_frame` relative to `world`. The
listener looks up the latest transform and prints its translation. RViz2 shows
the frame axes and names.

From `Lecture/Lecture3/2_tf2_and_urdf`:

```bash
source /opt/ros/jazzy/setup.bash
colcon build --packages-select tf2_demo
source install/setup.bash
ros2 launch tf2_demo demo.launch.py
```

In RViz2, the fixed frame is set to `world`; the `TF` display shows the
relationship between `world` and `moving_frame`.

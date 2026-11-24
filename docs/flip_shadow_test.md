# BR flip shadow test
Source ROS 2 Humble and a built workspace, then run from the repository root:

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
python3 scripts/test_flip_shadow.py
```

This script launches only the shadow state machine, remaps ALL its mission,
reference, observation, feedback and diagnostic topics under a fresh random
namespace, and supplies synthetic test data. It must never be adapted to publish
controller commands. The expected result is a full six-stage progression, a
three-observation verification, rejection of wrong/duplicate stage feedback,
a fault on unhealthy feedback, and a zero-angle verification-only path.
The script tests software sequencing, not real hardware or physical perception.
The new flip_grasp_geometry.hpp is a standalone calibrated geometry screen:
it requires measured tool envelope, support plane, jaw range and map-frame
workspace/obstacle bounds. Its pass is NOT IK, approach/lift collision checking,
force closure or actuation permission.

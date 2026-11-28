# B53 optional debug window and quiet console

B53_SHOW_DEBUG=1 (default): existing MEIC_nvwa_vision_debug window.
B53_SHOW_DEBUG=0: do not spawn any viewer, create SHM mailbox, or publish rendered DDS preview. In box RGB-D mode retain internal render/geometry scheduling and /br/diagnostics/b53_task_preview; internal image annotation work remains, so this is not a fully zero-render CPU mode. RGB-only headless retains raw inference and statistics without the render worker. No new terminal window.
B53_CONSOLE_STATS=0 (default): suppress periodic GPU inference lines from both TRT runtimes, and rendered viewer numeric reports. B53_CONSOLE_STATS=1 restores these; ROS startup/shutdown/warnings/errors and one-time engine memory messages remain. Other launchers with unset env preserve existing GPU log behavior. Existing legacy viewer is not part of the integrated debug UI; its own output is unchanged.
Host validation: run standard RGB-D command with B53_SHOW_DEBUG=1 then 0. In headless mode check ROS_DOMAIN_ID=21 ros2 topic hz /br/diagnostics/b53_task_preview and /br/vision/cuboid_keypoints, and stop via Ctrl+C. No ROS/hardware test run here. No formal output semantics or control changes.

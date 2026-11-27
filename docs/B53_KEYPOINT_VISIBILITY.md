# B53 prominent keypoints, compact text

Operator screenshot after 60895542: IPC/Pose 30 FPS, Seg 29, Geo 28, GUI 30.5; true top face 197 mm, UP_AXIS_UNCERTAIN with R0.55 B0.43 F1; one unresolved top, background monitor candidate, 7 Seg candidates for five physical objects. One blue base size rejection at 392 mm is evidence of rejection, not proof of accurate dimensions. No algorithm or threshold change in this commit.

Restore large high-contrast Pose dots (radius 3 with dark backing), visible boundary crosses (10 px with dark backing). Existing triple-plane diamonds, line widths, text fonts, font thickness, class labels and sidebar are unchanged. Lower panel now also shows Pose dots for uniquely associated, non-size-rejected tops with unknown orientation, hollow to distinguish unconfirmed direction; unmatched/merged/size-rejected top points remain suppressed below. Existing task gates, diagnostics, output messages, and headless switches unchanged. No orientation approval is implied by drawing points.

Test on host: build nvwa_br_tensorrt and run existing RGB-D launch. Check visible raw points and fitted points at normal window scale, and that false top boxes are not restored below. Full ROS build and real camera tests pending.

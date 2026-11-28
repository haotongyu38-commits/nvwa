# nvwa_br_tr_observer

BR-side, read-only observer for the inventory label displayed by TR. It does
not run an AprilTag detector, open a camera, publish TF, send messages to TR,
or issue tasks. It consumes the existing BR native detector's diagnostic JSON.

## Build

From the BR workspace with ROS 2 Humble sourced:

~~~bash
colcon build --packages-up-to nvwa_br_tr_observer
source install/setup.bash
~~~

## Inputs

Use the already-running original AprilTag detector and its native
/tag_detections topic. Do not start a second detector or modify the frozen
april_ws.zip source. Configure exact image stage, optical frame, CameraInfo
topic, resolution and tag family from the running camera.

In one BR terminal, observe only the dynamic inventory IDs:

~~~bash
python3 scripts/br_isaac_tag_observer.py \
  --camera tr_inventory --frame "$TR_OPTICAL_FRAME" \
  --info "$TR_CAMERA_INFO" --detections /tag_detections \
  --output /br/diagnostics/tr_inventory_tag --family tag36h11 \
  --ids {100..163} --width "$TR_IMAGE_WIDTH" --height "$TR_IMAGE_HEIGHT"
~~~

In another BR terminal:

~~~bash
ros2 run nvwa_br_tr_observer br_tr_inventory_observer --ros-args \
  -p camera_id:=tr_inventory -p optical_frame:="$TR_OPTICAL_FRAME" \
  -p image_width:="$TR_IMAGE_WIDTH" -p image_height:="$TR_IMAGE_HEIGHT" \
  -p tag_family:=tag36h11 \
  -p input_topic:=/br/diagnostics/tr_inventory_tag \
  -p output_topic:=/br/vision/tr_inventory \
  -p health_topic:=/br/diagnostics/tr_observation_health
~~~

The tag observer requires exact-stamp CameraInfo. The inventory consumer also
checks camera/frame identity, family, resolution, duplicate/multiple tags,
quad geometry, ID range, carrying capacity and capture age. Defaults require
3 consecutive same-ID frames spanning at least 100 ms, with a 180 ms maximum
inter-frame gap and 300 ms TTL. Change these only after recorded-frame tests.

## Outputs

- /br/vision/tr_inventory: nvwa_interfaces/TrInventory.
- /br/diagnostics/tr_observation_health: DiagnosticArray.

The output is always advisory_only=true and
physical_inventory_verified=false. A valid label is a stable visual claim
about TR's displayed inventory, not proof that the physical objects exist,
are correctly classified, are held, or are ready to transfer. Never feed it
directly into MissionInventoryItem, MissionDirective, a controller, or an
actuator. C must use its own world model and verify each item physically.

The existing observer reports hamming and decision_margin as null. The new
consumer does not fabricate or silently assume those quality values. Validate
the real tag footprint, confusion matrix and latency at the planned distances.

Fixed identity/relative pose and the four-zone LED observer are separate work
items. No TR DDS/network link, command, target tower ID, mission priority,
handshake or actuator interface is part of this package.

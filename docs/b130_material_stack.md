# B130 material proposal path (current-frame display-only)

The preceding native stack port used a failed RAW_MASK ROI as its admission
condition, after coast and span fallback. This differs from the offline
colour reference: a tall stack can have no independent YOLO base mask,
or an old inferred cube can prevent recovery. The screenshot does not
identify which gate failed; these are concrete restrictions in the code.

The new default B130_MATERIAL=1 path uses OpenCV inRange, morphologyEx,
connectedComponentsWithStats and undistortPoints on the current RGB-D
acquisition. It does not require a YOLO mask or upper CAD. Existing
Eigen-backed plane RANSAC and the unchanged tested B130 C++ stack
solver supply two independent 350mm lateral centers, with current
depth first-hit/colour/projected support tests. Two candidates are
explicitly inferred, NOT_MEASURED, and only enter the existing debug
panels. Both layers have an R1/R2 or B1/B2 label (layer number, not
persistent tower identity). Measured CAD always wins over the new
candidate; compatible old inferred duplicate display may be superseded.
No new data is injected into YOLO, measured tracking, tower certification,
or task execution. B129 and camera/startup/UI/model config are untouched.

B130_STACK=0 disables both B130 paths. B130_STACK=1 B130_MATERIAL=0
selects the earlier YOLO-mask proposal path. The new default caps
material components at 3 per colour and actual attempts at 4, with
6.5ms cooperative allowance inside the original 24ms deadline. It is
not a hard-preemptible bound. Timing remains to be validated on hardware.

Developer evidence: reran unchanged native C++ core on its previous
12 recorded ROI fixtures; all passed. Independently generated material
components from the six uploaded RAW images using OpenCV Python bindings
to the same operations (640px width, HSV, 3x3 closing, components);
used 1000-target native sampling and Python RANSAC plane preparation,
passed them to the compiled unchanged C++ core. All 12 red/blue pairs
passed, sampled ray IoU 0.778–0.958, support 0.730–0.972, no SAM masks.
This is a development-stage input/core test, NOT a run of the full
C++ adapter (its plane extraction differs), independent validation,
or ROS/TensorRT live latency measurement. No actual SAM/FoundationPose
runtime is integrated. The existing C++ OpenCV and Eigen dependencies
are used, not extra model downloads or Python in runtime. Added CTest
for the OpenCV material-region implementation; full ROS C++ build
including this new test must run on the user's environment.

Audit fields: b130_material_enabled/regions/attempts/pairs;
b54/b130_material/* reason, iou, support, free, accepted;
b130_stack_queued/retained/duplicate/superseded_old_inferred/ms.

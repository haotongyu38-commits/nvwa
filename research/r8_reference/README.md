# Original R8 algorithms (unaltered source snapshot)
Files were copied from the user's own **nvwa_update/main** for traceability, not blindly substituted into production ROS nodes.
- pose_solver.py and test_pose_solver.py: monocular 8-point PnP with depth disambiguation, R8 bottom-centered object reference
- tower_taxonomy.py/tests: original **30** states; do not pretend this satisfies current request for **34**.
- docs: object-frame convention, visibility and taxonomy reference.
- dataset YAML includes legacy absolute paths; cannot serve as deployment configuration.
See docs/MIGRATION_AUDIT.md for staged adoption.

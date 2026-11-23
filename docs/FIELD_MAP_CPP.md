# Geometry-to-PGM field map generation (C++17)
Package nvwa_br/nvwa_field_tools, executable nvwa_generate_field_map:
ros2 run nvwa_field_tools nvwa_generate_field_map field/field_geometry.yaml /tmp/nvwa_maps
It intentionally fails when the V3 site boundary and origin have not been verified. It generates Nav2-compatible binary occupancy PGM and YAML from field geometry polygons. Unknown outside bounds is gray 205, free inside bounds 254, occupied/keepout polygons black 0.
The checked-in rectangular_fixture.yaml is SYNTHETIC ONLY for testing. Never deploy it as official field geometry.
This is 2D top-down occupancy ONLY. Ramp/step/elevation zones must be handled separately by geometric field model, allowed-topology graph and MID360 dynamic terrain obstacle layer.

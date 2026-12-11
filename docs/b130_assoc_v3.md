# B130 V3: prevent wrong-size coasts and distinguish TOP contact

Capture 359ace1 (20261211_210314): 36 complete raw frames; 1905 unique
geometry traces (both rotated trace segments, not latest alone).
Previous d742d3e capture: 1621 traces. These are different trajectories,
not paired A/B experiments. Accepted red/blue stack proposals:
1441/1331 now vs 1150/400 previously. New 5544 queued cells, 3052 retained,
2492 dropped. Blue upper layer dropped 702 times, lower 361.
Non-lattice coast audit rows: 740 blue BASE observations with 200mm
CAD, 4 red BASE with 200mm, 44 TOP with 350mm; 788 rows in 771 frames.
264 dropped blue-upper cells occurred on frames with wrong-size blue
coast. 339 dropped blue-upper cells had a measured 200mm candidate
near nominal contact height using optical -Y as an approximation.
302 satisfy an approximate more restrictive contact-policy probe with
metric_top true. Actual exact blocking pairs cannot be reconstructed
from old logs because inferred poses were not fully exported.
Do not interpret these counts as causal recovery or predicted recall.

The old 2D association can borrow a TOP CAD for a merged BASE mask and
reuse a coast track within the same frame. The B130 strict coast matcher
filters incompatible nominal edge/class before ranking and permits one
coast per track per frame. It does not alter observe() or extend hold.
A current verified stack proposal may replace an overlapping stale
same-size/same-colour coast even when its historical center differs by
more than .15m. Existing current measured evidence always wins.
A separately measured metric TOP200 may touch the current inferred
upper 350 layer: projected extent overlap along the current up axis is
limited to 40mm, lateral center must be inside base footprint, rise must
be .235–.36m. This is a display-only distinction, not physical contact
or task certification. Large overlap remains rejected. Logs record
actual conflicting edge, center, seg index, inferred state, and contact
exceptions, so future trace analysis need not infer the blocking pair.
B130_ASSOC_V3=0 restores the prior association/dedup policy.

P50/P95 total geometry 12.923/17.475ms vs 10.255/15.339ms in previous
capture. No new inference, model, historical hold or solver search.
Standalone C++ policy predicates tested with 16 assertions using g++.
An integration test for strict TowerTracker association is added to
CTest; full Eigen/OpenCV/ROS/TensorRT build and actual live retention
are not verified in the development container. Next replay should
check wrong-size coast rows=0, preservation of measured CAD, retained
layer continuity and geometry P95. No claim of full flicker elimination.

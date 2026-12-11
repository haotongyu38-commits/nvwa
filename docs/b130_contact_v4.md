# B130 V4: distinguish adjacent layers and audit final drawing

Input capture d575429 (20261211_212201_10630): 1747 unique geometry
sequences (2..1748), 36 complete RGB-D frames, wrong-size coast rows
with reported fit status = 0. 5070 B130 cells queued, 3119 retained,
1951 dropped. Red pair proposals 1347, blue 1188. Compared with prior
1905-frame capture, not paired trajectories, P50/P95 14.18/20.12 ms
vs 12.92/17.47 ms. Retention ratio 61.52% vs 55.05%. New B130 retained
layers toggle across adjacent sequences R1/R2/B1/B2 562/440/634/596
times, respectively. These are inferred-candidate presence changes,
not all-source rendered-object continuity.
Blue upper layer 250 conflicts with inferred 200mm, 212 coincided with
TOP coast in the old seg-index join. Since multiple rows can share a
seg index, the join cannot disambiguate all cases. 815 inferred and
137 measured 350mm blocker centers fit an approximate adjacent-layer
position test using optical Y (not actual up extent, not projected
recovery counts). Sequence 1223: accepted blue pair IoU .7574, support
.7670; B1 blocked by inferred 350mm separated by 343mm vertically,
B2 blocked by TOP200 coast; the latter's upper evidence level was L0.

V4 keeps measured CAD and all certification gates unchanged.
A current inferred stack layer may coexist with a distinct 350mm
same-color layer when separation along its actual local up axis and
projected half extent satisfy the limited contact predicate (maximum
35mm nominal overlap, .315-.39m rise, lateral center within footprint).
No exception for a true duplicate or gross overlap. A historical
coast that conflicts with current validated stack may be removed from
DISPLAY_ONLY, including wrong-size overlap; does not modify identity,
hold, measured poses or certification. B130_CONTACT_V4=0 selects the
old V3 contact/competition policy. No solver threshold changes.

Restore original B129 upper display palette: solid hatched measured
red/cyan/yellow; orange dashed partial; gray dashed inference. B130
layer labels keep nominal color and index in text, never measured
hatching. Lower B130 nominal yellow dotted wire unchanged in style,
extra R/B colored labels removed. V2 current-frame wire safety stays
enabled; no old optical pose wire restored. Existing legacy drawings
made before dedup can still appear in the lower diagnostic panel.

Opt-in capture: per-candidate row ID, class/color, mask source flag,
center, axes (column order), edge, observed bbox, inferred/coast/top
flags; exact conflict row, local displacement and other projected
radius; supersession row; contact counters; actual upper drawing box,
evidence/style; B130 lower stroke count; split budget vs invalid mask
reasons; 48 raw samples spaced at least 1.5s instead of 36 at 1s.
Full trace still collected by existing recorder. Diagnostic overhead
and trace rotation should be considered when interpreting performance.

Standalone g++ C++17 policy checks: 26 assertions passed including
adjacent, duplicate, excessive penetration and wrong-size examples.
ROS/OpenCV/Eigen integration build, full online replay and jitter
improvement not verified here. Re-run same capture and compare
all-source layer visibility, measured CAD, wrong-size coasts and
geometry P95. No promotion from inferred to measured.

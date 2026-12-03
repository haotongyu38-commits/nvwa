# B121 size-unknown rendering
Display and audit only; size/coverage/classification, metric_full, action_full,
tracking updates, observed slot masks and TOP veto are unchanged.
Current raw-mask unknown-size CAD receives a green dashed instance box and
explicit question mark; upper pane retains dotted CAD with unknown label.
Accepted current tracked extents that fail the strict semantic display gate
can be drawn as dashed unverified observed-slot-only geometry, with matching
current source and slot IDs and no explicit empty/WRONG contradiction.
b121_drawn_strict preserves the previous definition; b121_drawn_provisional
counts the new overlay and b121_drawn totals both. Original gate is logged.
Actual current plane inlier tangent spans are an audit fallback when an outline
is unavailable. Source is explicit; missing raw observations remain unavailable
rather than substituting nominal dimensions. Class/size conflict subreasons
are logged without changing the gate. No full ROS/hardware verification here.

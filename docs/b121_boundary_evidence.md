# B121 boundary evidence correction

Session 20261203_205420, clean 390f57a8: 1232 unique geometry frames,
3464 geometry instance rows carrying R diagnostics, zero valid R,
44 ATTEMPT_LIMIT, 10782/13856 side states NO_PHYSICAL_BOUNDARY.
The old edge_corners counter is legacy two-plane corner rendering, not R.
metric_full predicate unchanged. No real precision improvement established.

Near outside depth may remain on the face due to aligned depth sampling.
Previously a coplanar near probe vetoed before farther probes. Now only
with a raw mask transition bracketing the actual RGB peak at +/-3 px,
two farther valid physical depth probes can overcome a near coplanar
sample. Invalid depth and a mask alone cannot certify an edge.
A coplanar contact may be considered only between two current separately
fitted raw 350 mm CADs (neighbor independent size veto, no inferred CAD,
existing physical contact gate plus <=6 mm normal gap). Actual RGB
gradient, both disjoint mask memberships, actual neighbor depth surface
and contact plane proximity remain required. A TOP color seam alone
cannot pass this route. No thresholds changed in the four-line RGB
fitter, nearSize, finite surface RMS, coverage, original TOP veto,
or tower assembly. Existing geometry fallback preserved.

Frame and instance counters record evaluated gradient peaks and those
with physical evidence; R committed corners separate from edge_corners.
No raw RGB/depth frames in the diagnostic log, so the exact proportion
of alignment bleed vs contact failures is unknown. Synthetic tests added;
full ROS/camera integration still needs hardware verification.

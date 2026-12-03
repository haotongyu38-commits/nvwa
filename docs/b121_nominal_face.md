# B121 fixed-size frontal recovery experiment

Run B121_NOMINAL_FACE=1 B121_TRACKING=1 bash scripts/b121.sh run three.
Without the new flag the old geometry is unchanged. Existing q.edge is
already nominal; this alternative estimates pose only from current RGB
edge lines and depth plane when all old CAD routes fail. Both rule sizes
are checked, TOP size veto is preserved. The existing RGB line fitter
requires >=18/24 independent line samples per side. A fixed square must
reproject within 2 pixels of all observed corners. Finite cube surface
coverage >=78% at 6 mm, inlier RMS <=4 mm, all-point RMS <=6 mm, >=12/16
interior cells. Every projected edge requires >=9/12 actual RGB contrast,
inside current plane depth and farther non-coplanar outside depth.
Invalid depth is not positive boundary evidence. This intentionally
rejects occluded/coplanar contacts and may not improve full-tower rate.
At most one attempt per frame; start before 19 ms, accept before 24 ms
and under 5 ms. This is a result budget, not a hard compute interrupt.
No nominal or recovered coordinates overwrite raw size audit or plane
samples. The accepted model is explicitly tagged; original downstream
material, geometry, tower and action gates still apply.

Mask audit uses original network instance indices, native grid, exact
pixel count/bounds, 8-connected foreground components, broad HSV red,
blue and other counts; up to three masks per frame, TOP first and rotating
order. A single color or disconnected mask is evidence, not proof of
partial object: a single-color face is possible and noise may fragment.
Large ROIs skip histogram/components. Face-full failure reasons include
all failing sides, without relaxing the old predicate. No mask union,
trim, sample density, calibration or tracking change.

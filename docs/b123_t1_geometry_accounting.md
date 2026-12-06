# B123 T1 geometry accounting (telemetry only)

Base: b6e9c914, the last accessible remote b123-audit. The separately reported
local c57a853 and its task/stats files were not accessible remotely. Integrate
this commit without resetting local work. No algorithm thresholds, sampling
stride/erosion, plane fitting, classification, assembly, or budget changed.

T1_V1 is emitted on geometry summary; b54/trace/geometry_audit has one row per
final geometry Seg index per completed acquisition (enable existing jitter/trace).
Rows cover merged/duplicates, admission/budget skips, frame sync errors,
pre-plane failures, and post-plane CAD failures. NO_GEOMETRY instance rows
have the same fields. Deduplicate by acquisition sequence plus index; do not
sum the throttled task preview or shadow copies. No geometry row is fabricated
for acquisitions that threw or did not complete. Shadow does not control T1.
Unmeasured values use --, not a false zero. Existing geometry_attempted counts
processed candidates, including background. Existing geometry_measured means
a plane was available, not accepted CAD. Three separate invariants:

- candidates = attempted + skipped
- attempted = plane_measured + preplane_failed
- plane_measured = cad_available + postplane_failed

geom_audit_closed additionally checks the existing counters where present.
Sum geom_preplane_fail_* only for the second equality; don't mix post-plane
or not-admitted reasons. A NO_CAD reason means no unique earlier predicate
is identifiable; keep the existing per-path detail, not a guessed cause.
The sampled cloud already excludes pixels outside inst.mask and normally
erodes four-neighbour edges. Record mask probes, raw-valid, eroded-valid,
actual sampled, fit input, max/total original plane hits and far refit mask-cloud
denominator/hits/fraction separately. The +4px native ROI is used for contours,
not the original depth sample loop. The 85% test is left unchanged for T1.
T2/T4/T3/T5 require same-scene live logs and analysis of this ledger first.
No build or live test has been performed on this remote commit.

Run python3 scripts/b123_t1_check.py debug/b54/latest.jsonl.gz to independently check per-frame ledger sums, unique indices, terminal reasons and deduplication. --self-test runs a synthetic valid/invalid fixture.

# B123 multi-tower isolation
Fix concrete cross-object state bugs, not physical-size or contact thresholds.
The optimizer's equal-timestamp expiration previously erased another tower's
seed during same-acquisition updates. Preserve other IDs at equal timestamps.
The previous single-attempt budget also starved later towers. Rotate eligible
root order and permit at most three attempts, still subject to the existing
22ms admission, 5ms per candidate and 28ms result deadline. No historical
extent is promoted to current when a tower is skipped. Multi-tower throughput
requires physical testing; >3 towers can still be budget-limited.
Strict chain assembly checks used contacts instead of hiding them from the
ambiguity check. Shared/ambiguous claims are rejected, not forcibly resolved.
Multi-object semantic association uses current measured slot IDs as evidence.
Disjoint or conflicting IDs cannot inherit a different tower's complete/flip
posterior; unknown IDs require same source plus tight spatial evidence.
Near-tied associations start fresh. Single-tower legacy association remains.
Independent debug rows include tower ID, observed type, source, structure
and per-tower visual advice; no single best pose/advice used for the multi
sidebar. Existing single-tower fields and action authorization unchanged.
Tests: adjacent full and partial towers, alternating order, equal timestamps,
overlapping rectangles, source-ID remap, disappearing top, conflicting shared
slot, replacement stack. No modifications to PnP, size, CAD residuals or
gravity gates. Test real two full, full+partial and two partial scenes at
29-30Hz, stationary objects and moving camera. Compare per-ID slot continuity,
cross-tower swaps, accepted counts, budget skips and b121_track_ms.
# B123 compact tower cards and strict-partial isolation

Default Debug right sidebar is graphical. V toggles the existing detailed view.
Each card is keyed by the semantic display ID, sorted by current status then ID.
The count separates current observations, current full, pending and history;
solid layers have current independent CAD IDs, outlines are unmeasured/reference.
The top color arrangement is only directional when the current per-ID team evidence
is known. Unknown direction is marked ?. Up to nine cards are drawn with an
explicit overflow count. No stale acquisition is borrowed by the sidebar.

In multi-root/multi-chain scenes, soft contact no longer replaces an existing
strict partial stack. It is still allowed to add an unclaimed candidate; the
previous single-tower path remains. Diagnostic tower_display_soft_strict_preserved
counts preserved strict inputs. Single-slot historical bridge reports only the
one currently measured slot instead of carrying the previous full slot IDs.
No physical thresholds, PnP, size gates, action authorization or metric_full
predicate changed. No live camera/ROS/TensorRT build performed by this commit.

Validate full+full, full+partial and two partial stacks with a moving camera.
Compare ID swaps, slot conflicts, soft-strict preservation, per-ID card counts,
current full and history, and geometry FPS. Verify V switches views and that
stale evidence clears the cards. Test command: bash scripts/b123.sh test.

## Build and runtime verification
B123 build now verifies the version marker in the viewer, standalone pipeline
and component. It writes a revision/hash receipt; B123 run refuses missing,
stale or changed binaries. The camera child also verifies its resolved overlay
and starts the exact verified viewer. Window title: MEIC - B123_TOWER_CARDS_V2.
If the current acquisition has no matching card schema, the compact panel
explicitly requests a pipeline rebuild instead of silently showing empty cards.

## Compact mixed view and TOP identity isolation
V3 limits card height, restores per-ID summaries and key performance/depth/pose fields. V opens the original detailed panel. The visual top direction has three consecutive measured votes, an explicit pending mark and a 750ms expiry. It cannot authorize actions. A TOP track remap is permitted in multi-tower association only with matching base IDs and no base conflicts; one matching base also needs the same source and tight current metric/overlap. The existing posterior is retained for action switching, with an additional consecutive-vote requirement and immediate contradiction veto. Added regression for alternating TOP IDs/directions. Full ROS build and camera tests are required.

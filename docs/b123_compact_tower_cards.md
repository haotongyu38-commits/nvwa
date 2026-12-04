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

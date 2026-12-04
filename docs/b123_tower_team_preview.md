# V3 tower team preview (read-only)
Domestic V3 rulebook sections 3.5.6-3.5.8 and 8.1.3-8.1.4:
the upward monochrome TOP determines full-tower ownership, independently
of the base/middle colors. Mixed top scores neither team. The TOP must
be lifted, flipped and returned to the same tower. For a legal L1/L2
tower, TOP points are 40/80 respectively; base/middle points do not
transfer. A local camera does not certify green site containment, flat
placement, release or legal robot access. All labels are visual candidates,
not scoring verification or actuator authorization.

Existing configs/bringup/b56_r9.yaml team_color: red (or blue) sets
B53_TARGET_UP for both perception and native viewer. Keep current structure,
direction, tracking and safety gates. Only unique raw current source with
matching observed slot tracks and existing current advisory is used.
No ownership claimed from held/partial/unknown estimates. Opponent
full towers remain complete geometric structures; do not classify by
base material. The UI label is per tower; single tower sidebar shows
team, TOP color and keep/flip. Multiple towers use per-tower image labels.
No changes to PnP, size experiment, tracking or ROS action interfaces.

Test: both team colors, each TOP orientation, mixed base colors,
partial/missing layers, historical hold, and multiple towers. In red
mode, blue-up full tower displays opponent full / flip 180; red-up full
tower displays own full / keep, regardless of base/middle material.

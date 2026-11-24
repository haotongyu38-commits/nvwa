# Eight-tower live world state, not automatic scoring

Node nvwa_br_world_state publishes /br/world/eight_towers every 200 ms as EightTowerWorld:
- observed[8]: last verified observation from /br/tower/observed; observed_fresh[i] becomes false when older than TTL 1.5s, and transmitted verified bit is false.
- finished_reference[8]: separately confirmed post-operation references; reference_exists[i] survives temporary observation loss **within the process lifetime**.
- unresolved_change[8]: latched once a /br/tower/events is received after a valid reference; reset only after a higher-version trusted finished reference.
- world_revision: monotonic in-process revision count, never treated as verified physical timestamp.

No default coordinate or structure is fabricated. Site id 1..8 is fixed by the field configuration, not detection ranking; history refuses frame-less/stale/unverified baseline or non-RED_UP/BLUE_UP top.
Current in-memory history is not persisted across reboot. On restart a new real observation and finished-reference source must re-establish historical truth; never resurrect old data as a live verified fact without rechecking. Future durable checkpoint journal must distinguish HISTORICAL and CURRENT.
Do not run this node as a second producer of /br/tower/events: nvwa_br_monitor exclusively owns events and static/dynamic tower TF.

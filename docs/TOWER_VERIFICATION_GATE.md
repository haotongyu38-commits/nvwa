# BR tower rule verification — source-level safe gate
- Official V3 tower rules are NOT present or authenticated in this repository.
- `field/tower_rules.template.yaml` has approved:false and no patterns.
- To enable `nvwa_br_verifier`, first transcribe the real rules, record exact official source title/revision, verify all tower patterns and set approved:true. It refuses startup otherwise.
- Input is **not** raw `/br/world/tower_candidates`. A separate sensor fusion/geometry validator must publish `/br/world/tower_verification_evidence` with complete occlusion-free structure, geometric consistency, trusted global frame, known canonical top direction and measured reprojection error.
- The node additionally checks a known rule pattern and multiple timestamp-distinct consistent observations before publishing `/br/tower/observed`. It is not a proof of physical success or legal scoring.
- A real opponent-flipped tower can violate the canonical pattern: the current rules-only verifier intentionally rejects it. A separate *reference-aware anomaly verification* pipeline is still required to trigger TOP_FLIPPED. NEVER turn rejected candidates directly into verified tower changes.
- `/br/tower/finished_reference` is NOT automatically published. It requires actual robot operation success and independent physical/post-action verification.

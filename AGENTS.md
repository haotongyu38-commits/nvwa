# NVWA development constraints
- MEIC LOGO; TR manual/RC/optional monocular camera; both RGB-D cameras installed on BR.
- Never modify legacy nvwa_meic or nvwa_update without separate request; audit then port.
- **Upstream pb2025_sentry_nav is the reference implementation: if it works, use it as-is.**
  Do NOT edit vendored upstream package sources (e.g. `small_gicp_relocalization`).
  Add capability from the outside: new NVWA packages that call/wrap theirs.
  Treat their code as a textbook, not a scratchpad.
- TR and BR must not exchange runtime data.
- Don't make physical motor or arm drivers; only bridge requested motion/operations.
- Tower fixed sites -> /tf_static; detected tower poses -> dynamic /tf; structural state in world registry.
- All data are stamped/frame tagged; unobservable or stale -> UNKNOWN.
- Mission interruption requires asynchronous cancel acknowledgement and safe stop; only restore task checkpoint, never stale velocity/path.
- Never claim hardware testing when only synthetic tests passed.

- BR owns MEIC LOGO PnP. TR does not run MEIC LOGO positioning.
- GPU infer: fail on unsupported TensorRT raw binding shapes/types; no silent reinterpretation.
- Never call partially detected tower candidates 'verified'; opponent top-flip requires semantic color and physical validation.

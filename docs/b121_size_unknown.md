# B121 P0 incomplete corner size status

The failed R experiment remains archived, not reintroduced. Legacy nearSize
tolerance, measured cloud coverage, TOP direct span/oversize veto, and
assembly/action predicates are unchanged.

fitLocalCube now records its selected outline support and raw extents.
A new fitSizeUnknownCube is used only after original current CAD paths fail,
on a RAW_MASK with matching current pose/seg labels. Base additionally
requires current matching color and >260 mm size evidence; TOP must not
have a size veto. Complete contradictory faces veto the fallback. At
least one observed corner, two supported incident sides, >=80 plane
inliers, <=6 mm plane RMS, each visible span >=60% of nominal and bounded
upper extent, and existing >=78% cloud support are required. This is a
bounded provisional geometric hypothesis, not an independently measured
size or a verified action pose. No nominal edge overwrites raw lengths.
Previously accepted incomplete-outline fits retain their geometry, but are
marked inferred at the main node to prevent them counting as measured
slots / action-ready geometry. Existing independent CAD paths are logged
INDEPENDENT_CAD (not falsely identified as four-corner measurements).

Logs: size_verify_status, size_corner_support, size_side_support,
size_measured_untrimmed (width,height mm; raw observed extent, not true
full size), size_used_for_geometry (fixed nominal mm or --), size_unknown_gate.
When no CAD exists, support describes best audited outline, REJECTED means
complete outline with no accepted CAD (not necessarily a nearSize failure).
Complete outline measurement accuracy and incomplete geometry availability
must be reported separately. The true rate of physical size confirmation
may decrease when incomplete fits are no longer counted as measured.
No tracking or filter changes. No real camera test performed here.

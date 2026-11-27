# B53 single-instance top rejection and clean depth panel

Operator image: true top RED_UP, target RED_UP; lower blue base also has a raw Pose top label, causing global UNKNOWN. Local orientation agrees with the user-provided ground truth in this screenshot only.

Lower panel now starts from raw RGB instead of copying upper raw detections. It displays supported geometry and Pose dots for bases or direction-supported tops, no raw bbox outlines or masks. Upper remains network diagnostic with merged filter. A unique clipped-box IoU match (>=.5, margin >=.12) associates a raw Pose with Seg for local diagnostic; ambiguous matches unresolved. Add separately supported outline metric and conservative top size veto when white span or opposite supported outline sides imply >260 and <=400 mm. No positive top inference from a short span. No formal class mutation, no suppression of raw ROS outputs. Mixed/occluded masks can bias dimensions; this is a diagnostic veto, not production authority.

Terminal reports per-candidate match/angle separately even if global task remains UNKNOWN; rejected top candidates do not block unique remaining top, unmatched or uncertain candidates still block. 0 mm intersection distinct from nonzero face extent. No camera/map site association or motion authorization. Both panels and worker rate unchanged.

Tests added in nvwa_common/test/test_preview_size_evidence.cpp. Compile with g++ -std=c++17 -O2 -UNDEBUG -I nvwa_common/include -I /usr/include/eigen3 nvwa_common/test/test_preview_size_evidence.cpp -o /tmp/b53_size && /tmp/b53_size. No ROS or hardware execution verified remotely.

## Integrated viewer
Both SHM and rendered DDS viewers now use MEIC_nvwa_vision_debug with a local 480x720 sidebar. No extra image subscriptions or mailbox changes; task diagnostics are independently timestamped (not claimed to match the lower snapshot exactly), expire at 500 ms, and update at 5 Hz while video remains independent. No automatic task terminal or periodic viewer stats prints by default; B53_CONSOLE_STATS=1 enables numeric console logs for debugging. ROS startup/error logs remain. Manual legacy task terminal script retained but not launched. Sidebar uses OpenCV ASCII fonts, no extra packages. No tower structure or actuation verification. Existing filtered preview and raw ROS contract remain unchanged.

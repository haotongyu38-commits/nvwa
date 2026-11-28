# B53 Chinese debug panel

Default rendered viewer sidebar is Chinese when Pillow and a CJK font are available. Ubuntu 22.04: `sudo apt install python3-pil fonts-noto-cjk` if missing. No automatic package installation or system configuration. `B53_DEBUG_LANG=en` retains the English sidebar; `B53_DEBUG_FONT=/path/to/font.ttc` selects a local font. No font files are bundled. Missing font or Pillow falls back to English with a single viewer startup warning. Headless operation unchanged.

The sidebar refreshes at the existing 5 Hz cadence. It retains read-only status, task evidence validity and local-only/global flip distinction, shows FPS cards, confirmation progress and up to six instances prioritized by top candidates and size rejection. Other instances are counted, not discarded. Native C++ overlay labels (RED350, BLUE350, TOP200, F, etc.) remain ASCII and both image panels are unchanged. No inference, geometry or SHM protocol changes.

Test: `python3 scripts/test_b53_debug_panel.py` (without ROS). Chinese renderer fixture requires Pillow and a CJK font; otherwise it explicitly reports skip and checks fallback. GUI/real-camera performance must be verified on the host.

"""Run from workspace: python3 scripts/test_b53_debug_panel.py (no ROS required)."""
import numpy as np
from b53_debug_panel import decision,scene_decision,render_panel,compose,HEIGHT,WIDTH,zh_decision,chinese_font_path,_render_english,_render_chinese
r={"up":"RED_UP","red_angle_deg":"0","blue_angle_deg":"180","top_candidate":"true","class_id":"2","instance":"0"}
assert decision(r,"RED_UP")[0]=="MATCH / NO FLIP"
assert decision(r,"BLUE_UP")[0]=="FLIP 180 DEG"
assert decision(dict(r,up="MIXED",red_angle_deg="90"),"RED_UP")[0]=="FLIP 90 DEG"
assert scene_decision([r],{"unresolved_top":"0","flip_ready":"true"},"RED_UP")=="MATCH / NO FLIP"
assert scene_decision([r],{"unresolved_top":"0","flip_ready":"false","flip_frames":"3"},"RED_UP").startswith("WAIT")
assert scene_decision([r,r],{"unresolved_top":"0","local_flip_ready":"true"},"RED_UP").startswith("UNKNOWN")
assert scene_decision([r],{"unresolved_top":"1"},"RED_UP").startswith("UNKNOWN")
for ok in (True,False):
    panel=render_panel({},30.,30.,20.,ok,{"unresolved_top":"0"},[r],"RED_UP","MANUAL",100.,0)
    assert panel.shape==(HEIGHT,WIDTH,3) and panel.dtype==np.uint8
    for h in (360,720):
        frame=np.full((h,640,3),123,np.uint8)
        canvas=compose(frame,panel)
        assert canvas.shape==(720,640+WIDTH,3) and np.array_equal(canvas[:h,:640],frame)
assert zh_decision("MATCH / NO FLIP")=="方向匹配 · 无需翻转"
assert zh_decision("FLIP 180 DEG")=="建议翻转 180°"
assert zh_decision("WAIT / CONSENSUS 2/5")=="等待多帧确认"
args=({},30.,30.,20.,True,{"unresolved_top":"0","flip_ready":"true"},[r],"RED_UP","MANUAL",100.,0)
assert _render_english(*args).shape==(HEIGHT,WIDTH,3)
if chinese_font_path():
    panel=_render_chinese(*args,chinese_font_path())
    assert panel.shape==(HEIGHT,WIDTH,3) and panel.dtype==np.uint8
    assert np.unique(panel.reshape(-1,3),axis=0).shape[0]>20
    print("PASS Chinese renderer")
else:
    print("SKIP Chinese renderer (Pillow/CJK font unavailable); English fallback checked")
print("PASS B53 debug panel fixtures")

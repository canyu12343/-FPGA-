"""Run the operator form entirely off-screen, with synthetic controls and no camera."""
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest.mock import patch
import tkinter as tk
import json
import field_form as gui
from field_intake import store,GOAL
from dev_pixels import require


def test():
    with TemporaryDirectory() as folder:
        base=Path(folder).resolve()
        name="hallway_20000101_000000"
        dest=base/name
        store(dest/"operator_presets.json",dict(default="S",boxes_cm={"S":[20,8,10],"X":[10,8,4]},
              height_cm="35",range_cm="40",pitch_deg="20",appearance={"S":"印刷纸箱","X":"纯白盒"}))
        root=tk.Tk()
        root.withdraw()
        root.lift=lambda:None
        received=[]
        seen=[]
        def mock(out,private,receipt):
            require(out==dest,"wrong destination")
            received.append(receipt)
            store(out/"counts"/(str(len(received))+".json"),
                dict(split=receipt["split"],band=receipt["dist_tier_mm"],pairs=8,verified=True))
        def loop():
            from time import monotonic
            import tkinter.ttk as ttk
            def widgets(node):
                for sub in node.winfo_children():
                    yield sub
                    yield from widgets(sub)
            items=list(widgets(root))
            press,=[w for w in items if isinstance(w,tk.Button)]
            partition,band,pose,box,mat,light=[w for w in items if isinstance(w,ttk.Combobox)]
            height,distance,angle,l,w,h,yaw=[e for e in items if isinstance(e,ttk.Entry) and
                                           not isinstance(e,ttk.Combobox)]
            def enter(e,val):
                e.delete(0,"end")
                e.insert(0,str(val))
            def capture():
                press.invoke()
                end=monotonic()+1.5
                while press["state"]=="disabled":
                    if monotonic()>=end:raise AssertionError("operator feedback timed out")
                    root.update()
            require(box.get()=="小纸箱" and "小纸箱" in press.cget("text"),"object name")
            require(mat.get()=="印刷纸箱","preset")
            require(not angle.get(),"a saved pitch note is not a live measurement")
            enter(angle,"31.4")
            capture()
            require(received[0]["pitch_deg"]==31.4,"manual pitch note")
            require(len(received)==1 and received[0]["yaw_note"]==0 and yaw.get()=="35","angle")
            capture()
            require(len(received)==2 and received[1]["yaw_note"]==35,"second pose")
            box.set("手机白盒")
            require(l.get()=="10" and h.get()=="4" and mat.get()=="纯白盒","white carton")
            partition.set("盲测")
            require(not distance.get() and not yaw.get() and not angle.get(),"development pose carried into holdout")
            capture()
            require(len(received)==2,"missing holdout pose")
            for widget,value in ((distance,41),(yaw,-20),(h,5),(angle,32)):enter(widget,value)
            capture()
            require(len(received)==3 and received[-1]["split"]=="blind_eval","private selection")
            band.set("1 m")
            require(not distance.get() and not angle.get(),"previous tape distance or pitch note carried over")
            capture()
            require(len(received)==3,"missing distance")
            pose.set("新位置一")
            require(not height.get() and not angle.get(),"stale pose")
            require(not yaw.get(),"private pose must be explicitly entered")
            partition.set("开发")
            require(box.get()=="中纸箱" and yaw.get()=="0","first one metre suggestion")
            for wid,v in ((height,45),(distance,94),(yaw,0)):enter(wid,v)
            box.set("中纸箱")
            for wid,v in ((l,30),(w,18),(h,18)):enter(wid,v)
            mat.set("印刷纸箱")
            capture()
            require(box.get()=="中纸箱" and yaw.get()=="35","one metre second pose")
            capture()
            require(box.get()=="手机白盒" and yaw.get()=="35" and distance.get()=="94" and h.get()=="4","one metre third pose")
            capture()
            require(len(received)==6,"expected exactly six manual clicks")
            require([r["box_id"] for r in received[-3:]]==["M","M","X"],"mixed identities")
            band.set("2 m")
            require(box.get()=="中纸箱" and yaw.get()=="35" and not distance.get(),"2 m suggestions")
            enter(distance,197)
            capture()
            require(box.get()=="大纸箱" and yaw.get()=="-35" and distance.get()=="197","second 2 m shot")
            band.set("3 m")
            require(box.get()=="大纸箱" and yaw.get()=="35" and not distance.get(),"3 m suggestion")
            seen.append(True)
        root.mainloop=loop
        try:
            with patch.object(gui,"RESULTS",base),patch.object(gui,"collect",mock),patch.object(gui.tk,"Tk",return_value=root):
                gui.main(name)
            require(seen==[True],"missing UI checks")
        finally:root.destroy()
    print("PASS hidden form, operator-only trigger, material, split, pose reset and two views")

if __name__=="__main__":test()

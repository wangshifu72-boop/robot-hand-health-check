"""Write Shadow Hand variants without wrist joints. usage: make_wristless.py <menagerie> <outdir>"""
import sys, os, mujoco
root, out = sys.argv[1:3]
for side in ("right", "left"):
    p = side[0] + "h_"
    for fix in (False, True):
        s = mujoco.MjSpec.from_file(f"{root}/shadow_hand/{side}_hand.xml")
        s.meshdir = os.path.abspath(f"{root}/shadow_hand/assets")
        for j in ("WRJ1", "WRJ2"):
            s.delete(s.actuator(p + "A_" + j)); s.delete(s.joint(p + j))
        if fix:
            for b in ("ffknuckle", "mfknuckle", "rfknuckle", "lfmetacarpal"):
                s.add_exclude(bodyname1=p + "palm", bodyname2=p + b)
        s.compile()
        open(f"{out}/shadow_{side}_nowrist{'_fixed' if fix else ''}.xml", "w", encoding="utf-8").write(s.to_xml())

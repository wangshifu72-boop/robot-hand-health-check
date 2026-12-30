"""Mass that comes from geoms that never collide (visual meshes). usage: visual_mass.py model..."""
import mujoco,sys
for p in sys.argv[1:]:
    try:
        a=mujoco.MjModel.from_xml_path(p); s=mujoco.MjSpec.from_file(p)
        for g in s.geoms:
            if g.contype==0 and g.conaffinity==0: g.mass=0
        b=s.compile()
    except Exception as e: print("%-60s"%p[-60:],"skip",str(e).split("\n")[0][:90]); continue
    d=a.body_mass-b.body_mass; k=[(a.body(i).name,round(float(d[i]),4)) for i in range(a.nbody) if d[i]>1e-6]
    print("%-60s"%p[-60:],"total %.3f, from visuals %.4f"%(a.body_mass.sum(),d.sum()),k[:5])

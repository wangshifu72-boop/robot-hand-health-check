import mujoco, re
for s in ("left","right"):
    u=open(f"third_party/up/dexhand021_{s}.urdf",encoding="utf-8").read()
    links=re.findall(r'<link name="([^"]+)"\s*>(.*?)</link>',u,re.S); M={n:float(re.search(r'<mass value="([^"]+)"',b)[1]) for n,b in links if "<mass" in b}
    print(s,"URDF total %.3f"%sum(M.values()),{k:round(v,3) for k,v in M.items() if v>.03})
    for f in ("","_simplified"):
        m=mujoco.MjModel.from_xml_path(f"third_party/up/dexrobot_mujoco/dexrobot_mujoco/models/dexhand021_{s}{f}.xml")
        print("  mjcf"+f,"total %.3f"%m.body_mass.sum(),{m.body(i).name:round(float(m.body_mass[i]),3) for i in range(m.nbody) if m.body_mass[i]>.03})

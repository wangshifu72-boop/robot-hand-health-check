"""BrainCo converter: mass of each converted MJCF against the mass in its URDF.

Run from the root of a brainco-description checkout (it writes zz_<tag>_*.xml into the mjcf folders):
  python brainco_converter_mass.py urdf_to_mjcf.py <tag> <file.urdf> [...]
"""
import subprocess,sys,mujoco,xml.etree.ElementTree as ET,os
from concurrent.futures import ThreadPoolExecutor as T
files=sys.argv[3:]; conv,tag=sys.argv[1:3]
def go(u):
    decl=sum(float(x.get("value")) for x in ET.parse(u).getroot().iterfind("link/inertial/mass"))
    o=os.path.join(os.path.dirname(os.path.dirname(u)),"mjcf",f"zz_{tag}_"+os.path.basename(u)[:-5]+".xml")
    os.makedirs(os.path.dirname(o),exist_ok=True)
    r=subprocess.run([sys.executable,conv,u,"-o",o],capture_output=True,text=True)
    if r.returncode: return u,decl,"conv fail "+r.stderr[-120:]
    try: m=mujoco.MjModel.from_xml_path(o)
    except Exception as e: return u,decl,"load fail "+str(e)[:120]
    return u,decl,round(float(m.body_mass.sum()),4)
with T(4) as ex:
    for u,d,x in ex.map(go,files): print(tag,os.path.basename(u),"urdf %.4f"%d,"mjcf",x,flush=True)

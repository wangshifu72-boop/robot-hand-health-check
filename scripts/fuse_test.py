"""Does MuJoCo's URDF import (fusestatic) merge a fixed child link's inertia correctly? No meshes, hand-computed reference."""
import mujoco, numpy as np
def rpy(r,p,y):
    c,s=np.cos,np.sin
    return np.array([[c(y),-s(y),0],[s(y),c(y),0],[0,0,1]])@np.array([[c(p),0,s(p)],[0,1,0],[-s(p),0,c(p)]])@np.array([[1,0,0],[0,c(r),-s(r)],[0,s(r),c(r)]])
def urdf(jr,cc,cr,geom):
    g='<collision><geometry><box size=".02 .02 .02"/></geometry></collision>' if geom else ''
    f=lambda v:" ".join(map(str,v))
    return f'''<robot name="t"><link name="base"/><joint name="j" type="revolute"><parent link="base"/><child link="a"/><axis xyz="0 0 1"/><limit lower="-1" upper="1" effort="1" velocity="1"/></joint>
<link name="a"><inertial><origin xyz="0.01 0.02 0.03"/><mass value="0.1"/><inertia ixx="1e-4" iyy="1.2e-4" izz="0.9e-4" ixy="0" ixz="0" iyz="0"/></inertial>{g}</link>
<joint name="fix" type="fixed"><parent link="a"/><child link="b"/><origin xyz="0 0.07 0" rpy="{f(jr)}"/></joint>
<link name="b"><inertial><origin xyz="{f(cc)}" rpy="{f(cr)}"/><mass value="0.3"/><inertia ixx="3e-4" iyy="2e-4" izz="1.5e-4" ixy="2e-5" ixz="0" iyz="1e-5"/></inertial>{g}</link></robot>'''
def ref(jr,cc,cr):
    R=rpy(*jr);Q=R@rpy(*cr);I=np.array([[3e-4,2e-5,0],[2e-5,2e-4,1e-5],[0,1e-5,1.5e-4]])
    P=[(.1,np.array([.01,.02,.03]),np.diag([1e-4,1.2e-4,.9e-4])),(.3,np.array([0,.07,0])+R@np.array(cc),Q@I@Q.T)]
    c=sum(m*x for m,x,_ in P)/.4;return c,sum(J+m*((x-c)@(x-c)*np.eye(3)-np.outer(x-c,x-c)) for m,x,J in P)
if __name__=="__main__":
    print("MuJoCo",mujoco.__version__)
    H=np.pi/2
    for name,jr,cc,cr in [("no rotation",(0,0,0),(.01,.02,.05),(0,0,0)),("joint yaw 90",(0,0,H),(.01,.02,.05),(0,0,0)),("joint rpy 90 0 90",(H,0,H),(.01,.02,.05),(0,0,0)),("joint 0.3 0.4 0.5",(.3,.4,.5),(.01,.02,.05),(0,0,0)),("inertial rotated",(0,0,0),(.01,.02,.05),(.3,.4,.5)),("both",(.3,.4,.5),(.01,.02,.05),(.6,.2,-.4))]:
        for geom in ((0,1) if "-a" in __import__("sys").argv else (0,)):
            for save in ((0,1) if "-a" in __import__("sys").argv else (0,)):
                try:
                    m=mujoco.MjModel.from_xml_string(urdf(jr,cc,cr,geom))
                    if save:
                        mujoco.mj_saveLastXML("work/fuse/t.xml",m); m=mujoco.MjModel.from_xml_path("work/fuse/t.xml")
                    b=m.nbody-1;c,I=ref(jr,cc,cr);R=np.zeros(9);mujoco.mju_quat2Mat(R,m.body_iquat[b]);R=R.reshape(3,3);J=R@np.diag(m.body_inertia[b])@R.T
                    print(f"  {name:20s} geom={geom} resaved={save} nbody={m.nbody} mass={m.body_mass[b]:.3f} com err {np.linalg.norm(c-m.body_ipos[b])*1e3:7.3f} mm, inertia err {np.abs(I-J).max()/np.abs(I).max()*100:6.1f} %")
                except Exception as e: print("  ",name,geom,save,str(e)[:100])

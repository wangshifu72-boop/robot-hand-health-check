import mujoco, sys, json
m=mujoco.MjModel.from_xml_path("third_party/up/dexrobot_mujoco/dexrobot_mujoco/models/dexhand021_right.xml"); d=mujoco.MjData(m)
d.ctrl[m.actuator("act_r_f_joint2_1").id]=.3; q=[]
for i in range(400):
    q.append(float(d.joint("r_f_joint2_1").qpos[0])); mujoco.mj_step(m,d)
json.dump(q,open(f"results/fig_{mujoco.__version__}.json","w")); print(mujoco.__version__,q[-3:],q[50],q[100],q[200])

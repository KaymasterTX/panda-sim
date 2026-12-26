"""Kinematic cross-check and simulated servo test. No real robot is involved."""
import json
import sys
from pathlib import Path
from math import sin, cos, pi
from panda_lab import load, measure, mj, np

# Local joint origins and rotations, from Franka's franka_arm.xacro.
# https://github.com/frankarobotics/franka_ros/tree/develop/franka_description/robots/common
origins = [(0,0,.333,0), (0,0,0,-pi/2), (0,-.316,0,pi/2),
           (.0825,0,0,pi/2), (-.0825,.384,0,-pi/2), (0,0,0,pi/2), (.088,0,0,pi/2)]

def rz(q):
    return np.array([[cos(q),-sin(q),0],[sin(q),cos(q),0],[0,0,1]])

def manufacturer_fk(q):
    p, r = np.zeros(3), np.eye(3)
    for (x,y,z,a),angle in zip(origins,q):
        p += r @ [x,y,z]
        r = r @ [[1,0,0],[0,cos(a),-sin(a)],[0,sin(a),cos(a)]] @ rz(angle)
    flange = p+r[:,2]*.107
    hand = r @ rz(-pi/4)
    return {"flange":(flange,r), "tcp":(flange+.1034*hand[:,2],hand)}

def verify():
    m,d = load()
    assert m.nu == 8 and m.nq == 9
    refpos = measure(d,"tcp")[0]
    assert [m.joint(i).name for i in range(7)] == [f"joint{i}" for i in range(1,8)]
    rng = np.random.default_rng(1213)
    poses = np.vstack([d.qpos[:7].copy(),rng.uniform(*m.jnt_range[:7].T,size=(100,7))])
    errors = {"flange":[],"tcp":[]}
    for q in poses:
        d.qpos[:7] = q
        mj.mj_forward(m,d)
        for name,(ref,ori) in manufacturer_fk(q).items():
            p,r = measure(d,name)
            angle = 2*np.arcsin(min(1.0,np.linalg.norm(r-ori)/np.sqrt(8)))
            errors[name].append((1000*np.linalg.norm(p-ref),np.degrees(angle)))
            if not np.allclose(p, d.sensor(name+"_framepos").data, rtol=1e-7, atol=1e-10):
                raise AssertionError(f"{name} position disagrees with the frame sensor")
    result = {"version":mj.__version__,"hardware_validation":False,
              "note":"Kinematic agreement with nominal Franka URDF only. Joint samples are not collision-filtered trajectories.",
              "poses":len(poses),"seed":1213, "home_tcp_mm":(refpos*1000).tolist()}
    for name,values in errors.items():
        mm,deg = np.max(values,axis=0)
        assert mm < .001 and deg < .001
        result[name] = dict(max_error_mm=float(mm),max_error_deg=float(deg))
    mj.mj_resetDataKeyframe(m,d,0)
    mj.mj_step(m,d,nstep=round(2/m.opt.timestep))
    mj.mj_forward(m,d)
    result["after_2s_unloaded_home_command_tcp_mm"] = (1000*measure(d,"tcp")[0]).tolist()
    start = d.qpos[0]
    d.ctrl[0] = .1
    mj.mj_step(m,d,nstep=round(1/m.opt.timestep))
    result["joint1_change_rad_after_1s"] = float(d.qpos[0]-start)
    assert abs(d.qpos[0]-start-.1)<.005 and not any(d.warning.number) and np.isfinite(d.qpos).all()
    print(json.dumps(result,indent=2))
    if "--save" in sys.argv:
        Path(__file__).with_name("verification.json").write_text(json.dumps(result,indent=2)+"\n",encoding="utf-8")

if __name__ == "__main__":
    verify()

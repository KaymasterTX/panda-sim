"""Panda coordinate viewer for MuJoCo Studio, local simulation only."""
from pathlib import Path
import sys
import xml.etree.ElementTree as ET

HERE = Path(__file__).resolve().parent
import mujoco as mj
import numpy as np


def build_xml():
    """Add non-colliding frame markers without changing the original physics."""
    arm = ET.parse(HERE / "panda.xml").getroot()
    scene = ET.parse(HERE / "scene.xml").getroot()
    arm.set("model", "Franka Emika Panda | base, flange and TCP")
    arm.append(ET.Comment("Derived from Google DeepMind Menagerie. KaymasterTX merged the scene, converted STL collisions to OBJ, added reference frames and sensors."))
    visual = scene.find("visual")
    visual.find("global").attrib.update(azimuth="128", elevation="-23")
    arm.append(visual)
    ET.SubElement(arm, "statistic", center=".26 0 .38", extent="1.35")
    arm.find("asset").extend(scene.find("asset"))
    arm.find("worldbody").extend(scene.find("worldbody"))

    def frame(body, name, z, length, radius):
        parent = arm.find(f".//body[@name='{body}']")
        ET.SubElement(parent, "site", name=name, pos=f"0 0 {z}", size=str(radius*1.5),
                      rgba="1 .67 .11 1", group="1")
        for i,(axis,color) in enumerate(zip("xyz",("1 .08 .05 1",".08 .85 .24 1",".05 .38 1 1"))):
            xyz = [0,0,z]
            xyz[i] += length
            end = " ".join(map(str,xyz))
            ET.SubElement(parent, "site", name=f"{name}_{axis}", type="capsule",
                          fromto=f"0 0 {z} {end}", size=str(radius), rgba=color, group="1")
            ET.SubElement(parent, "site", type="sphere", pos=end, rgba=color,
                          size=str(1.7*radius), group="1")

    frame("link0","base",0,.205,.0045)
    frame("link7","flange",.107,.108,.0025)
    frame("hand","tcp",.1034,.095,.0035)
    sensors = ET.SubElement(arm,"sensor")
    for name in ("flange","tcp"):
        for kind in ("framepos","framequat"):
            ET.SubElement(sensors,kind,name=f"{name}_{kind}",objtype="site",
                          objname=name,reftype="site",refname="base")
    ET.indent(arm)
    ET.ElementTree(arm).write(HERE/"panda_axes.xml",encoding="utf-8",xml_declaration=True)


def load():
    m = mj.MjModel.from_xml_path(str(HERE / "panda_axes.xml"))
    d = mj.MjData(m)
    mj.mj_resetDataKeyframe(m,d,m.key("home").id)
    mj.mj_forward(m,d)
    return m,d


def measure(d, name):
    base = d.site("base")
    tip = d.site(name)
    R = base.xmat.reshape(3,3).T
    return R @ (tip.xpos - base.xpos), R @ tip.xmat.reshape(3,3)


def run():
    from mujoco.studio import app, launch_native, viewer_protocol
    from mujoco.studio.dear_imgui import dear_imgui as ui

    class PandaView(app.App):
        def build_gui(self):
            super().build_gui()
            if not self.config.show_options or self.model is None or self.data is None:
                return
            if any(mj.mj_name2id(self.model,mj.mjtObj.mjOBJ_SITE,s)<0 for s in ("base","tcp","flange")):
                return
            visible,_ = ui.Begin("Options",True)
            if visible:
                ui.SeparatorText("Panda  /  base frame")
                tcp,rot = measure(self.data,"tcp")
                flange,_ = measure(self.data,"flange")
                if ui.BeginTable("##PandaCoordinates",3):
                    for row in [("mm","TCP","Flange"), *[(a,f"{t:.2f}",f"{f:.2f}")
                                  for a,t,f in zip("XYZ",tcp*1000,flange*1000)]]:
                        ui.TableNextRow()
                        for value in row:
                            ui.TableNextColumn()
                            ui.TextUnformatted(value)
                    ui.EndTable()
                quat = np.empty(4)
                mj.mju_mat2Quat(quat,np.ascontiguousarray(rot).reshape(9))
                ui.SeparatorText("TCP orientation")
                ui.TextUnformatted(f"w  {quat[0]: .4f}      x  {quat[1]: .4f}")
                ui.TextUnformatted(f"y  {quat[2]: .4f}      z  {quat[3]: .4f}")
                if self.model.nkey and ui.Button("Return to home"):
                    self.ux_state.key_idx = 0
                    self.reset_physics()
            ui.End()

    m,d = load()
    launch_native.run(viewer_protocol.ViewerConfig(title="Franka Panda | MuJoCo Studio",
                      gfx="opengl_headless",width=1240,height=820),model=m,data=d,
                      plugins=[PandaView(),*app.SIM_PLUGINS])


if __name__ == "__main__":
    if "--build" in sys.argv:
        build_xml()
    else:
        run()

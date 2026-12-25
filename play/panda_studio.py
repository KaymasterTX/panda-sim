"""Panda jog controls in MuJoCo Studio 4.1. Keep Studio in charge of stepping."""
import math
import sys
import time
from dataclasses import dataclass

import mujoco as mj
import numpy as np
from mujoco.studio import app, launch_native, messages, plugin, sim, sim_history, viewer_protocol
from mujoco.studio.dear_imgui import dear_imgui as ui
from panda_play import Arm, HIGH, LOW, MOVES, SPEED


@dataclass(frozen=True)
class Action(messages.Event):
    name: str


@dataclass(frozen=True)
class Held(messages.Snapshot):
    keys: tuple = ()
    slow: bool = False
    stamp: float = 0.


@dataclass(frozen=True)
class Status(messages.Snapshot):
    tcp: bool = True
    closed: bool = False
    demo: str = ""
    hint: str = "F down / G grip / R up"


def rotation(axis, angle):
    q, mat = np.empty(4), np.empty(9)
    mj.mju_axisAngle2Quat(q, np.eye(3)[axis], angle)
    mj.mju_quat2Mat(mat, q)
    return mat.reshape(3, 3)


def angles(mat):
    # Relative orientation Rz(yaw) Ry(pitch) Rx(roll) from the initial tool pose.
    return np.degrees([math.atan2(mat[2,1],mat[2,2]),
                       math.atan2(-mat[2,0],math.hypot(mat[2,1],mat[2,2])),
                       math.atan2(mat[1,0],mat[0,0])])


class Control(plugin.SimPlugin):
    """Only this plugin writes the jog targets. The native StepControl calls mj_step."""
    def __init__(self, arm):
        self.a = arm
        self.home = arm.orientation.copy()
        self.start()

    def start(self):
        self.tcp = True
        self.held = Held()
        self.last = self.a.d.time
        self.previous = None
        self.limit = ""
        self.grip = 255.

    def direct(self):
        self.tcp = False
        self.held = Held()
        self.a.demo.clear()
        self.limit = ""

    def on_model(self):
        return self.handle.model is self.a.m and self.handle.data is self.a.d

    @messages.handler
    def reset(self, e: messages.ResetEvent):
        if self.on_model():
            self.a.reset()
            self.start()

    @messages.handler
    def reload_scene(self, e: messages.LoadModelEvent):
        if self.on_model() and not e.path:
            self.a = Arm()
            self.home = self.a.orientation.copy()
            self.start()
            self.handle.set_model(self.a.m, data=self.a.d)
            return True
        return False

    @messages.handler
    def state_edit(self, e: messages.StateEvent):
        # Yield to the native Joints, Controls and State editors on manual edits.
        if self.on_model() and e.state_sig & int(mj.mjtState.mjSTATE_CTRL | mj.mjtState.mjSTATE_QPOS):
            self.direct()

    @messages.handler
    def scrub(self, e: sim_history.SimHistorySnapshot):
        if self.on_model() and e.index < 0:
            self.direct()

    @messages.handler
    def held_input(self, e: Held):
        self.held = e
        if e.keys:
            self.a.demo.clear()

    @messages.handler
    def command(self, e: Action):
        if not self.on_model():
            return
        a = self.a
        if e.name == "native":
            self.direct()
        elif e.name == "tcp" and not self.tcp:
            # Take over at the present pose, including the present wrist angle.
            a.q[:] = a.d.qpos[:7]
            a.target[:] = a.tip.xpos
            a.orientation[:] = a.tip.xmat.reshape(3,3)
            self.start()
            self.grip = float(a.d.ctrl[7])
            a.closed = self.grip < 127.5
        elif e.name == "grip" and self.tcp:
            a.demo.clear()
            a.closed = not a.closed
            self.grip = 0. if a.closed else 255.
        elif e.name == "stop":
            a.demo.clear()
            self.held = Held()
        elif e.name == "demo":
            a.start_demo()
            self.start()

    def move(self, keys, dt, slow):
        a = self.a
        self.limit = ""
        if not keys:
            return
        v = np.zeros(3)
        rot = a.orientation.copy()
        for key in keys:
            if key in MOVES:
                v += MOVES[key]
            elif key in ("x-","x+","y-","y+","z-","z+"):
                speed = math.radians(7. if slow else 30.)
                rot = rotation("xyz".index(key[0]), speed*dt*(1 if key[1]=="+" else -1)) @ rot
        step = (.024 if slow else SPEED) * dt / max(1.,np.linalg.norm(v))
        # From outside the training box, allow a smooth jog back towards it.
        pos = np.clip(a.target+step*v, np.minimum(LOW,a.target), np.maximum(HIGH,a.target))
        if np.array_equal(pos,a.target) and np.array_equal(rot,a.orientation):
            self.limit = "Travel limit"
            return
        old = a.orientation.copy()
        a.orientation[:] = rot
        if a.solve(pos):
            a.target[:] = pos
        else:
            a.orientation[:] = old
            self.limit = "IK limit - reverse direction"

    def advance(self, dt):
        a = self.a
        if a.demo:
            action, duration = a.demo[0]
            if action in ("close","open"):
                a.closed = action == "close"
                self.grip = 0. if a.closed else 255.
            self.move((action,) if action in MOVES else (),dt,False)
            a.timer += dt
            if a.timer + 1e-9 >= duration:
                a.demo.pop(0)
                a.timer = 0.
        else:
            fresh = time.monotonic()-self.held.stamp < .25
            self.move(self.held.keys if fresh else (),dt,self.held.slow)
        a.d.ctrl[:7] = a.q + a.d.qfrc_bias[:7]/a.kp
        a.d.ctrl[7] = self.grip
        if not a.lifted and a.block.xpos[2] > .065 and a.pinch():
            a.lifted = True

    def status(self):
        a = self.a
        if not self.tcp:
            return Status(False,False,"","Use Inspector > Controls")
        demo = a.demo[0][0] if a.demo else ""
        if demo:
            hint = "Demo / " + {"f":"lower","r":"lift","d":"move right"}.get(demo,demo)
        elif self.limit:
            hint = self.limit
        elif a.success():
            hint = "Placed on target!"
        elif a.closed:
            hint = "Holding block" if a.pinch() else "Closing / no block"
        else:
            hint = "F down / G grip / R up"
        return Status(True,a.closed,demo,hint)

    @messages.handler
    def prepare(self, e: messages.PreStepEvent):
        if e.model is not self.a.m or e.data is not self.a.d:
            return
        dt = e.data.time-self.last
        if dt < -1.e-8:
            self.direct()
            self.last = e.data.time
        if dt >= .009999 or self.previous is None or not self.tcp:
            self.last = e.data.time
            if self.tcp:
                self.advance(max(0.,min(.05,dt)))
            status = self.status()
            if status != self.previous:
                self.handle.send_to_viewer(status)
                self.previous = status


class PandaStudio(app.App):
    def __init__(self, home):
        self.home = home
        self.status_arm = Status()
        self.slow = False
        self.closeup = False
        self.rot_mode = False
        super().__init__()

    def valid(self):
        return (self.model is not None and self.data is not None and not self.model_path
                and self.model.nu == 8 and self.model.nv == 15
                and mj.mj_name2id(self.model,mj.mjtObj.mjOBJ_SITE,"tcp") >= 0)

    def align_camera(self):
        super().align_camera()
        if self.valid():
            cam = self.viewer.camera
            cam.lookat[:] = (.465,0,.120) if self.closeup else (.275,0,.305)
            cam.distance = .55 if self.closeup else 1.24
            cam.azimuth = 90.
            cam.elevation = -27.

    @messages.handler(priority=0)
    def scene_ready(self, e: messages.PostModelEvent):
        if self.valid():
            self.viewer.vis_options.sitegroup[1] = 0
            self.align_camera()

    @messages.handler
    def notice(self, e: Status):
        self.status_arm = e

    def send(self,name):
        self.viewer.send_to_sim(Action(name))

    def demo(self):
        if self.status_arm.demo:
            self.send("stop")
        else:
            self.reset_physics()
            self.viewer.send_to_sim(messages.RequestPauseEvent(pause_state=sim.PauseState.UNPAUSED))
            self.send("demo")

    def handle_keyboard_events(self):
        # Space, Backspace, stepping, etc. keep their Studio meanings.
        if self.valid() and not ui.GetIO().WantCaptureKeyboard:
            if ui.IsKeyPressed(ui.Key.P,False) and self.status_arm.tcp:
                self.demo()
                return
            if self.status_arm.tcp:
                if ui.IsKeyPressed(ui.Key.G,False):
                    self.send("grip")
                    return
                if any(ui.IsKeyDown(getattr(ui.Key,k.upper())) for k in MOVES):
                    return
        super().handle_keyboard_events()

    def panel(self):
        st = self.status_arm
        ui.SeparatorText("Panda  /  control")
        if ui.RadioButton("TCP jog",st.tcp) and not st.tcp:
            self.send("tcp")
        ui.SameLine()
        if ui.RadioButton("Joint controls",not st.tcp) and st.tcp:
            self.send("native")
        ui.TextUnformatted(st.hint)
        held = []
        io = ui.GetIO()
        paused = self.step_control_state.get_pause_state() != sim.PauseState.UNPAUSED
        if st.tcp:
            if not io.WantCaptureKeyboard and not paused:
                held.extend(k for k in MOVES if ui.IsKeyDown(getattr(ui.Key,k.upper())))
            if ui.RadioButton("Move",not self.rot_mode):
                self.rot_mode = False
            ui.SameLine()
            if ui.RadioButton("Rotate",self.rot_mode):
                self.rot_mode = True
            ui.SameLine()
            _,self.slow = ui.Checkbox("Fine",self.slow)
            if ui.BeginTable("##motion",2):
                for i,(neg,pos) in enumerate([("a","d"),("s","w"),("f","r")]):
                    for sign,key in [("-",neg),("+",pos)]:
                        ui.TableNextColumn()
                        axis = "XYZ"[i]
                        label = f"R{axis} {sign}" if self.rot_mode else f"{axis} {sign}    {key.upper()}"
                        ui.Button(label,ui.Vec2(-1,24))
                        if ui.IsItemActive() and not paused:
                            held.append(axis.lower()+sign if self.rot_mode else key)
                ui.EndTable()
            if ui.Button("Open   G" if st.closed else "Close   G",ui.Vec2(-1,25)):
                self.send("grip")
            if paused:
                ui.TextUnformatted("Paused - Space to run")
        else:
            ui.TextWrapped("Move actuator1-7 in Controls. Actuator8 opens the gripper. TCP jog resumes here.")
        self.viewer.send_to_sim(Held(tuple(set(held)),self.slow or io.KeyShift,time.monotonic()))
        if ui.Button("Stop demo" if st.demo else "Reset + demo",ui.Vec2(111,23)):
            self.demo()
        ui.SameLine()
        if ui.Button("Overview" if self.closeup else "Close-up",ui.Vec2(-1,23)):
            self.closeup = not self.closeup
            self.align_camera()
        groups = self.viewer.vis_options.sitegroup
        _,axes = ui.Checkbox("Frames",bool(groups[1]))
        groups[1] = int(axes)
        ui.SameLine()
        ui.TextUnformatted(f"Grip {self.data.qpos[7:9].sum()*1000:.1f} mm")

    def telemetry(self):
        d = self.data
        tip = d.site("tcp")
        ui.SeparatorText("Panda  /  tool")
        ui.TextUnformatted("TCP in base  (mm)")
        ui.TextUnformatted("   ".join(f"{name} {v:.1f}" for name,v in zip("XYZ",tip.xpos*1000)))
        ui.TextUnformatted("Roll / Pitch / Yaw vs start (deg)")
        ui.TextUnformatted("     ".join(f"{v: .1f}" for v in angles(tip.xmat.reshape(3,3) @ self.home.T)))
        ui.SeparatorText("7 joints  /  actuator torque")
        if ui.BeginTable("##feedback",4):
            for row in [("Axis","deg","deg/s","N m"), *[
                    (f"J{i+1}", f"{math.degrees(d.qpos[i]):.1f}",
                     f"{math.degrees(d.qvel[i]):.1f}",f"{d.qfrc_actuator[i]:.2f}") for i in range(7)]]:
                ui.TableNextRow()
                for item in row:
                    ui.TableNextColumn()
                    ui.TextUnformatted(item)
            ui.EndTable()

    def build_gui(self):
        super().build_gui()
        if not self.valid():
            return
        for title,show,draw in [("Options",self.config.show_options,self.panel),
                                ("Inspector",self.config.show_inspector,self.telemetry)]:
            if show:
                visible,_ = ui.Begin(title,True)
                if visible:
                    draw()
                ui.End()


def check():
    """Exercise the Studio controller and dynamics without opening a window."""
    arm = Arm()
    control = Control(arm)
    arm.start_demo()
    steps = round(.010 / arm.dt)
    for _ in range(1500):
        control.advance(steps * arm.dt)
        mj.mj_step(arm.m, arm.d, nstep=steps)
        if not arm.demo:
            break
    # Advance one idle control tick so the final jog limit gives way to the result.
    control.advance(steps * arm.dt)
    assert not arm.demo and arm.success(), "Pick-and-place did not finish on target"
    assert not any(arm.d.warning.number) and np.isfinite(arm.d.qpos).all()
    print("PASS", control.status().hint, "block (mm):", np.round(arm.block.xpos * 1000, 2))


def main():
    a = Arm()
    view = PandaStudio(a.orientation.copy())
    ctrl = Control(a)
    launch_native.run(viewer_protocol.ViewerConfig(
        title="Panda Control | MuJoCo Studio",gfx="opengl_headless",width=1280,height=840),
        model=a.m, data=a.d, plugins=[view,ctrl,*app.SIM_PLUGINS])


if __name__ == "__main__":
    try:
        if "--test" in sys.argv:
            check()
        else:
            main()
    except Exception:
        if sys.stderr is not None:
            raise
        import ctypes
        import traceback
        ctypes.windll.user32.MessageBoxW(None,traceback.format_exc(),"Panda Studio",16)

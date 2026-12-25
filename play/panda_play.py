"""Panda desktop pick-and-place trainer. Run with -B, or add --test for a headless check."""
import os
import sys
import time
import traceback
import xml.etree.ElementTree as ET
from pathlib import Path
from functools import lru_cache

ROOT = Path(__file__).resolve().parent.parent
import numpy as np
import mujoco as mj

ORIGIN = np.array([.450, 0., .150])
GOAL = np.array([.580, 0.])
LOW = np.array([.320, -.160, .021])
HIGH = np.array([.580, .160, .180])
SPEED = .105
MOVES = {"w": (0,1,0), "s": (0,-1,0), "a": (-1,0,0), "d": (1,0,0),
         "r": (0,0,1), "f": (0,0,-1)}


def model():
    src = ROOT / "models" / "franka_emika_panda"
    xml = ET.parse(src / "panda_axes.xml").getroot()
    xml.find("compiler").set("meshdir", str(src / "assets"))
    xml.find("option").attrib.update(cone="elliptic", impratio="20")
    xml.remove(xml.find("keyframe"))
    xml.find("visual/headlight").attrib.update(ambient=".40 .42 .45", diffuse=".29 .29 .29")
    xml.find("visual/rgba").set("haze", ".34 .42 .49 1")
    xml.find("asset/texture[@type='skybox']").attrib.update(rgb1=".17 .27 .36", rgb2=".49 .59 .68")
    xml.find("asset/texture[@name='groundplane']").attrib.update(
        rgb1=".255 .32 .38", rgb2=".265 .33 .39", markrgb=".33 .4 .47")
    xml.find("asset/material[@name='groundplane']").attrib.update(reflectance="0", texrepeat="10 10")
    world = xml.find("worldbody")
    for light in list(world.findall("light")):
        world.remove(light)
    ET.SubElement(world, "light", pos="1 -.8 1.6", dir="-.43 .53 -1", directional="true",
                  diffuse=".51 .49 .46", specular=".14 .14 .14")
    ET.SubElement(world, "light", pos=".6 .6 1", dir="-.1 -.6 -1", directional="true",
                  diffuse=".12 .14 .16", specular=".06 .06 .06", castshadow="false")
    # The markings are visual only. The original plane is the contact surface.
    def mark(x, y, dx, dy, color, height=.0002):
        ET.SubElement(world, "site", type="box", pos=f"{x} {y} {height}",
                      size=f"{dx} {dy} .00008", rgba=color)
    for x in (.275, .665):
        mark(x, 0, .0008, .207, ".44 .55 .61 1")
    for sign in (-1, 1):
        mark(.47, sign*.207, .195, .0008, ".44 .55 .61 1")
        for x in np.arange(.30,.66,.025):
            mark(x, sign*.201, .00065, .003, ".44 .55 .61 1")
    gx, gy = GOAL
    mark(gx, gy, .044, .044, ".016 .42 .32 1")
    for sign in (-1, 1):
        mark(gx + sign*.044, gy, .0015, .0455, ".25 .98 .75 1", .0005)
        mark(gx, gy + sign*.044, .0455, .0015, ".25 .98 .75 1", .0005)
    mark(gx, gy, .009, .001, ".70 1 .85 1", .0005)
    mark(gx, gy, .001, .009, ".70 1 .85 1", .0005)
    box = ET.SubElement(world, "body", name="block", pos=".45 0 .021")
    ET.SubElement(box, "freejoint")
    ET.SubElement(box, "geom", name="cube", type="box", size=".021 .021 .021",
                  mass=".040", friction="1.5 .005 .0001", condim="4", solref=".005 1",
                  rgba=".99 .34 .055 1")
    return mj.MjModel.from_xml_string(ET.tostring(xml, encoding="unicode"))


class Arm:
    def __init__(self):
        self.m = m = model()
        self.d = mj.MjData(m)
        self.ik = mj.MjData(m)
        self.jac = np.zeros((6, m.nv))
        self.reg = 0.0001 * np.eye(6)
        self.kp = m.actuator_gainprm[:7, 0]
        self.tip = self.d.site("tcp")
        self.block = self.d.body("block")
        self.fingers = {m.body(name).id for name in ("left_finger", "right_finger")}
        self.dt = float(m.opt.timestep)
        self.reset()

    def reset(self):
        mj.mj_resetData(self.m, self.d)
        self.target = ORIGIN.copy()
        # Downward tool pose at (450, 0, 150) mm. Only reset initializes qpos.
        self.q = np.array([0., .032055, 0., -2.565258, 0., 2.597313, -np.pi/4])
        self.d.qpos[:7] = self.q
        self.d.qpos[7:9] = .04
        self.d.ctrl[:] = [*self.q, 255.]
        mj.mj_forward(self.m, self.d)
        self.orientation = self.tip.xmat.reshape(3, 3).copy()
        self.closed = False
        self.lifted = False
        self.demo = []
        self.timer = 0.
        self.limited = False
        self.substep = 0

    def solve(self, pos):
        # Damped least-squares IK on a separate state. The simulation follows
        # these targets via the seven Menagerie actuators, including their limits.
        data = self.ik
        data.qpos[:7] = self.q
        for _ in range(8):
            mj.mj_kinematics(self.m, data)
            mj.mj_comPos(self.m, data)
            # The site is fixed in 'hand'. Calculate its world transform.
            body = data.body("hand")
            rot = body.xmat.reshape(3, 3)
            xyz = body.xpos + rot @ self.m.site_pos[self.tip.id]
            delta = self.orientation @ rot.T
            err = np.array([*(pos-xyz), (delta[2,1]-delta[1,2])/2,
                            (delta[0,2]-delta[2,0])/2, (delta[1,0]-delta[0,1])/2])
            if err @ err < 1.e-12:
                self.q[:] = data.qpos[:7]
                return True
            mj.mj_jac(self.m, data, self.jac[:3], self.jac[3:], xyz, body.id)
            j = self.jac[:, :7]
            dq = j.T @ np.linalg.solve(j @ j.T + self.reg, err)
            lo, hi = self.m.jnt_range[:7].T
            data.qpos[:7] = np.clip(data.qpos[:7]+dq, lo+.05, hi-.05)
        return False

    def pinch(self):
        touched = set()
        for c in self.d.contact:
            a, b = self.m.geom_bodyid[c.geom]
            if a == self.block.id:
                touched.add(b)
            if b == self.block.id:
                touched.add(a)
        return self.fingers <= touched

    def success(self):
        p = self.block.xpos
        # Check the full footprint, including any rotation, and wait for rest.
        radius = .021 * np.abs(self.block.xmat.reshape(3,3)[:2]).sum(axis=1)
        return (self.lifted and not self.closed and p[2] < .023 and
                np.all(np.abs(p[:2]-GOAL)+radius <= .044) and
                np.linalg.norm(self.d.qvel[9:]) < .025 and not self.pinch())

    def start_demo(self):
        self.reset()
        # Replay the very same jog keys used by the human operator.
        self.demo = [("f", 1.80), ("close", .72), ("r", 1.70), ("d", 1.60),
                     ("f", 2.00), ("open", .66), ("r", 1.55)]

    def tick(self, keys=(), slow=False):
        if self.demo:
            action, duration = self.demo[0]
            if action in ("close", "open"):
                self.closed = action == "close"
            keys = (action,)
            slow = False
            self.timer += self.dt
            if self.timer + 1.e-9 >= duration:
                self.demo.pop(0)
                self.timer = 0.
        if self.substep == 0:
            directions = [MOVES[k] for k in keys if k in MOVES]
            self.limited = False
            if directions:
                v = np.sum(directions, axis=0)
                step = (.024 if slow else SPEED) * (5*self.dt) / max(1., np.linalg.norm(v))
                pos = np.clip(self.target + v*step, LOW, HIGH)
                if np.array_equal(pos, self.target) or not self.solve(pos):
                    self.limited = True
                else:
                    self.target[:] = pos
        self.substep = (self.substep+1) % 5
        self.d.ctrl[:7] = self.q + self.d.qfrc_bias[:7]/self.kp
        self.d.ctrl[7] = 0. if self.closed else 255.
        mj.mj_step(self.m, self.d)
        if not self.lifted and self.block.xpos[2] > .065 and self.pinch():
            self.lifted = True


def check():
    arm = Arm()
    arm.start_demo()
    while arm.demo:
        action = arm.demo[0][0]
        while arm.demo and arm.demo[0][0] == action:
            arm.tick()
        print(action, "TCP", (arm.tip.xpos*1000).round(2), "block",
              (arm.block.xpos*1000).round(2), "contact", arm.pinch())
    assert arm.success()
    print("PASS", arm.d.time)


def coach(arm):
    if arm.demo:
        name = {"r":"上升", "f":"下降", "d":"右移", "close":"闭合夹爪", "open":"松开夹爪"}
        action = arm.demo[0][0]
        return "正在演示  /  " + name[action], "按 P 停止演示，或直接手动接管"
    if arm.success():
        return "放置成功", "按退格键重新练习，或继续操作"
    xyz = arm.tip.xpos
    block = arm.block.xpos
    near = np.max(np.abs(xyz[:2]-block[:2])) < .010
    if arm.closed:
        if arm.pinch():
            if np.max(np.abs(block[:2]-GOAL)) < .012:
                if xyz[2] > .027:
                    return "按住 F 下降到底", "对准绿色区域，等方块接触桌面"
                return "按空格松开夹爪", "放稳后按 R 抬起夹爪"
            if xyz[2] < .089:
                return "已夹住，按住 R 上升", "先抬高方块，再向右移动"
            if abs(block[1]) < .012:
                return "按住 D 向右移到底", "移到绿色区域上方，松开 D"
            return "移到绿色区域上方", "用 W A S D 移动，按住 Shift 微调"
        if arm.d.qpos[7:9].sum() < .027:
            return "没有夹住，按空格张开", "按退格键重新对准方块"
        return "夹爪正在闭合", "等双指夹住方块再上升"
    if (np.any(block[:2] < LOW[:2]-.012) or np.any(block[:2] > HIGH[:2]+.012)):
        return "方块已离开练习范围", "按退格键重新开始"
    if near:
        if xyz[2] > .026:
            return "按住 F 下降到底", "对准橙色方块后，夹爪会在抓取高度停下"
        return "按空格闭合夹爪", "稍等半秒，看到夹住提示后再抬起"
    if xyz[2] < .070:
        return "按住 R 抬高夹爪", "先越过方块，再水平移动"
    dx, dy = (block[:2]-xyz[:2])*1000
    return "用 W A S D 对准方块", f"还需移动   X {dx:+.0f} mm     Y {dy:+.0f} mm"


@lru_cache(maxsize=52)
def font(size, bold):
    from PIL import ImageFont
    file = "msyhbd.ttc" if bold else "msyh.ttc"
    configured = os.environ.get("PANDA_FONT")
    if configured:
        return ImageFont.truetype(configured, size)
    if "WINDIR" in os.environ:
        path = Path(os.environ["WINDIR"]) / "Fonts" / file
        if path.is_file():
            return ImageFont.truetype(str(path), size)
    raise RuntimeError("Set PANDA_FONT to the path of a Chinese TTF or TTC font.")


class Pendant:
    WIDTH, HEIGHT = 352, 696
    buttons = {
        "w": (98,316,170,373), "r": (260,316,332,373),
        "a": (20,380,92,437), "s": (98,380,170,437),
        "d": (176,380,248,437), "f": (260,380,332,437),
        "space": (20,451,332,500),
        "p": (20,515,171,561), "reset": (181,515,332,561),
        "v": (20,571,171,613), "c": (181,571,332,613)
    }
    def __init__(self):
        self.state = None
        self.rect = (0,0,1,1)
        self.pixels = None

    def layout(self,w,h):
        scale = min(h/self.HEIGHT, w*.45/self.WIDTH, 1.6)
        width = int(round(scale*self.WIDTH/4))*4
        height = int(round(scale*self.HEIGHT))
        self.rect = (w-width,(h-height)//2,width,height)

    def hit(self,x,y):
        left, top, w, h = self.rect
        x, y = (x-left)*self.WIDTH/w, (y-top)*self.HEIGHT/h
        for key, (x0,y0,x1,y1) in self.buttons.items():
            if x0 <= x < x1 and y0 <= y < y1:
                return key

    def draw(self,arm,down,hover,axes,slow,view):
        from PIL import Image, ImageDraw
        left, top, w, h = self.rect
        xyz = tuple(np.rint(arm.tip.xpos*1000).astype(int))
        gap = max(0,round(arm.d.qpos[7:9].sum()*1000))
        head, note = coach(arm)
        demo = arm.demo[0][0] if arm.demo else ""
        active = frozenset(down) if not demo else frozenset([demo if demo in MOVES else "space"])
        state = (w,h,xyz,gap,head,note,demo,active,hover,axes,slow,view,arm.closed,arm.limited)
        if self.state == state:
            return self.pixels
        self.state = state
        sc = h/self.HEIGHT
        def pt(*values):
            return tuple(round(v*sc) for v in values)
        bg, surface, edge = "#101c29","#213345","#354b5e"
        fg, muted, accent = "#f2f7fa","#abbfd0","#59e6ba"
        im = Image.new("RGB",(w,h),bg)
        g = ImageDraw.Draw(im)
        def box(bounds,c,r=8,line=None):
            g.rounded_rectangle(pt(*bounds), radius=round(r*sc), fill=c, outline=line, width=max(1,round(sc)))
        def txt(x,y,s,size=14,c=fg,b=False,anchor="lm"):
            g.text(pt(x,y),s,fill=c,font=font(round(size*sc),b),anchor=anchor)
        txt(20,30,"PANDA",22,accent,True)
        txt(119,31,"抓放练习",18,fg,True)
        box((264,16,332,44),"#173d3a",14)
        txt(298,29,"演示中" if demo else "手动",13,accent,True,"mm")
        txt(20,62,"把橙色方块放到绿色区域",15,muted)
        box((20,86,332,160),"#153937",10)
        txt(33,108,head,17,accent,True)
        txt(33,137,note,13,"#c2e3dc")
        txt(20,188,"夹爪中心  /  基座坐标",14,muted)
        txt(332,188,"mm",14,muted,False,"rm")
        for i, (symbol, color, val) in enumerate(zip("XYZ",("#ff9a82",accent,"#87bcff"),xyz)):
            x = 20 + i*106
            txt(x,219,symbol,15,color,True)
            txt(x+23,219,str(val),21,fg,True)
        txt(20,253,"夹爪开度",14,muted)
        box((95,250,250,256),edge,3)
        if gap > 1:
            box((95,250,95+155*min(gap,80)/80,256),accent,3)
        txt(332,253,f"{gap} mm",15,fg,True,"rm")
        g.line(pt(20,274,332,274),fill=edge)
        txt(20,294,"按住移动",14,fg,True)
        txt(332,294,"已到边界" if arm.limited else ("精调  24 mm/s" if slow else "常速  105 mm/s"),
            13,"#ffb988" if arm.limited else muted,False,"rm")
        labels = {"w":"前  +Y","s":"后  −Y","a":"左  −X","d":"右  +X","r":"升  +Z","f":"降  −Z"}
        for key, (x0,y0,x1,y1) in self.buttons.items():
            x, y = (x0+x1)/2,(y0+y1)/2
            pressed = key in active
            hot = key == hover
            fill = "#31485c" if hot else surface
            color = bg if pressed else fg
            if key == "space":
                fill = "#8bf9d4" if hot or pressed else accent
                color = bg
            elif key in ("r","f"):
                fill = "#2a5274" if hot else "#203e59"
            elif pressed or (key=="c" and axes):
                fill = "#2f6960"
            box((x0,y0,x1,y1),accent if pressed else fill,8,accent if hot else None)
            if key in MOVES:
                txt(x,y-10,key.upper(),17,color,True,"mm")
                txt(x,y+11,labels[key],13,bg if pressed else "#cee0ee",False,"mm")
            else:
                title = {"space":"空格    "+("张开夹爪" if arm.closed else "闭合夹爪"),
                         "p":"P   "+("停止演示" if demo else "重置并演示"),
                         "reset":"退格    重置", "v":"V    切换视角",
                         "c":"C    "+("隐藏坐标轴" if axes else "显示坐标轴")}[key]
                txt(x,y,title,16 if key=="space" else 14,color,True,"mm")
        txt(20,641,"Shift  精调    /    左键拖动旋转    /    滚轮缩放",13,muted)
        txt(20,669,"视角  ·  "+view+"     按键方向以基座为准",13,muted)
        self.pixels = np.ascontiguousarray(np.asarray(im)[::-1])
        return self.pixels


class Play:
    views = [("全景", (.275,0,.307), 1.185, 90.,-27.),
             ("近景", (.46,0,.113), .52, 90.,-27.),
             ("俯视", (.46,0,.050), .66, 90.,-78.)]

    def __init__(self):
        self.arm = Arm()
        self.panel = Pendant()
        self.cam = mj.MjvCamera()
        self.opt = mj.MjvOption()
        self.opt.geomgroup[3] = 0
        self.axes = False
        self.keys = set()
        self.mouse = None
        self.drag = None
        self.hover = None
        self.view(0)

    def view(self,i):
        self.view_id = i % len(self.views)
        self.view_name, point, self.cam.distance, self.cam.azimuth, self.cam.elevation = self.views[self.view_id]
        self.cam.lookat[:] = point

    def clear(self):
        self.keys.clear()
        self.drag = self.mouse = self.hover = None

    def action(self,k):
        if k == "v":
            self.view(self.view_id+1)
        elif k == "c":
            self.axes = not self.axes
        elif k == "reset":
            self.clear()
            self.arm.reset()
            self.view(0)
        elif k == "p":
            self.clear()
            if self.arm.demo:
                self.arm.demo.clear()
            else:
                self.arm.start_demo()
        elif k == "space" or k in MOVES:
            self.arm.demo.clear()
            if k == "space":
                self.arm.closed = not self.arm.closed

    def on_key(self,window,key,scancode,event,mods):
        k = self.mapping.get(key)
        if k and event == glfw.PRESS:
            self.action(k)
            self.keys.add(k)
        elif k and event == glfw.RELEASE:
            self.keys.discard(k)

    def pointer(self,x,y):
        w,h = glfw.get_window_size(self.win)
        fw,fh = glfw.get_framebuffer_size(self.win)
        return x*fw/max(1,w), y*fh/max(1,h)

    def motion(self,win,x,y):
        x,y = self.pointer(x,y)
        self.hover = self.panel.hit(x,y)
        if self.mouse and self.mouse != self.hover:
            self.mouse = None
        if self.drag is not None:
            ox,oy = self.drag
            self.cam.azimuth -= (x-ox)*.32
            self.cam.elevation = np.clip(self.cam.elevation-(y-oy)*.27,-89.,-4.)
            self.drag = (x,y)
            self.view_name = "自由"

    def click(self,win,button,event,mods):
        if button != glfw.MOUSE_BUTTON_LEFT:
            return
        if event == glfw.RELEASE:
            self.mouse = self.drag = None
            return
        x,y = self.pointer(*glfw.get_cursor_pos(win))
        k = self.panel.hit(x,y)
        if k:
            self.action(k)
            self.mouse = k
        elif x < self.panel.rect[0]:
            self.drag = (x,y)

    def wheel(self,win,x,y):
        self.cam.distance = np.clip(self.cam.distance * .89**y,.23,2.1)
        self.view_name = "自由"

    def focus(self,win,focused):
        if not focused:
            self.clear()

    def controls(self):
        return self.keys | ({self.mouse} if self.mouse else set())

    def frame(self,w,h):
        a, panel, ctx = self.arm, self.panel, self.ctx
        panel.layout(w,h)
        left,top,pw,ph = panel.rect
        self.opt.sitegroup[1] = int(self.axes)
        mj.mjv_updateScene(a.m,a.d,self.opt,None,self.cam,mj.mjtCatBit.mjCAT_ALL,self.scene)
        # Show the vertical projection of the actual TCP. No collision geometry.
        pos = a.tip.xpos.copy()
        pos[2] = .0011
        if np.max(np.abs(pos[:2] - a.block.xpos[:2])) < .016 and a.block.xpos[2] < .025:
            pos[2] = .0430
        for size in ([.011,.001,.0004],[.001,.011,.0004]):
            geom = self.scene.geoms[self.scene.ngeom]
            mj.mjv_initGeom(geom, mj.mjtGeom.mjGEOM_BOX, np.array(size), pos,
                            np.eye(3).ravel(), np.array([.98,.99,1.,.94],np.float32))
            self.scene.ngeom += 1
        mj.mjr_render(mj.MjrRect(0,0,left,h),self.scene,ctx)
        mj.mjr_rectangle(mj.MjrRect(left,0,pw,h),16/255,28/255,41/255,1.)
        down = self.controls()
        pixels = panel.draw(a,down,self.hover,self.axes,"shift" in down,self.view_name)
        mj.mjr_drawPixels(pixels.ravel(),None,mj.MjrRect(left,h-top-ph,pw,ph),ctx)

    def run(self):
        global glfw
        import glfw
        if not glfw.init():
            raise RuntimeError("GLFW initialization failed")
        try:
            monitor = glfw.get_primary_monitor()
            x,y,sw,sh = glfw.get_monitor_workarea(monitor)
            height = min(840,sh-90)
            width = min(int(height*1.65),sw-60)
            glfw.window_hint(glfw.SAMPLES,4)
            glfw.window_hint(glfw.VISIBLE,glfw.FALSE)
            self.win = win = glfw.create_window(width,height,"Panda Play  |  MuJoCo   ·   机械臂抓放练习",None,None)
            if not win:
                raise RuntimeError("Could not create an OpenGL window")
            glfw.set_window_size_limits(win, min(860,width),min(558,height),glfw.DONT_CARE,glfw.DONT_CARE)
            glfw.set_window_pos(win, x+(sw-width)//2,y+(sh-height)//2+10)
            glfw.make_context_current(win)
            glfw.swap_interval(1)
            self.ctx = mj.MjrContext(self.arm.m, mj.mjtFontScale.mjFONTSCALE_100)
            self.scene = mj.MjvScene(self.arm.m,maxgeom=1000)
            self.mapping = {ord(k.upper()): k for k in (*MOVES,"v","c","p")}
            self.mapping.update({glfw.KEY_SPACE:"space",glfw.KEY_BACKSPACE:"reset",
                                 glfw.KEY_LEFT_SHIFT:"shift",glfw.KEY_RIGHT_SHIFT:"shift"})
            glfw.set_key_callback(win,self.on_key)
            glfw.set_cursor_pos_callback(win,self.motion)
            glfw.set_mouse_button_callback(win,self.click)
            glfw.set_scroll_callback(win,self.wheel)
            glfw.set_window_focus_callback(win,self.focus)
            self.frame(*glfw.get_framebuffer_size(win))
            glfw.swap_buffers(win)
            glfw.show_window(win)
            previous, remainder = time.perf_counter(), 0.
            while not glfw.window_should_close(win):
                glfw.poll_events()
                now = time.perf_counter()
                fw,fh = glfw.get_framebuffer_size(win)
                if not fw or not fh or glfw.get_window_attrib(win,glfw.ICONIFIED):
                    glfw.wait_events_timeout(.2)
                    previous = time.perf_counter()
                    continue
                remainder += min(now-previous,.050)
                previous = now
                pressed = self.controls()
                while remainder >= self.arm.dt:
                    self.arm.tick(pressed,"shift" in pressed)
                    remainder -= self.arm.dt
                self.frame(fw,fh)
                glfw.swap_buffers(win)
                # Cap the refresh rate even on high-refresh laptop displays.
                idle = 1/60 - (time.perf_counter()-now)
                if idle > 0:
                    time.sleep(idle)
        finally:
            if hasattr(self,"ctx"):
                self.ctx.free()
            if getattr(self,"win",None):
                glfw.destroy_window(self.win)
            glfw.terminate()


if __name__ == "__main__":
    if "--test" in sys.argv:
        check()
    else:
        try:
            Play().run()
        except Exception:
            if sys.stderr is not None:
                raise
            import ctypes
            ctypes.windll.user32.MessageBoxW(None,traceback.format_exc(),"Panda Play",16)

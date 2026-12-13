"""MuJoCo Studio 4.1 native viewer for the archived bicycle assembly."""
import argparse
from pathlib import Path
import time
import threading
import numpy as np
import mujoco as mj
from mujoco.studio import launch_native, messages, plugin, ux
from mujoco.studio.viewer_protocol import ViewerConfig
from mujoco.studio.dear_imgui import dear_imgui as ui

from studio_scene import DEFAULT_RUN, STAGES, Recording

TITLE = 'AIR5058  |  Bicycle assembly  -  MuJoCo Studio ' + mj.__version__
MINT = ui.Vec4(.39, .92, .78, 1.)
MUTED = ui.Vec4(.7, .77, .85, 1.)

class PlaybackPanel(plugin.ViewerPlugin):
    """Studio owns the camera and UI; only the timestamp is sent to the replay loop."""
    def __init__(self, clip, t, playing, view):
        self.clip = clip
        self.t = float(np.clip(t, 0., clip.duration))
        self.playing = playing
        self.speed = 1.
        self.repeat = False
        self.view = view
        self.last_clock = None
        self.frames = 0
        self.ready = threading.Event()
        self.target_time = self.t

    def set_view(self, view):
        self.view = view
        viewer = self.viewer
        camera = viewer.camera
        if view in ('free','hub'):
            mj.mjv_defaultFreeCamera(viewer.model,camera)
            viewer.camera_index = ux.TUMBLE_CAMERA_IDX
            if view=='free':
                camera.lookat[:] = [-.06,-.045,.255]
                camera.azimuth = 73.
                camera.elevation = -24.
                camera.distance = 1.79
            else:
                camera.lookat[:] = [.098,.076,.192]
                camera.azimuth = 77.
                camera.elevation = -24.
                camera.distance = .50
        else:
            key = viewer.model.camera(view).id
            viewer.camera_index = ux.set_camera(viewer.model,camera,key)

    @messages.handler
    def model_loaded(self, event: messages.PostModelEvent):
        self.set_view(self.view)
        self.last_clock = None

    def toggle(self):
        if self.t >= self.clip.duration:
            self.t = 0.
        self.playing = not self.playing

    def jump(self,t):
        self.t = float(np.clip(t,0.,self.clip.duration))

    def step(self,sign):
        self.playing = False
        times = self.clip.times
        i = times.searchsorted(self.t,side='right') if sign>0 else times.searchsorted(self.t,side='left')-1
        self.jump(times[max(0,min(len(times)-1,i))])

    @messages.handler
    def update(self, event: messages.UpdateEvent):
        if self.viewer.model.nq != self.clip.model.nq:
            return
        now = time.monotonic()
        if self.last_clock is not None and self.playing:
            self.t += self.speed*(now-self.last_clock)
            if self.t>=self.clip.duration:
                if self.repeat:
                    self.t %= self.clip.duration
                else:
                    self.t = self.clip.duration
                    self.playing = False
        self.last_clock = now
        self.frames += 1
        if self.frames==3:
            print(f'Studio ready | {self.frames} frames | recorded time {self.viewer.data.time:.3f} s | '
                  f'{self.viewer.model.nbody} bodies | {self.view} camera',flush=True)
            self.ready.set()
        if not ui.GetIO().WantCaptureMouse and self.view in ('free','hub'):
            ux.move_camera_with_mouse(self.viewer.model,self.viewer.camera,fly_camera=False)
        if ui.GetIO().WantCaptureKeyboard and ui.IsAnyItemActive():
            return
        if ui.IsKeyPressed(ui.Key.Space,False):
            self.toggle()
        if ui.IsKeyPressed(ui.Key.LeftArrow):
            self.step(-1)
        if ui.IsKeyPressed(ui.Key.RightArrow):
            self.step(1)
        for i,t in enumerate(self.clip.landmarks):
            if ui.IsKeyPressed(getattr(ui.Key,'N'+str(i)),False):
                self.jump(t)
        for k,cam in [('F','free'),('H','hub'),('W','wrist'),('T','wide')]:
            if ui.IsKeyPressed(getattr(ui.Key,k),False):
                self.set_view(cam)

    def controls(self):
        n = int(self.clip.stage[self.clip.index(self.t)])
        ui.TextColored(MINT,f'{n} / 7    {STAGES[n]}')
        ui.SameLine()
        ui.TextColored(MUTED,'   PLAYING' if self.playing else '   PAUSED')
        ui.SetNextItemWidth(318.)
        changed,value = ui.SliderFloat('##timeline',self.t,0.,self.clip.duration,
                                       f'%.2f / {self.clip.duration:.2f} s')
        if changed:
            self.jump(value)
            self.playing = False
        if ui.Button('Pause' if self.playing else 'Play',ui.Vec2(72,0)):
            self.toggle()
        ui.SameLine()
        if ui.Button('From start'):
            self.jump(0.)
            self.playing = True
        ui.SameLine()
        if ui.Button('<'):
            self.step(-1)
        ui.SameLine()
        if ui.Button('>'):
            self.step(1)
        ui.SameLine()
        _, self.repeat = ui.Checkbox('Loop',self.repeat)
        ui.TextUnformatted('Speed')
        for scale in [.25,.5,1.,2.]:
            ui.SameLine()
            if ui.Button(('*' if self.speed==scale else '')+f'{scale:g}x',ui.Vec2(59,0)):
                self.speed = scale
        ui.Separator()
        ui.TextUnformatted('Step')
        for i in range(1,8):
            ui.SameLine()
            if ui.Button(str(i),ui.Vec2(31,0)):
                self.jump(self.clip.landmarks[i])
            if ui.IsItemHovered():
                ui.SetTooltip(STAGES[i])
        for i,(name,key) in enumerate([('Orbit','free'),('Hub','hub'),('Wrist','wrist'),('Top','wide'),('Rack','bay')]):
            if i:
                ui.SameLine()
            if ui.Button(name,ui.Vec2(57,0)):
                self.set_view(key)
        if ui.Button('Socket close-up'):
            self.jump(80.8 if self.clip.seed==30 else self.clip.landmarks[6]-2.)
            self.set_view('wrist')
            self.playing = False
        ui.SameLine()
        if ui.Button('Tightening'):
            self.jump(self.clip.landmarks[6]+4.)
            self.set_view('hub')
            self.playing = False
        ui.Separator()
        obs = next((r for r in reversed(self.clip.measurements) if r['sim_s']<=self.t),None)
        if obs is not None and n>=5:
            if 'turns' in obs:
                line = f"Ring   {obs['turns']:.3f} turns    {obs['advance_mm']:.2f} mm"
            else:
                line = f"Offset  {obs['offset_mm']:.2f} mm    Teeth  {abs(obs['tooth_deg']):.2f} deg"
            ui.TextColored(MINT,line)
        ui.TextColored(MUTED,'Space  play / pause    Arrows  step')
        ui.TextColored(MUTED,'F  orbit    H  hub    W  wrist    T  top')

    @messages.handler
    def draw_panel(self, event: messages.BuildGuiEvent):
        if self.viewer.model.nq != self.clip.model.nq:
            return
        ui.SetNextWindowPos(ui.Vec2(15,15),ui.Cond.Once.value)
        ui.SetNextWindowBgAlpha(.94)
        flags = ui.WindowFlags.AlwaysAutoResize.value | ui.WindowFlags.NoSavedSettings.value
        opened,_ = ui.Begin('AIR5058   /   7-step replay',flags=flags)
        try:
            if opened:
                self.controls()
        finally:
            ui.End()
        self.target_time = self.t

def launch(a):
    clip = Recording(a.run)
    panel = PlaybackPanel(clip,a.at,not a.paused,a.view)
    model = clip.model
    data = mj.MjData(model)
    clip.sample(data,panel.t)
    cfg = ViewerConfig(title=TITLE,width=1320,height=810,gfx=a.gfx)
    with launch_native.launch(cfg,plugins=[panel]) as handle:
        previous = None
        while handle.is_running():
            t = panel.target_time
            if t != previous:
                clip.sample(data,t)
                previous = t
            model,data = handle.sync(model,data)
            if model is not clip.model:
                raise RuntimeError('This viewer is tied to a single recording.')
            time.sleep(1./90 if panel.playing else 1./35)

if __name__ == '__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--run',type=Path,default=DEFAULT_RUN)
    p.add_argument('--at',type=float,default=0.)
    p.add_argument('--paused',action='store_true')
    p.add_argument('--view',default='free',choices=['free','hub','wrist','wide','bay'])
    p.add_argument('--gfx',default='opengl_software')
    launch(p.parse_args())

"""Offline only. Left camera is fixed, the inset follows the part or wrist camera."""
from live import run
from rig import build, BASE
from appearance import enhanced
from report import font, text, read, INK, GOLD
from scene_setup import draw_setup
from cameras import OVERVIEW, detail
import mujoco as mj
import numpy as np
import argparse, os, subprocess
from pathlib import Path
from scipy.spatial.transform import Rotation
from PIL import Image,ImageDraw

NAMES = ['空爪就绪','交接碟片','碟片落座','放置锁环','交接工具','对齿与试转','扶轮旋入','归还工具']
NOTES = ['从散件开始','看碟片能否跟着接收爪抬起','将碟片中心孔套在花鼓上','手腕退开后检查锁环位置',
         '右爪接过工具，试提高度 16 mm','看锁环是否跟随套筒转动','跟踪锁环相对花鼓的转角','接回工具，分段拔出后放回支架']
WHITE = '#f8fcfc'
MINT = '#84e0cc'
MUTE = '#b8cdd0'

def pose(m,key,eye,target,fov):
    z = np.asarray(eye)-target
    z /= np.linalg.norm(z)
    x = np.cross([0.,0.,1.],z)
    x /= np.linalg.norm(x)
    R = np.column_stack([x,np.cross(z,x),z])
    i = m.camera(key).id
    m.cam_pos[i] = eye
    m.cam_quat[i] = np.roll(Rotation.from_matrix(R).as_quat(),1)
    m.cam_fovy[i] = fov

class Replay:
    def __init__(self,folder):
        self.folder = folder
        self.rec = read(folder)
        self.z = dict(np.load(folder/'states.npz'))
        if self.rec.get('independent',{}).get('settled') and self.rec['sim_s']>self.z['time'][-1]:
            self.z['qpos'][-1] = self.z['checkpoints'][-1]
            self.z['time'][-1] = self.rec['sim_s']
        self.m = build(draw_setup(self.rec['seed']))
        self.d = mj.MjData(self.m)
        self.big = mj.Renderer(self.m,height=508,width=856,max_geom=2200)
        self.small = mj.Renderer(self.m,height=340,width=340,max_geom=2200)
        if not enhanced():
            self.m.vis.headlight.diffuse[:] = [.35,.35,.35]
        pose(self.m,'overhead',*OVERVIEW)
        self.rows = [v for v in self.rec['observations'] if 'offset_mm' in v]

    def render(self,rend,key):
        rend.update_scene(self.d,camera=key)
        rend.scene.flags[mj.mjtRndFlag.mjRND_SHADOW] = enhanced()
        return Image.fromarray(rend.render())

    def frame(self,i):
        t = self.z['time'][i]
        stage = self.z['step'][i]
        name = self.z['label'][i]
        self.d.qpos[:] = self.z['qpos'][i]
        mj.mj_forward(self.m,self.d)
        img = Image.new('RGB',(1280,720),INK)
        d = ImageDraw.Draw(img)
        text(d,32,27,'双臂自行车碟片装配    /    视觉伺服试跑',32,WHITE,True)
        text(d,1248,36,f"MuJoCo   ·   种子 {self.rec['seed']}   ·   1.0×   ·   {t:06.2f} s",21,MUTE,False,'rt')
        img.paste(self.render(self.big,'overhead'),(28,89))
        key,desc = 'inspection','装配近景回放'
        if stage==6 or stage==5 and name in ('hover','aligned','inserted','probe'):
            key,desc = 'wrist','腕部视角回放'
        elif name=='withdraw tool':
            key,desc = 'closeup','轮心视角回放'
        else:
            p,q,f = detail(self,stage,t)
            pose(self.m,key,p,q,f*1.34)
            mj.mj_camlight(self.m,self.d)
        text(d,910,93,desc,23,MINT,True)
        img.paste(self.render(self.small,key),(910,135))
        latest = [q for q in self.rows if q['sim_s']<=t]
        note = NOTES[stage]
        line1,line2='',''
        if stage in (5,6) and latest:
            row = latest[-1]
            if 'turns' in row:
                line1 = f"相对转数    {row['turns']:.3f} 圈"
                line2 = f"轴向推进    {row['advance_mm']:.2f} mm"
            else:
                line1 = f"中心偏差    {row['offset_mm']:.2f} mm"
                line2 = f"齿向偏差    {abs(row['tooth_deg']):.2f}°"
                if 'probe_deg' in row:
                    line2 = f"试转响应    {row['probe_deg']:.2f}°"
        elif stage==7 and latest and 'turns' in latest[-1]:
            line1 = f"旋入结束    {latest[-1]['turns']:.3f} 圈"
            line2 = f"轴向推进    {latest[-1]['advance_mm']:.2f} mm"
        if line1:
            text(d,910,497,'最近一次视觉测量',19,MUTE)
            text(d,910,529,line1,23,WHITE,True)
            text(d,910,564,line2,23,WHITE,True)
        else:
            text(d,910,503,'控制输入',20,MUTE)
            text(d,910,540,'RGB-D、关节编码器、指垫力',21,WHITE)
        text(d,32,621,f'{stage} / 7    {NAMES[stage]}',28,GOLD,True)
        if stage==5 and name=='hover':
            note = '接近时注入一次平移和旋转偏差'
        if stage==7 and t>self.z['time'][-1]-.8:
            note = '工具已放回支架，两爪已松开'
        text(d,411,625,note,23,WHITE)
        d.rectangle((30,684,1250,690),fill='#45626b')
        d.rectangle((30,684,30+int(1220*t/self.z['time'][-1]),690),fill=MINT)
        return img

    def close(self):
        self.big.close()
        self.small.close()

if __name__=='__main__':
    ap = argparse.ArgumentParser()
    ap.add_argument('folder',type=Path)
    ap.add_argument('out',type=Path)
    a = ap.parse_args()
    player = Replay(a.folder)
    try:
        times = player.z['time']
        if a.out.suffix=='.jpg':
            img = Image.new('RGB',(1280,1080))
            for i,t in enumerate([10,24,43,66,80,89]):
                item = player.frame(abs(times-t).argmin())
                img.paste(item.resize((640,360)),(640*(i%2),360*(i//2)))
            img.save(a.out,quality=93)
        else:
            with subprocess.Popen([os.getenv('FFMPEG','ffmpeg'),'-v','error','-y','-f','rawvideo',
                 '-pix_fmt','rgb24','-s','1280x720','-r','12','-i','-','-an','-c:v','libx264',
                 '-threads','2','-preset','veryfast','-crf','18','-pix_fmt','yuv420p','-movflags',
                 '+faststart',str(a.out)],stdin=subprocess.PIPE) as proc:
                for i in range(len(times)):
                    proc.stdin.write(player.frame(i).tobytes())
                    if i%240==0:
                        print(i,len(times),flush=True)
                proc.stdin.close()
                if proc.wait():
                    raise RuntimeError('encoding failed')
    finally:
        player.close()

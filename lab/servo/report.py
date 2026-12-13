"""Draw a six-frame sheet from actual camera data and measured quantities."""
from pathlib import Path
import json, os
from functools import lru_cache
from PIL import Image, ImageDraw, ImageFont

ROOT = Path(__file__).resolve().parent/'evidence'
INK = '#142e39'
TEAL = '#076b68'
RED = '#a4412f'
GOLD = '#ffca74'

@lru_cache(None)
def font(n,bold):
    path = Path(os.getenv('CJK_FONTS','/usr/share/fonts/opentype/noto'))
    return ImageFont.truetype(str(path/('NotoSansCJK-'+('Bold' if bold else 'Regular')+'.ttc')),n,index=2)

def text(d,x,y,s,n,color=INK,bold=False,anchor='lt'):
    d.text((x,y),s,font=font(n,bold),fill=color,anchor=anchor)

def read(folder):
    return json.loads((folder/'result.json').read_text())

def sheet():
    success = ROOT/'full_30_offset'
    rows = {r['name']:r for r in read(success)['observations']}
    free = ROOT/'30_free'
    slip = read(free)['observations'][-1]
    q = list(rows.values())[-1]
    hover,aligned,probe = [rows[k] for k in ('hover','aligned','probe')]
    panels = [
        (success,'hover','带偏差接近',f"中心偏差 {hover['offset_mm']:.2f} mm   ·   齿向偏差 {hover['tooth_deg']:.2f}°"),
        (success,'aligned','看图纠偏后再下压',f"中心偏差 {aligned['offset_mm']:.2f} mm   ·   齿向偏差 {aligned['tooth_deg']:.2f}°"),
        (success,'probe','试转传动正常',f"工具转 {probe['tool_step_deg']:.2f}°   ·   锁环相对花鼓转 {probe['probe_deg']:.2f}°"),
        (success,'turn_09','旋入途中',f"全段共转 {q['turns']:.3f} 圈   ·   轴向推进 {q['advance_mm']:.2f} mm"),
        (ROOT/'30_opaque','hover','封盖挡住视线，停止','连续 3 帧看不到锁环，保持在上方'),
        (free,'probe','工具空转，停止',f"工具转 {slip['tool_step_deg']:.2f}°   ·   锁环相对花鼓只变 {abs(slip['probe_deg']):.2f}°")]
    im = Image.new('RGB',(1416,1212),'#f4f6f5')
    d = ImageDraw.Draw(im)
    d.rectangle((0,0,1416,136),fill=INK)
    text(d,40,25,'腕部相机如何看出锁环在转',43,'white',True)
    text(d,1374,38,'MuJoCo   /   第 5、6 步   /   种子 30',22,'#bdd8db',False,'rt')
    text(d,40,90,'蓝绿点标记套筒，黄紫点标记锁环，红青点标记花鼓。相机随工具转动，转数按锁环相对花鼓的角度累计。',23,'#dbedee')
    for i,(folder,name,title,note) in enumerate(panels):
        x,y = 36+(i%3)*455,159+(i//3)*486
        im.paste(Image.open(folder/(name+'.png')).convert('RGB').crop((19,31,403,415)).resize((384,384)),(x+24,y))
        color = TEAL if i<4 else RED
        text(d,x+24,y+398,title,27,color,True)
        text(d,x+24,y+438,note,20)
    d.line((60,1132,1355,1132),fill='#bacacc',width=2)
    text(d,60,1153,'前四幅取自七步连续试跑，后两幅为交接后的独立对照。图中读数来自 RGB-D，中空套筒与色标为仿真改动。',22,INK)
    im.save(ROOT/'腕部视觉伺服.jpg',quality=94,subsampling=0)

if __name__=='__main__':
    sheet()

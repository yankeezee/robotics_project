"""Draw the two stand-alone figures from the public aggregates. Requires Pillow."""
from pathlib import Path
import csv
from PIL import Image, ImageDraw, ImageFont

HERE = Path(__file__).resolve().parent
SCALE = 2
ink, muted, line = '#112F41', '#496579', '#D6E0E2'
teal, amber, blue = '#007465', '#BE5120', '#295F9B'


def table(file):
    with (HERE/file).open(encoding='utf-8') as f:
        return list(csv.DictReader(f))


def new(height):
    global im, draw
    im = Image.new('RGB', (1200*SCALE, height*SCALE), 'white')
    draw = ImageDraw.Draw(im)


def label(x, y, msg, px=19, color=ink, bold=False, anchor='lm'):
    for family in [('segoeui', 'segoeuib'), ('DejaVuSans', 'DejaVuSans-Bold')]:
        try:
            font = ImageFont.truetype(family[int(bold)]+'.ttf', px*SCALE)
            break
        except OSError:
            font = None
    if font is None:
        raise RuntimeError('Install Segoe UI or DejaVu Sans')
    draw.text((int(SCALE*x), int(SCALE*y)), msg, font=font, fill=color, anchor=anchor)


def stroke(x1,y1,x2,y2,c=line,w=1):
    draw.line(tuple(round(SCALE*v) for v in (x1,y1,x2,y2)), fill=c, width=w*SCALE)


def dot(x,y,c,r=8):
    draw.ellipse(tuple(round(SCALE*v) for v in (x-r,y-r,x+r,y+r)), fill=c)


def report(name):
    im.save(HERE / (name+'.png'), dpi=(240,240), optimize=True)


new(636)
rows = table('outcomes.csv')
label(30,37,'When did an early turn leave room to pass?',33,ink,True)
label(30,84,'Webots with RGB and 2D LiDAR   /   HuNavSim pedestrians   /   Eight matched starts per block',21,muted)
label(32,138,'Controller',18,muted,True)
label(568,138,'Mean minimum signed gap (cm)',18,muted,True,'mm')
label(957,138,'Overlap',18,muted,True,'mm')
label(1094,138,'Contact',18,muted,True,'mm')
stroke(30,164,1168,164)
xpos = lambda n: 620 + n * 16
for v in (-20,-15,-10,-5,0,5,10,15):
    x = xpos(v)
    stroke(x,204,x,533,muted if v == 0 else line,2 if v == 0 else 1)
    label(x,183,str(v),16,muted, v==0,'mm')
for j,(block, desc) in enumerate([('live-oncoming','Ordinary approach'), ('timed','Faster, central approach on a timer')]):
    y = 206 + j * 170
    label(31,y,desc,19,ink,True)
    for i,(p,title,c) in enumerate([('kalman','Nav2',blue),('predictive','Speed only',amber),('hybrid','Speed + turn',teal)]):
        h = y + 40 + i * 41
        r = next(r for r in rows if r['source'].startswith('H') and r['block']==block and r['policy']==p)
        gap = float(r['mean_min_gap_cm'])
        label(31,h,title,20,c,True)
        x = xpos(gap)
        stroke(xpos(0),h,x,h,c,9)
        dot(x,h,c)
        label(x + (16 if gap > 0 else -16),h,f'{gap:+.1f}',19,c,True,'lm' if gap > 0 else 'rm')
        for col,x in [('geometry_overlap',957), ('person_contact',1094)]:
            label(x,h,r[col]+' / 8',21,ink,True,'mm')
stroke(30,552,1168,552)
label(31,575,'Overlap uses a 30 cm pedestrian disk. Contact requires a shared Webots contact point.',18,ink)
label(31,605,'Hybrid turned in all 16 drives. The timed block also changed the pedestrian start and speed.   H1 / H2',17,muted)
report('history')

new(438)
label(30,37,'Forecast error at the same 63 starting points',31,ink,True)
label(30,78,'Ten visually annotated paths   /   320 × 180 pixels   /   Lower error is better',20,muted)
dot(40,123,blue)
label(58,123,'Hold position',18,ink)
dot(242,123,teal)
label(260,123,'Constant velocity',18,ink)
label(1092,123,'Paths improved',17,muted,True,'mm')
for v in range(0,81,10):
    x = 136 + 10*v
    stroke(x,162,x,330)
    label(x,352,str(v),16,muted,False,'mm')
for i,r in enumerate(r for r in table('forecast.csv') if r['sample']=='common-origins'):
    y = 185 + 60*i
    label(30,y,r['h_s'] + ' s',19,ink,True)
    left,right = [136 + 10*float(r[z]) for z in ('cv_px','hold_px')]
    stroke(left,y,right,y,muted,3)
    dot(left,y,teal)
    dot(right,y,blue)
    label(left-14,y,f"{float(r['cv_px']):.1f}",18,teal,True,'rm')
    label(right+14,y,f"{float(r['hold_px']):.1f}",18,blue,True)
    label(1092,y,r['better_paths']+' / 10',20,ink,True,'mm')
stroke(28,377,1168,377)
label(30,405,'Mean endpoint error in pixels, weighted equally by path. One standalone camera session.   V10',18,muted)
report('field')

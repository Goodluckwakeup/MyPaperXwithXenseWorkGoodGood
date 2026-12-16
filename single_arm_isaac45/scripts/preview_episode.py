"""Create a four-stream video and selected-frame contact sheet for review."""
from pathlib import Path
import argparse,json,subprocess
from PIL import Image,ImageDraw
parser=argparse.ArgumentParser();parser.add_argument('--episode',type=Path,required=True);args=parser.parse_args()
episode=args.episode
frames=[json.loads(x) for x in (episode/'capture/frames.jsonl').read_text().splitlines()]
preview=episode/'preview';preview.mkdir(exist_ok=True)
raw=episode/'capture/raw'
def tile(index):
    canvas=Image.new('RGB',(1280,960),'#eeeeee');draw=ImageDraw.Draw(canvas)
    for name,label,box in [('global','Global RGB',(0,0,640,480)),('wrist','Wrist RGB',(640,0,1280,480)),('left_tactile','Left tactile RGB',(0,480,640,960)),('right_tactile','Right tactile RGB',(640,480,1280,960))]:
        p=raw/f'{index:06}'/f'{name}.png'
        with Image.open(p) as source:
            im=source.convert('RGB');im.thumbnail((640,450))
            x0,y0,x1,y1=box;canvas.paste(im,(x0+(640-im.width)//2,y0+30+(450-im.height)//2))
        draw.rectangle((box[0],box[1],box[2],box[1]+27),fill='#222222')
        draw.text((box[0]+10,box[1]+8),label+' | t='+format(frames[index]['time_s'],'.2f')+'s | '+frames[index]['phase'],fill='white')
    return canvas
cmd=['ffmpeg','-hide_banner','-loglevel','error','-f','rawvideo','-pix_fmt','rgb24','-s','1280x960','-r','30','-i','-','-an','-c:v','libx264','-preset','fast','-crf','22','-pix_fmt','yuv420p','-n',str(preview/'four_streams.mp4')]
proc=subprocess.Popen(cmd,stdin=subprocess.PIPE)
try:
    for i in range(len(frames)):proc.stdin.write(tile(i).tobytes())
finally:proc.stdin.close()
if proc.wait()!=0:raise RuntimeError('Video encoding failed')
selected=[0,4,7,12,15,20,22.5,26.5]
sheet=Image.new('RGB',(1280,2*270),'white');draw=ImageDraw.Draw(sheet)
for k,t in enumerate(selected):
    index=round(t*30)
    with Image.open(raw/f'{index:06}'/'global.png') as im:
        im=im.convert('RGB');im.thumbnail((320,240));x=(k%4)*320;y=(k//4)*270;sheet.paste(im,(x,y+25));draw.text((x+6,y+7),f'{t:g}s {frames[index]["phase"]}',fill='black')
sheet.save(preview/'keyframes.png')
tile(360).save(preview/'four_streams_t12.png')
print(preview,flush=True)

"""Run: python join.py RENDER_DIR OUT_DIR"""
from PIL import Image,ImageDraw
import sys,os;sys.path.insert(0,os.path.join(os.path.dirname(os.path.abspath(__file__)),'..'));IN,OUT=sys.argv[1:3];from label import font
w=Image.new('RGB',(2400,790),(238,241,244));d=ImageDraw.Draw(w)
for i,(n,t) in enumerate((('s','Small phone: 140 × 64 × 7 mm'),('m','Medium phone: 162 × 74 × 8 mm'),('l','Large phone: 172 × 82 × 12 mm'))):
    w.paste(Image.open(f'{IN}/three_{n}.png').convert('RGB'),(i*800,90));d.text((i*800+20,25),t,font=font(22,'-Bold'),fill=(20,40,65))
w.save(f'{OUT}/08_phone_sizes.png')

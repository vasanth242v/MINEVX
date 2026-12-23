"""Draw callouts on the renders. Run: python label.py RENDER_DIR OUT_DIR CHECK.json (needs Pillow)"""
import json,sys,os
from PIL import Image,ImageDraw,ImageFont
F='C:/Windows/Fonts/%s.ttf'
K=1.55
def font(n,b=''): return ImageFont.truetype(F%('arialbd' if b else 'arial'),int(n*K))
def call(name,labels,out,pad=520,title=None):
    im=Image.open(f'{IN}/{name}.png').convert('RGB');A=json.load(open(f'{IN}/{name}.json'));W,H=im.size
    bg=(238,241,244);c=Image.new('RGB',(W+2*pad,H+(110 if title else 0)),bg);oy=110 if title else 0;c.paste(im,(pad,oy));d=ImageDraw.Draw(c)
    if title:d.text((24,18),title,font=font(30,'-Bold'),fill=(20,40,65))
    for side in(0,1):
        L=sorted([(A[q[0]][1]+(q[3][1] if len(q)>3 else 0),A[q[0]][0]+(q[3][0] if len(q)>3 else 0),q[1]) for q in labels if q[2]==side]);n=len(L);ys=[];gap=min(150,(H-80)/max(n,1))
        for y,_,_ in L: ys.append(max(oy+y*H,(ys[-1]+gap) if ys else oy+45))
        over=ys[-1]-(oy+H-50) if ys else 0
        if over>0:
            ys[-1]-=over
            for i in range(n-2,-1,-1): ys[i]=min(ys[i],ys[i+1]-gap)
        for (y,x,t),yy in zip(L,ys):
            px,py=pad+x*W,oy+y*H;f=font(22);lines=t.split('\n');tw=max([d.textlength(lines[0],font=font(22,'-Bold'))]+[d.textlength(q,font=font(19)) for q in lines[1:]])
            tx=18 if side==0 else pad+W+18;ex=tx+tw+8 if side==0 else tx-8
            kx=pad+14 if side==0 else pad+W-14
            d.line([(ex,yy),(kx,yy),(px,py)],fill=(255,255,255),width=5);d.line([(ex,yy),(kx,yy),(px,py)],fill=(20,40,65),width=2);d.ellipse([px-6,py-6,px+6,py+6],fill=(230,90,20),outline='white',width=2)
            for i,q in enumerate(lines): d.text((tx,yy-21*len(lines)+42*i),q,font=font(22,'-Bold') if i==0 else font(19),fill=(20,40,65))
    c.save(out)
if __name__=='__main__':
    IN,OUT,CHK=sys.argv[1:4]; os.makedirs(OUT,exist_ok=True); R=json.load(open(CHK))
    call('exploded',[('D500 head','LDROBOT D500 LiDAR\n360° map, up to 12 m',0),('10 D500 adapter','D500 adapter\nholes from the datasheet',1),('09 Tower plate','Tower plate\nalso fits your MK4 head',0),('08 Gas sensor carrier','Sensor carrier\nmethane, temperature, humidity',0),('06 Top deck','Top deck, 3 mm sheet',0),('Emergency stop button','Emergency stop',0),('Phone (example size)','Any phone\n140 to 172 mm long',1,(.06,-.01)),('14 Phone side jaw R','Sliding phone holder\ntilts and adjusts',1),('05 Electronics tray','Electronics tray',0,(-.13,-.01)),('01 Body','One-piece printed body',1,(.055,.025)),('07 Front bumper','Front bumper',1),('Tyre RF','100 mm wheel, one of 4',1)],f'{OUT}/02_exploded.png',title='MINEVX rover v4: main parts')
    call('inside',[('Raspberry Pi 4','Raspberry Pi 4',0),('ESP32 controller','ESP32\nmotors and 2 sensors',1),('Screw terminal board','Power terminals',1),('LED strip','LED strip light',0),('Power switch','Power switch',0),('Charge socket','Charge socket',1)],f'{OUT}/03_inside_upper.png',title='Inside, upper level')
    call('lower',[('Battery 3S2P 18650 pack','Battery 11.1 V 5.2 Ah',0),('Driver heat sink 0','Motor driver, left',0),('Driver heat sink 1','Motor driver, right',1),('5 V 5 A converter','5 V converter',0),('Fuse and relay board','Fuse and stop relay',1),('Motor RF','Gear motor, one of 4',1),('Encoder LF','Wheel encoder, front two only',0),('15 Front motor plate R','Front motor plate\nremovable, one each side',1)],f'{OUT}/04_inside_lower.png',title='Inside, lower level')
    # dimension sheet from orthographic views (480 mm across the width); numbers come from the check file
    lo,hi=R['envelope']; ln,wd,ht=round(hi[1]-lo[1]),round(hi[0]-lo[0]),round(hi[2]); lz=round(R['lidar_base_z']); GC=27; WH=100   # GC: FLOOR - DROP in build.py
    s=Image.open(f'{IN}/side.png').convert('RGB');n=Image.open(f'{IN}/nose.png').convert('RGB');W,H=s.size;k=W/480
    c=Image.new('RGB',(2*W,H+110),(238,241,244));c.paste(s,(0,110));c.paste(n,(W,110));d=ImageDraw.Draw(c);d.text((24,18),f'MINEVX rover v4: main dimensions in mm ({lz} = floor to underside of LiDAR, {GC} = ground clearance)',font=font(30,'-Bold'),fill=(20,40,65))
    Z=lambda z:110+H/2-(z-135)*k
    def dim(p,q,t):
        d.line([p,q],fill=(255,255,255),width=6);d.line([p,q],fill=(200,60,10),width=3);v=p[0]==q[0]
        for r in(p,q): d.line([(r[0]-10,r[1]),(r[0]+10,r[1])] if v else [(r[0],r[1]-10),(r[0],r[1]+10)],fill=(200,60,10),width=3)
        f=font(24,'-Bold');tw=d.textlength(t,font=f);mx,my=(p[0]+q[0])/2,(p[1]+q[1])/2;b=[mx-tw/2-6,my-26,mx+tw/2+6,my+26];d.rectangle(b,fill='white');d.text((b[0]+6,b[1]+2),t,font=f,fill=(200,60,10))
    Y=lambda y:W/2+y*k   # side camera at +X looks toward -X: +Y is to the right
    X=lambda x:W+W/2+x*k
    dim((Y(-ln/2),Z(-16)),(Y(ln/2),Z(-16)),f'{ln} length');dim((Y(-110),Z(50)),(Y(110),Z(50)),'220 wheelbase');dim((Y(205),Z(0)),(Y(205),Z(ht)),f'{ht}');dim((Y(0),Z(0)),(Y(0),Z(GC)),f'{GC}');dim((Y(-205),Z(0)),(Y(-205),Z(WH)),f'Ø{WH}')
    dim((X(-wd/2),Z(-16)),(X(wd/2),Z(-16)),f'{wd} width');dim((X(-90),Z(135)),(X(90),Z(135)),'180');dim((X(205),Z(0)),(X(205),Z(lz)),f'{lz}')
    c.resize((W*2*3//4,(H+110)*3//4),Image.LANCZOS).save(f'{OUT}/05_dimensions.png')

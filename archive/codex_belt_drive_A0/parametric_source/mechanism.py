"""MiniTRON-6. X forward, Y left, Z up. Local part dimensions in mm.
All shaped solids are modeled on left in absolute transverse station coordinates.
Part codes ending -R are mirrors in the sagittal plane.
"""
import cadquery as cq
from common import *
from math import sin,cos,pi,sqrt,asin,atan2
from scipy.optimize import brentq
D=cfg['transmission']
L,K=G['thigh']*1e3,G['shank']*1e3
U=D['stator_y_mm']; V=U+D['spacing_mm']; W=V+54
Y=[G[a+'_y']*1000 for a in axes]
assert np.allclose(Y[:2],[V-3,W+3])
R=G['wheel_radius']*1000
def center(length):
    d=(D['driven']-D['pin'])*D['pitch_mm']/(2*pi)
    return brentq(lambda c:2*sqrt(c*c-d*d)+(D['pin']+D['driven'])*D['pitch_mm']/2+2*d*asin(d/c)-length,28,110)
C=center(D['leg_belt_mm']); B=center(D['wheel_belt_mm'])
P=[]; base='base_link'; thigh,shin,wheel=['left_'+i for i in links]
rho={'abs':.00082,'steel':.00782,'alloy':.0027,'rubber':.0011,'pcb':.0019,'cu':.0089,'belt':.0012,'other':.001}
def add(code,name,link,obj,col='ice',mat='abs',g=None,mirror=True,group='structure',printable=None):
    a=obj.val() if hasattr(obj,'val') else obj
    if len(a.Solids())==1:a=a.Solids()[0]
    P.append((code,name,link,a,col,mat,g,mirror,group,mat=='abs' if printable is None else printable))
def plate(ps,y,t):
    return cq.Workplane('XZ',origin=(0,y,0)).polyline(ps).close().extrude(-t).val()
def cyl(x,y,z,r,t,axis=(0,1,0)):
    return cq.Solid.makeCylinder(r,abs(t),(x,y,z),axis if t>0 else tuple(-c for c in axis))
def box(x,y,z,a,b,c,r=0,edges='|Y'):
    s=cq.Workplane().box(a,b,c)
    if r:s=s.edges(edges).fillet(r)
    return s.val().translate((x,y,z))
def bore(a,x,y,z,r,h):return a.cut(cyl(x,y,z,r,h))
def ring(x,y,z,ro,ri,t):
    return bore(cyl(x,y,z,ro,t),x,y-1,z,ri,t+2)
def pcd(rad,n=4,phase=pi/4):
    return [(rad*cos(phase+i*2*pi/n),rad*sin(phase+i*2*pi/n)) for i in range(n)]
def drills(obj,x,y,z,coords,r,t):
    return obj.cut(*(cyl(x+i,y-1,z+j,r,t+2) for i,j in coords))
def slot(obj,x,y,z,ww,hh,t):
    return obj.cut(box(x,y+t/2,z,ww,t+2,hh,min(ww,hh)*.45))
def screw(code,link,x,y,z,l=10,d=3,face=1,group='hardware',head=2.6,mirror=True):
    # Under-head plane at y with shank along signed Y
    obj=cyl(x,y,z,d*.479,face*l).fuse(cyl(x,y,z,d*.86,-face*head))
    obj=obj.cut(plate([(x+i,z+j) for i,j in pcd(d*.45,6)],y-face*(head+.1),face*1.4))
    add(code,'M%d socket screw'%d,link,obj,'steel','steel',group=group,mirror=mirror)
bolt=pcd(14)
rear=[(8,0),(-8,0),(0,9.5),(0,-9.5)]
def cheek(code,link,y,l,up,driver,name,col):
    # Web with flared boss ends and tie windows
    obj=box(0,y+3,-l/2,48,6,l+46,22)
    obj=drills(obj,0,y,0,bolt,1.7,6)
    obj=bore(obj,0,y-1,0,4.25,8)
    obj=drills(obj,0,y,driver,rear,1.7,6)
    obj=bore(obj,0,y-1,driver,5.2,8)
    for x in [-18,18]:
        for z in [-l*.19,-l*.5,-l*.8]:
            obj=slot(obj,x,y,z,3.4,10,6)
    for z in up:
        obj=drills(obj,0,y,z,[(i,0) for i in (-16,16)],1.68,6)
        obj=bore(obj,0,y-1,z,4.3,8)
    for z in [-l*.51,-l*.2,-l*.8]:
        if min(abs(z-t) for t in up+[driver,0])>20:obj=slot(obj,0,y,z,20,10,6)
    # Through arc and mating index peg. Extra 0.045 rad each end before hard stop.
    low,hi=cfg['limits']['hip' if link==thigh else 'knee']
    aa=np.linspace(low-.045,hi+.045,50)
    pts=[(r*cos(a),r*sin(a)) for r,b in [(18.1,aa),(21.9,aa[::-1])] for a in b]
    arc=plate(pts,y-1,8)
    for a in (aa[0],aa[-1]):
        arc=arc.fuse(cyl(20*cos(a),y-1,20*sin(a),1.9,8))
    obj=obj.cut(arc)
    if link==thigh:obj=drills(obj,0,y,driver,rear,2.9,1.1)
    add(code,name,link,obj,col,'alloy')
def plates():
    cheek('T01',thigh,V-6,L,[-L,-L+C],-L+2*C,'Thigh load plate','ice')
    cheek('S01',shin,W,K,[-K],-K+B,'Shank load plate','orange')
    h=box(0,U-3,C,49,6,2*C+48,22)
    h=drills(h,0,U-6,2*C,rear,1.7,6)
    h=bore(h,0,U-7,2*C,5.2,8)
    for z in [0,C]:
        h=drills(h,0,U-6,z,[(i,0) for i in (-16,16)],1.68,6)
        h=bore(h,0,U-7,z,4.3,8)
    for z in [21,71.6]:
        x=17 if z==21 else 18
        h=drills(h,0,U-6,z,[(-x,0),(x,0)],2.18,6)
    add('H01','Hip load plate',base,h,'slate','alloy')

def gear(n,y,z):
    rad=n/pi
    # Prototype trapezoid sampling of 2 mm belt envelope. Root and flank need gauge test.
    poly=[]
    for i in range(n):
        for f,h in ((-.48,1.0),(-.32,.90),(-.21,.26),(.21,.26),(.32,.9),(.48,1.0)):
            ang=(i+f)*2*pi/n
            poly.append(((rad-h)*cos(ang),z+(rad-h)*sin(ang)))
    return plate(poly,y-3.9,7.8)
def belt(y,z,c):
    r=16/pi; R=64/pi
    a=asin((R-r)/c)
    def loop(t):
        pts=[]
        for rad,ctr,m,n in [(R,z,-pi-a,a),(r,z+c,a,pi-a)]:
            for b in np.linspace(m,n,50):
                pts.append(((rad+t)*cos(b),ctr+(rad+t)*sin(b)))
        return pts
    return plate(loop(.83),y-3,6).cut(plate(loop(-.18),y-4,8))
def drive(code,link,child,u,z0,single=False):
    """Local u axial, output at z0. Wheel module reflected about shank mount."""
    pos=len(P)
    c=B if single else C
    zm=z0+(c if single else 2*c)
    z1=z0+c
    def component(k,n,o,col='steel',mat='steel',mass=None,gp='drive',childpart=False):
        add(code+k,n,child if childpart else link,o,col,mat,mass,group=gp)
    mot=cyl(0,0,zm,25,21.3).fuse(cyl(0,21.3,zm,2,4.7))
    mot=drills(mot,0,0,zm,rear,1.5,5)
    fr=pcd(6,4,0)
    mot=drills(mot,0,16,zm,fr,1.5,5.3)
    for dx,dz in pcd(17,6):
        mot=bore(mot,dx,18.5,zm+dz,4.8,4)
    for y in [4,16.8]:
        mot=mot.cut(ring(0,y,zm,26,24.2,1.4))
    component('02','5010 brushless motor',mot,'graphite','other',cfg['motor']['mass']*1000,'motor')
    ad=cyl(0,21.3,zm,10,5.7).fuse(cyl(0,27,zm,2.5,17.2))
    ad=bore(ad,0,21,zm,2.04,5.2)
    ad=drills(ad,0,21.3,zm,fr,1.62,5.7)
    for x,z in fr:ad=bore(ad,x,24.8,zm+z,2.8,3)
    component('03','Rotating pilot adapter',ad,'steel','alloy')
    for i,(x,z) in enumerate(rear):
        screw(code+'m'+str(i),link,x,-4.1 if link==thigh else -6,zm+z,7 if link==thigh else 9,head=1.8 if link==thigh else 2.6)
    for i,(x,z) in enumerate(fr):
        screw(code+'f'+str(i),link,x,24.8,zm+z,7,face=-1,head=2)
    component('04','Diametric magnet',cyl(0,44.2,zm,3,2),'brass','steel',.44,'sensor')
    pcb=box(0,49.5,zm,23,1.6,22.5,1)
    holes=[(-9,8),(9,8),(-9,-8),(9,-8)]
    pcb=drills(pcb,0,48.7,zm,holes,1.22,1.6)
    pcb=pcb.fuse(box(0,48,zm,5,1.4,5))
    component('05','AS5600 breakout fit envelope',pcb,'pcb','pcb',1.8,'sensor')
    # Open sensor bridge. Two tubular legs extend down to ears on the rear web.
    bridge=box(0,51.4,zm,62,2.2,23,3)
    bridge=drills(bridge,0,50.3,zm,holes,1.02,2.2)
    bridge=slot(bridge,0,50.3,zm,11,8,2.2)
    for x in [-28,28]:
        bridge=bridge.fuse(box(x,25.15,zm,5,50.3,16,1.7)).fuse(box(x,-3,zm,8,6,16,2))
        bridge=bridge.cut(box(24*np.sign(x),-3,zm,1,8,20))
    component('06','Encoder saddle',bridge,'slate','abs',gp='sensor')
    for i,(x,zz) in enumerate(holes):
        screw(code+'e'+str(i),link,x,48.7,zm+zz,3.5,2,group='sensor',head=1.5)
    def pin(k,y,z,rev=False):
        a=gear(16,y,z).fuse(cyl(0,y+(-10.8 if rev else 3.9),z,6.5,6.9))
        a=bore(a,0,y-12,z,2.51,24)
        a=a.cut(cyl(-8,y+(-7 if rev else 7),z,1.35,7,(1,0,0)))
        component(k,'16T clamp pulley',a,'brass','alloy')
    pin('07',32,zm)
    def tower(k,z,t,output):
        # Seat with 1 mm back shoulder, open outboard for retainer compound
        a=box(0,2.5,z,42,5,18,7).fuse(cyl(0,0,z,14,t))
        a=drills(a,0,0,z,[(-16,0),(16,0)],1.58,5)
        a=bore(a,0,-1,z,10,t+2)
        a=bore(a,0,t-14,z,11.03,15)
        for i,x in enumerate([-16,16]):
            screw(code+k+str(i),link,x,-6,z,11)
        component(k+'2','Bearing cartridge',a,'ice','abs')
        for i in [0,1]:
            component(k+str(i+3),'608ZZ bearing',ring(0,t-14+7*i,z,11,4,7),'steel','steel',12)
    if not single:
        tower('J',z1,21,False)
        # Stepped shaft, cross-pinned to compound hub at u=24.5
        shaft=cyl(0,5,z1,4,30.95).fuse(cyl(0,35.95,z1,2.5,15.5))
        shaft=shaft.cut(cyl(-8,24.5,z1,1.51,16,(1,0,0)))
        component('08','Jackshaft 8 to 5',shaft)
        a=gear(64,32,z1).fuse(cyl(0,21.4,z1,9,7))
        a=bore(a,0,20,z1,4.08,17)
        a=a.cut(cyl(-11,24.5,z1,1.56,22,(1,0,0)))
        a=drills(a,0,28,z1,pcd(13.4,6),3.7,8)
        component('09','64T compound pulley',a,'slate','abs')
        component('10','Cross dowel 3 x 17',cyl(-8.5,24.5,z1,1.5,17,(1,0,0)))
        pin('11',47,z1,True)
        component('12','Stage 1 belt',belt(32,z1,C),'rubber','belt')
    y=32 if single else 47
    tower('O',z0,y-5,True)
    component('13','Output belt',belt(y,z0,c),'rubber','belt')
    out=gear(64,y,z0)
    if not single:
        # Integral stand-off ring between pulley and moving cheek
        out=out.fuse(cyl(0,50.75,z0,18,3.25))
        out=drills(out,0,43,z0,bolt,1.47,12)
        out=drills(out,0,43,z0,pcd(12,4,0),2.6,12)
        shaft=cyl(0,27,z0,4,33).fuse(cyl(0,25,z0,6,2))
        shaft=bore(shaft,0,50,z0,2,12)
        component('14','Shoulder spindle',shaft,childpart=True)
        screw(code+'15',child,0,60,z0,9,4,-1)
        for i,(x,z) in enumerate(bolt):
            screw(code+'b'+str(i),child,x,60,z0+z,15,3,-1)
    else:
        shaft=cyl(0,-31,z0,4,67).fuse(cyl(0,36,z0,6,2))
        for yk in (32,-21):
            cut=cyl(-13,yk,z0,1.52,26,(1,0,0))
            shaft=shaft.cut(cut)
            out=out.cut(cut)
        component('14','Wheel spindle',shaft,childpart=True)
        for i,yk in enumerate((32,-21)):
            component('p'+str(i),'Wheel dowel',cyl(-11,yk,z0,1.5,22,(1,0,0)),childpart=True)
    out=bore(out,0,y-5,z0,4.08,14)
    component('16','64T output flange',out,'graphite','abs',childpart=True)
    # Protect belt runs. Shell sidewalls connect through integral bonded edges.
    shape=box(0,55.5 if single else 52.5,(zm+z0)/2+2,51,2,zm-z0+49,21)
    if not single:
        shape=bore(shape,0,50,z0,22.5,6)
        shape=shape.cut(box(0,53,zm,60,6,25))
        # Cut only a window and keep end connected by side strips
        shape=box(0,52.55,(zm+z0)/2,52,1.9,zm-z0+48,18)
        shape=bore(shape,0,50,z0,18.25,6)
        shape=shape.cut(box(0,52,zm+8,62,7,40))
    for x in (-23,23):
        # Rails bear against plate. Tie through adjacent cheek slots.
        h=(54.5 if single else 51.6)
        start=z0+10
        end=zm-16
        shape=shape.fuse(box(x,h/2,(start+end)/2,2,h,end-start))
    for i in [-8,0,8]:
        shape=slot(shape,i,53 if single else 51,zm-24,4,13,6)
    if not single:
        shape=shape.cut(cyl(20,50,z0,1.52,5))
        component('18','Travel stop peg',cyl(20,51.65,z0,1.5,7))
    component('17','Snap shield',shape,'orange' if single else 'ice' if link!=base else 'slate','abs',gp='cover')
    for i in range(pos,len(P)):
        a=list(P[i]); sh=a[3]
        if single:sh=sh.mirror('XZ')
        a[3]=sh.translate((0,u,0))
        if a[2]==child:a[3]=a[3].translate((0,0,-z0))
        P[i]=tuple(a)
def tire():
    y=Y[2]; w=G['wheel_width']*1e3
    hub=ring(0,y-10,0,13,4.05,20)
    hub=hub.cut(cyl(-16,W+21,0,1.6,32,(1,0,0)))
    a=ring(0,y-9,0,R-5,R-9,18)
    for alpha in np.arange(0,360,45):
        sp=box(3,y,28,7,9,36,2).rotate((0,0,0),(0,1,0),float(alpha))
        a=a.fuse(sp)
    a=a.fuse(hub).clean().cut(cyl(-19,W+21,0,1.6,38,(1,0,0)))
    add('R01','Eight spoke rim',wheel,a,'graphite')
    t=cq.Workplane('XZ',origin=(0,y-w/2,0)).circle(R).circle(R-5).extrude(-w).edges('%CIRCLE').fillet(1.9).val()
    for k in [-5,0,5]:
        t=t.cut(ring(0,y+k-0.8,0,R+2,R-1.4,1.6))
    add('R02','Grooved tyre',wheel,t,'rubber','rubber')

def body():
    # Structural spools, cradled battery and removable instrument trays
    for i,(x,z) in enumerate([(17,21),(-17,21),(-18,71.6),(18,71.6)]):
        add('B0'+str(i),'Cross tie spacer',base,ring(x,-23,z,3.8,2.1,46),'steel','alloy',mirror=False)
        screw('BX'+str(i),base,x,-29,z,64,4,group='frame',mirror=False)
        a=plate([(x+dx,z+dz) for dx,dz in pcd(4,6)],29,3.3)
        add('BN'+str(i),'M4 locknut',base,bore(a,x,28,z,2,6),'steel','steel',mirror=False)
    tray=box(0,0,26.3,81,46,3,1,'|Z')
    for x in [-39,39]:
        tray=tray.fuse(box(x,0,33,3,44,12,1,'|Z'))
    for x in [-24,24]:
        tray=tray.cut(box(x,0,26,4,39,6,1,'|Z'))
    add('B04','Battery saddle',base,tray,'slate',mirror=False)
    add('B05','4S battery',base,box(0,0,47.55,75,34.5,39.5,3),'battery','other',cfg['battery']['mass']*1000,False,'battery')
    for i,(x,z,s) in enumerate([(48,98,1),(-48,98,-1),(-51,35,-1)]):
        a=box(x+s*7,0,z,1.6,52,52,2,'|X')
        mount=box(x+s*9,0,z,2.4,61,53,3,'|X')
        for b in [-1,1]:
            for d in [-1,1]:
                cut=cyl(x-14,b*22,z+d*22,1.75,28,(1,0,0))
                a=a.cut(cut);mount=mount.cut(cut)
            mount=mount.cut(box(x+s*9,0,z+10*b,6,35,8,2,'|X'))
        a=a.fuse(box(x-s*1,0,z,14.4,36,37,2,'|X'))
        add('D0'+str(i),'Dual FOC module envelope',base,a,'pcb','pcb',28,False,'electronics')
        add('D1'+str(i),'Controller sled',base,mount,'slate',mirror=False,group='electronics')
    top=box(0,0,128,112,66,3,5,'|Z')
    for x in [-42,42]:
        for y in [-25,25]:top=top.cut(cyl(x,y,125,1.8,6,(0,0,1)))
    top=top.cut(box(0,-23,128,58,7,6,3,'|Z'))
    top=top.fuse(box(0,0,133.25,26,20,7.5,2,'|Z'))
    add('D20','Logic and IMU carrier',base,top,'ice',mirror=False,group='electronics')
    for i,(n,x,y,z,l,w,h,m) in enumerate([('RP2040',0,21,132,51,21,5,5),('MPU6050',0,0,138,21,16,2,2),('5V converter',0,-50,132,45,23,13,10)]):
        add('D2'+str(i+1),n,base,box(x,y,z,l,w,h,1.8,'|Z'),'pcb','pcb',m,False,'electronics')
    add('D24','Regulator shelf',base,box(0,-47,124.5,47,30,2,2,'|Z'),'slate',mirror=False,group='electronics')
    # Harness and PDB mass allowance, plus mount blocks to instrument trays
    add('D26','PDB, terminals and loom envelope',base,box(0,0,2,58,38,20,3),'graphite','other',88,False,'electronics')
    add('D27','Power distribution plinth',base,box(0,0,-14.25,61,38,12.5,2),'slate',mirror=False,group='electronics')
    for i,(x,z,length) in enumerate([(64,98,11.6),(-61.35,98,6.3),(-62.85,35,3.3)]):
        part=box(x,0,z-9,length,42,7,1)
        if i==0:part=part.intersect(plate([(55,80),(70,80),(69.6,93),(55,93)],-22,44))
        add('D3'+str(i),'Controller sled anchor',base,part,'slate',mirror=False,group='electronics')
    for i,(link,y,z) in enumerate([(thigh,V+5,-117),(shin,W-5,-42)]):
        add('L0'+str(i),'Flex conduit and wire bundle',link,box(-26.5 if link==thigh else -19,y,z,5,10,39,2),'graphite','other',13,group='wire')
    add("B15","Hip deck seat",base,box(0,26,(119.044+126.5)/2,10,6,126.5-119.044),"slate",group="frame")
    add("B16","Side sill",base,box(0,21,-11,28,4,7),"slate",group="frame")
    # Front air intake fan, open central swept volume 
    fan=box(64,46,69,10,40,40,4,'|X').cut(cyl(58,46,69,17.5,12,(1,0,0)))
    for a,b in pcd(22.63):
        fan=fan.cut(cyl(58,46+a,69+b,1.6,12,(1,0,0)))
    fan=fan.fuse(box(64,46,69,4,37,3)).fuse(cyl(60,46,69,6,8,(1,0,0)))
    add('D25','40 mm fan',base,fan,'graphite','other',14,False,'electronics')
    add('D28','Fan transition ledge',base,plate([(69,49),(74.5,49),(74.5,50),(73.86,55),(69,55)],26,40),'slate',mirror=False,group='electronics')
    add('D29','Regulator carrier cleat',base,box(15,-33,126,10,8,1),'slate',mirror=False,group='electronics')
    # Chamfered exoshell, split fore and aft at roof centre
    front=[(0,-23),(46,-23),(77,24),(77,50),(72,94),(59,133),(48,142),(0,142)]
    back=[(0,-23),(-50,-23),(-67,8),(-67,112),(-56,136),(-43,142),(0,142)]
    def wrap(ps,inside):return plate(ps+inside,-80,160)
    a=wrap(front,[(0,139.5),(47,139.5),(57,131),(69.6,93),(74.5,50),(74.5,25),(44.5,-20.5),(0,-20.5)])
    b=wrap(back,[(0,139.5),(-42,139.5),(-54,134),(-64.5,111),(-64.5,9),(-48.5,-20.5),(0,-20.5)])
    # Bottom spindle windows and wiring exits
    for i,f in enumerate([a,b]):
        for s in [-1,1]:
            f=f.cut(box(0,55*s,-22,55,54,10))
            f=f.cut(box(0,25*s,-22,37,12,10))
        for y in [-61,-37,37,61]:
            for x in [20 if i==0 else -20]:
                f=f.cut(cyl(x,y,138,1.6,6,(0,0,1)))
        if i==0:
            for z in range(55,86,6):
                f=f.cut(box(74,46,z,15,35,3,1.4,'|X'))
            f=f.cut(box(68,0,106,18,106,5,2,'|X'))
            add('B10','Nose and roof front',base,f,'ice',mirror=False,group='shell')
            add('B11','Dark visor insert',base,box(68,0,106,6,105.8,4.9,2,'|X'),'graphite','abs',mirror=False,group='shell')
        else:
            for y in [-47,0,47]:
                for z in range(64,106,7):
                    f=f.cut(box(-66,y,z,9,36,3,1,'|X'))
            f=f.cut(box(-66,0,29,10,24,16,3,'|X'))
            add('B12','Vented rear door',base,f,'slate',mirror=False,group='shell')
    panel=plate(front+back[-2:0:-1],80,2.6)
    # clearance for removable drive guard, crown and sensor
    panel=panel.cut(box(0,81,26,66,6,165,7))
    for k in [-1,1]:
        for j in range(4):
            panel=slot(panel,k*47,80,62+7*j,20,3,3)
    add('B13','Side cowling',base,panel,'ice',group='shell')
    rail=box(0,49,145,88,14,6,2,'|Z')
    for x in [-20,20]:
        for y in [37,61]:
            # feet widen to bolt row
            rail=rail.fuse(cyl(x,y,142,6.4,6,(0,0,1)))
            rail=rail.cut(cyl(x,y,141,1.7,9,(0,0,1)))
    rail=rail.cut(box(0,49,147,84,4,4,1,'|Z'))
    add('B14','Accessory rail',base,rail,'graphite',group='shell')
def build():
    plates()
    for a in [('H',base,thigh,U,0),('T',thigh,shin,V,-L),('W',shin,wheel,W,-K,True)]:
        drive(*a)
    tire()
    body()
    return P


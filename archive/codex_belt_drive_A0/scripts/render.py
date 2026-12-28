"""Orthographic plates from the exported mechanical components. Use a GL context or Xvfb."""
from geometry import *
import pyvista as pv
import sys
from PIL import Image, ImageDraw, ImageFont
dest=ROOT/'renders'
titles=['Front','Rear','Left','Right','Top','Bottom','Front left','Front right','Rear left','Rear right','Extended','Balance datum','Crouch','Exploded assembly','Shell transparency','Internal layout','Control stack','Battery saddle','Hip drive','Knee drive','Wheel drive','Reduction section','Rotor feedback','Serial linkage','Overall dimensions','Mass centre','Joint axes','Actuator module','Chassis','MiniTRON-6']
views=[(1,0,0),(-1,0,0),(0,1,0),(0,-1,0),(0,0,1),(0,0,-1),(1,.82,.36),(1,-.82,.36),(-1,.82,.36),(-1,-.82,.36)]
def pose(i):
    return {11:'extend',12:'stand',13:'crouch',25:'stand',26:'stand',27:'stand',30:[.67,-1.34,0]}.get(i,[.54,-1.08,0])
def include(i,p):
    c=p['part'];g=p['group'];l=p['link']
    if i==16:return g not in ('cover','shell')
    if i==17:return c.startswith('D') or c=='B05'
    if i==18:return c in ('B04','B05','H01','B00','B01','B02','B03')
    if i in (19,20,21,22,23,28):
        if p['flip']<0:return False
        drive={19:'H',20:'T',21:'W',22:'H',23:'H',28:'H'}[i]
        if i==23:return c in ['H01','H02','H03','H04','H05','H06','H07','H12'] or c.startswith('He') or c.startswith('Hf')
        return (c.startswith(drive) and (i==28 or g!='cover')) or (i==21 and c in ['S01','R01','R02'])
    if i==24:return p['flip']==1 and (l!='base_link' or c.startswith('H'))
    if i==29:return l=='base_link' and g not in ('shell','cover')
    return True
@lru_cache(None)
def dataset(code):
    a=rawmesh(code)
    return np.array(a.vertices),np.array(a.faces)
def render(i,size=(2200,1800)):
    direction=np.array({13:(.6,1,.15),14:(.62,1,.45),18:(1,.45,.7),21:(.45,-1,.34),22:(1,0,0),23:(1,.35,.17),25:(1,0,0),26:(0,1,0),30:(1,.78,.32)}.get(i,views[i-1] if i<11 else (.65,1,.3)),float)
    direction/=np.linalg.norm(direction)
    vup=np.array([1.,0,0]) if i in [5,6] else np.array([0.,0,1])
    side=np.cross(vup,direction);side/=np.linalg.norm(side)
    up=np.cross(direction,side)
    po=pose(i);F=fk(po,True)
    groups={}
    for p in parts():
        if not include(i,p):continue
        s=1.
        if i==15 and p['group'] in ('cover','shell'):s=.13
        if i==23 and p['part']=='H06':s=.21
        if i==18 and p['part']=='H01':s=.23
        if i==26:s=.32
        R,t=F[p['link']]
        x,f=dataset(p['part'])
        pts=(x-[0,p['offset'],0])*[1,p['flip'],1]@R.T+1000*t
        if i==14:pts+=p['explode_mm']
        key=(p['color'],s,p['material'] in ('alloy','steel'))
        groups.setdefault(key,[]).append((pts,f if p['flip']==1 else f[:,::-1]))
    plots=pv.Plotter(off_screen=True,window_size=size,lighting='none')
    plots.set_background('#f3f6f8',top='#c8d4df')
    bounds=[]
    for (color,op,metal),g in groups.items():
        vertices=np.concatenate([r[0] for r in g]);bounds.append(vertices)
        offsets=np.r_[0,np.cumsum([len(r[0]) for r in g])]
        cells=np.concatenate([q[1]+off for q,off in zip(g,offsets)])
        mesh=pv.PolyData.from_regular_faces(vertices,cells)
        if i==22:mesh=mesh.clip('x',origin=(.25,0,0))
        if mesh.n_points==0:continue
        plots.add_mesh(mesh,color='#'+color,opacity=op,smooth_shading=True,split_sharp_edges=True,feature_angle=36,
            ambient=.24,diffuse=.75,specular=.48 if metal else .15,specular_power=34 if metal else 23)
    def light(x,y,z,intensity,c):
        a=direction*x+side*y+up*z
        plots.add_light(pv.Light(position=tuple(a*1000),focal_point=(0,0,0),color=c,intensity=intensity,light_type='scene light'))
    light(.8,-.78,1.05,1.05,'#fff3de')
    light(.7,1,.15,.53,'#daeaff')
    light(-1,.8,.8,.92,'#f5faff')
    light(.12,-1,-1,.28,'#bed9eb')
    v=np.concatenate(bounds)
    mat=np.array([side,up,direction])
    a=v@mat.T;lo=a.min(0);hi=a.max(0)
    ctr=(hi+lo)/2@mat
    h=max(hi[1]-lo[1],(hi[0]-lo[0])*size[1]/size[0])*.61
    if i==25:h*=1.11
    plots.camera_position=[ctr+direction*1800,ctr,up]
    plots.enable_parallel_projection()
    plots.camera.parallel_scale=h;plots.reset_camera_clipping_range()
    if i==26:
        cen=whole(F)[1]*1000
        plots.add_mesh(pv.Sphere(radius=8,center=cen),color='#ef4e26',lighting=False)
        for u in (side,up):plots.add_mesh(pv.Line(cen-22*u,cen+22*u).tube(radius=1.35),color='#c53612',lighting=False)
    if i==27:
        for n,(R,t) in F.items():
            if n=='base_link':continue
            plots.add_mesh(pv.Arrow(start=t*1000-[0,48,0],direction=(0,1,0),scale=105,shaft_radius=.023),color='#00a7a5',lighting=False)
    if i not in [15,18,23,26]:plots.enable_ssao(radius=13,bias=.25,kernel_size=72,blur=True)
    plots.enable_anti_aliasing('fxaa')
    out=Image.fromarray(plots.screenshot())
    plots.close()
    draw=ImageDraw.Draw(out)
    def font(sz,b=False):return ImageFont.truetype('/usr/share/fonts/truetype/lato/Lato-'+('Heavy' if b else 'Regular')+'.ttf',sz)
    w,H=size
    if i==25:
        def xy(u,z):return (w/2+(u-(hi[0]+lo[0])/2)*H/(2*h),H/2-(z-(hi[1]+lo[1])/2)*H/(2*h))
        x0,y0=xy(lo[0],hi[1]);x1,y1=xy(hi[0],lo[1])
        def dim(a,b,label):
            col='#234459';draw.line([a,b],fill=col,width=3)
            for x,y in [a,b]:draw.ellipse((x-6,y-6,x+6,y+6),fill=col)
            draw.text(((a[0]+b[0])/2,(a[1]+b[1])/2),label,font=font(32,True),anchor='mm',fill=col,stroke_width=6,stroke_fill='#edf2f6')
        dim((x0,y1+56),(x1,y1+56),f'{hi[0]-lo[0]:.1f} mm')
        dim((x1+100,y0),(x1+100,y1),f'{hi[1]-lo[1]:.1f} mm')
        dim((xy(-163,0)[0],y1-350),(xy(163,0)[0],y1-350),'326 mm track')
    if i!=30:
        draw.text((70,70),f'MT / 06     •     A0      /      {i:02}',font=font(26,True),fill='#356377')
        draw.text((70,112),titles[i-1],font=font(46,True),fill='#0f2e43')
        draw.text((w-70,H-60),'CAD   /   '+('SECTION  X = 0.25 mm' if i==22 else 'ORTHOGRAPHIC'),anchor='rs',font=font(24,True),fill='#547181')
    out.save(dest/('%02d_%s.png'%(i,titles[i-1].lower().replace(' ','_'))),compress_level=3)
    print('view',i,flush=True)
if __name__=='__main__':
    for i in (map(int,sys.argv[1:]) if len(sys.argv)>1 else range(1,31)):render(i)

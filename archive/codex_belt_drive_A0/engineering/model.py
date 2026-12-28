"""MiniTRON-6 independent SI mechanics calculations. Angles in radians, all axes +Y."""
from pathlib import Path
from math import pi, sin, cos, sqrt, atan2, acos
import json
import numpy as np

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
D = json.loads((ROOT / 'design.json').read_text())
G = D['geometry']
A, B, r = G['thigh'], G['shank'], G['wheel_radius']
motor = D['motor']
drive = D['drive']
pack = D['battery']
g = 9.81
axes = ('hip','knee','wheel')
names = ('thigh','shank','wheel')

def fk(h,k):
    """Hip to wheel centre, x and z."""
    return np.array([-A*sin(h)-B*sin(h+k), -A*cos(h)-B*cos(h+k)])

def ik(x,z,sign=-1):
    c = (x*x+z*z-A*A-B*B)/(2*A*B)
    if abs(c)>1+1e-10:
        raise ValueError("Foot outside geometric annulus")
    k = sign*acos(max(-1,min(1,c)))
    h = atan2(-x,-z)-atan2(B*sin(k), A+B*cos(k))
    return (h+pi)%(2*pi)-pi, k

def jac(h,k):
    x,z = fk(h,k)
    return np.array([[z,-B*cos(h+k)],[-x,B*sin(h+k)]])

def R(q):
    return np.array([[cos(q),0,sin(q)],[0,1,0],[-sin(q),0,cos(q)]])

def bodies(links,q,pitch=0.):
    """q is bilateral. Return world COM, inertia and joint origin with wheel centres at x = 0, z = r."""
    h,k,w = q
    x,z = fk(h,k)
    axis = np.array([0.,0.,r])
    hip = axis - R(pitch) @ [x,0,z]
    def transform(key,o,t):
        b = links[key]
        assert b['mass']>0
        rot = R(t)
        I = rot @ b['inertia'] @ rot.T
        assert np.allclose(I,I.T)
        ev = np.linalg.eigvalsh(I)
        assert min(ev)>0 and ev[2] <= ev[0]+ev[1]+1e-10
        return b['mass'], o + rot @ b['com'], I, o
    out={'base_link':transform('base_link',hip,pitch)}
    for side,s in [('left',1),('right',-1)]:
        a=hip+[0,s*G['hip_y'],0]
        b=hip+R(pitch+h) @ [0,s*G['knee_y'],-A]
        c=axis+[0,s*G['wheel_y'],0]
        for name,origin,t in zip(names,(a,b,c),[h,h+k,h+k+w]):
            key=side+'_'+name
            out[key]=transform(key,origin,pitch+t)
    return out

def combine(parts):
    M=sum(x[0] for x in parts.values())
    p=sum(m*c for m,c,_,_ in parts.values())/M
    I=sum(J+m*((c-p)@(c-p)*np.eye(3)-np.outer(c-p,c-p)) for m,c,J,_ in parts.values())
    return M,p,I

def trim(links,q):
    """Solve sagittal static balance via pitch about axle line."""
    _,p,_=combine(bodies(links,q))
    return atan2(-p[0],p[2]-r)

def loads(parts,ax=0.,az=0.,alpha_w=0.):
    """Whole-machine translation, with optional spinning wheels. Neglect pitch accelerations.
    Static equilibrium exact for symmetric machine with trimmed pitch. Additional terms
    for commanded rigid acceleration are a force screen, not a controller.
    """
    M,p,I=combine(parts)
    fl = M*(G['wheel_y']+p[1])/(2*G['wheel_y'])
    out=[]
    for side,mass in [('left',fl),('right',M-fl)]:
        F = mass*np.array([ax,0.,g+az])
        contact = parts[side+'_wheel'][3]-[0,0,r]
        def moment(a,f):
            return a[2]*f[0]-a[0]*f[2]
        T = []
        for n,name in enumerate(names):
            joint=parts[side+'_'+name][3]
            tau=-moment(contact-joint,F)
            for sub in names[n:]:
                m,c,J,o = parts[side+'_'+sub]
                tau += moment(c-joint,m*np.array([ax,0.,g+az]))
                if sub=='wheel':
                    tau += J[1,1]*alpha_w
            if name=='wheel':
                tau += motor['inertia']*drive['wheel']['ratio']**2*alpha_w
            T.append(tau)
        out.append([F[0],F[2],*T])
    return np.array(out)

def effort(j, speed, voltage, current=None, net=False):
    """Positive motoring quadrant, equivalent DC convention. Speed cap independent."""
    u=drive[j]
    if current is None: current=motor['peak_A']
    w=abs(speed)
    if w>u['speed']+1.e-8: return 0.
    i = max(0.,min(current,(voltage-motor['kt']*w*u['ratio'])/motor['resistance']))
    out = min(u['effort'],i*motor['kt']*u['ratio']*u['efficiency'])
    return max(0.,out-(u['friction']+w*u['damping'] if net else 0.))

def iq(j,tau):
    u=drive[j]
    return abs(tau)/(u['ratio']*u['efficiency']*motor['kt'])

def bus(P,V0=None):
    """Constant power sag incl. distribution. P negative for regeneration."""
    if V0 is None: V0=pack['nominal_V']
    det = V0*V0 - 4*pack['resistance']*P
    if det<0: raise ValueError("Power exceeds Thevenin maximum")
    V = .5*(V0+sqrt(det))
    return V, P/V

def belt(drive_kind):
    t=D['transmission']
    rp=t['pin']*t['pitch_mm']/(2*pi)
    Rbig=t['driven']*t['pitch_mm']/(2*pi)
    delta=Rbig-rp
    L=t[drive_kind+'_belt_mm']
    lo=rp+Rbig
    hi=L/2
    for _ in range(60):
        c=(lo+hi)/2
        a=np.arcsin(delta/c)
        length = 2*sqrt(c*c-delta*delta)+pi*(rp+Rbig)+2*delta*a
        if length > L: hi=c
        else: lo=c
    assert abs(length-L)<1e-6
    wrap=pi-2*a
    return L,c,wrap*180/pi,t['pin']*wrap/(2*pi),rp,Rbig

def kinematics_grid():
    """Independent derivative and inverse checks over physical software limit rectangle."""
    grid=[]
    for h in np.linspace(*D['limits']['hip'],35):
        for k in np.linspace(*D['limits']['knee'],37):
            x,z=fk(h,k)
            assert np.allclose(ik(x,z),[h,k],atol=1e-9)
            eps=1e-6
            fd=np.column_stack([ (fk(h+eps,k)-fk(h-eps,k))/(2*eps),
                                  (fk(h,k+eps)-fk(h,k-eps))/(2*eps)])
            assert np.max(abs(fd-jac(h,k)))<1.e-8
            grid.append([h,k,x,z,np.linalg.cond(jac(h,k))])
    return np.array(grid)

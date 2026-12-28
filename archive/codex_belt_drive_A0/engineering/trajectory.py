"""Prescribed-path inverse dynamics for vertical launch. No policy, no forward simulation."""
from model import *

def launch(links, h, beta_exit=0.38, n=201):
    """Both wheels stay inertially fixed. Body pitch places COM above axle.
    The residual base torque quantifies the pitch constraint the simplified path needs.
    """
    beta=np.linspace(D['poses']['crouch'][0],beta_exit,n)
    # Hold wheel at zero absolute orientation. Iterate for the small CAD wheel eccentricity.
    bodies_i=[]
    p=[]
    theta=[]
    for b in beta:
        phi=trim(links,[b,-2*b,0])
        for _ in range(3):
            q=[b,-2*b,b-phi]
            phi=trim(links,q)
        group=bodies(links,q,phi)
        bodies_i.append(group)
        m,x,I=combine(group)
        p.append(x)
        theta.append([phi,phi+b,phi-b,0])
    pos=np.array(p)
    z=pos[:,2]
    assert np.all(np.diff(z)>0)
    stroke=z[-1]-z[0]
    az=g*h/stroke
    vz=np.sqrt(2*az*(z-z[0]))
    t=vz/az
    def grad(a):
        return np.gradient(a,z,axis=0,edge_order=2)
    def accel(a):
        return (grad(grad(a)).T*(vz**2) + grad(a).T*az).T
    angles=np.array(theta)
    q=np.diff(angles,axis=1)
    qd=(grad(q).T*vz).T
    qdd=accel(q)
    alph=accel(angles)
    shape=(n,2,3)
    tau=np.zeros(shape)
    constraint=np.zeros(n)
    axes_to_index={'base_link':0,'thigh':1,'shank':2,'wheel':3}
    for name in bodies_i[0]:
        i=axes_to_index[name.split('_',1)[1] if name != 'base_link' else name]
        points=np.array([group[name][1] for group in bodies_i])
        mass=bodies_i[0][name][0]
        F=mass*(accel(points)+[0,0,g])
        J=bodies_i[0][name][2][1,1]
        def moments(v):
            return v[:,2]*F[:,0]-v[:,0]*F[:,2]+alph[:,i]*J
        constraint+=moments(points)
        if i:
            side=name.split('_')[0]
            for j in range(i):
                o=np.array([group[side+'_'+names[j]][3] for group in bodies_i])
                tau[:,int(side=='right'),j]+=moments(points-o)
    # Split normal force equally, assume zero tangential reaction. Net pitch residual
    # remains explicit, so this calculation cannot be mistaken for viable free motion.
    for side_i,side in enumerate(['left','right']):
        for j,key in enumerate(axes):
            x=np.array([group[side+'_'+names[j]][3][0] for group in bodies_i])
            tau[:,side_i,j]-=.5*m*(g+az)*x
            tau[:,side_i,j]+=qdd[:,j]*motor['inertia']*drive[key]['ratio']**2
    gross_power=np.sum(np.maximum(0,tau*qd[:,None,:]),axis=(1,2))
    details=np.column_stack([t,z,vz,q,qd,qdd,tau[:,0,:],tau[:,1,:],gross_power,constraint])
    summary={'height_m': h,'rise_m':stroke,'v_takeoff_m_s':vz[-1], 'push_s':t[-1],
        'flight_s':2*vz[-1]/g,'grf_total_N':m*(g+az),'launch_J':m*g*h,
        'work_min_J':m*g*(h+stroke),'avg_min_W':m*g*(h+stroke)/t[-1],
        'peak_pos_W':gross_power.max(), 'residual_Nm':max(abs(constraint))}
    for j,name in enumerate(axes):
        summary[name+'_Nm']=abs(tau[:,:,j]).max()
        summary[name+'_rad_s']=abs(qd[:,j]).max()
        summary[name+'_motor_rpm']=abs(qd[:,j]).max()*drive[name]['ratio']*30/pi
    return details,summary

def pose_sweep(links):
    out=[]
    for b in np.linspace(D['poses']['extend'][0],D['poses']['crouch'][0],165):
        q=[b,-2*b,0]
        pitch=trim(links,q)
        state=bodies(links,q,pitch)
        m,x,I=combine(state)
        l=loads(state)
        tor=np.max(abs(l[:,2:]),axis=0)
        out.append([b,-2*b,pitch,state['base_link'][3][2],x[2],*tor,
                    max(iq(k,t+drive[k]['friction']) for k,t in zip(axes,tor))])
    return np.array(out)

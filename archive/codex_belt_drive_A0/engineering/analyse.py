"""Regenerate calculations, spreadsheet and report from design.json + generated CAD.
Usage from project root: python engineering/analyse.py
"""
import csv, hashlib
from trajectory import *

def table(path,fields,rows):
    with (HERE/path).open('w',newline='') as f:
        w=csv.writer(f)
        w.writerow(fields.split() if isinstance(fields,str) else fields)
        w.writerows(rows)

def get_fea():
    out={}
    for plate in ('H01','T01','S01'):
        data=json.loads((HERE/'structural_analysis'/(plate+'_FEA.json')).read_text())
        path=ROOT/'CAD'/'step'/(plate+'.step')
        assert data['sha256']==hashlib.sha256(path.read_bytes().split(b'DATA;',1)[1]).hexdigest(), \
            f'Run finite_element.py {plate} after the STEP change'
        assert data['poses']==D['poses'], 'Rerun finite_element.py for current poses'
        out[plate]=data
    return out

def verify_properties(links):
    parts=json.loads((ROOT/'CAD'/'assembly'/'parts.json').read_text())
    assert len(links)==7 and {p['link'] for p in parts}==set(links)
    for key,v in links.items():
        ps={p['id']:(p['mass'],np.array(p['com']),np.array(p['inertia']),None)
                 for p in parts if p['link']==key}
        m,c,I=combine(ps)
        assert np.isclose(v['mass'],m,rtol=1e-9)
        assert np.allclose(v['com'],c,atol=1e-10)
        assert np.allclose(v['inertia'],I,atol=1e-10)
    return parts

def envelope(parts,group,q):
    # Binary STL from generate_cad.py, metres in output.
    total=[]
    h,k,w=q
    angles={'base_link':0,'thigh':h,'shank':h+k,'wheel':h+k+w}
    for b in parts:
        fn=ROOT/'CAD'/'components'/(b['part']+'.stl')
        pts=np.fromfile(fn,dtype=np.dtype([('normal','<f4',(3,)),('xyz','<f4',(3,3)),('attr','<u2')]),offset=84)['xyz'].reshape(-1,3).astype(float)
        pts[:,1]=(pts[:,1]-b['offset'])*b['flip']
        key=b['link']
        angle=angles[key.split('_')[-1] if key!='base_link' else key]
        verts=pts@R(angle).T+1000*group[key][3]
        total.append([verts.min(axis=0),verts.max(axis=0)])
    return np.max(np.array(total)[:,1,:],axis=0)-np.min(np.array(total)[:,0,:],axis=0)

def structure(M):
    F=M*g/2
    # Conservative examples, nominal section stresses without notch factors.
    d=8.
    out=drive['knee']['effort']
    big=belt('leg')[-1]
    delta=1000*out/big
    # Extra 25% for slack and pretension. Requires measured span tension.
    radial=1.25*delta
    load=radial+F
    bm=radial*12+F*25
    bend=32*bm/(pi*d**3)
    shear=16*1000*out/(pi*d**3)
    vm=sqrt(bend**2+3*shear**2)
    tower_bend=load*35*14/(pi*(28**4-20**4)/64)
    bolt_pry=load*35/(2*9)
    # Simple projected tooth shear with 3 effective teeth, two uncertain dimensions.
    tooth=delta/(D['transmission']['belt_width_mm']*.8*3)
    small_vm=sqrt((32*radial*11/(pi*5**3))**2+3*(16*1000*out/(4*pi*5**3))**2)
    return dict(delta=delta,radial=radial,bm=bm,bend=bend,shear=shear,vm=vm,small_vm=small_vm,
                tower_MPa=tower_bend,bolt_N=bolt_pry,tooth_MPa=tooth)

def main():
    L=json.loads((HERE/'mass_properties'/'links.json').read_text())
    parts=verify_properties(L)
    f=get_fea()
    w=kinematics_grid()
    table('kinematics/workspace.csv','hip_rad knee_rad x_m z_m jacobian_condition',w)
    sweep=pose_sweep(L)
    table('torque_calculations/stance_sweep.csv',
        'hip_rad knee_rad trim_rad hip_z_m com_z_m hip_Nm knee_Nm wheel_Nm max_current_with_friction_A',sweep)
    stat={}
    for p,q in D['poses'].items():
        raw=bodies(L,q)
        M,x,I=combine(raw)
        phi=trim(L,q)
        eq=bodies(L,q,phi)
        a=loads(eq)
        F=a[:,1]
        assert min(F)>0 and abs(sum(F)-M*g)<1e-9
        e=combine(eq)
        assert abs(e[1][0])<1e-10
        z=raw['base_link'][3][2]
        t=np.max(abs(a[:,2:]),axis=0)
        stat[p]=dict(com=x,inertia=I,hip_z=z,overall=z+G['top'],bounds_mm=envelope(parts,raw,q),trim=phi,
            trim_com=e[1],torque=t,current=[iq(j,v+drive[j]['friction']) for j,v in zip(axes,t)],
            grf=F,cond=np.linalg.cond(jac(*q[:2])))
    S=stat['stand']
    Q=stat['crouch']
    P=structure(M)
    C=motor['continuous_A']
    H=motor['peak_A']
    mu=D['contact']['mu']
    dry=M*g*mu
    vlim=drive['wheel']['speed']*r
    eq=bodies(L,D['poses']['stand'],S['trim'])
    wheel_J=sum(eq[s+'_wheel'][2][1,1]+drive['wheel']['ratio']**2*motor['inertia'] for s in ('left','right'))
    meff=M+wheel_J/r**2
    terr=.03*M*g
    def accel(I):
        F=2*effort('wheel',0,pack['min_V'],I,True)/r
        return (min(F,dry)-terr)/meff
    ac=accel(C)
    ap=accel(H)
    dy=loads(eq,ax=1,alpha_w=1/r)
    tw=effort('wheel',0,pack['min_V'],C,True)
    v=1.0
    yaw=1.0
    turn_w=[(v+yaw*G['wheel_y']*s)/r for s in (-1,1)]
    pitch_out=9.81*G['wheel_y']/S['com'][2]
    launch_rows=[]
    strokelanding=.025
    for h in (.05,.10,.15,.20):
        details,s=launch(L,h)
        table(f'dynamics/launch_{round(1000*h)}mm.csv',
        't_s com_z_m com_v_m_s h_rad k_rad w_rad hd_rad_s kd_rad_s wd_rad_s hdd_rad_s2 kdd_rad_s2 wdd_rad_s2 L_hip_Nm L_knee_Nm L_wheel_Nm R_hip_Nm R_knee_Nm R_wheel_Nm positive_joint_W base_residual_Nm',details)
        omega=2*pi/s['flight_s']
        ly=Q['inertia'][1,1]*omega
        s.update(dict(land_average_N=M*g*(1+h/strokelanding),land_linear_peak_N=M*g*(1+2*h/strokelanding),
            flip_rad_s=omega,flip_L_Nms=ly,flip_J=.5*ly*omega,flip_avg_moment_Nm=ly/s['push_s']))
        launch_rows.append(s)
    table('dynamics/summary.csv',list(launch_rows[0]),[list(e.values()) for e in launch_rows])
    # Shared power priors. Quiescent electronics and motor stage efficiency require measurement.
    idle=10.
    eta_inv=.90
    def power(i,v):
        p=idle+2*sum((a*a*motor['resistance']+a*motor['kt']*drive[k]['ratio']*q)/eta_inv
            for k,a,q in zip(axes,i,v))
        return p
    cases=[('Trimmed hold',S['current'],[0]*3),('Low-speed duty',[1.5,2.8,1.4],[.3,.6,.5/r]),
        ('All at continuous',[C]*3,[drive[j]['speed'] for j in axes]),
        ('Peak corner',[H]*3,[drive[j]['speed'] for j in axes])]
    energy=[]
    for label,cur,speeds in cases:
        pin=power(cur,speeds)
        V,I=bus(pin)
        energy.append([label,pin,V,I,60*.8*pack['capacity_Ah']/I])
    table('dynamics/power.csv','case input_W sagged_V pack_A extrapolated_minutes',energy)
    V=energy[-1][2]
    speed=[]
    for j in ('knee','wheel'):
        u=drive[j]
        for rpm in np.unique(np.r_[np.arange(0,6201,50),30/pi*u['speed']*u['ratio']]):
            omega=rpm*pi/(30*u['ratio'])
            ib=max(0,min(H,(V-rpm/motor['kv'])/motor['resistance']))
            tq=ib*motor['kt']*u['ratio']*u['efficiency']
            speed.append([j,rpm,omega,V,ib,tq,effort(j,omega,V),effort(j,omega,V,C,True)])
    table('torque_calculations/curves.csv','axis motor_rpm joint_rad_s bus_V ideal_A open_envelope_Nm capped_Nm net_cont_Nm',speed)
    ratios=[]
    for n,eff in [(1,1),(4,.9),(6,.87),(9,.83),(12,.81),(16,.8),(20,.76),(25,.72),(32,.67)]:
        kv_max=drive['knee']['speed']*drive['knee']['ratio']
        ratios.append([n,eff,n*eff*motor['kt']*C,n*eff*motor['kt']*H,kv_max/n,
            n*n*motor['inertia'],S['torque'][1]/(n*eff*motor['kt']),Q['torque'][1]/(n*eff*motor['kt'])])
    table('torque_calculations/ratio_sweep.csv','ratio eta cont_Nm peak_Nm max_rad_s Jref_kgm2 stand_A crouch_A',ratios)
    i_full=pack['nominal_V']*motor['kv']
    zmax=sweep[:,4]
    vbound=max(abs(np.gradient(zmax,sweep[:,1])))*drive['knee']['speed']
    limit={}
    for cur in [C,H]:
        good=sweep[sweep[:,-1]<=cur]
        limit[str(cur)]=good[-1] if len(good) else None
    data=dict(mass=M,stat=stat,structure=P,energy=energy,ratios=ratios,launch=launch_rows,
        effort_c={j:effort(j,0,V,C) for j in axes},max_sweep_velocity=vbound,hold_limits=limit,
        acceleration_cont=ac,acceleration_peak=ap,dyn_roll=dy,traction=dry,meff=meff,turn_w=turn_w,
        vlim=vlim,vno=r*i_full*pi/(30*drive['wheel']['ratio']),tip_accel=pitch_out,landing_stroke=strokelanding,
        aux_W=idle,inverter_eta=eta_inv,work_min=w.min(0),work_max=w.max(0),parts=len(parts),
        design_sha256=hashlib.sha256((ROOT/'design.json').read_bytes()).hexdigest(),
        mass_sha256=hashlib.sha256((HERE/'mass_properties'/'links.json').read_bytes()).hexdigest())
    (HERE/'results.json').write_text(json.dumps(data,default=lambda x:x.tolist(),indent=2)+'\n')
    print(M,'kg. COM',S['com'],'Stand / crouch A',S['current'],Q['current'])
    print('FK, IK, Jacobian checks',len(w),'poses. Mass properties checked for',len(parts),'components')
    from workbook import build
    from report import write
    build(data,L,f,sweep,w,speed)
    write(data,L,f)

if __name__=='__main__':main()

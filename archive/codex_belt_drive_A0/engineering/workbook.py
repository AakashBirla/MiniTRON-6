"""Create a linked engineering workbook. Aqua cells are scenarios, gray cells are solver snapshots."""
from model import *
import xlsxwriter as xw

def build(data,L,f,sweep,w,speed):
    book=xw.Workbook(HERE/'MiniTRON6-Calculations.xlsx')
    book.set_properties({'title':'MiniTRON-6 | Engineering calculations','author':'MiniTRON-6'})
    fmt=book.add_format
    title=fmt({'font_size':16,'bold':1,'bg_color':'#092739','font_color':'white','valign':'vcenter'})
    note=fmt({'italic':1,'bg_color':'#ECF2F3','font_color':'#22444D','valign':'vcenter'})
    header=fmt({'bold':1,'font_color':'white','bg_color':'#146573','valign':'vcenter'})
    locked=fmt({'num_format':'0.00000','bg_color':'#F0F3F6','font_color':'#495B6E'})
    calc=fmt({'num_format':'0.00000','bg_color':'#F7FCFA','font_color':'#122F38'})
    aqua=fmt({'num_format':'0.00000','font_color':'#00559C','bg_color':'#DAF4FB'})
    warn=fmt({'font_color':'#9E3300','bg_color':'#FFF0DD'})
    bold=fmt({'bold':1,'font_color':'#104653'})
    def sheet(key,label,desc,cols,wid=17):
        a=book.add_worksheet(key)
        a.hide_gridlines(2)
        a.set_landscape()
        a.fit_to_pages(1,0)
        a.freeze_panes(4,1)
        a.set_column(0,len(cols)-1,wid)
        a.set_column(0,0,26)
        a.set_row(0,34)
        a.set_row(1,24)
        a.set_row(3,22)
        a.merge_range(0,0,0,max(6,len(cols)-1),'MINITRON  /  '+label,title)
        a.merge_range(1,0,1,max(6,len(cols)-1),desc,note)
        a.write_row(3,0,cols,header)
        return a
    def literal(ws,i,j,x,style=locked):
        ws.write(i-1,j,x,style)
    def form(ws,i,j,s,result):
        ws.write_formula(i-1,j,'='+s,calc,float(result))
    def snapshot(key,title,desc,cols,rows):
        a=sheet(key,title,desc,cols,19)
        for i,row in enumerate(rows,4): a.write_row(i,0,row,locked)
        a.autofilter(3,0,len(rows)+3,len(cols)-1)
        return a
    M=data['mass']
    S=data['stat']['stand']
    Q=data['stat']['crouch']
    main=sheet('Review','01   /   Design gates','Aqua cells are local scenarios. Grey cells are Python or CAD results. Regenerate the workbook after edits to design.json.',
              ['Quantity','Value','Unit','Basis','', '', ''])
    inputs=sheet('Inputs','02   /   Screening assumptions','Change aqua cells to explore sensitivities. This does not modify design.json, rigid-body outputs or CAD.', ['Input','Value','Unit','Source'])
    inputs.set_column(3,3,64)
    rows=[('Mass',M,'kg','CAD estimate, replace with measured'),
        ('Gravity',g,'m/s²','Model'),('Wheel radius',r,'m','geometry.wheel_radius'),
        ('Thigh',A,'m','geometry.thigh'),('Shank',B,'m','geometry.shank'),('KV',motor['kv'],'rpm/V','Supplier listing'),
        ('Equivalent Kt',motor['kt'],'Nm/A','60 / (2π KV), rounded counterpart in design.json'),
        ('R equivalent',motor['resistance'],'Ω','Estimate'),('I sustained',motor['continuous_A'],'A','Trial limit'),
        ('I peak',motor['peak_A'],'A','Trial limit'),('J rotor',motor['inertia'],'kg m²','Estimate'),
        ('Pack OCV',pack['nominal_V'],'V','4S nominal'),('Pack resistance',pack['resistance'],'Ω','Estimate incl. leads'),
        ('Capacity',pack['capacity_Ah'],'Ah','Listing'),('Usable',.8,'fraction','Screen'),
        ('Ground μ',D['contact']['mu'],'ratio','Dry estimate'),('Landing stroke',data['landing_stroke'],'m','Hypothesis'),
        ('Launch stroke',data['launch'][0]['rise_m'],'m','Rigid-body solution'),
        ('Crouch Iyy',Q['inertia'][1,1],'kg m²','CAD, pitch about COM'),('Strength screen',240,'MPa','6061-T6 proof stress target'),
        ('Wheel speed limit',drive['wheel']['speed'],'rad/s','Feedback limit'),('Leg speed limit',drive['knee']['speed'],'rad/s','Feedback limit')]
    for i,(name,x,unit,src) in enumerate(rows,5):
        literal(inputs,i,0,name,bold)
        if i==11: form(inputs,i,1,'ROUND(60/(2*PI()*B10),6)',x)
        else:literal(inputs,i,1,x,aqua)
        literal(inputs,i,2,unit)
        inputs.write(i-1,3,src)
    info=[('Stand torque, knee',S['torque'][1],'Nm','Inverse statics with pitch trim, larger side'),
        ('Crouch torque, knee',Q['torque'][1],'Nm','Inverse statics with pitch trim, larger side'),
        ('Stand hold reserve',data['effort_c']['knee']-S['torque'][1],'Nm','Before friction. Negative means overload'),
        ('Crouch hold reserve',data['effort_c']['knee']-Q['torque'][1],'Nm','Before friction. Negative means overload'),
        ('Rolling ceiling',data['vlim'],'m/s','Kinematic speed governor, no slip'),
        ('Grip limit',data['traction'],'N','Bilateral ground force, flat floor'),
        ('COM speed screen',data['max_sweep_velocity'],'m/s','Symmetric trimmed path, kinematic only')]
    for i,(name,x,unit,src) in enumerate(info,5):
        literal(main,i,0,name,bold)
        s={7:'Ratios!C10-B5',8:'Ratios!C10-B6',9:'Inputs!B25*Inputs!B7',10:'Inputs!B5*Inputs!B6*Inputs!B20'}
        if i in s:form(main,i,1,s[i],x)
        else: literal(main,i,1,x)
        literal(main,i,2,unit)
        main.merge_range(i-1,3,i-1,6,src,note)
    main.conditional_format('B7:B8',{'type':'cell','criteria':'<','value':0,'format':warn})
    main.merge_range('A13:G13','Jump and flip sheets are demand estimates only. They do not authorize physical trials.',warn)
    ratio=sheet('Ratios','03   /   Leg reduction','Hypothetical efficiency per candidate. Velocity is governed by sensor speed. No reduction proves belt strength.',
             ['Ratio','Efficiency','Continuous Nm','Peak Nm','Speed rad/s','J ref kg m²','Stand A','Crouch A'])
    for i,row in enumerate(data['ratios'],5):
        for j,x in enumerate(row):
            if j<2:literal(ratio,i,j,x,aqua)
            else:form(ratio,i,j,[None,None,f'A{i}*B{i}*Inputs!B11*Inputs!B13',
                 f'A{i}*B{i}*Inputs!B11*Inputs!B14',f'Inputs!B26*16/A{i}',f'A{i}^2*Inputs!B15',
                 f'Review!B5/(A{i}*B{i}*Inputs!B11)',f'Review!B6/(A{i}*B{i}*Inputs!B11)'][j],x)
    launch=sheet('Launch','04   /   Jump and rotation demand','All distances in metres. Constant acceleration along measured COM stroke, equal takeoff and landing heights. Fixed tucked inertia.',
                 ['Ballistic rise m','Takeoff m/s','Push s','Flight s','Kinetic J','Work min J','Avg power W','Push N','Land avg N','Land peak N','Flip rad/s','Flip L Nms','Flip J','Moment Nm'])
    for i,row in enumerate(data['launch'],5):
        literal(launch,i,0,row['height_m'],aqua)
        for j,(x,s) in enumerate([
            ('v_takeoff_m_s','SQRT(2*Inputs!B6*A#)'),('push_s','2*Inputs!B22/B#'),
            ('flight_s','2*B#/Inputs!B6'),('launch_J','Inputs!B5*Inputs!B6*A#'),
            ('work_min_J','Inputs!B5*Inputs!B6*(Inputs!B22+A#)'),('avg_min_W','F#/C#'),
            ('grf_total_N','Inputs!B5*Inputs!B6*(1+A#/Inputs!B22)'),
            ('land_average_N','Inputs!B5*Inputs!B6*(1+A#/Inputs!B21)'),
            ('land_linear_peak_N','Inputs!B5*Inputs!B6*(1+2*A#/Inputs!B21)'),
            ('flip_rad_s','2*PI()/D#'),('flip_L_Nms','K#*Inputs!B23'),
            ('flip_J','.5*L#*K#'),('flip_avg_moment_Nm','L#/C#')],1):
            form(launch,i,j,s.replace('#',str(i)),row[x])
    power=sheet('Power','05   /   Pack sag and runtime','Bus watts copied from DC-equivalent drive cases. Peak row is instantaneous. Extrapolated minutes ignore thermal limits.',
                ['Case','Input W','Loaded V','Battery A','Minutes'])
    for i,(name,p,vb,ib,runtime) in enumerate(data['energy'],5):
        literal(power,i,0,name,bold)
        literal(power,i,1,p,aqua)
        form(power,i,2,f'(Inputs!B16+SQRT(Inputs!B16^2-4*Inputs!B17*B{i}))/2',vb)
        form(power,i,3,f'B{i}/C{i}',ib)
        form(power,i,4,f'60*Inputs!B18*Inputs!B19/D{i}',runtime)
    power.write('E8','Pulse only',warn)
    structure=sheet('Structure','06   /   Plate strength','Unit transfer coefficients from the finest mesh. Ground loads are assumed equally shared. Replace material allowables with lot data.',
        ['Plate','Mesh mm','Tets','MPa/N','mm/N','Static MPa','Static mm','Yield factor','3g factor'])
    for i,(p,run) in enumerate(f.items(),5):
        fine=run['meshes'][-1]
        stat=fine['data']['stand']
        strength=stat['peak_MPa_N']*M*g/2
        for j,x in enumerate([p,fine['size_mm'],fine['tetrahedra'],stat['peak_MPa_N'],stat['disp_mm_N']]):
            literal(structure,i,j,x)
        form(structure,i,5,f'D{i}*Inputs!B5*Inputs!B6/2',strength)
        form(structure,i,6,f'E{i}*Inputs!B5*Inputs!B6/2',stat['disp_mm_N']*M*g/2)
        form(structure,i,7,f'Inputs!B24/F{i}',240/strength)
        form(structure,i,8,f'H{i}/3',80/strength)
    snapshot('Links','07   /   CAD rigid bodies','Body-frame centres in m. Tensor at each local centre, kg m². Off-diagonal entries are signed.',
            ['Link','Mass kg','X','Y','Z','Ixx','Iyy','Izz','Ixy','Ixz','Iyz'],
            [[k,v['mass'],*v['com'],*np.array(v['inertia']).diagonal(),v['inertia'][0][1],v['inertia'][0][2],v['inertia'][1][2]] for k,v in L.items()])
    snapshot('Sweep','08   /   Inverse statics','Equal leg poses. Pitch chosen to bring whole-machine COM above the contact line.',
            ['Hip rad','Knee rad','Pitch rad','Hip z m','COM z m','Hip Nm','Knee Nm','Wheel Nm','Max current A'],sweep)
    snapshot('Workspace','09   /   Leg reach','Geometry only, without cable and collision exclusions. All sampled points checked with inverse kinematics and finite differences.',
            ['Hip rad','Knee rad','X m','Z m','Condition'],w)
    snapshot('Curves','10   /   Torque-speed screen','Motoring quadrant only. Hard software speed gate. Open values omit the speed gate, feedback performance and inductance.',
            ['Axis','Motor rpm','Joint rad/s','Bus V','Equivalent A','Open Nm','Capped Nm','Cont net Nm'],speed)
    snapshot('Dynamics','11   /   Constrained trajectory','Python calculation before saturation. Nonzero pitch residual signifies a required external moment. These motions are infeasible as prescribed.',
            list(data['launch'][0]),[list(row.values()) for row in data['launch']])
    def chart(ws,place,key,n,xc,yc,txt,xlabel,ylabel):
        c=book.add_chart({'type':'scatter','subtype':'straight'})
        c.add_series({'categories':[key,4,xc,n+3,xc],'values':[key,4,yc,n+3,yc],
                      'line':{'color':'#007D80','width':2.75}})
        c.set_title({'name':txt})
        c.set_x_axis({'name':xlabel,'label_position':'low','major_gridlines':{'visible':False}})
        c.set_y_axis({'name':ylabel,'label_position':'low','major_gridlines':{'visible':True,'line':{'color':'#D8E1E2'}}})
        c.set_legend({'none':True})
        c.set_size({'width':690,'height':302})
        ws.insert_chart(place,c)
    chart(main,'A15','Sweep',len(sweep),3,8,'Current rises as the body lowers','Hip height (m)','Max joint current (A)')
    chart(launch,'A11','Launch',4,0,9,'Impact screen at fixed stopping distance','Ballistic height (m)','Total peak force (N)')
    chart(ratio,'A16','Ratios',len(data['ratios']),0,5,'Inertia penalty of higher reduction','Reduction','Rotor inertia at joint (kg m²)')
    book.close()

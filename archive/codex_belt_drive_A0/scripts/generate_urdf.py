from geometry import *
from xml.etree import ElementTree as E
def tostr(seq):return ' '.join(f'{a:.12g}' for a in seq)
def add(parent,tag,**attrib):
    return E.SubElement(parent,tag,{k:str(v) for k,v in attrib.items()})
def build():
    robot=E.Element('robot',name='MiniTRON6')
    vis=json.loads((DESC/'config/visuals.json').read_text())
    for name,d in splitmat().items():
        link=add(robot,'link',name=name);m=add(link,'inertial')
        add(m,'origin',xyz=tostr(d['com']),rpy='0 0 0');add(m,'mass',value=d['mass'])
        add(m,'inertia',**dict(zip('ixx ixy ixz iyy iyz izz'.split(),np.array(d['inertia'])[np.triu_indices(3)])))
        for n in vis[name]:
            v=add(link,'visual',name=n)
            add(add(v,'geometry'),'mesh',filename='../meshes/visual/'+n+'.stl')
            col=[int(n[i:i+2],16)/255 for i in range(len(n)-6,len(n),2)]
            add(add(v,'material',name='finish_'+n),'color',rgba=tostr([*col,1]))
        for k,(kind,origin,size) in enumerate(collision(name)):
            c=add(link,'collision',name=name+'_contact'+str(k))
            add(c,'origin',xyz=tostr(origin),rpy='0 0 0' if kind=='box' else '-1.5707963267948966 0 0')
            g=add(c,'geometry')
            if kind=='box':add(g,'box',size=tostr(size))
            else:add(g,'cylinder',radius=size[0],length=size[1])
    add(robot,'link',name='imu_link')
    im=add(robot,'joint',name='imu_mount',type='fixed')
    add(im,'parent',link='base_link');add(im,'child',link='imu_link')
    add(im,'origin',xyz=tostr(G['imu']),rpy='0 0 0')
    for a,b,name,axis,o in joints():
        d=cfg['drive'][axis]
        j=add(robot,'joint',name=name,type='revolute' if axis!='wheel' else 'continuous')
        add(j,'parent',link=a);add(j,'child',link=b)
        add(j,'origin',xyz=tostr(o),rpy='0 0 0');add(j,'axis',xyz='0 1 0')
        bounds=cfg['limits'][axis]
        add(j,'limit',effort=d['effort'],velocity=d['speed'],**(dict(zip(['lower','upper'],bounds)) if bounds else {}))
        add(j,'dynamics',damping=d['damping'],friction=d['friction'])
        t=add(robot,'transmission',name=name+'_transmission')
        add(t,'type').text='transmission_interface/SimpleTransmission'
        add(add(t,'joint',name=name),'hardwareInterface').text='hardware_interface/EffortJointInterface'
        act=add(t,'actuator',name=name+'_bldc')
        add(act,'mechanicalReduction').text=str(d['ratio'])
    E.indent(robot)
    for name in ('urdf','xacro'):(DESC/name).mkdir(exist_ok=True)
    text=E.tostring(robot,encoding='unicode')
    (DESC/'urdf/MiniTRON6.urdf').write_text(text)
    text=text.replace('<robot name="MiniTRON6">','<robot xmlns:xacro="http://www.ros.org/wiki/xacro" name="MiniTRON6">\n  <xacro:arg name="mesh_root" default="../meshes/visual"/>')
    (DESC/'xacro/MiniTRON6.urdf.xacro').write_text(text.replace('../meshes/visual/','$(arg mesh_root)/'))
    dump(DESC/'config/actuators.json',{k:cfg[k] for k in ['motor','drive','limits','simulation']})
if __name__=='__main__':build()

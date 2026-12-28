from geometry import *
from manifold3d import Manifold,Mesh
from itertools import product
import csv
def check():
    ps=parts()
    objs=[]
    for p in ps:
        tr=local(p)
        assert tr.is_volume and tr.is_watertight,p['id']
        ob=Manifold(Mesh(tr.vertices.astype('f'),tr.faces.astype('uint32')))
        assert not ob.is_empty(),p['id']
        objs.append(ob)
    report={}
    # bilateral symmetry, plus asymmetric body parts
    qs=[cfg['poses'][k] for k in ['stand','extend','crouch']]+[[a,b,0] for a,b in product(np.linspace(*cfg['limits']['hip'],5),np.linspace(*cfg['limits']['knee'],5))]
    for k,pose in enumerate(qs):
        F=fk(pose);sh=[]
        for p,o in zip(ps,objs):
            R,t=F[p['link']]
            sh.append(o.transform(np.column_stack([R,t*1000])))
        bb=np.array([a.bounding_box() for a in sh])
        ok=(bb[:,None,:3]+.012<bb[None,:,3:]).all(2)
        for i,j in np.argwhere(np.triu(ok&ok.T,1)):
            a,b=ps[i],ps[j]
            key=(a['id'],b['id'])
            if k and (a['link']==b['link'] or ('right_' in a['link'] and 'right_' in b['link'])):continue
            if k and a['link'].endswith('wheel') and b['link'].endswith('shank'):continue
            v=(sh[i]^sh[j]).volume()
            if v>.025 and v>report.get(key,[0])[0]:
                report[key]=[round(v,4),k,a['link'],b['link']]
    print('Tested',len(objs),'closed component meshes at',len(qs),'poses. Pairs over threshold',len(report))
    with open(ROOT/'validation/intersections.csv','w') as f:
        wr=csv.writer(f);wr.writerow(['A','B','max_sample_mm3','pose_index','link_A','link_B'])
        for k,v in sorted(report.items(),key=lambda p:-p[1][0]):wr.writerow([*k,*v])
if __name__=='__main__':check()

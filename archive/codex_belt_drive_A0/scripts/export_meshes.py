from geometry import *
def export():
    path=DESC/'meshes'
    for a in ['visual','collision']:(path/a).mkdir(exist_ok=True,parents=True)
    output={}
    for l in fk():
        groups={}
        for p in parts():
            if p['link']==l:
                groups.setdefault(p['color'],[]).append(local(p).apply_scale(.001))
        output[l]=[]
        for col,meshes in groups.items():
            tr=trimesh.util.concatenate(meshes)
            name=l+'_'+col
            for ext in ['stl','obj']:tr.export(path/'visual'/(name+'.'+ext))
            output[l].append(name)
        ts=[]
        for shape,at,d in collision(l):
            if shape=='box':tr=trimesh.creation.box(d)
            else:
                tr=trimesh.creation.cylinder(*d,sections=48)
                tr.apply_transform(trimesh.transformations.rotation_matrix(-np.pi/2,[1,0,0]))
            ts.append(tr.apply_translation(at))
        trimesh.util.concatenate(ts).export(path/'collision'/(l+'.stl'))
    dump(DESC/'config/visuals.json',output)
    dump(DESC/'config/poses.json',cfg['poses'])
if __name__=='__main__':export()

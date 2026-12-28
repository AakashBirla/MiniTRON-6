"""Linear static screen of T01, H01 and S01 STEP in mm, N and MPa. No CAD idealization in the mesh.
Run again after regenerating CAD. Results per newton of vertical wheel load."""
import json, hashlib
from itertools import product
from model import *
import gmsh
from skfem import Basis, MeshTet, ElementVector, ElementTetP1, asm
from skfem.models.elasticity import linear_elasticity,lame_parameters
from scipy.sparse.linalg import splu

E=69000.0
NU=0.33
PLATE='T01'
OUT=HERE/'structural_analysis'
def sha():
    return hashlib.sha256(STEP.read_bytes().split(b'DATA;',1)[1]).hexdigest()

def mesh_step(size):
    gmsh.initialize()
    try:
        gmsh.option.setNumber('General.Terminal',0)
        gmsh.option.setNumber("General.NumThreads",1)
        gmsh.option.setNumber('Mesh.MeshSizeMax',size)
        gmsh.option.setNumber('Mesh.MeshSizeMin',0.67*size)
        gmsh.option.setNumber("Mesh.MeshSizeFromCurvature",16)
        occ=gmsh.model.occ
        obj=occ.importShapes(str(STEP))
        occ.synchronize()
        assert len(obj)==1 and obj[0][0]==3
        volume=occ.getMass(*obj[0])
        grid=gmsh.model.mesh
        grid.generate(3)
        ids,xy,_=grid.getNodes()
        cells=grid.getElementsByType(4)[1].reshape(-1,4)
        a=ids.argsort()
        elements=np.searchsorted(ids[a],cells)
        pts=xy.reshape(-1,3)[a]
        mesh=MeshTet(pts.T.copy(),elements.T.copy()).remove_unused_nodes()
        return mesh,volume
    finally:
        gmsh.finalize()

def wrench(points, centre, force):
    """Least-norm nodal forces on selected cylindrical surfaces. Preserve force and moment."""
    op=np.vstack((np.tile(np.eye(3),len(points)),np.hstack([
        np.array([[0,-z,y],[z,0,-x],[-y,x,0]]) for x,y,z in points-centre])))
    rhs=np.r_[force,[0.,0.,0.]]
    out=op.T@np.linalg.solve(op@op.T,rhs)
    assert np.linalg.norm(op@out-rhs)<1e-8
    return out

def solve(size,dump):
    mesh,vol=mesh_step(size)
    b=Basis(mesh,ElementVector(ElementTetP1()),intorder=1)
    l,u=lame_parameters(E,NU)
    nodes=mesh.p.T
    hip=np.array([(x*14/sqrt(2),z*14/sqrt(2)) for x,z in product([-1,1],repeat=2)])
    knee=np.array([(x*16,-1000*A+z) for x,z in product([-1,1],[0,belt('leg')[1]])])
    def select(centres,rad):
        dist=np.linalg.norm(nodes[:,[0,2]][:,None,:]-centres[None,:,:],axis=2)
        cond=abs(dist-rad)<1.e-4
        assert min(cond.sum(axis=0))>=8
        return np.where(cond.any(axis=1))[0]
    if PLATE=='H01':
        fixed=select(np.array([(-17,21),(17,21),(-18,71.6),(18,71.6)]),2.18)
        end=select(knee+[0,1000*A],1.68)
    else:
        fixed=select(hip,1.7)
        end=select(knee if PLATE=='T01' else np.array([[-16,-1000*B],[16,-1000*B]]),1.68)
    free=np.setdiff1d(np.arange(b.N),b.nodal_dofs[:,fixed].ravel())
    K=asm(linear_elasticity(l,u),b)
    H=K[free,:][:,free]
    try:
        from cvxopt import matrix, spmatrix, cholmod
        m=H.tocoo()
        data=spmatrix(m.data,m.row,m.col,size=m.shape)
        L=cholmod.symbolic(data)
        cholmod.numeric(data,L)
        def lin(rhs):
            x=matrix(rhs)
            cholmod.solve(L,x)
            return np.array(x).ravel()
    except ImportError:
        lin=splu(H.tocsc(),permc_spec="MMD_AT_PLUS_A",diag_pivot_thresh=0.).solve
    print("mesh",size,"mm",len(nodes),"nodes",mesh.nelements,"tets",flush=True)
    result={}
    centre=mesh.p[:,mesh.t].mean(axis=1).T
    wt=b.dx.ravel()
    assert abs(wt.sum()/vol-1)<.03
    for pose in ['stand','crouch']:
        h,k,_=D['poses'][pose]
        angle={'H01':0.,'T01':h,'S01':h+k}[PLATE]
        force=R(-angle) @ [0.,0.,1.]
        point=1000*np.array([fk(h,k)[0],G['wheel_y'],fk(h,k)[1]])
        if PLATE=='S01':
            point-=1000*R(h)@[0.,0.,-A]
        v=wrench(nodes[end],R(-angle)@point,force)
        F=np.zeros(b.N)
        F[b.nodal_dofs[:,end].T.ravel()]=v
        disp=np.zeros_like(F)
        disp[free]=lin(F[free])
        residual=K@disp-F
        reaction=residual[b.nodal_dofs[:,fixed]].sum(axis=1)
        assert np.linalg.norm(reaction+force)<1e-7
        mat=b.interpolate(disp).grad[:,:,:,0]
        sig=u*(mat+mat.swapaxes(0,1))+l*np.eye(3)[:,:,None]*np.trace(mat)
        dev=sig-(np.eye(3)[:,:,None]/3)*np.trace(sig)
        vm=np.sqrt(1.5*(dev**2).sum(axis=(0,1)))
        i=np.argsort(vm)
        p99=np.interp(.99*wt.sum(),np.cumsum(wt[i]),vm[i])
        d=np.linalg.norm(disp[b.nodal_dofs],axis=0)
        result[pose]=dict(peak_MPa_N=float(vm.max()),p99_MPa_N=float(p99),
            peak_com_mm=centre[vm.argmax()].tolist(),disp_mm_N=float(d.max()),
            strain_energy_Nmm_at_1N=float(0.5*disp@F),
            equilibrium_error_N=float(np.linalg.norm(reaction+force)))
        print(pose,result[pose],flush=True)
        if dump:
            np.savez_compressed(OUT/(pose+'_field.npz'),xyz_mm=nodes,indices=mesh.t.T,
                                  vm_MPa_N=vm,u_mm_N=disp[b.nodal_dofs].T)
    return dict(size_mm=size,vertices=len(nodes),tetrahedra=mesh.nelements,
                volume_mm3=float(wt.sum()),step_volume_mm3=vol,data=result)

if __name__=='__main__':
    import sys
    for PLATE in sys.argv[1:] or ['H01','S01','T01']:
        STEP=ROOT/'CAD'/'step'/(PLATE+'.step')
        E,NU=1300.0,0.36
        abs_screen=solve(2.0,False)
        E,NU=69000.0,0.33
        results={'abs_1300MPa_036':abs_screen,'sha256':sha(),'young_MPa':E,'poisson':NU,'poses':D['poses'],'meshes':[]}
        for mesh_size in (3.0,2.0,1.5):
            results['meshes'].append(solve(mesh_size,PLATE=='T01' and mesh_size==1.5))
        assert sha()==results['sha256']
        (OUT/(PLATE+'_FEA.json')).write_text(json.dumps(results,indent=2)+'\n')

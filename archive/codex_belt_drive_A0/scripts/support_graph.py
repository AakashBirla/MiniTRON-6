from geometry import *
import fcl,networkx as nx
def graph():
    info=list(scene())
    ids=[p['id'] for p,m in info]
    def mod(m):
        a=fcl.BVHModel();a.beginModel(len(m.vertices),len(m.faces))
        a.addSubModel(m.vertices,m.faces);a.endModel()
        return fcl.CollisionObject(a)
    objects=[mod(m) for p,m in info]
    bb=np.array([m.bounds for p,m in info]);a=bb[:,0];b=bb[:,1]
    ok=(a[:,None,:]<b[None,:,:]+1.1).all(2)
    G=nx.Graph();G.add_nodes_from(ids)
    pairs=[]
    for i,j in np.argwhere(np.triu(ok & ok.T,1)):
        d=fcl.distance(objects[i],objects[j],fcl.DistanceRequest(),fcl.DistanceResult())
        if d<=.21:G.add_edge(ids[i],ids[j])
        if d<1.1:pairs.append((ids[i],ids[j],round(max(0,d),4)))
    comp=sorted(nx.connected_components(G),key=len,reverse=True)
    print('Islands within 0.21 mm:',[len(a) for a in comp],comp[1:])
    dump(ROOT/'validation/support_graph.json',{'islands':[sorted(a) for a in comp],'pairs_under_1.1mm':pairs})
if __name__=='__main__':graph()

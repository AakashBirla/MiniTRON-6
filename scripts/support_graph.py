"""Every instance must touch the rest of the robot: contact graph from exact mesh distances."""
import numpy as np, fcl, networkx as nx
from geometry import *


def graph(limit=.45):
    info = list(scene('stand')); names = [f"{i['part']}#{k}" for k, (i, p, a) in enumerate(info)]
    def obj(m):
        b = fcl.BVHModel(); b.beginModel(len(m.vertices), len(m.faces)); b.addSubModel(m.vertices, m.faces); b.endModel()
        return fcl.CollisionObject(b)
    O = [obj(a) for *_, a in info]; B = np.array([a.bounds for *_, a in info])
    ok = (B[:, None, 0] < B[None, :, 1]+limit).all(2); G_ = nx.Graph(); G_.add_nodes_from(range(len(info)))
    for i, j in np.argwhere(np.triu(ok & ok.T, 1)):
        d = fcl.distance(O[i], O[j], fcl.DistanceRequest(), fcl.DistanceResult())
        if d <= limit: G_.add_edge(int(i), int(j), gap=round(max(0, d), 3))
    comp = sorted(nx.connected_components(G_), key=len, reverse=True)
    dump(ROOT/'validation/support_graph.json', dict(limit_mm=limit, instances=len(info), islands=[len(c) for c in comp], detached=[[names[k] for k in c] for c in comp[1:]]))
    print('instances', len(info), 'islands', [len(c) for c in comp]); print([[names[k] for k in c] for c in comp[1:]])
    return comp


if __name__ == '__main__': graph()

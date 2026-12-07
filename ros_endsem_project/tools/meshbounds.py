import sys, xml.etree.ElementTree as ET, numpy as np, glob, os
ns={'c':'http://www.collada.org/2005/11/COLLADASchema'}
def bounds(path):
    t=ET.parse(path); r=t.getroot()
    unit=r.find('.//c:asset/c:unit',ns); scale=float(unit.get('meter')) if unit is not None else 1.0
    up=r.find('.//c:asset/c:up_axis',ns); up=up.text if up is not None else 'Y_UP'
    # geometries
    geoms={}
    for g in r.findall('.//c:library_geometries/c:geometry',ns):
        pts=[]
        for src in g.findall('.//c:mesh/c:source',ns):
            fa=src.find('c:float_array',ns)
            if 'position' in src.get('id','').lower() or 'pos' in src.get('id','').lower():
                a=np.array(fa.text.split(),float).reshape(-1,3); pts.append(a)
        if pts: geoms[g.get('id')]=np.vstack(pts)
    allp=[]
    def walk(node,M):
        m=node.find('c:matrix',ns)
        L=np.eye(4)
        if m is not None: L=np.array(m.text.split(),float).reshape(4,4)
        for tr in node.findall('c:translate',ns):
            T=np.eye(4); T[:3,3]=np.array(tr.text.split(),float); L=L@T
        for ro in node.findall('c:rotate',ns):
            a=np.array(ro.text.split(),float); ax=a[:3]/np.linalg.norm(a[:3]); th=np.radians(a[3])
            K=np.array([[0,-ax[2],ax[1]],[ax[2],0,-ax[0]],[-ax[1],ax[0],0]])
            R=np.eye(4); R[:3,:3]=np.eye(3)+np.sin(th)*K+(1-np.cos(th))*K@K; L=L@R
        for sc in node.findall('c:scale',ns):
            S=np.diag(list(np.array(sc.text.split(),float))+[1]); L=L@S
        M2=M@L
        for ig in node.findall('c:instance_geometry',ns):
            gid=ig.get('url')[1:]
            if gid in geoms:
                p=geoms[gid]; ph=np.hstack([p,np.ones((len(p),1))]); allp.append((M2@ph.T).T[:,:3])
        for ch in node.findall('c:node',ns): walk(ch,M2)
    for vs in r.findall('.//c:library_visual_scenes/c:visual_scene',ns):
        for n in vs.findall('c:node',ns): walk(n,np.eye(4))
    if not allp: allp=list(geoms.values())
    P=np.vstack(allp)*scale
    if up=='Z_UP': pass
    return P.min(0),P.max(0),up,scale
for f in sorted(glob.glob(sys.argv[1]+'/*.dae')):
    mn,mx,up,s=bounds(f); print(os.path.basename(f),up,s,np.round(mn,4),np.round(mx,4))

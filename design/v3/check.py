"""Interference, mesh, LiDAR view, camera view, mass checks. usage: check.py FILE.blend OUT.json"""
import bpy, bmesh, sys, json, math
from mathutils import Vector, Matrix
from mathutils.bvhtree import BVHTree
a=[x for x in sys.argv if x.endswith(('.blend','.json'))]
bpy.ops.wm.open_mainfile(filepath=a[0]); S=bpy.context.scene
N=[float(x) for x in sys.argv if x.replace('.','').isdigit()]
if N:
    q=bpy.data.objects['PHONE SIZE']
    for k,v in zip(('length_mm','height_mm','thickness_mm'),N): q[k]=v
    q.update_tag(); S.frame_set(1)
for l in bpy.context.view_layer.layer_collection.children: l.exclude=False
bpy.context.view_layer.update(); dg=bpy.context.evaluated_depsgraph_get(); R={}
P=[]
for o in S.objects:
    if o.type not in('MESH','CURVE') or o.get('kind') in('studio','mark',None): continue
    me=bpy.data.meshes.new_from_object(o.evaluated_get(dg)); me.transform(o.matrix_world)
    c=[Vector(v.co) for v in me.vertices]; bb=([min(v[i] for v in c) for i in range(3)],[max(v[i] for v in c) for i in range(3)])
    bm=bmesh.new(); bm.from_mesh(me); vol=bm.calc_volume(); bad=sum(not e.is_manifold for e in bm.edges)
    n=set(bm.verts); shells=0
    while n:
        st=[n.pop()]; shells+=1
        while st:
            v=st.pop()
            for e in v.link_edges:
                w=e.other_vert(v)
                if w in n: n.remove(w); st.append(w)
    P.append(dict(o=o,n=o.name,k=o['kind'],me=me,bb=bb,vol=vol,bad=bad,shells=shells,bvh=BVHTree.FromBMesh(bm))); bm.free()
R['custom_parts']={p['n']:dict(mm=[round(p['bb'][1][i]-p['bb'][0][i],1) for i in range(3)],cm3=round(p['vol']/1000,1),bad_edges=p['bad'],shells=p['shells']) for p in P if p['k']=='custom'}
def inter(p,q):
    A=bpy.data.objects.new('A',p['me']);B=bpy.data.objects.new('B',q['me'])
    for x in(A,B): S.collection.objects.link(x)
    m=A.modifiers.new('b','BOOLEAN');m.operation='INTERSECT';m.solver='EXACT';m.object=B;m.use_self=True
    d=bpy.context.evaluated_depsgraph_get();me=bpy.data.meshes.new_from_object(A.evaluated_get(d));bm=bmesh.new();bm.from_mesh(me);v=abs(bm.calc_volume());bm.free()
    bpy.data.objects.remove(A);bpy.data.objects.remove(B);return v
base=[p for p in P if p['k']!='mk4']; mk=[p for p in P if p['k']=='mk4']
swap={*[p['n'] for p in base if p['n'][:5]=='Screw' and p['bb'][0][2]>240],'10 D500 adapter','LDROBOT D500 base','D500 head','D500 window','LiDAR cable'}
def pairs(X,Y=None):
    out=[];n=0
    it=((X[i],X[j]) for i in range(len(X)) for j in range(i)) if Y is None else ((x,y) for x in X for y in Y)
    for p,q in it:
        if any(p['bb'][0][i]>=q['bb'][1][i]-.02 or q['bb'][0][i]>=p['bb'][1][i]-.02 for i in range(3)): continue
        n+=1
        if not p['bvh'].overlap(q['bvh']):
            continue
        v=inter(p,q)
        if v>1: out.append((round(v,1),p['n'],q['n']))
    return n,sorted(out,reverse=True)
R['pairs_tested'],R['overlaps_mm3']=pairs(base)
R['mk4_bb']=[len(mk)]+[[round(min(p['bb'][0][i] for p in mk),1) for i in range(3)],[round(max(p['bb'][1][i] for p in mk),1) for i in range(3)]]
R['phone_bb']=[[round(v,1) for v in b] for b in next(p for p in base if p['n']=='Phone (example size)')['bb']]
R['mk4_pairs'],R['mk4_overlaps']=pairs([p for p in base if p['n'] not in swap and p['n'][:5]!='Screw'],mk)
def ray(o,d,skip,far=5000,pool=base):
    h=[(r[3],p['n']) for p in pool if p['n'] not in skip for r in [p['bvh'].ray_cast(o,d,far)] if r[0]]
    return min(h) if h else None
L=next(p for p in base if p['n']=='LDROBOT D500 base')['bb'][0][2]; bl={}
for dz in range(23,34,1):
    for k in range(720):
        d=Vector((math.cos(k*math.pi/360),math.sin(k*math.pi/360),0));h=ray(Vector((0,20,L+dz)),d,swap)
        if h: bl.setdefault(dz,{}).setdefault(h[1],0);bl[dz][h[1]]+=.5
R['lidar_base_z']=round(L,1);R['lidar_blocked_deg_by_height']=bl
c=next(p for p in base if p['n']=='Phone lens 0')['bb'];o=Vector([(c[0][0]+c[1][0])/2,c[0][1]-.5,(c[0][2]+c[1][2])/2]);cb={}
for i in range(-40,41,2):
    for j in range(-27,28,1):
        d=Vector((math.tan(math.radians(i)),-1,math.tan(math.radians(j)))).normalized();h=ray(o,d,{'Phone lens 0','Phone lens ring 0'})
        if h:cb.setdefault(h[1],[]).append((i,j))
R['camera_xyz']=[round(x,1) for x in o];R['camera_blocked_80x54']={k:len(v) for k,v in cb.items()}
# phone tilt sweep
ph=[p for p in base if p['o'].users_collection[0].name.startswith('03') and not p['n'].startswith(('13','Tilt'))]+[p for p in base if p['n']=='Phone USB-C plug']
rest=[p for p in base if p not in ph and p['n'] not in('Phone USB cable',) and p['n'][:5]!='Screw'];T={}
for deg in(-20,-15,-10,10,15,20,25):
    M=Matrix.Translation((0,-120,146))@Matrix.Rotation(math.radians(deg),4,'X')@Matrix.Translation((0,120,-146));hit=[]
    for p in ph:
        me=p['me'].copy();me.transform(M);bm=bmesh.new();bm.from_mesh(me);b=BVHTree.FromBMesh(bm);bm.free()
        for q in rest:
            if b.overlap(q['bvh']): hit.append((p['n'],q['n']))
    T[deg]=sorted(set(hit))
R['tilt_hits']=T
m=0;cg=Vector()
for p in base:
    g=p['o']['mass_g']; m+=g; cg+=g*Vector([(p['bb'][0][i]+p['bb'][1][i])/2 for i in range(3)])
cg/=m;R['mass_g']=round(m);R['cg']=[round(x,1) for x in cg]
R['envelope']=[[round(min(p['bb'][0][i] for p in base),1) for i in range(3)],[round(max(p['bb'][1][i] for p in base),1) for i in range(3)]]
json.dump(R,open(a[1],'w'),indent=1);print(json.dumps(R,indent=1))

"""Join the 9 printed parts into one connected STL file for a 350 x 350 x 350 mm printer.
Run: blender --background --factory-startup --python join_print.py -- ROVER.blend OUT_DIR
Also writes a cleaned STL of every separate part to OUT_DIR/separate_parts.
Each part lies on its flattest side. Thin bars at bed level hold neighbours together; cut them after printing."""
import bpy, bmesh, sys, os, json
from mathutils import Matrix, Vector
from mathutils.bvhtree import BVHTree
SRC, OUT = (sys.argv[sys.argv.index('--')+1:] if '--' in sys.argv else sys.argv[1:])[:2]; SEP = os.path.join(OUT, 'separate_parts'); os.makedirs(SEP, exist_ok=True)
BAR_W, BAR_H, BITE, MAX_GAP = 3.0, 2.5, 0.8, 12.0
DOWN = {'z-': Matrix.Identity(3), 'x-': Matrix(((0,0,-1),(0,1,0),(1,0,0))), 'x+': Matrix(((0,0,1),(0,1,0),(-1,0,0))),
        'y+': Matrix(((1,0,0),(0,0,1),(0,-1,0))), 'y-': Matrix(((1,0,0),(0,0,-1),(0,1,0)))}
TURN = Matrix(((0,-1,0),(1,0,0),(0,0,1)))
# file: [(part, side on the bed, quarter turn, x, y)]
FILES = {
 'MINEVX_print_all_9_parts': [
  ('01_Body','z-',0,0,0), ('11_Phone_holder_base','y-',0,183,0), ('14_Phone_side_jaw_L','y-',0,183,80), ('14_Phone_side_jaw_R','y-',0,183,111),
  ('12_Phone_top_clamp','y-',0,183,142), ('13_Tilt_bracket_L','z-',0,214,142), ('13_Tilt_bracket_R','z-',0,238,142),
  ('15_Front_motor_plate_L','x+',0,183,187), ('15_Front_motor_plate_R','x-',0,236,187)]}

def clean(me):
    """Remove the tiny sliver triangles that boolean cuts leave, without opening the solid."""
    for flat, d in [(f, d) for f in (0, 1) for d in (.002, .005, .001, .01, .0005, .02)]:
        bm = bmesh.new(); bm.from_mesh(me)
        if flat: bmesh.ops.dissolve_limit(bm, angle_limit=.002, verts=bm.verts, edges=bm.edges)
        bmesh.ops.triangulate(bm, faces=bm.faces)
        bmesh.ops.remove_doubles(bm, verts=bm.verts, dist=d); bmesh.ops.dissolve_degenerate(bm, edges=bm.edges, dist=d)
        bmesh.ops.triangulate(bm, faces=bm.faces)
        if all(len(e.link_faces) == 2 for e in bm.edges) and all(f.calc_area() > 1e-6 for f in bm.faces):
            out = bpy.data.meshes.new('clean'); bm.to_mesh(out); bm.free(); return out
        bm.free()
    raise SystemExit('could not clean '+me.name)

def export(o, path):
    bpy.ops.object.select_all(action='DESELECT'); o.select_set(True)
    bpy.ops.wm.stl_export(filepath=path, export_selected_objects=True)

bpy.ops.wm.open_mainfile(filepath=SRC); dg = bpy.context.evaluated_depsgraph_get(); MESH = {}
for o in bpy.data.objects:
    if o.get('kind') == 'custom':
        me = bpy.data.meshes.new_from_object(o.evaluated_get(dg)); me.transform(o.matrix_world); me.materials.clear(); me = clean(me)
        MESH[o.name.replace(' ', '_')] = ([v.co.copy() for v in me.vertices], [tuple(p.vertices) for p in me.polygons])

def load(name, down, turn, x, y):
    me = bpy.data.meshes.new(name); me.from_pydata(MESH[name][0], [], MESH[name][1])
    o = bpy.data.objects.new(name, me); bpy.context.collection.objects.link(o)
    m = DOWN[down].copy()
    if turn: m = TURN @ m
    o.data.transform(m.to_4x4()); c = [v.co for v in o.data.vertices]
    lo = Vector([min(p[i] for p in c) for i in range(3)])
    o.data.transform(Matrix.Translation(Vector((x, y, 0))-lo)); o.name = name; return o

def stats(me):
    bm = bmesh.new(); bm.from_mesh(me); bad = sum(1 for e in bm.edges if len(e.link_faces) != 2); vol = bm.calc_volume()
    seen, n = set(), 0
    for v in bm.verts:
        if v in seen: continue
        n += 1; st = [v]; seen.add(v)
        while st:
            for e in st.pop().link_edges:
                for w in e.verts:
                    if w not in seen: seen.add(w); st.append(w)
    bm.free(); c = [v.co for v in me.vertices]
    return dict(shells=n, bad_edges=bad, volume_mm3=round(vol), size=[round(max(p[i] for p in c)-min(p[i] for p in c), 1) for i in range(3)])

def gaps(objs, axis):
    """Straight gaps between two different parts, seen along x or y just above the bed."""
    vs, fs, own = [], [], []
    for k, o in enumerate(objs):
        b = len(vs); vs += [v.co.copy() for v in o.data.vertices]
        for p in o.data.polygons: fs.append([b+i for i in p.vertices]); own.append(k)
    t = BVHTree.FromPolygons(vs, fs); d = Vector((1,0,0)) if axis == 0 else Vector((0,1,0))
    def walk(s, z):
        p = Vector((-5, s, z)) if axis == 0 else Vector((s, -5, z)); prev = None; res = []
        for _ in range(400):
            h, n, i, _d = t.ray_cast(p, d)
            if h is None: return res
            if prev and prev[1] != own[i] and prev[2] > .9 and n.dot(d) < -.9 and .5 < h[axis]-prev[0] <= MAX_GAP:
                res.append((prev[1], own[i], prev[0], h[axis]))
            prev = (h[axis], own[i], n.dot(d)); p = h+d*1e-3
        return res
    found = {}; s = 2.0
    while s < 345:
        rows = [walk(s+a, z) for a in (-2, 0, 2) for z in (.4, 2.2)]
        for a, b, g0, g1 in rows[2]:
            if all(any(r[0] == a and r[1] == b and abs(r[2]-g0) < .1 and abs(r[3]-g1) < .1 for r in q) for q in rows):
                found.setdefault((min(a, b), max(a, b)), []).append((axis, s, g0, g1))
        s += 1.7
    return found

rep = {}
bpy.ops.wm.read_factory_settings(use_empty=True)
for n in sorted(MESH):
    o = load(n, 'z-', 0, 0, 0); export(o, os.path.join(SEP, n+'.stl')); bpy.data.objects.remove(o)
for fn, items in FILES.items():
    bpy.ops.wm.read_factory_settings(use_empty=True)
    objs = [load(*i) for i in items]; parts = [stats(o.data) for o in objs]; pair = {}
    for ax in (0, 1):
        for k, v in gaps(objs, ax).items(): pair.setdefault(k, []).extend(v)
    bars = []
    for k, v in sorted(pair.items()):
        ax = max((0, 1), key=lambda a: sum(1 for q in v if q[0] == a)); v = sorted(q for q in v if q[0] == ax)
        span = v[-1][1]-v[0][1]; n = 1 if span < 8 else 2 if span < 90 else 3
        for j in range(n):
            goal = v[0][1]+span*((j+.5)/n if n == 1 else .08+.84*j/(n-1)); q = min(v, key=lambda q: abs(q[1]-goal))
            bars.append((k, q))
    root = {i: i for i in range(len(objs))}
    def find(i):
        while root[i] != i: i = root[i]
        return i
    for (a, b), _ in bars: root[find(a)] = find(b)
    base = objs[0]
    for o in objs[1:]+[None]*len(bars):
        if o is None:
            (_, (ax, s, g0, g1)) = bars[len(bars)-pending]; pending -= 1
            lo = [g0-BITE, s-BAR_W/2, 0]; hi = [g1+BITE, s+BAR_W/2, BAR_H]
            if ax: lo[0], lo[1], hi[0], hi[1] = lo[1], lo[0], hi[1], hi[0]
            bm = bmesh.new(); bmesh.ops.create_cube(bm, size=1)
            for v in bm.verts: v.co = Vector([lo[i] if v.co[i] < 0 else hi[i] for i in range(3)])
            me = bpy.data.meshes.new('bar'); bm.to_mesh(me); bm.free(); o = bpy.data.objects.new('bar', me); bpy.context.collection.objects.link(o)
        else: pending = len(bars)
        md = base.modifiers.new('u', 'BOOLEAN'); md.operation = 'UNION'; md.solver = 'MANIFOLD'; md.object = o
        bpy.context.view_layer.objects.active = base; bpy.ops.object.modifier_apply(modifier='u')
        bpy.data.objects.remove(o)
    base.data = clean(base.data)
    p = os.path.join(OUT, fn+'.stl'); export(base, p)
    bpy.ops.wm.stl_import(filepath=p); r = stats(bpy.context.selected_objects[0].data)
    add = sum((q[3]-q[2])*BAR_W*BAR_H for _, q in bars)
    r.update(parts=len(items), bars=len(bars), groups=len({find(i) for i in root}), expected_volume_mm3=round(sum(x['volume_mm3'] for x in parts)+add),
             gaps_mm=sorted({round(q[3]-q[2], 1) for _, q in bars}), parts_ok=all(x['shells'] == 1 and not x['bad_edges'] for x in parts))
    rep[fn] = r; print(fn, r)
json.dump(rep, open(os.path.join(OUT, 'joined_check.json'), 'w'), indent=1)

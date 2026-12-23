"""MINEVX inspection rover, Blender 5.3.1. Units are mm. Front is -Y, up is +Z.
Run: blender --background --factory-startup --python build.py -- OUT_DIR [MK4_Lite_Working_Model.blend]"""
import bpy, bmesh, sys, os, math, json
from mathutils import Vector, Matrix
args = sys.argv[sys.argv.index('--')+1:] if '--' in sys.argv else sys.argv[1:]
OUT = os.path.abspath(args[0]); MK4 = args[1] if len(args) > 1 else None
os.makedirs(OUT, exist_ok=True)
bpy.ops.wm.read_factory_settings(use_empty=True)
S = bpy.context.scene; S.name = 'MINEVX rover'
S.unit_settings.system = 'METRIC'; S.unit_settings.scale_length = 0.001; S.unit_settings.length_unit = 'MILLIMETERS'

# ---------- main dimensions (edit here) ----------
WHEEL_D, WHEEL_W, WHEELBASE = 100, 44, 220
AXLE_Z = 65                          # drawn at 65, then the whole car drops by DROP so the wheels touch the ground
DROP = AXLE_Z - WHEEL_D/2
BODY_X, BODY_Y = 90, 150             # half width, half length
FLOOR, RIM, WALL, PAD = 42, 132, 2.0, 3   # body bottom, body top, wall, wall at the motors
DECK_T = 3; DECK = RIM + DECK_T      # top of deck
WHEEL_IN = 94                        # inner face of wheel and hub, clears the 6.3 mm motor boss
MOTOR_D, SHAFT_OFF = 37, 7
BOSS_D, BOSS_L = 12, 6.3             # rear motor RMCS-4086 drawing; ASSUMED the same for the front motor
REAR_L, REAR_SHAFT = 57, 15.5        # RMCS-4086 drawing: body length, shaft length from the end of the boss
FRONT_L, FRONT_SHAFT = 70, 15        # RMCS-4096 has no drawing: length is a guess; 15 mm shaft ASSUMED from the end of the boss
PLATE_T, OPEN_D = 3, 44              # removable front motor plate, round opening in the body wall
PLATE_YZ = [(-133.5, 55.9), (-124.5, 45), (-86.5, 45), (-86.5, 95), (-133.5, 95)]   # y, z; lower front corner follows the sloped body
PLATE_SCREWS = [(-129.5, 91), (-90.5, 91), (-123, 49.5), (-97, 49.5)]
TRAY_Z = 96
TOWER_Y, TOWER_P = 20, 88            # tower centre and MK4 88 mm bolt square
CARRIER_Z = DECK + 50; PLATE_Z = CARRIER_Z + 3 + 50; PLATE_TOP = PLATE_Z + 3
PHONE = (161.6, 8.0, 73.8); PH_Y, PH_Z = -120, 160   # example phone in landscape: length, thickness, height
PH_MIN, PH_MAX = (140, 7, 64), (172, 12, 82)          # sizes the holder accepts, case included
PIVOT_Z = 146
LIDAR_Z = PLATE_TOP + 3              # underside of the D500
# D500 / STL-19P datasheet section 5.1: body 38.59 square, three holes. Its forward mark faces -Y, so its connector faces -X.
D5 = 38.59; D5_HOLES = [(-8.525, TOWER_Y-23.4), (-8.525, TOWER_Y+23.4), (23.395, TOWER_Y)]

COL = {}
def coll(n):
    if n not in COL:
        COL[n] = bpy.data.collections.new(n); S.collection.children.link(COL[n])
    return COL[n]
def mat(n, rgb, rough=.45, metal=0, emit=0, alpha=1):
    m = bpy.data.materials.new(n); m.use_nodes = True; m.diffuse_color = (*rgb, 1)
    b = next(x for x in m.node_tree.nodes if x.type == 'BSDF_PRINCIPLED')
    b.inputs['Base Color'].default_value = (*rgb, 1); b.inputs['Roughness'].default_value = rough
    b.inputs['Metallic'].default_value = metal
    if emit: b.inputs['Emission Color'].default_value = (*rgb, 1); b.inputs['Emission Strength'].default_value = emit
    return m
M = dict(navy=mat('Body navy', (.018, .04, .075)), teal=mat('Printed teal', (.0, .23, .25)), orange=mat('Orange', (.85, .16, .02)),
 wood=mat('Plywood', (.52, .33, .16), .6), alu=mat('Aluminium', (.62, .65, .68), .32, .9), rubber=mat('Rubber', (.012, .012, .013), .85), black=mat('Black plastic', (.02, .02, .023), .35),
 steel=mat('Steel', (.45, .46, .48), .3, 1), pcb=mat('PCB green', (.01, .16, .05), .4), blue=mat('Battery wrap', (.02, .1, .5), .35),
 red=mat('Emergency red', (.7, .01, .01), .3), yellow=mat('Warning yellow', (.9, .55, .02), .4), glass=mat('Screen', (.01, .02, .035), .08),
 lamp=mat('Lamp', (1, .93, .78), .2, 0, 6), white=mat('White sensor', (.8, .8, .78), .4), gold=mat('Gold', (.8, .5, .12), .3, 1),
 screen=mat('Phone screen', (.0, .20, .22), .1, 0, .6), window=mat('Optical window', (.12, .0, .015), .05))

def obj(name, me, c, m, mass=0, kind='bought'):
    o = bpy.data.objects.new(name, me); coll(c).objects.link(o)
    if m: me.materials.clear(); me.materials.append(M[m])
    o['kind'] = kind; o['mass_g'] = float(mass); return o
def bm_mesh(bm, name):
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces); me = bpy.data.meshes.new(name); bm.to_mesh(me); bm.free(); return me
def bbox(a, b, r=0, axes='z', seg=4):
    bm = bmesh.new(); bmesh.ops.create_cube(bm, size=1)
    for v in bm.verts:
        for i in range(3): v.co[i] = (a[i]+b[i])/2 + v.co[i]*(b[i]-a[i])
    if r:
        def par(e):
            d = (e.verts[0].co-e.verts[1].co).normalized(); return any(abs(d['xyz'.index(k)]) > .99 for k in axes)
        bmesh.ops.bevel(bm, geom=[e for e in bm.edges if par(e)], offset=r, segments=seg, profile=.5, affect='EDGES')
    return bm
def bcyl(p, d, h, axis='z', seg=48, d2=None):
    bm = bmesh.new(); bmesh.ops.create_cone(bm, cap_ends=True, segments=seg, radius1=d/2, radius2=(d if d2 is None else d2)/2, depth=h)
    R = {'z': Matrix(), 'x': Matrix.Rotation(math.pi/2, 4, 'Y'), 'y': Matrix.Rotation(-math.pi/2, 4, 'X')}[axis]
    off = Vector([h/2 if k == axis else 0 for k in 'xyz'])
    bmesh.ops.transform(bm, matrix=Matrix.Translation(Vector(p)+off) @ R, verts=bm.verts); return bm
def bprism(pts, a, b, axis):          # polygon in the other two axes, extruded along axis
    bm = bmesh.new(); f = []
    def P(u, v, w): return {'x': (w, u, v), 'y': (u, w, v), 'z': (u, v, w)}[axis]
    A = [bm.verts.new(P(u, v, a)) for u, v in pts]; B = [bm.verts.new(P(u, v, b)) for u, v in pts]; n = len(pts)
    bm.faces.new(A); bm.faces.new(B[::-1])
    for i in range(n): bm.faces.new((A[i], A[(i+1) % n], B[(i+1) % n], B[i]))
    return bm
def make(name, bm, c, m, **k): return obj(name, bm_mesh(bm, name), c, m, **k)
def boolean(o, op, bms):
    for i, bm in enumerate(bms):
        t = bpy.data.objects.new('tmp', bm_mesh(bm, 'tmp')); S.collection.objects.link(t)
        md = o.modifiers.new('b', 'BOOLEAN'); md.operation = op; md.object = t; md.solver = 'EXACT'
        dg = bpy.context.evaluated_depsgraph_get(); me = bpy.data.meshes.new_from_object(o.evaluated_get(dg))
        o.modifiers.clear(); old = o.data; o.data = me; me.name = o.name; bpy.data.meshes.remove(old)
        bpy.data.objects.remove(t)
    return o
cut = lambda o, *b: boolean(o, 'DIFFERENCE', b)
add = lambda o, *b: boolean(o, 'UNION', b)
def bev(o, w=.8, seg=2):
    md = o.modifiers.new('edge', 'BEVEL'); md.width = w; md.segments = seg; md.limit_method = 'ANGLE'; md.angle_limit = math.radians(40); md.harden_normals = False; return o
def smooth(o):
    for p in o.data.polygons: p.use_smooth = True
    o.data.set_sharp_from_angle(angle=math.radians(35)); return o
def screw(p, d=5.5, h=3, axis='z', sgn=1, c='08 Fasteners'):
    q = list(p)
    if sgn < 0: q['xyz'.index(axis)] -= h
    o = make('Screw', bcyl(q, d, h, axis, 20), c, 'steel', mass=1); o['fast'] = 1; return o

C1, C2, C3, C4, C5, C6, C7 = '01 Chassis', '02 Sensor tower', '03 Phone mount', '04 Drive', '05 Electronics', '06 Sensors', '07 Wiring'
# ---------- 01 chassis ----------
B, F, T = BODY_Y, FLOOR, WALL
outer = [(-B, 70), (-B+25, F), (B-25, F), (B, 70), (B, RIM), (-B, RIM)]
inner = [(-B+T, 72), (-B+T+23, F+T), (B-T-23, F+T), (B-T, 72), (B-T, RIM+1), (-B+T, RIM+1)]
AX = [(sx, sy*WHEELBASE/2) for sx in (-1, 1) for sy in (-1, 1)]
MZ = AXLE_Z + SHAFT_OFF
tri = lambda x0, x1, z, up: [(x0, z), (x1, z), (x1, up)]   # 45 degree support under a tab, so it prints without scaffolding
def bprism_y(pts, y0, y1):                             # prism along y from points in x, z
    bm = bprism([(y, z) for y, z in pts], y0, y1, 'x')
    bmesh.ops.transform(bm, matrix=Matrix(((0, 1, 0, 0), (1, 0, 0, 0), (0, 0, 1, 0), (0, 0, 0, 1))), verts=bm.verts)
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces); return bm
o = make('01 Body', bprism(outer, -BODY_X, BODY_X, 'x'), C1, 'navy', kind='custom', mass=0)
cut(o, bprism(inner, -BODY_X+T, BODY_X-T, 'x'))
add_, sub = [], []
for sx in (-1, 1):
    xi = BODY_X-T; w = sx*(xi+1)
    for y in (-60, 60):
        add_.append(bprism_y([(sx*76, TRAY_Z), (sx*76, TRAY_Z-3), (w, TRAY_Z-3-abs(w-sx*76)), (w, TRAY_Z)], y-7, y+7)); sub.append(bcyl((sx*81.5, y, TRAY_Z-12), 2.8, 13, seg=20))
    for y in (-141, -48, 48, 141):
        add_.append(bprism_y([(sx*77, RIM), (sx*77, RIM-9), (w, RIM-9-abs(w-sx*77)), (w, RIM)], y-5, y+5)); sub.append(bcyl((sx*81.5, y, RIM-13), 2.8, 14, seg=20))
    for k in range(5):
        for q in (-1, 1): sub.append(bbox((sx*88-4, q*(34+k*9)-2.2, 106), (sx*88+4, q*(34+k*9)+2.2, 118), 2, 'x'))
    for y in (-WHEELBASE/2, WHEELBASE/2):
        if y < 0:                                      # front: round opening, the motor sits on its own plate
            sub.append(bcyl((sx*88-5, y, MZ), OPEN_D, 10, 'x', 64))
            sub += [bcyl((sx*88-5, a, b), 3.4, 10, 'x', 20) for a, b in PLATE_SCREWS]; continue
        add_.append(bcyl((min(sx*(BODY_X-PAD), sx*(xi+1)), y, MZ), 44, PAD-T+1, 'x', 48))
        sub.append(bcyl((sx*88-5, y, AXLE_Z), 13, 10, 'x'))
        for k in range(6):
            a = k*math.pi/3 + math.pi/6
            sub.append(bcyl((sx*88-5, y+15.5*math.cos(a), MZ+15.5*math.sin(a)), 3.3, 10, 'x', 20))
            sub.append(bcyl((min(sx*(BODY_X-1.7), sx*(BODY_X+.1)), y+15.5*math.cos(a), MZ+15.5*math.sin(a)), 3.3 if sx > 0 else 6.4, 1.8, 'x', 24, 6.4 if sx > 0 else 3.3))
sub += [bcyl((70, -B-2, 112), 4, 8, 'y', 20), bcyl((-40, B-6, 111), 20.2, 10, 'y'), bcyl((30, B-6, 111), 12, 10, 'y')]   # LED wire, round switch, charge socket
for x in (-46, 46): sub.append(bcyl((x, -B-2, 86), 3.3, 8, 'y', 20))
add(o, *add_); cut(o, *sub); bev(o, .5)
o = make('05 Electronics tray', bbox((-85, -98, TRAY_Z), (85, 98, TRAY_Z+3), 4), C1, 'wood', kind='sheet', mass=60)
PI = (-76, -72)                      # Pi board corner; holes at 3.5 mm, 58 x 49 pattern
pih = [(PI[0]+x, PI[1]+y) for x in (3.5, 61.5) for y in (3.5, 52.5)]
cut(o, *[bcyl((x, y, TRAY_Z-1), 2.7, 6, seg=20) for x, y in pih], *[bcyl((sx*81.5, y, TRAY_Z-1), 3.3, 6, seg=20) for sx in (-1, 1) for y in (-60, 60)],
    *[bbox((x-9, y-14, TRAY_Z-1), (x+9, y+14, TRAY_Z+4), 4) for x, y in ((-60, 80), (60, 80), (60, -80), (-60, -84), (0, -84))],
    *[bbox((min(sx*75.5, sx*90), y-6.5, TRAY_Z-1), (max(sx*75.5, sx*90), y+6.5, TRAY_Z+4)) for sx in (-1, 1) for y in (-48, 48)]); bev(o, .4)   # notches let the tray pass the rim tabs
o = make('06 Top deck', bbox((-BODY_X, -B, RIM), (BODY_X, B, DECK), 6), C1, 'wood', kind='sheet', mass=100)
P2 = TOWER_P/2; TP = [(sx*P2, TOWER_Y+sy*P2) for sx in (-1, 1) for sy in (-1, 1)]
cut(o, *[bcyl((sx*81.5, y, RIM-1), 3.4, 6, seg=20) for sx in (-1, 1) for y in (-141, -48, 48, 141)], *[bcyl((x, y, RIM-1), 4.5, 6, seg=24) for x, y in TP],
    bbox((-20, TOWER_Y-15, RIM-1), (20, TOWER_Y+15, DECK+1), 5), bbox((58, -92, RIM-1), (74, -80, DECK+1), 4), bcyl((0, 115, RIM-1), 22.3, 6),
    *[bcyl((sx*58, y, RIM-1), 3.4, 6, seg=20) for sx in (-1, 1) for y in (-133, -107)]); bev(o, .4)
o = make('07 Front bumper', bbox((-92, -B-3, 74), (92, -B, 98), 4, 'y'), C1, 'wood', kind='sheet', mass=8)
cut(o, *[bcyl((x, -B-5, 86), 3.4, 8, 'y', 20) for x in (-46, 46)]); bev(o, .4)
for x in (-46, 46): screw((x, -B-3, 86), 5.5, 2, 'y', -1)

# ---------- 02 tower ----------
for i, (x, y) in enumerate(TP):
    make(f'Standoff M3x50 lower {i}', bcyl((x, y, DECK), 6.4, 50, seg=6), C2, 'white', mass=2)
    make(f'Standoff M3x50 upper {i}', bcyl((x, y, CARRIER_Z+3), 6.4, 50, seg=6), C2, 'white', mass=2)
o = make('08 Gas sensor carrier', bbox((-52, TOWER_Y-52, CARRIER_Z), (52, TOWER_Y+52, CARRIER_Z+3), 6), C2, 'wood', kind='sheet', mass=20)
cut(o, *[bcyl((x, y, CARRIER_Z-1), 4.5, 6, seg=24) for x, y in TP], *[bbox((-30+k*12-3, TOWER_Y-10, CARRIER_Z-1), (-30+k*12+3, TOWER_Y+8, CARRIER_Z+4), 2.9) for k in range(6)]); bev(o, .4)
o = make('09 Tower plate', bbox((-54, TOWER_Y-54, PLATE_Z), (54, TOWER_Y+54, PLATE_TOP), 8), C2, 'wood', kind='sheet', mass=20)
cut(o, *[bcyl((x, y, PLATE_Z-1), 4.5, 6, seg=24) for x, y in TP], bbox((-23, TOWER_Y-23, PLATE_Z-1), (23, TOWER_Y+23, PLATE_TOP+1), 3),
    bbox((-3, TOWER_Y+41, PLATE_Z-1), (13, TOWER_Y+50, PLATE_TOP+1), 2), bbox((-32, TOWER_Y-5, PLATE_Z-1), (-20, TOWER_Y+5, PLATE_TOP+1), 2), *[bcyl((x, y, PLATE_Z-1), 8, 6, seg=24) for x, y in D5_HOLES], *[bcyl((sx*30, TOWER_Y+sy*30, PLATE_Z-1), 3.3, 6, seg=20) for sx in (-1, 1) for sy in (-1, 1)]); bev(o, .4)
o = make('10 D500 adapter', bbox((-36, TOWER_Y-36, PLATE_TOP), (36, TOWER_Y+36, PLATE_TOP+3), 6), C2, 'wood', kind='sheet', mass=10)
cut(o, *[bcyl((sx*30, TOWER_Y+sy*30, PLATE_TOP-1), 3.3, 6, seg=20) for sx in (-1, 1) for sy in (-1, 1)],
    *[bcyl((x, y, PLATE_TOP-1), 2.3, 6, seg=20) for x, y in D5_HOLES], bbox((-31, TOWER_Y-5, PLATE_TOP-1), (-25, TOWER_Y+5, PLATE_TOP+4), 2)); bev(o, .4)
for x, y in TP: screw((x, y, PLATE_TOP), 7, 2.6)
for sx in (-1, 1):
    for sy in (-1, 1): screw((sx*30, TOWER_Y+sy*30, PLATE_TOP+3))
    for y in (-141, -48, 48, 141): screw((sx*81.5, y, DECK), 5.5, 2)

# ---------- 03 phone: adjustable holder ----------
pw, pt, ph = PHONE; GAP = 13.0                        # channel depth; foam fills what the phone does not
yf0 = PH_Y-GAP/2; yr0 = PH_Y+GAP/2                    # camera-side and screen-side channel faces
jx = pw/2+.4; PC = yf0+pt/2                           # side jaw face; phone centre
ctl = bpy.data.objects.new('PHONE SIZE', None); coll(C3).objects.link(ctl); ctl.empty_display_size = 25; ctl.location = (0, PH_Y, 262)
for k, v, a, b, t in (('length_mm', pw, PH_MIN[0], PH_MAX[0], 'Long side of the phone with its case'), ('height_mm', ph, PH_MIN[2], PH_MAX[2], 'Short side of the phone with its case'), ('thickness_mm', pt, PH_MIN[1], PH_MAX[1], 'Thickness with its case')):
    ctl[k] = float(v); ctl.id_properties_ui(k).update(min=float(a), max=float(b), soft_min=float(a), soft_max=float(b), description=t)
def drive(o, path, idx, prop, expr):
    d = (o.driver_add(path, idx) if idx is not None else o.driver_add(path)).driver; d.type = 'SCRIPTED'
    v = d.variables.new(); v.name = 'v'; v.targets[0].id = ctl; v.targets[0].data_path = f'["{prop}"]'; d.expression = expr
def origin(o, p): o.data.transform(Matrix.Translation(-Vector(p))); o.location = p; return o
o = make('11 Phone holder base', bbox((-46.9, yf0-3, PH_Z-11), (46.9, yr0+3, PH_Z)), C3, 'teal', kind='custom', mass=60)
add(o, bbox((-46.9, yf0-3, PH_Z-2), (46.9, yf0, PH_Z+8)), bbox((-46.9, yr0, PH_Z-2), (46.9, yr0+3, PH_Z+4)), bbox((-14, yf0-3, PH_Z), (14, yf0, PH_Z+58)),
    *[bbox((s*44-2.9, PH_Y-6, PIVOT_Z-5), (s*44+2.9, PH_Y+6, PH_Z-8)) for s in (-1, 1)])
cut(o, *[bcyl((s*44-5, PH_Y, PIVOT_Z), 4.3, 10, 'x', 24) for s in (-1, 1)], bbox((-2.2, yf0-4, PH_Z+28), (2.2, yf0+1, PH_Z+54)), *[bcyl((s*34, yf0-4, PH_Z-5), 3.4, 12, 'y', 20) for s in (-1, 1)]); bev(o, .5)
for s, n in ((-1, 'L'), (1, 'R')):
    B2 = lambda a, b, y0, y1, z0, z1: bbox((min(s*a, s*b), y0, z0), (max(s*a, s*b), y1, z1))
    ya = yf0-3.2                                       # sliding face, in front of the base
    o = make(f'14 Phone side jaw {n}', B2(jx-68, jx+4, ya-4, ya, PH_Z-10, PH_Z), C3, 'teal', kind='custom', mass=13)
    add(o, B2(jx, jx+4, ya-4, yr0+3, PH_Z-10, PH_Z+18), B2(jx-14, jx+4, ya-1, yr0+3, PH_Z-4, PH_Z), B2(jx-5, jx+4, ya-1, yf0, PH_Z-2, PH_Z+18), B2(jx-5, jx+4, yr0, yr0+3, PH_Z-2, PH_Z+18))
    cut(o, B2(jx-55, jx-34, ya-5, ya+1, PH_Z-7.2, PH_Z-2.8)); bev(o, .5)
    drive(o, 'delta_location', 0, 'length_mm', f'{s}*(v-{pw})/2')
    make(f'Jaw thumbscrew {n}', bcyl((s*34, ya-10, PH_Z-5), 10, 6, 'y', 12), C3, 'black', mass=4)
    f = origin(make(f'Foam pad {n}', B2(jx-4.6, jx-.4, yf0+pt, yr0, PH_Z+2, PH_Z+17), C3, 'rubber', mass=1), (0, yr0, 0))
    drive(f, 'delta_location', 0, 'length_mm', f'{s}*(v-{pw})/2'); drive(f, 'delta_scale', 1, 'thickness_mm', f'({GAP}-v)/{GAP-pt}')
yc = yf0-3.2
o = make('12 Phone top clamp', bbox((-14, yc-3, PH_Z+ph-38), (14, yc, PH_Z+ph+3.6)), C3, 'orange', kind='custom', mass=10)
add(o, bbox((-14, yc-3, PH_Z+ph+.4), (14, yr0+3, PH_Z+ph+3.6)), bbox((-14, yr0, PH_Z+ph-4), (14, yr0+3, PH_Z+ph+3.6)))
cut(o, bcyl((0, yc-4, PH_Z+ph-32), 4.3, 8, 'y', 24)); bev(o, .5); drive(o, 'delta_location', 2, 'height_mm', f'v-{ph}')
k = make('Clamp thumbscrew', bcyl((0, yc-9, PH_Z+ph-32), 12, 6, 'y', 12), C3, 'black', mass=4); drive(k, 'delta_location', 2, 'height_mm', f'v-{ph}')
for s, n in ((-1, 'L'), (1, 'R')):
    a, b = sorted((s*47.2, s*52.2)); a2, b2 = sorted((s*47.2, s*68))
    o = make(f'13 Tilt bracket {n}', bbox((a2, PH_Y-19, DECK), (b2, PH_Y+19, DECK+4), 2), C3, 'navy', kind='custom', mass=8)
    add(o, bbox((a, PH_Y-9, DECK+2), (b, PH_Y+9, PIVOT_Z+6), 5, 'x'))
    cut(o, bcyl((a-2, PH_Y, PIVOT_Z), 4.3, 9, 'x', 24), *[bcyl((s*58, y, DECK-1), 3.4, 8, seg=20) for y in (-133, -107)]); bev(o, .4)
    for y in (-133, -107): screw((s*58, y, DECK+4))
    make(f'Tilt knob {n}', bcyl((s*52.4 if s > 0 else s*52.4-6, PH_Y, PIVOT_Z), 13, 6, 'x', 12), C3, 'black', mass=5)
def fit(o):                                            # phone body follows the three size values
    origin(o, (0, yf0, PH_Z))
    for i, p, v0 in ((0, 'length_mm', pw), (1, 'thickness_mm', pt), (2, 'height_mm', ph)): drive(o, 'delta_scale', i, p, f'v/{v0}')
o = bev(make('Phone (example size)', bbox((-pw/2, yf0, PH_Z), (pw/2, yf0+pt, PH_Z+ph), 9, 'y', 6), C3, 'black', mass=190), 1.2); fit(o)
o = make('Phone screen', bbox((-pw/2+4, yf0+pt+.01, PH_Z+4), (pw/2-4, yf0+pt+.15, PH_Z+ph-4), 5, 'y'), C3, 'screen'); fit(o)
CAM = (-62, yf0-1.6, PH_Z+ph-17)                       # lens position on the phone back: estimate
for i, x in enumerate((CAM[0], CAM[0]+19)):
    for o in (make(f'Phone lens ring {i}', bcyl((x, yf0-1.5, CAM[2]), 14, 1.48, 'y'), C3, 'steel'), make(f'Phone lens {i}', bcyl((x, yf0-1.7, CAM[2]), 10, .19, 'y'), C3, 'glass')):
        drive(o, 'delta_location', 0, 'length_mm', f'-(v-{pw})/2'); drive(o, 'delta_location', 2, 'height_mm', f'v-{ph}')

# ---------- 04 drive ----------
for sx, y in AX:
    n = ('L' if sx < 0 else 'R')+('F' if y < 0 else 'B'); X = lambda a, b: (min(sx*a, sx*b))
    front = y < 0; xi = BODY_X-WALL-PLATE_T if front else BODY_X-PAD; face = BODY_X-WALL if front else BODY_X   # gearbox face; face the motor screws sit in
    ML, SL = (FRONT_L, FRONT_SHAFT) if front else (REAR_L, REAR_SHAFT)
    if front:
        o = make(f'15 Front motor plate {n[0]}', bprism(PLATE_YZ, min(sx*xi, sx*face), max(sx*xi, sx*face), 'x'), C4, 'teal', kind='custom')
        cs = lambda a: (y+15.5*math.cos(a), MZ+15.5*math.sin(a))
        cut(o, bcyl((sx*86.5-5, y, AXLE_Z), 13, 10, 'x'), *[bcyl((sx*86.5-5, a, b), 3.4, 10, 'x', 20) for a, b in PLATE_SCREWS],
            *[bcyl((sx*86.5-5, *cs(k*math.pi/3+math.pi/6)), 3.3, 10, 'x', 20) for k in range(6)],
            *[bcyl((min(sx*(face-1.7), sx*(face+.1)), *cs(k*math.pi/3+math.pi/6)), 3.3 if sx > 0 else 6.4, 1.8, 'x', 24, 6.4 if sx > 0 else 3.3) for k in range(6)]); bev(o, .4)
        for a, b in PLATE_SCREWS:
            screw((sx*BODY_X, a, b), 5.5, 2, 'x', sx); q = make('Nut M3', bcyl((X(xi, xi-2.4), a, b), 6.3, 2.4, 'x', 6), '08 Fasteners', 'steel', mass=1); q['fast'] = 1
    smooth(make(f'Gearbox {n}', bcyl((X(xi, xi-24), y, MZ), MOTOR_D, 24, 'x', 64), C4, 'steel', mass=90))
    smooth(make(f'Motor {n}', bcyl((X(xi-24, xi-min(ML, 58)), y, MZ), 33, min(ML, 58)-24, 'x', 64), C4, 'alu', mass=100))
    if y < 0: smooth(make(f'Encoder {n}', bcyl((X(xi-58, xi-ML), y, MZ), 33, ML-58, 'x', 64), C4, 'black', mass=15))
    smooth(make(f'Motor boss {n}', bcyl((X(xi, xi+BOSS_L), y, AXLE_Z), BOSS_D, BOSS_L, 'x', 48), C4, 'steel')); tip = xi+BOSS_L+SL
    o = make(f'Shaft {n}', bcyl((X(xi+BOSS_L, tip), y, AXLE_Z), 6, SL, 'x', 32), C4, 'steel')
    cut(o, bbox((X(tip-12, tip+1), y-4, AXLE_Z+2.5), (X(tip-12, tip+1)+13, y+4, AXLE_Z+4))); smooth(o)   # D flat, 0.5 mm deep on the last 12 mm
    WS = WHEEL_IN-93                                   # wheel numbers below were drawn with the inner face at 93
    o = make(f'Wheel hub {n}', bcyl((X(93+WS, 126+WS), y, AXLE_Z), 14, 33, 'x', 48), C4, 'orange', mass=8); cut(o, bcyl((X(92+WS, 115+WS), y, AXLE_Z), 6.2, 23, 'x', 32))
    # wheel: tyre with lugs, rim, spoked disc
    R = WHEEL_D/2; w0, w1 = WHEEL_IN, WHEEL_IN+WHEEL_W; bm = bmesh.new()
    prof = [(R-16, w0+3), (R-9, w0), (R-5, w0+5), (R-5, w1-5), (R-9, w1), (R-16, w1-3)]
    N = 96; rings = []
    for k in range(N):
        a = 2*math.pi*k/N; rings.append([bm.verts.new((sx*x, y+r*math.cos(a), AXLE_Z+r*math.sin(a))) for r, x in prof])
    for k in range(N):
        A, Bb = rings[k], rings[(k+1) % N]
        for j in range(len(prof)): jj = (j+1) % len(prof); bm.faces.new((A[j], A[jj], Bb[jj], Bb[j]))
    for k in range(18):
        for side in (0, 1):
            a = 2*math.pi*(k+.5*side)/18; l = bbox((R-7, -3.5, 0), (R-.7, 3.5, 19), 0)
            for v in l.verts: v.co.y += (v.co.z-9)*.35*(1 if side else -1)
            mx = Matrix(((0, 0, sx, sx*(w0+3+19*side)), (math.cos(a), -math.sin(a), 0, y), (math.sin(a), math.cos(a), 0, AXLE_Z), (0, 0, 0, 1)))
            bmesh.ops.transform(l, matrix=mx, verts=l.verts); tm = bpy.data.meshes.new('t'); l.to_mesh(tm); l.free(); bm.from_mesh(tm); bpy.data.meshes.remove(tm)
    smooth(make(f'Tyre {n}', bm, C4, 'rubber', mass=80))
    o = make(f'Rim {n}', bcyl((X(w0+4, w1-4), y, AXLE_Z), 2*(R-16.3), WHEEL_W-8, 'x', 64), C4, 'orange', mass=40)
    cut(o, bcyl((X(w0+3, 120+WS), y, AXLE_Z), 56, 120+WS-w0-3, 'x', 64), bcyl((X(126+WS, w1), y, AXLE_Z), 56, w1-126-WS, 'x', 64), bcyl((X(110+WS, 130+WS), y, AXLE_Z), 14.4, 20, 'x', 48),
        *[bcyl((X(110+WS, 130+WS), y+18*math.cos(i*math.pi/3), AXLE_Z+18*math.sin(i*math.pi/3)), 9, 20, 'x', 32) for i in range(6)]); smooth(o)
    for i in range(6):
        a = i*math.pi/3+math.pi/6; q = (sx*face, y+15.5*math.cos(a), MZ+15.5*math.sin(a)); o = make('Screw', bcyl((min(sx*(face-1.7), sx*face), q[1], q[2]), 3 if sx > 0 else 6, 1.7, 'x', 20, 6 if sx > 0 else 3), '08 Fasteners', 'steel', mass=1); o['fast'] = 1

# ---------- 05 electronics ----------
z0 = F+T
bev(make('Battery 3S2P 18650 pack', bbox((-34, -30, z0+.5), (34, 30, z0+41.5), 6, 'x'), C5, 'blue', mass=330), 1)
for i, s in enumerate((-1, 1)):
    x = s*34; y = -61; zb = F+T
    bev(make(f'Motor driver BTS7960 {i}', bbox((x-25, y-25, zb+4), (x+25, y+25, zb+6)), C5, 'pcb', mass=66), .2)
    fins = bbox((x-22, y-22, zb+8), (x+22, y+22, zb+14)); o = make(f'Driver heat sink {i}', fins, C5, 'alu')
    add(o, *[bbox((x-22, y-22+k*6.1, zb+13), (x+22, y-22+k*6.1+1.6, zb+40)) for k in range(8)])
    for a in (-21, 21):
        for b in (-21, 21): make('Spacer', bcyl((x+a, y+b, zb), 6, 4, seg=20), C5, 'white')
bev(make('5 V 5 A converter', bbox((-62, 40, F+T+2), (-2, 80, F+T+24)), C5, 'black', mass=60), 1)
bev(make('Fuse and relay board', bbox((8, 40, F+T+2), (62, 80, F+T+22)), C5, 'pcb', mass=45), .4)
zp = TRAY_Z+3+6; px, py = PI
o = make('Raspberry Pi 4', bbox((px, py, zp), (px+85, py+56, zp+1.4), 3), C5, 'pcb', mass=46)
cut(o, *[bcyl((x, y, zp-1), 2.7, 4, seg=20) for x, y in pih])
for x, y in pih: make('Pi standoff', bcyl((x, y, TRAY_Z+3), 5, 6, seg=6), C5, 'gold')
zt = zp+1.4
for nm, a, b, h, m in (('USB A', (70, 2.5), (87.5, 15.5), 16, 'steel'), ('USB B', (70, 20.5), (87.5, 33.5), 16, 'steel'), ('Ethernet', (66, 37.8), (87.5, 53.8), 13.5, 'steel'), ('GPIO', (7, 49.9), (58, 55), 8.5, 'black'), ('SoC', (22, 25), (37, 40), 2.4, 'steel'), ('USB-C', (6.7, -1), (15.7, 6.3), 3.2, 'steel')):
    make('Pi '+nm, bbox((px+a[0], py+a[1], zt), (px+b[0], py+b[1], zt+h)), C5, m)
z = TRAY_Z+3
bev(make('ESP32 controller', bbox((19, -56, z+4), (74, -28, z+5.6), 1), C5, 'pcb', mass=10), .2); make('ESP32 module', bbox((53, -51, z+5.6), (71, -33, z+8.8)), C5, 'steel')
for x in (22, 71):
    for y in (-53, -31): make('ESP32 spacer', bcyl((x, y, z), 4, 4, seg=16), C5, 'white')
bev(make('Screw terminal board', bbox((26, 0, z), (76, 40, z+14)), C5, 'black', mass=30), .5)
smooth(make('Emergency stop button', bcyl((0, 115, DECK+12), 40, 12), C5, 'red', mass=45)); smooth(make('Emergency stop collar', bcyl((0, 115, DECK), 29, 12), C5, 'yellow'))
make('Emergency stop contact block', bbox((-14, 101, RIM-38), (14, 129, RIM)), C5, 'black')
smooth(make('Power switch', bcyl((-40, B-14, 111), 19.6, 14.1, 'y'), C5, 'black', mass=8)); smooth(make('Power switch rim', bcyl((-40, B+.1, 111), 23, 2.4, 'y'), C5, 'red')); smooth(make('Charge socket', bcyl((30, B-10, 111), 11.6, 13, 'y'), C5, 'steel', mass=8))

# ---------- 06 sensors ----------
L = LIDAR_Z; c = (0, TOWER_Y)
h5 = D5/2
o = make('LDROBOT D500 base', bbox((-h5, TOWER_Y-h5, L), (h5, TOWER_Y+h5, L+22.2), 6), C6, 'black', mass=45)
add(o, *[bbox((min(x, 0)-3.6 if abs(x) < 10 else 10, min(y, TOWER_Y) if abs(x) < 10 else y-3.6, L), (x+3.6 if abs(x) < 10 else x, max(y, TOWER_Y) if abs(x) < 10 else y+3.6, L+3.3)) for x, y in D5_HOLES], *[bcyl((x, y, L), 7.2, 3.3, seg=32) for x, y in D5_HOLES])
cut(o, *[bcyl((x, y, L-1), 2.5, 6, seg=20) for x, y in D5_HOLES], *[bcyl((x, y, L+1.3), 4.46, 3, seg=24) for x, y in D5_HOLES], bbox((-h5-1, TOWER_Y-4.6, L+4), (-h5+3, TOWER_Y+4.6, L+8)))
for x, y in D5_HOLES: screw((x, y, L+1.3), 3.8, 1.9)
smooth(make('D500 head', bcyl((0, TOWER_Y, L+22.2), 35.29, 12.8, seg=72), C6, 'black')); smooth(make('D500 window', bcyl((0, TOWER_Y, L+23.2), 35.5, 10, seg=72), C6, 'window'))
zc = CARRIER_Z+3
# MQ-4 module, typical 32 x 20 mm board
make('Methane sensor MQ-4 board', bbox((-37, TOWER_Y+14, zc+3), (-5, TOWER_Y+34, zc+4.6), 1), C6, 'pcb', mass=8)
for x in (-34, -8):
    for y in (17, 31): make('MQ-4 spacer', bcyl((x, TOWER_Y+y, zc), 4, 3, seg=16), C6, 'white')
smooth(make('Methane sensor MQ-4 can', bcyl((-24, TOWER_Y+24, zc+4.6), 18, 16), C6, 'steel'))
make('BME280 board', bbox((14, TOWER_Y-36, zc+1), (30, TOWER_Y-22, zc+2.6)), C6, 'pcb', mass=2); make('BME280 pad', bbox((15, TOWER_Y-35, zc), (29, TOWER_Y-23, zc+1)), C6, 'white'); make('BME280 chip', bbox((21, TOWER_Y-30, zc+2.6), (23.5, TOWER_Y-27.5, zc+3.6)), C6, 'steel')
make('LED strip', bbox((-75, -B-1.2, 108), (75, -B, 116)), C6, 'white', mass=4)
for k in range(9): make(f'LED {k}', bbox((-68+17*k-2.5, -B-2.6, 109.5), (-68+17*k+2.5, -B-1.2, 114.5)), C6, 'lamp')

# ---------- 07 wiring ----------
def cable(n, pts, d=3.2, m='black'):
    cu = bpy.data.curves.new(n, 'CURVE'); cu.dimensions = '3D'; cu.bevel_depth = d/2; cu.bevel_resolution = 4; cu.resolution_u = 16
    sp = cu.splines.new('BEZIER'); sp.bezier_points.add(len(pts)-1)
    for p, q in zip(sp.bezier_points, pts): p.co = q; p.handle_left_type = p.handle_right_type = 'AUTO'
    o = bpy.data.objects.new(n, cu); coll(C7).objects.link(o); cu.materials.append(M[m]); o['kind'] = 'cable'; o['mass_g'] = 12.; return o
o = make('Phone USB-C plug', bbox((pw/2+.3, PC-3, PH_Z+ph/2-5), (pw/2+20, PC+3, PH_Z+ph/2+5), 2.5, 'x'), C7, 'black', mass=2)
drive(o, 'delta_location', 0, 'length_mm', f'(v-{pw})/2'); drive(o, 'delta_location', 2, 'height_mm', f'(v-{ph})/2'); drive(o, 'delta_location', 1, 'thickness_mm', f'(v-{pt})/2')
c = cable('Phone USB cable', [(pw/2+19, PC, PH_Z+ph/2), (pw/2+27, PC+4, PH_Z+ph/2-10), (pw/2+19, PC+22, 160), (68, -88, 141), (66, -86, 128), (40, -76, 126), (22, -61, 114)], 3.4)
bpy.context.view_layer.update(); c.shape_key_add(name='Basis')
for nm, ax, dv, prop, v0 in (('length', 0, 10, 'length_mm', pw), ('height', 2, 10, 'height_mm', ph)):   # cable end follows the plug
    kb = c.shape_key_add(name=nm); kb.slider_min = -3; kb.slider_max = 3
    for q in list(kb.data)[:2]:
        for h in ('co', 'handle_left', 'handle_right'):
            w = getattr(q, h).copy(); w[ax] += dv; setattr(q, h, w)
    d = kb.driver_add('value').driver; d.type = 'SCRIPTED'; v = d.variables.new(); v.name = 'v'; v.targets[0].id = ctl; v.targets[0].data_path = f'["{prop}"]'; d.expression = f'(v-{v0})/20'
cable('LiDAR cable', [(-17.5, TOWER_Y, L+6), (-26.5, TOWER_Y, L+4), (-28, TOWER_Y, L-5), (-20, TOWER_Y, L-15), (6, TOWER_Y+4, 220), (47, TOWER_Y+4, 212), (56, TOWER_Y+2, 180), (40, TOWER_Y+2, 146), (12, TOWER_Y, 138), (6, TOWER_Y-6, 128), (18, -25, 120), (20, -43, 114)], 2.6)
cable('BME280 cable', [(12.5, TOWER_Y-29, zc+2.2), (8, TOWER_Y-18, zc+6), (6, TOWER_Y-3, zc-1.5), (6, TOWER_Y-2, zc-14), (-4, TOWER_Y-2, 140), (-4, TOWER_Y-6, 126), (20, -20, 118), (40, -30, 110)], 2.2, 'orange')
cable('Methane sensor cable', [(-3, TOWER_Y+24, zc+6), (-3, TOWER_Y+14, zc+8), (-6, TOWER_Y+4, zc-1.5), (-6, TOWER_Y+3, zc-14), (-12, TOWER_Y+2, 140), (-12, TOWER_Y-2, 126), (4, -8, 120), (27, -18, 113)], 2.2, 'orange')
t = bpy.data.curves.new('Name', 'FONT'); t.body = 'MINEVX'; t.size = 17; t.extrude = .3; t.align_x = 'CENTER'; t.align_y = 'CENTER'
for s in (-1, 1):
    o = bpy.data.objects.new(f'Name {"L" if s < 0 else "R"}', t); coll(C1).objects.link(o); o['kind'] = 'mark'; o['mass_g'] = 0.
    o.matrix_world = Matrix.Translation((s*(BODY_X+.3), 0, 68)) @ Matrix.Rotation(s*math.pi/2, 4, 'Z') @ Matrix.Rotation(math.pi/2, 4, 'X')
t.materials.append(M['orange'])

# ---------- optional MK4 head ----------
if MK4:
    with bpy.data.libraries.load(MK4, link=False) as (a, b): b.scenes = [next(n for n in a.scenes if 'Assembled' in n)]
    src = b.scenes[0]; bpy.context.window.scene = src; src.frame_set(1); bpy.context.view_layer.update(); dst = coll('09 Optional MK4 head'); e = bpy.data.objects.new('MK4 position', None); dst.objects.link(e)
    dg = bpy.context.evaluated_depsgraph_get()
    skip = ('Surface', 'Sight line')
    for so in list(src.objects):
        if so.type not in ('MESH', 'CURVE') or so.name.split('.')[0] in skip or any(c.name.startswith('90') for c in so.users_collection): continue
        ev = so.evaluated_get(dg); me = bpy.data.meshes.new_from_object(ev, depsgraph=dg); me.transform(so.matrix_world)
        n = bpy.data.objects.new('MK4 '+so.name, me); dst.objects.link(n); n.parent = e; n['kind'] = 'mk4'; n['mass_g'] = 0.
    e.location = (0, TOWER_Y, PLATE_TOP)
    bpy.context.window.scene = S; old = list(src.objects); bpy.data.scenes.remove(src)
    for o in old:
        try: bpy.data.objects.remove(o)
        except ReferenceError: pass
    dst.hide_render = True; bpy.context.view_layer.layer_collection.children[dst.name].exclude = True

# ---------- drop the car so the wheels touch the ground ----------
for o in S.objects:
    if o.parent is None: o.matrix_world = Matrix.Translation((0, 0, -DROP)) @ o.matrix_world
for o in S.objects:
    if o.get('kind') == 'custom':
        bm = bmesh.new(); bm.from_mesh(o.data); o['mass_g'] = round(bm.calc_volume()/1000*1.24, 1); bm.free()
bpy.context.view_layer.update(); S['drop'] = float(DROP); DECK -= DROP; PLATE_TOP -= DROP; TRAY_Z -= DROP
# ---------- exploded view on the timeline: frame 1 assembled, frame 60 apart ----------
for o in S.objects:
    if o.type not in ('MESH', 'CURVE', 'FONT') or o.get('kind') == 'mk4': continue
    n = o.name; b = [o.matrix_world @ Vector(v) for v in o.bound_box]; zlo = min(v.z for v in b); cx = sum(v.x for v in b)/8; cn = o.users_collection[0].name; d = None
    if cn == C7 and n != 'Phone USB-C plug':
        for f, h in ((1, False), (2, True)): o.hide_render = o.hide_viewport = h; o.keyframe_insert('hide_render', frame=f); o.keyframe_insert('hide_viewport', frame=f)
        o.hide_render = o.hide_viewport = False; continue
    if cn == C3 or n == 'Phone USB-C plug': d = (0, -110, 120)
    elif cn == '08 Fasteners' and n.startswith('Screw') and zlo > DECK-1 and zlo < DECK+6: d = (0, -110, 120) if zlo > DECK+3 else (0, 0, 90)
    elif cn == '08 Fasteners' and zlo > PLATE_TOP+2: d = (0, 0, 262)
    elif cn == '08 Fasteners' and zlo > PLATE_TOP-1: d = (0, 0, 225)
    elif n.startswith(('06', 'Emergency')): d = (0, 0, 90)
    elif n.startswith('Standoff M3x50 lower'): d = (0, 0, 112)
    elif n.startswith('Standoff M3x50 upper'): d = (0, 0, 182)
    elif n.startswith(('LDROBOT', 'D500')): d = (0, 0, 285)
    elif n.startswith('10'): d = (0, 0, 252)
    elif n.startswith('09'): d = (0, 0, 215)
    elif n.startswith('08') or (cn == C6 and zlo > DECK): d = (0, 0, 147)
    elif zlo >= TRAY_Z and cn == C5 and n not in ('Power switch', 'Charge socket', 'Status LED') or n.startswith('05'): d = (0, 0, 45)
    elif n.startswith(('Tyre', 'Rim', 'Wheel hub')): d = (70 if cx > 0 else -70, 0, 0)
    elif n.startswith(('07', 'ToF')): d = (0, -80, 0)
    if d:
        p = o.location.copy(); o.keyframe_insert('location', frame=1); o.location = p+Vector(d); o.keyframe_insert('location', frame=60); o.location = p; o['explode'] = 1
S.frame_start, S.frame_end = 1, 90; S.frame_set(1)

# ---------- studio ----------
st = coll('90 Studio')
fl = make('Ground', bbox((-9000, -9000, -4), (9000, 9000, 0)), '90 Studio', None); fl['kind'] = 'studio'
g = mat('Ground grey', (.33, .34, .36), .7); fl.data.materials.append(g)
w = bpy.data.worlds.new('World'); S.world = w; w.use_nodes = True
bg = next(x for x in w.node_tree.nodes if x.type == 'BACKGROUND'); bg.inputs[0].default_value = (.55, .62, .7, 1); bg.inputs[1].default_value = .55
def look(o, tgt): o.rotation_euler = (Vector(tgt)-o.location).to_track_quat('-Z', 'Y').to_euler()
for n, loc, pwr, sz in (('Key', (-700, -900, 1100), 10e6, 500), ('Fill', (1000, -500, 600), 3.6e6, 700), ('Rim', (300, 1000, 900), 6e6, 400)):
    l = bpy.data.lights.new(n, 'AREA'); l.energy = pwr; l.size = sz; o = bpy.data.objects.new(n, l); st.objects.link(o); o.location = loc; look(o, (0, 0, 100)); o['kind'] = 'studio'
def cam(n, loc, tgt, lens=70):
    c = bpy.data.cameras.new(n); c.lens = lens; c.clip_end = 10000; c.clip_start = 1; o = bpy.data.objects.new(n, c); st.objects.link(o); o.location = loc; look(o, tgt); return o
cam('Cam front', (-640, -900, 520), (0, 0, 118)); cam('Cam rear', (680, 880, 560), (0, 0, 118)); cam('Cam side', (1500, 0, 135), (0, 0, 135), 105); cam('Cam nose', (0, -1500, 135), (0, 0, 135), 105); cam('Cam top', (0, 0, 1700), (0, 0, 0), 105); cam('Cam exploded', (-1050, -1350, 1350), (0, -45, 190), 98); cam('Cam inside', (-420, -560, 900), (0, 0, 75), 80)
S.camera = bpy.data.objects['Cam front']
S.render.engine = 'CYCLES'; S.cycles.samples = 64; S.cycles.use_denoising = True; S.cycles.device = 'CPU'; S.render.resolution_x = 1600; S.render.resolution_y = 1100
S.view_settings.view_transform = 'AgX'; S.view_settings.look = 'AgX - Medium High Contrast'
bpy.ops.wm.save_as_mainfile(filepath=os.path.join(OUT, 'MINEVX_rover.blend'), compress=True)

# ---------- STL for custom parts ----------
sd = os.path.join(OUT, 'stl'); os.makedirs(sd, exist_ok=True); bpy.context.view_layer.update()
for o in S.objects: o.select_set(False)
for o in S.objects:
    if o.get('kind') == 'custom':
        o.select_set(True); bpy.ops.wm.stl_export(filepath=os.path.join(sd, o.name.replace(' ', '_')+'.stl'), export_selected_objects=True, apply_modifiers=True); o.select_set(False)
print('BUILT', len(S.objects))

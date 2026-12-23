"""Full-size cutting templates for the 3 mm sheet parts. Run: blender --background --factory-startup --python sheet.py -- ROVER.blend OUT_DIR
Writes one DXF with all parts laid out on a 600 x 300 mm sheet, and a PDF with one part per page at 100 % scale (A3)."""
import bpy, bmesh, sys, os, math
from mathutils import Vector, Matrix
SRC, OUT = (sys.argv[sys.argv.index('--')+1:] if '--' in sys.argv else sys.argv[1:])[:2]; os.makedirs(OUT, exist_ok=True)
bpy.ops.wm.open_mainfile(filepath=SRC)
LAY = [('06 Top deck', 1, 2, 2), ('05 Electronics tray', 0, 306, 2), ('09 Tower plate', 0, 480, 2), ('08 Gas sensor carrier', 0, 480, 114),
       ('10 D500 adapter', 0, 480, 222), ('07 Front bumper', 0, 2, 186)]
def loops(o):
    """Outline and holes at mid thickness, as closed lists of points."""
    bm = bmesh.new(); bm.from_mesh(o.data); bm.transform(o.matrix_world)
    d = [max(v.co[i] for v in bm.verts)-min(v.co[i] for v in bm.verts) for i in range(3)]; ax = d.index(min(d))
    n = Vector([float(i == ax) for i in range(3)]); mid = sum(v.co[ax] for v in bm.verts)/len(bm.verts)
    lo = min(v.co[ax] for v in bm.verts); hi = max(v.co[ax] for v in bm.verts)
    r = bmesh.ops.bisect_plane(bm, geom=bm.verts[:]+bm.edges[:]+bm.faces[:], plane_co=n*((lo+hi)/2), plane_no=n)['geom_cut']
    nb = {}
    for e in r:
        if isinstance(e, bmesh.types.BMEdge):
            a, b = e.verts; nb.setdefault(a, []).append(b); nb.setdefault(b, []).append(a)
    k = [i for i in range(3) if i != ax]; out = []; todo = set(nb)
    while todo:
        s = v = next(iter(todo)); p = None; L = []
        while True:
            todo.discard(v); L.append((v.co[k[0]], v.co[k[1]])); w = [x for x in nb[v] if x is not p]; p, v = v, w[0]
            if v is s: break
        out.append(L)
    assert all(len(x) == 2 for x in nb.values()), o.name
    bm.free(); return out
P = {}
for n, turn, x, y in LAY:
    q = loops(bpy.data.objects[n])
    if turn: q = [[(-b, a) for a, b in l] for l in q]
    mx = min(a for l in q for a, b in l); my = min(b for l in q for a, b in l)
    P[n] = [[(a-mx, b-my) for a, b in l] for l in q]
f = ['0', 'SECTION', '2', 'HEADER', '9', '$ACADVER', '1', 'AC1009', '9', '$INSUNITS', '70', '4', '0', 'ENDSEC', '0', 'SECTION', '2', 'ENTITIES']
for n, turn, x, y in LAY:
    for l in P[n]:
        f += ['0', 'POLYLINE', '8', n.replace(' ', '_'), '66', '1', '70', '1']
        for a, b in l: f += ['0', 'VERTEX', '8', n.replace(' ', '_'), '10', f'{a+x:.3f}', '20', f'{b+y:.3f}']
        f += ['0', 'SEQEND']
    assert max(a for l in P[n] for a, b in l)+x <= 600 and max(b for l in P[n] for a, b in l)+y <= 300, n
f += ['0', 'ENDSEC', '0', 'EOF']; open(os.path.join(OUT, 'MINEVX_sheet_parts_3mm.dxf'), 'w').write('\n'.join(f)+'\n')
boxes = []
for n, t, x, y in LAY: boxes.append((x, y, x+max(a for l in P[n] for a, b in l), y+max(b for l in P[n] for a, b in l), n))
for i, a in enumerate(boxes):
    for b in boxes[:i]: assert a[0] >= b[2]+1 or b[0] >= a[2]+1 or a[1] >= b[3]+1 or b[1] >= a[3]+1, (a, b)
# PDF, A3 landscape 420 x 297 mm
K = 72/25.4; pages = []
for n, t, x, y in LAY:
    q = P[n]; w = max(a for l in q for a, b in l); h = max(b for l in q for a, b in l); ox, oy = (420-w)/2, 30+(240-h)/2
    c = [f'{K:.6f} 0 0 {K:.6f} 0 0 cm 0.25 w']
    for l in q: c.append(' '.join(f'{a+ox:.3f} {b+oy:.3f} {"m" if i == 0 else "l"}' for i, (a, b) in enumerate(l))+' h S')
    for l in q:                                        # cross in every round hole
        A = [a for a, b in l]; B = [b for a, b in l]; dx = max(A)-min(A); dy = max(B)-min(B)
        if abs(dx-dy) < .1 and dx < 9: cx, cy = (max(A)+min(A))/2+ox, (max(B)+min(B))/2+oy; c.append(f'0.1 w {cx-3:.2f} {cy:.2f} m {cx+3:.2f} {cy:.2f} l S {cx:.2f} {cy-3:.2f} m {cx:.2f} {cy+3:.2f} l S 0.25 w')
    c.append(f'20 15 m 120 15 l S 20 13 m 20 17 l S 120 13 m 120 17 l S BT /F1 4 Tf 20 19 Td (This line must measure 100 mm. Print at 100 %, not "fit to page".) Tj ET')
    c.append(f'BT /F1 6 Tf 20 280 Td (MINEVX {n[3:]}: {w:.0f} x {h:.0f} mm, 3 mm sheet) Tj ET'); pages.append('\n'.join(c))
ob = ['<</Type/Catalog/Pages 2 0 R>>', f'<</Type/Pages/Count {len(pages)}/Kids[{" ".join(f"{4+2*i} 0 R" for i in range(len(pages)))}]>>', '<</Type/Font/Subtype/Type1/BaseFont/Helvetica>>']
for i, c in enumerate(pages):
    ob += [f'<</Type/Page/Parent 2 0 R/MediaBox[0 0 {420*K:.2f} {297*K:.2f}]/Resources<</Font<</F1 3 0 R>>>>/Contents {5+2*i} 0 R>>', f'<</Length {len(c)}>>\nstream\n{c}\nendstream']
b = b'%PDF-1.4\n'; pos = []
for i, o in enumerate(ob): pos.append(len(b)); b += f'{i+1} 0 obj\n{o}\nendobj\n'.encode('latin1')
x = len(b); b += f'xref\n0 {len(ob)+1}\n0000000000 65535 f \n'.encode()+b''.join(f'{p:010d} 00000 n \n'.encode() for p in pos)+f'trailer\n<</Size {len(ob)+1}/Root 1 0 R>>\nstartxref\n{x}\n%%EOF\n'.encode()
open(os.path.join(OUT, 'MINEVX_sheet_templates_A3.pdf'), 'wb').write(b); print('SHEET OK', [(n, len(P[n])) for n in P])

"""Run: blender --background --factory-startup --python render.py -- FILE OUTDIR JOBS SAMPLES PCT ; also writes projected label anchors"""
import bpy,sys,json
from mathutils import Vector
from bpy_extras.object_utils import world_to_camera_view as W
f,out,jobs,smp,pct=sys.argv[-5:]
bpy.ops.wm.open_mainfile(filepath=f);S=bpy.context.scene;S.cycles.samples=int(smp);S.render.resolution_percentage=int(pct);DZ=S.get('drop',0)
for j in jobs.split(','):
    S.frame_set(60 if j=='exploded' else 1); C=bpy.data.collections; vl=bpy.context.view_layer
    for o in S.objects:
        if o.name.endswith('cable'): o.animation_data_clear(); o.hide_render=j=='exploded'
        else: o.hide_render=False
        if j in('inside','lower') and o.get('kind')!='studio':
            z=min((o.matrix_world@Vector(b)).z for b in o.bound_box)
            if o.users_collection[0].name[:2] in('02','03','07') or o.name.startswith(('06 ','Emergency stop')) or z>131-DZ or (j=='lower' and (o.name.startswith(('05 ','Pi ','Raspberry','ESP32','IMU','Screw terminal')))): o.hide_render=True
        if j=='mk4':
            if o.name in('10 D500 adapter','LDROBOT D500 base','D500 head','D500 window','LiDAR cable') or (o.name.startswith('Screw') and o.location.z*0+min((o.matrix_world@Vector(b)).z for b in o.bound_box)>238.5-DZ): o.hide_render=True
    C['09 Optional MK4 head'].hide_render=True; vl.layer_collection.children['09 Optional MK4 head'].exclude=True
    if j=='mk4': C['09 Optional MK4 head'].hide_render=False; vl.layer_collection.children['09 Optional MK4 head'].exclude=False
    S.camera=bpy.data.objects['Cam '+{'mk4':'front','lower':'inside'}.get(j,j)]
    if j=='mk4': S.camera.data.lens=62; S.camera.location.z=560
    if j=='exploded': S.render.resolution_x,S.render.resolution_y=1500,1700
    else: S.render.resolution_x,S.render.resolution_y=1600,1100
    if j in('side','nose','top','rearview'): S.camera.data.type='ORTHO'; S.camera.data.ortho_scale=480
    vl.update(); S.render.filepath=f'{out}/{j}.png'; bpy.ops.render.render(write_still=True)
    A={}
    for o in S.objects:
        if o.type in('MESH',) and not o.hide_render and o.get('kind') not in('studio',):
            c=sum((o.matrix_world@Vector(b) for b in o.bound_box),Vector())/8; p=W(S,S.camera,c); A[o.name]=[p.x,1-p.y]
    json.dump(A,open(f'{out}/{j}.json','w'))

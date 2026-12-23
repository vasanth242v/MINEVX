"""Three phone sizes. Run: blender --background --factory-startup --python three3.py -- ROVER.blend OUT_DIR"""
import bpy,sys
F,OUT=sys.argv[-2:]
from mathutils import Vector
bpy.ops.wm.open_mainfile(filepath=F);S=bpy.context.scene;q=bpy.data.objects['PHONE SIZE']
c=S.camera;c.location=(-330,-620,430);c.rotation_euler=(Vector((8,-110,190))-c.location).to_track_quat('-Z','Y').to_euler();c.data.lens=85
S.render.resolution_x,S.render.resolution_y=800,700;S.cycles.samples=20
for n,l,h,t in(('s',140,64,7),('m',161.6,73.8,8),('l',172,82,12)):
    q['length_mm'],q['height_mm'],q['thickness_mm']=float(l),float(h),float(t);q.update_tag();S.frame_set(1);S.render.filepath=f'{OUT}/three_{n}.png';bpy.ops.render.render(write_still=True)

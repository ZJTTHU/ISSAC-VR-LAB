import bpy, sys
from mathutils import Vector

SRC = sys.argv[sys.argv.index("--") + 1]
OUT = sys.argv[sys.argv.index("--") + 2]
PREVIEW = sys.argv[sys.argv.index("--") + 3]
ROT_Z = float(sys.argv[sys.argv.index("--") + 4]) if len(sys.argv) > sys.argv.index("--") + 5 else 0.0

bpy.ops.wm.read_factory_settings(use_empty=True)
bpy.ops.import_scene.gltf(filepath=SRC)
objs = [o for o in bpy.context.scene.objects if o.type == "MESH"]
bpy.ops.object.select_all(action="DESELECT")
for o in objs:
    o.select_set(True)
bpy.context.view_layer.objects.active = objs[0]
if len(objs) > 1:
    bpy.ops.object.join()
obj = bpy.context.view_layer.objects.active
bpy.ops.object.transform_apply(location=True, rotation=True, scale=True)
obj.rotation_euler = (0, 0, ROT_Z)
bpy.ops.object.transform_apply(rotation=True)
bb = [Vector(c) for c in obj.bound_box]
mn = Vector((min(v[i] for v in bb) for i in range(3)))
mx = Vector((max(v[i] for v in bb) for i in range(3)))
center = (mn + mx) / 2
size = mx - mn
scale = 0.30 / size.z
obj.location = -center * scale
obj.scale = (scale, scale, scale)
bpy.ops.object.transform_apply(location=True, scale=True)
print("dims after:", tuple(round(v, 3) for v in (mx - mn) * scale))
# Crop the shoulder bust, keep head + neck (z above threshold).
import bmesh
CROP_Z = -0.06
bm = bmesh.new()
bm.from_mesh(obj.data)
geom = [v for v in bm.verts if v.co.z < CROP_Z]
bmesh.ops.delete(bm, geom=geom, context="VERTS")
bm.to_mesh(obj.data)
bm.free()
for o in list(bpy.context.scene.objects):
    if o.type != "MESH":
        bpy.data.objects.remove(o, do_unlink=True)
bpy.ops.object.select_all(action="DESELECT")
obj.select_set(True)
bpy.context.view_layer.objects.active = obj
bpy.ops.wm.usd_export(filepath=OUT, export_materials=True,
                      selected_objects_only=True, export_lights=False, export_cameras=False)

# quick front preview to verify facing (-Y should show the face)
bpy.ops.object.camera_add(location=(0, -1.1, 0.0))
cam = bpy.context.object
cam.data.lens = 50
cam.rotation_euler = (Vector((0, 0, 0)) - cam.location).to_track_quat("-Z", "Y").to_euler()
bpy.context.scene.camera = cam
bpy.ops.object.light_add(type="AREA", location=(0.6, -1, 0.6))
bpy.context.object.data.energy = 200
bpy.context.scene.render.engine = "CYCLES"
bpy.context.scene.cycles.device = "CPU"
bpy.context.scene.cycles.samples = 16
bpy.context.scene.render.resolution_x = 500
bpy.context.scene.render.resolution_y = 500
bpy.context.scene.render.filepath = PREVIEW
bpy.ops.render.render(write_still=True)
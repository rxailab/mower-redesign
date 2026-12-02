# Decimate the original mower's parts for the web and export one Draco GLB (part names and material names kept).
import bpy, sys
out = sys.argv[sys.argv.index('--') + 1]
TARGET = {'Chassis': 110000, 'Middle': 110000, 'Shell': 60000, 'Wheel_L': 45000, 'Wheel_R': 45000, 'Caster_L': 9000, 'Caster_R': 9000}
for o in list(bpy.data.objects):
    if o.type in ('LIGHT', 'CAMERA') or o.name == 'Backdrop': bpy.data.objects.remove(o)
for name, tris in TARGET.items():
    o = bpy.data.objects[name]
    n = sum(len(p.vertices) - 2 for p in o.data.polygons)
    m = o.modifiers.new('dec', 'DECIMATE'); m.ratio = min(1.0, tris / n); m.use_collapse_triangulate = True
    bpy.context.view_layer.objects.active = o
    bpy.ops.object.select_all(action='DESELECT'); o.select_set(True)
    bpy.ops.object.modifier_apply(modifier='dec')
    print('DEC', name, n, '->', sum(len(p.vertices) - 2 for p in o.data.polygons), flush=True)
bpy.ops.export_scene.gltf(filepath=out, export_format='GLB', use_selection=False, export_apply=True,
    export_draco_mesh_compression_enable=True, export_draco_mesh_compression_level=7,
    export_draco_position_quantization=14, export_draco_normal_quantization=10, export_draco_texcoord_quantization=10,
    export_materials='EXPORT', export_image_format='NONE', export_cameras=False, export_lights=False, export_animations=False, export_texcoords=False)
print('OK', out)

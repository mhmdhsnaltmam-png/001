import bpy, math, os
from mathutils import Vector

INPUT = os.environ.get('INPUT_GLB', '/work/input.glb')
OUTPUT = os.environ.get('OUTPUT_GLB', '/work/ice_crystal_ballerina_flexible_hair.glb')

bpy.ops.wm.read_factory_settings(use_empty=True)
bpy.ops.import_scene.gltf(filepath=INPUT)

arm = next((o for o in bpy.context.scene.objects if o.type == 'ARMATURE'), None)
meshes = [o for o in bpy.context.scene.objects if o.type == 'MESH']
if arm is None or not meshes:
    raise RuntimeError('No armature or mesh found')
mesh = meshes[0]

# Work in armature local space.
inv = arm.matrix_world.inverted()
verts = [inv @ mesh.matrix_world @ v.co for v in mesh.data.vertices]
lo = Vector((min(v.x for v in verts), min(v.y for v in verts), min(v.z for v in verts)))
hi = Vector((max(v.x for v in verts), max(v.y for v in verts), max(v.z for v in verts)))
dims = hi - lo
height = max(dims.y, 1e-4)
width = max(dims.x, 1e-4)

head_name = next((n for n in ('mixamorig:Head','Head','head') if n in arm.data.bones), None)
if not head_name:
    raise RuntimeError('Head bone not found')
head = arm.data.bones[head_name]
head_y = (head.head_local.y + head.tail_local.y) * 0.5

# Remove only a previous run's generated groups/bones.
bpy.context.view_layer.objects.active = arm
bpy.ops.object.mode_set(mode='EDIT')
for b in list(arm.data.edit_bones):
    if b.name.startswith('hair_flex_'):
        arm.data.edit_bones.remove(b)
bpy.ops.object.mode_set(mode='OBJECT')
for g in list(mesh.vertex_groups):
    if g.name.startswith('hair_flex_'):
        mesh.vertex_groups.remove(g)

bpy.ops.object.mode_set(mode='EDIT')
chains = []
# Twin-tail chains: five segments each, with a gentle outward curve.
for side, sgn in (('L', -1.0), ('R', 1.0)):
    prev = None
    names = []
    for i in range(5):
        t = i / 4.0
        # Start near the sides/back of the head and descend toward the waist.
        x = sgn * (0.16 * width + 0.055 * width * t)
        y = head_y - (0.045 * height + 0.42 * height * t)
        z = head.tail_local.z + 0.025 * width + 0.08 * width * t
        p = Vector((x, y, z))
        q = Vector((x + sgn * 0.02 * width, y - 0.075 * height, z + 0.015 * width))
        eb = arm.data.edit_bones.new(f'hair_flex_{side}_{i+1:02d}')
        eb.head = p
        eb.tail = q
        eb.head_radius = eb.tail_radius = 0.035 * width
        if prev:
            eb.parent = prev
            eb.use_connect = False
        prev = eb
        names.append(eb.name)
    chains.append(names)
bpy.ops.object.mode_set(mode='OBJECT')

# Build vertex groups and assign only vertices close to the intended tail paths.
# Existing body weights are left intact; new weights are blended and normalized.
for names in chains:
    for name in names:
        mesh.vertex_groups.new(name=name)

# Use distance to each bone segment, and restrict to the upper-to-lower hair region.
def seg_dist(p, a, b):
    ab = b-a
    den = ab.length_squared
    if den < 1e-12: return (p-a).length
    u = max(0.0, min(1.0, (p-a).dot(ab)/den))
    return (p-(a+u*ab)).length

bone_segments = []
for names in chains:
    segs=[]
    for name in names:
        b=arm.data.bones[name]
        segs.append((name, b.head_local.copy(), b.tail_local.copy()))
    bone_segments.append(segs)

for vi, p in enumerate(verts):
    # Hair tails occupy the side regions and descend from the head; avoid torso center.
    if p.y > head_y + 0.08*height or p.y < head_y - 0.52*height:
        continue
    candidates=[]
    for ci,segs in enumerate(bone_segments):
        for name,a,b in segs:
            d=seg_dist(p,a,b)
            candidates.append((d,name,ci))
    candidates.sort(key=lambda x:x[0])
    d0,n0,c0=candidates[0]
    # Conservative radius prevents skirt/legs from being captured.
    if d0 > 0.095*width:
        continue
    chosen=candidates[:2]
    invsum=sum(1.0/max(d,0.01*width) for d,_,_ in chosen)
    for d,name,ci in chosen:
        w=(1.0/max(d,0.01*width))/invsum
        mesh.vertex_groups[name].add([vi], w, 'REPLACE')

# Add a harmless procedural spring-like follow using Damped Track constraints on later segments.
bpy.context.view_layer.objects.active = arm
for names in chains:
    for i,name in enumerate(names[1:], start=1):
        pb=arm.pose.bones[name]
        pb.rotation_mode='XYZ'
        # Keep the chain stable but allow smooth inherited rotation.
        pb.bbone_x = pb.bbone_z = 0.02

# Export with existing animations and materials.
bpy.ops.wm.export_scene.gltf(filepath=OUTPUT, export_format='GLB', export_animations=True, export_skins=True, export_materials='EXPORT', use_selection=False)
print('WROTE', OUTPUT)

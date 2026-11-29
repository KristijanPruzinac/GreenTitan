"""Exo on a lawn: photo renders for the README (Cycles).  Run `python build.py --export` first.

    blender -b --python photo.py -- [--fast] [--samples N] [--hdri sky.hdr] [view ...]
    python photo.py ...                  (the same with the `bpy` module from PyPI)

Views: hero, rays, rear, open (lids off), top.  Lit by a sky HDRI (any equirectangular .hdr; the
README shots use Poly Haven's CC0 "kloofendal_48d_partly_cloudy_puresky"), turned per view so the sun
comes from the side; without one, Blender's physical sky.  Grass strands over the lawn with mowing
stripes, a ring of trees, and the two VL53L8CX sensors' 8x8 zones cast as rays against the scene
(dims.TOF, ZH; sensors.json): rays that hit end in a glowing dot, misses are not drawn.  `rays` adds a
garden wall and a post for them to see.  Writes out/photos/exo_<view>.png."""
import json
import math
import os
import random
import sys

import bpy
import bmesh  # noqa: E402  (after bpy)
from mathutils import Vector

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from dims import TOF, ZH                                       # noqa: E402

OUT = os.path.join(HERE, "out")
MM = 0.001
ARGS = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else sys.argv[1:]
FAST = "--fast" in ARGS
SAMPLES = int(ARGS[ARGS.index("--samples") + 1]) if "--samples" in ARGS else (48 if FAST else 96)
HDRI = ARGS[ARGS.index("--hdri") + 1] if "--hdri" in ARGS else os.environ.get("GT_HDRI", "")
TEX = ARGS[ARGS.index("--tex") + 1] if "--tex" in ARGS else os.environ.get("GT_TEX", "")
ROT = [0.0]                                                    # world z rotation of the HDRI (rad)
# view: camera az (0 = from the front, 90 = from the left), elevation, distance m, target mm, lens mm,
# f-stop, sun az (deg, same convention), lawn centre and radius (m)
VIEWS = {
    "hero": (-34, 6.5, 2.7, (-110, 0, 105), 85, 2.8, 105, (1.0, -0.8), 4.0),
    "rays": (-150, 26, 3.7, (430, -80, 140), 50, 5.6, 70, (0.6, 0.0), 5.2),
    "rear": (150, 9, 2.6, (-140, 0, 110), 85, 2.8, -100, (-1.4, 0.8), 5.0),
    "open": (-36, 40, 2.1, (-140, 0, 120), 70, 4.0, 110, (0.4, -0.4), 3.0),
    "top": (-90, 89.5, 2.8, (-130, 0, 0), 60, 8.0, 40, (-0.13, 0), 2.6),
}
VIEWS_ON = [v for v in ARGS if v in VIEWS] or list(VIEWS)


def srgb(h):
    h = h.lstrip("#")
    f = lambda c: c / 12.92 if c <= 0.04045 else ((c + 0.055) / 1.055) ** 2.4  # noqa: E731
    return tuple(f(int(h[i:i + 2], 16) / 255) for i in (0, 2, 4))


def principled(name, col, rough=0.5, metal=0.0, coat=0.0, emit=0.0, emit_col=None, spec=0.5):
    m = bpy.data.materials.new(name)
    m.use_nodes = True
    b = m.node_tree.nodes["Principled BSDF"]
    b.inputs["Base Color"].default_value = (*srgb(col), 1)
    b.inputs["Roughness"].default_value = rough
    b.inputs["Metallic"].default_value = metal
    b.inputs["Specular IOR Level"].default_value = spec
    if coat:
        b.inputs["Coat Weight"].default_value = coat
        b.inputs["Coat Roughness"].default_value = 0.25
    if emit:
        b.inputs["Emission Color"].default_value = (*srgb(emit_col or col), 1)
        b.inputs["Emission Strength"].default_value = emit
    return m


def surface(m, scale=0.0, strength=0.0, dist=0.002, bevel=0.0, tint=0.0):
    """Bump from fine noise, rounded edges (bevel shader, m), and a little colour variation."""
    nt = m.node_tree
    b = nt.nodes["Principled BSDF"]
    normal = None
    if bevel:
        bv = nt.nodes.new("ShaderNodeBevel")
        bv.samples = 8
        bv.inputs["Radius"].default_value = bevel
        normal = bv.outputs["Normal"]
    if scale:
        n = nt.nodes.new("ShaderNodeTexNoise")
        n.inputs["Scale"].default_value = scale
        n.inputs["Detail"].default_value = 10
        bp = nt.nodes.new("ShaderNodeBump")
        bp.inputs["Strength"].default_value = strength
        bp.inputs["Distance"].default_value = dist
        nt.links.new(n.outputs["Fac"], bp.inputs["Height"])
        if normal:
            nt.links.new(normal, bp.inputs["Normal"])
        normal = bp.outputs["Normal"]
    if normal:
        nt.links.new(normal, b.inputs["Normal"])
    if tint:
        n = nt.nodes.new("ShaderNodeTexNoise")
        n.inputs["Scale"].default_value = 6
        mix = nt.nodes.new("ShaderNodeMix")
        mix.data_type = "RGBA"
        mix.blend_type = "MULTIPLY"
        mix.inputs["Factor"].default_value = tint
        mix.inputs[6].default_value = b.inputs["Base Color"].default_value[:]
        nt.links.new(n.outputs["Color"], mix.inputs[7])
        nt.links.new(mix.outputs[2], b.inputs["Base Color"])
    return m


def materials():
    E = 0.0012                                                  # edge radius on the CAD solids
    M = {
        "green": surface(principled("green", "#2F6040", rough=0.5, coat=0.08), 1400, 0.05, bevel=E, tint=0.08),
        "black": surface(principled("black", "#1C1E21", rough=0.5), 1400, 0.05, bevel=E),
        "alu": surface(principled("alu", "#D4D7DA", rough=0.3, metal=1.0), 3000, 0.02, bevel=0.0008),
        "steel": surface(principled("steel", "#A9ACAF", rough=0.25, metal=1.0), bevel=0.0005),
        "rubber": surface(principled("rubber", "#151617", rough=0.78, spec=0.3), 260, 0.3, bevel=0.0015, tint=0.15),
        "pcb": surface(principled("pcb", "#17603B", rough=0.4), bevel=0.0004),
        "blue": surface(principled("blue", "#1C4FA6", rough=0.4), bevel=0.0006),
        "red": surface(principled("red", "#B8102A", rough=0.32, coat=0.4), bevel=0.0015),
        "brass": surface(principled("brass", "#C7A33B", rough=0.3, metal=1.0)),
        "phone": surface(principled("phone", "#121820", rough=0.08, coat=1.0), bevel=0.002),
        "term": surface(principled("term", "#36A861", rough=0.45), bevel=0.0004),
        "ray": principled("ray", "#000000", rough=1, emit=2.2, emit_col="#3CF5DA"),
        "hit": principled("hit", "#000000", rough=1, emit=30.0, emit_col="#B0FFF4"),
        "concrete": surface(principled("concrete", "#C9C3B8", rough=0.93, spec=0.3), 35, 0.4, 0.01, tint=0.18),
        "coping": surface(principled("coping", "#8C877E", rough=0.85), 50, 0.35, 0.006, tint=0.2),
        "timber": surface(principled("timber", "#5E4330", rough=0.85), 20, 0.6, 0.008, tint=0.3),
    }
    M["brick"] = scanned("brick", "brick_wall_09", 1.6, M["concrete"])
    M["bark"] = scanned("bark", "bark_willow_02", 0.5, M["timber"])
    return M


def scanned(name, base, size, fallback):
    """PBR material from a Poly Haven texture set in TEX (<base>_Diffuse/nor_gl/Rough/Displacement.jpg),
    box-projected in object space at `size` metres per tile.  Objects need their scale applied."""
    files = {k: os.path.join(TEX, f"{base}_{k}.jpg") for k in ("Diffuse", "nor_gl", "Rough", "Displacement")}
    if not TEX or not os.path.exists(files["Diffuse"]):
        return fallback
    m = bpy.data.materials.new(name)
    m.use_nodes = True
    nt = m.node_tree
    b = nt.nodes["Principled BSDF"]
    b.inputs["Specular IOR Level"].default_value = 0.35
    tc = nt.nodes.new("ShaderNodeTexCoord")
    mp = nt.nodes.new("ShaderNodeMapping")
    mp.inputs["Scale"].default_value = (1 / size,) * 3
    nt.links.new(tc.outputs["Object"], mp.inputs["Vector"])

    def tex(k, colour):
        t = nt.nodes.new("ShaderNodeTexImage")
        t.image = bpy.data.images.load(files[k])
        t.image.colorspace_settings.name = "sRGB" if colour else "Non-Color"
        t.projection, t.projection_blend = "BOX", 0.15
        nt.links.new(mp.outputs["Vector"], t.inputs["Vector"])
        return t
    nt.links.new(tex("Diffuse", True).outputs["Color"], b.inputs["Base Color"])
    nt.links.new(tex("Rough", False).outputs["Color"], b.inputs["Roughness"])
    nm = nt.nodes.new("ShaderNodeNormalMap")
    nt.links.new(tex("nor_gl", False).outputs["Color"], nm.inputs["Color"])
    bp = nt.nodes.new("ShaderNodeBump")
    bp.inputs["Strength"].default_value = 0.6
    bp.inputs["Distance"].default_value = 0.01
    nt.links.new(tex("Displacement", False).outputs["Color"], bp.inputs["Height"])
    nt.links.new(nm.outputs["Normal"], bp.inputs["Normal"])
    nt.links.new(bp.outputs["Normal"], b.inputs["Normal"])
    return m


def sun_of(img):
    """Azimuth and elevation (rad, world, before any rotation) of the brightest spot of an equirect image."""
    import numpy as np
    w, h = img.size
    px = np.empty(w * h * 4, dtype=np.float32)
    img.pixels.foreach_get(px)
    lum = px.reshape(h, w, 4)[..., :3].sum(axis=2)
    y, x = np.unravel_index(int(lum.argmax()), lum.shape)       # row 0 is the bottom in Blender
    u, v = (x + 0.5) / w, (y + 0.5) / h
    # Blender: u = atan2(dir.y, -dir.x) / 2pi + 0.5, v = elevation / pi + 0.5
    phi = (u - 0.5) * 2 * math.pi
    return math.atan2(math.sin(phi), -math.cos(phi)), (v - 0.5) * math.pi


def world(sun_az):
    sc = bpy.context.scene
    w = bpy.data.worlds.new("sky")
    w.use_nodes = True
    sc.world = w
    nt = w.node_tree
    bg = nt.nodes["Background"]
    if HDRI and os.path.exists(HDRI):
        img = bpy.data.images.load(HDRI)
        az0, el = sun_of(img)
        env = nt.nodes.new("ShaderNodeTexEnvironment")
        env.image = img
        tc = nt.nodes.new("ShaderNodeTexCoord")
        mp = nt.nodes.new("ShaderNodeMapping")
        ROT[0] = math.radians(sun_az) - az0
        mp.inputs["Rotation"].default_value[2] = ROT[0]
        nt.links.new(tc.outputs["Generated"], mp.inputs["Vector"])
        nt.links.new(mp.outputs["Vector"], env.inputs["Vector"])
        nt.links.new(env.outputs["Color"], bg.inputs["Color"])
        bg.inputs["Strength"].default_value = 1.0
        print(f"hdri sun at {math.degrees(el):.1f} deg up")
        return
    s = nt.nodes.new("ShaderNodeTexSky")
    for t in ("MULTIPLE_SCATTERING", "SINGLE_SCATTERING", "NISHITA"):
        try:
            s.sky_type = t
            break
        except TypeError:
            continue
    s.sun_elevation = math.radians(28)
    s.sun_rotation = math.radians(sun_az + 90)
    nt.links.new(s.outputs[0], bg.inputs[0])
    bg.inputs[1].default_value = 0.3


def lawn_material():
    m = bpy.data.materials.new("lawn")
    m.use_nodes = True
    nt = m.node_tree
    b = nt.nodes["Principled BSDF"]
    b.inputs["Roughness"].default_value = 0.95
    b.inputs["Specular IOR Level"].default_value = 0.2
    tc = nt.nodes.new("ShaderNodeTexCoord")
    sep = nt.nodes.new("ShaderNodeSeparateXYZ")
    nt.links.new(tc.outputs["Object"], sep.inputs[0])
    pp = nt.nodes.new("ShaderNodeMath")                          # mowing stripes 0.45 m wide along x
    pp.operation = "PINGPONG"
    pp.inputs[1].default_value = 0.45
    nt.links.new(sep.outputs["Y"], pp.inputs[0])
    st = nt.nodes.new("ShaderNodeMath")
    st.operation = "GREATER_THAN"
    st.inputs[1].default_value = 0.225
    nt.links.new(pp.outputs[0], st.inputs[0])
    n = nt.nodes.new("ShaderNodeTexNoise")
    n.inputs["Scale"].default_value = 2.5
    n.inputs["Detail"].default_value = 8
    r = nt.nodes.new("ShaderNodeValToRGB")
    r.color_ramp.elements[0].color = (*srgb("#1E2A0F"), 1)
    r.color_ramp.elements[1].color = (*srgb("#3B4A1E"), 1)
    nt.links.new(n.outputs["Fac"], r.inputs[0])
    mx = nt.nodes.new("ShaderNodeMix")
    mx.data_type = "RGBA"
    mx.blend_type = "MULTIPLY"
    nt.links.new(st.outputs[0], mx.inputs["Factor"])
    nt.links.new(r.outputs[0], mx.inputs[6])
    mx.inputs[7].default_value = (0.8, 0.87, 0.74, 1)
    nt.links.new(mx.outputs[2], b.inputs["Base Color"])
    bn = nt.nodes.new("ShaderNodeTexNoise")
    bn.inputs["Scale"].default_value = 500
    bp = nt.nodes.new("ShaderNodeBump")
    bp.inputs["Strength"].default_value = 0.7
    nt.links.new(bn.outputs["Fac"], bp.inputs["Height"])
    nt.links.new(bp.outputs["Normal"], b.inputs["Normal"])
    if HDRI and os.path.exists(HDRI):
        geo = nt.nodes.new("ShaderNodeNewGeometry")
        neg = nt.nodes.new("ShaderNodeVectorMath")
        neg.operation = "SCALE"
        neg.inputs["Scale"].default_value = -1
        nt.links.new(geo.outputs["Incoming"], neg.inputs[0])
        mp = nt.nodes.new("ShaderNodeMapping")
        mp.inputs["Rotation"].default_value[2] = ROT[0]
        nt.links.new(neg.outputs[0], mp.inputs["Vector"])
        env = nt.nodes.new("ShaderNodeTexEnvironment")
        env.image = bpy.data.images.load(HDRI, check_existing=True)
        nt.links.new(mp.outputs["Vector"], env.inputs["Vector"])
        em = nt.nodes.new("ShaderNodeEmission")
        nt.links.new(env.outputs["Color"], em.inputs["Color"])
        cam = nt.nodes.new("ShaderNodeCameraData")
        far = nt.nodes.new("ShaderNodeMapRange")
        far.inputs["From Min"].default_value, far.inputs["From Max"].default_value = 7.0, 16.0
        nt.links.new(cam.outputs["View Distance"], far.inputs["Value"])
        lp = nt.nodes.new("ShaderNodeLightPath")
        fac = nt.nodes.new("ShaderNodeMath")
        fac.operation = "MULTIPLY"
        nt.links.new(far.outputs["Result"], fac.inputs[0])
        nt.links.new(lp.outputs["Is Camera Ray"], fac.inputs[1])
        mix = nt.nodes.new("ShaderNodeMixShader")
        nt.links.new(fac.outputs[0], mix.inputs["Fac"])
        nt.links.new(b.outputs["BSDF"], mix.inputs[1])
        nt.links.new(em.outputs["Emission"], mix.inputs[2])
        nt.links.new(mix.outputs["Shader"], nt.nodes["Material Output"].inputs["Surface"])
    return m, st


def blade_material(stripe_src):
    gm = bpy.data.materials.new("blade")
    gm.use_nodes = True
    nt = gm.node_tree
    b = nt.nodes["Principled BSDF"]
    b.inputs["Roughness"].default_value = 0.62
    b.inputs["Specular IOR Level"].default_value = 0.35
    b.inputs["Subsurface Weight"].default_value = 0.0
    hi = nt.nodes.new("ShaderNodeHairInfo")
    ramp = nt.nodes.new("ShaderNodeValToRGB")                   # per strand: mostly greens, a few dry blades
    els = ramp.color_ramp.elements
    els[0].position, els[0].color = 0.0, (*srgb("#2B4A16"), 1)
    els[1].position, els[1].color = 0.93, (*srgb("#6E8F35"), 1)
    for pos, col in ((0.5, "#46702A"), (0.955, "#9A9455"), (1.0, "#7F6E42")):
        e = els.new(pos)
        e.color = (*srgb(col), 1)
    nt.links.new(hi.outputs["Random"], ramp.inputs[0])
    root = nt.nodes.new("ShaderNodeMix")                       # darker towards the root (self shadowing)
    root.data_type = "RGBA"
    pw = nt.nodes.new("ShaderNodeMath")
    pw.operation = "POWER"
    pw.inputs[1].default_value = 0.6
    nt.links.new(hi.outputs["Intercept"], pw.inputs[0])
    nt.links.new(pw.outputs[0], root.inputs["Factor"])
    dark = nt.nodes.new("ShaderNodeMix")
    dark.data_type = "RGBA"
    dark.blend_type = "MULTIPLY"
    dark.inputs["Factor"].default_value = 1.0
    nt.links.new(ramp.outputs[0], dark.inputs[6])
    dark.inputs[7].default_value = (0.3, 0.33, 0.25, 1)
    nt.links.new(dark.outputs[2], root.inputs[6])
    nt.links.new(ramp.outputs[0], root.inputs[7])
    # the stripes: blades laid one way look lighter
    tc = nt.nodes.new("ShaderNodeTexCoord")
    sep = nt.nodes.new("ShaderNodeSeparateXYZ")
    nt.links.new(tc.outputs["Object"], sep.inputs[0])
    pp = nt.nodes.new("ShaderNodeMath")
    pp.operation = "PINGPONG"
    pp.inputs[1].default_value = 0.45
    nt.links.new(sep.outputs["Y"], pp.inputs[0])
    st = nt.nodes.new("ShaderNodeMath")
    st.operation = "GREATER_THAN"
    st.inputs[1].default_value = 0.225
    nt.links.new(pp.outputs[0], st.inputs[0])
    sm = nt.nodes.new("ShaderNodeMix")
    sm.data_type = "RGBA"
    sm.blend_type = "MULTIPLY"
    nt.links.new(st.outputs[0], sm.inputs["Factor"])
    nt.links.new(root.outputs[2], sm.inputs[6])
    sm.inputs[7].default_value = (0.82, 0.88, 0.78, 1)
    nt.links.new(sm.outputs[2], b.inputs["Base Color"])
    tr = nt.nodes.new("ShaderNodeBsdfTranslucent")
    br = nt.nodes.new("ShaderNodeMix")                         # light through a blade is yellower
    br.data_type = "RGBA"
    br.blend_type = "MULTIPLY"
    br.inputs["Factor"].default_value = 1.0
    nt.links.new(sm.outputs[2], br.inputs[6])
    br.inputs[7].default_value = (1.1, 1.15, 0.6, 1)
    nt.links.new(br.outputs[2], tr.inputs["Color"])
    mx = nt.nodes.new("ShaderNodeMixShader")
    mx.inputs["Fac"].default_value = 0.25
    nt.links.new(b.outputs["BSDF"], mx.inputs[1])
    nt.links.new(tr.outputs["BSDF"], mx.inputs[2])
    nt.links.new(mx.outputs["Shader"], nt.nodes["Material Output"].inputs["Surface"])
    return gm


def ground():
    bpy.ops.mesh.primitive_plane_add(size=600, location=(0, 0, 0))
    g = bpy.context.object
    g.name = "ground"
    lm, _ = lawn_material()
    g.data.materials.append(lm)
    return lm


def lawn(lm, center, R):
    n = int(R * 50)
    cx, cy = center
    bpy.ops.mesh.primitive_grid_add(x_subdivisions=n, y_subdivisions=n, size=2 * R, location=(cx, cy, 0.0004))
    t = bpy.context.object
    t.name = "turf"
    t.data.materials.append(lm)
    vg = t.vertex_groups.new(name="density")
    for v in t.data.vertices:
        x, y = v.co.x + cx, v.co.y + cy
        under = -0.40 < x < 0.145 and abs(y) < 0.20
        edge = max(0.0, min(1.0, (R - math.hypot(v.co.x, v.co.y)) / (0.2 * R)))
        edge *= 1.0 if math.hypot(x + 0.13, y) < 2.4 else 0.5   # thinner away from the mower
        vg.add([v.index], 0.0 if under else edge, "REPLACE")
    ps = t.modifiers.new("grass", "PARTICLE_SYSTEM").particle_system
    s = ps.settings
    s.type = "HAIR"
    area = math.pi * R * R
    s.count = int(area * (5000 if FAST else 8000))
    s.hair_length = 0.042
    s.use_advanced_hair = True
    s.use_rotations = True
    s.rotation_mode = "NOR"
    s.phase_factor_random = 2.0
    s.factor_random = 0.02
    s.brownian_factor = 0.006
    s.length_random = 0.55
    s.hair_step = 3
    s.display_step = s.render_step = 2
    s.root_radius = 0.0018
    s.tip_radius = 0.0
    s.radius_scale = 1.0
    s.use_close_tip = True
    s.child_type = "INTERPOLATED"
    s.rendered_child_count = 2
    s.child_percent = 0                                         # viewport / depsgraph: no children
    s.display_percentage = 1
    s.virtual_parents = 0.0
    s.child_length = 1.0
    s.child_length_threshold = 0.3
    s.clump_factor = 0.25
    s.clump_shape = -0.3
    s.roughness_1 = 0.008
    s.roughness_1_size = 1.0
    s.roughness_endpoint = 0.004
    s.child_radius = 0.012
    s.kink = "NO"
    ps.vertex_group_density = "density"
    ps.vertex_group_length = "density"
    t.data.materials.append(blade_material(None))
    s.material_slot = "blade"


def backdrop():
    """Trees and shrubs around the lawn: out of focus, they make the horizon a garden."""
    leaves = [surface(principled(f"leaf{i}", c, rough=0.88, spec=0.3), 8, 1.0, 0.1, tint=0.35)
              for i, c in enumerate(("#26481A", "#2F5520", "#3A5A1E", "#22401C"))]
    rnd = random.Random(7)
    for ring, (r0, n, size) in enumerate([(14.0, 64, (0.9, 1.6)), (19.0, 36, (2.2, 3.6)), (26.0, 30, (3.0, 5.0))]):
        for k in range(n):
            a = 2 * math.pi * k / n + rnd.uniform(-0.04, 0.04)
            r = r0 + rnd.uniform(-1.0, 1.0)
            s = rnd.uniform(*size)
            z = s * (0.7 if ring == 0 else rnd.uniform(1.0, 1.6))
            bpy.ops.mesh.primitive_ico_sphere_add(subdivisions=4, radius=s, location=(r * math.cos(a), r * math.sin(a), z))
            o = bpy.context.object
            o.scale = (1, 1, 0.75 if ring == 0 else rnd.uniform(0.9, 1.3))
            d = o.modifiers.new("d", "DISPLACE")
            tx = bpy.data.textures.new(f"leaf{ring}_{k}", "CLOUDS")
            tx.noise_scale = 0.35 * s
            tx.noise_depth = 4
            d.texture, d.strength = tx, 0.45 * s
            o.data.materials.append(leaves[rnd.randrange(len(leaves))])
            bpy.ops.object.shade_smooth()
            if ring:
                bpy.ops.mesh.primitive_cylinder_add(radius=0.12 * s / 3, depth=z, location=(r * math.cos(a), r * math.sin(a), z / 2))
                bpy.context.object.data.materials.append(principled(f"bark{ring}{k}", "#3A2E24", rough=0.9))


def garden(M):
    """A rendered garden wall with a coping, slanted ahead, and a timber post: things for the ToF to see."""
    for loc, scale, mat, bw in (((1.00, 0.15, 0.26), (0.11, 1.3, 0.26), "concrete", 0.006),
                                ((1.00, 0.15, 0.54), (0.14, 1.33, 0.02), "coping", 0.004)):
        bpy.ops.mesh.primitive_cube_add(location=loc)
        o = bpy.context.object
        o.scale = scale
        o.rotation_euler.z = math.radians(-24)
        bpy.ops.object.transform_apply(location=False, rotation=False, scale=True)
        o.data.materials.append(M["brick"] if mat == "concrete" else M[mat])
        bev = o.modifiers.new("b", "BEVEL")
        bev.width, bev.segments = bw, 3
    bpy.ops.mesh.primitive_cylinder_add(radius=0.055, depth=0.95, location=(0.62, -0.43, 0.475), vertices=48)
    bpy.context.object.data.materials.append(M["bark"])
    bpy.ops.object.shade_smooth()


def mower(M, hide):
    with open(os.path.join(OUT, "parts.json")) as f:
        index = json.load(f)
    for p in index:
        if any(p["name"].startswith(h) for h in hide):
            continue
        bpy.ops.wm.stl_import(filepath=os.path.join(OUT, "stl", p["name"] + ".stl"), global_scale=MM)
        ob = bpy.context.selected_objects[0]
        ob.name = p["name"]
        bm = bmesh.new()
        bm.from_mesh(ob.data)
        bmesh.ops.remove_doubles(bm, verts=bm.verts, dist=1e-6)
        bm.to_mesh(ob.data)
        bm.free()
        for poly in ob.data.polygons:
            poly.use_smooth = True
        try:
            ob.data.set_sharp_from_angle(angle=math.radians(28))
        except Exception:
            pass
        ob.data.materials.append(M.get(p["mat"], M["green"]))


def rays(M):
    """8x8 zones per sensor over 45 x 45 deg, 1.5 m: a thin glowing line to each hit and a dot on it."""
    sc = bpy.context.scene
    dg = bpy.context.evaluated_depsgraph_get()
    x, y, inward = TOF
    sensors = [(x * MM, y * MM, ZH * MM, -inward), (x * MM, -y * MM, ZH * MM, inward)]
    segs = []
    for sx, sy, sz, yaw in sensors:
        o = Vector((sx, sy, sz))
        for i in range(8):
            for j in range(8):
                az = math.radians(yaw + (i - 3.5) * 45 / 8)
                el = math.radians((j - 3.5) * 45 / 8)
                d = Vector((math.cos(el) * math.cos(az), math.cos(el) * math.sin(az), math.sin(el)))
                ok, loc, *_ = sc.ray_cast(dg, o + d * 0.03, d, distance=1.5)
                if ok:
                    segs.append((o + d * 0.012, loc + Vector((0, 0, 0.012 if loc.z < 0.002 else 0))))
    cu = bpy.data.curves.new("rays", "CURVE")
    cu.dimensions = "3D"
    cu.bevel_depth = 0.00016
    cu.bevel_resolution = 1
    for a, b in segs:
        sp = cu.splines.new("POLY")
        sp.points.add(1)
        sp.points[0].co = (*a, 1)
        sp.points[1].co = (*b, 1)
    ob = bpy.data.objects.new("rays", cu)
    sc.collection.objects.link(ob)
    cu.materials.append(M["ray"])
    ob.visible_shadow = False
    bpy.ops.mesh.primitive_uv_sphere_add(radius=0.0026, segments=12, ring_count=8)
    proto = bpy.context.object
    proto.data.materials.append(M["hit"])
    proto.visible_shadow = False
    for _, h in segs:
        d = proto.copy()
        d.location = h
        sc.collection.objects.link(d)
    bpy.data.objects.remove(proto)
    print(f"rays: {len(segs)} of 128 zones hit")


def camera(view):
    sc = bpy.context.scene
    az, el, dist, target, lens, fstop = VIEWS[view][:6]
    cd = bpy.data.cameras.new("cam")
    cam = bpy.data.objects.new("cam", cd)
    sc.collection.objects.link(cam)
    sc.camera = cam
    cd.lens, cd.sensor_width = lens, 36
    t = Vector(target) * MM
    a, e = math.radians(az), math.radians(el)
    cam.location = t + dist * Vector((math.cos(e) * math.cos(a), math.cos(e) * math.sin(a), math.sin(e)))
    cam.rotation_euler = (t - cam.location).to_track_quat("-Z", "Y").to_euler()
    cd.dof.use_dof = True
    cd.dof.focus_distance = (t - cam.location).length
    cd.dof.aperture_fstop = fstop
    cd.dof.aperture_blades = 7
    cd.clip_end = 500


def setup():
    sc = bpy.context.scene
    sc.render.engine = "CYCLES"
    sc.cycles.device = "CPU"
    sc.cycles.samples = SAMPLES
    sc.cycles.use_denoising = True
    sc.cycles.max_bounces = 10
    sc.cycles.use_adaptive_sampling = True
    sc.cycles.adaptive_threshold = 0.01
    sc.render.resolution_x, sc.render.resolution_y = (1600, 1000)
    sc.render.resolution_percentage = 50 if FAST else 100
    sc.render.image_settings.file_format = "PNG"
    try:
        sc.cycles_curves.shape = "RIBBONS"                     # flat strands: less memory than thick curves
    except Exception:
        pass
    sc.view_settings.view_transform = "AgX"
    sc.view_settings.look = "AgX - Medium High Contrast"
    sc.view_settings.exposure = 0.3 if HDRI else 0.0


def build(view):
    bpy.ops.wm.read_factory_settings(use_empty=True)
    setup()
    M = materials()
    world(VIEWS[view][6])
    lm = ground()
    if not (HDRI and os.path.exists(HDRI)):
        backdrop()
    if view == "rays":
        garden(M)
    mower(M, ["lid_"] if view == "open" else [])
    rays(M)                                                     # before the grass: the cast ignores it anyway
    lawn(lm, *VIEWS[view][7:9])
    camera(view)


if __name__ == "__main__":
    os.makedirs(os.path.join(OUT, "photos"), exist_ok=True)
    for v in VIEWS_ON:
        build(v)
        sc = bpy.context.scene
        sc.render.filepath = os.path.join(OUT, "photos", f"exo_{v}.png")
        bpy.ops.render.render(write_still=True)
        print("RENDERED", sc.render.filepath, flush=True)

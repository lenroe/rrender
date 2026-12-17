"""Render the scenes exported by the `validate_cycles` example with Cycles and compare with rrender.

    blender -b --python scripts/validate_cycles.py -- <out> [spp] [--cpu] [--reuse]
"""
import json
import sys
from pathlib import Path

import bpy
import numpy as np
from mathutils import Matrix, Vector


def setup_cycles(d, spp, cpu):
    scene = bpy.context.scene
    scene.render.engine = "CYCLES"
    c = scene.cycles
    if not cpu:
        prefs = bpy.context.preferences.addons["cycles"].preferences
        prefs.compute_device_type = "METAL"
        prefs.get_devices()
        for dev in prefs.devices:
            dev.use = True
        c.device = "GPU"
    c.samples = spp
    c.use_adaptive_sampling = False
    c.use_denoising = False
    c.max_bounces = d["max_bounces"]
    for k in ["diffuse_bounces", "glossy_bounces", "transmission_bounces", "volume_bounces", "transparent_max_bounces"]:
        setattr(c, k, d["max_bounces"])
    c.sample_clamp_direct = 0.0
    c.sample_clamp_indirect = 0.0
    c.blur_glossy = 0.0
    c.caustics_reflective = True
    c.caustics_refractive = True
    c.pixel_filter_type = "BOX"
    c.filter_width = 1.0
    c.seed = 1
    scene.render.resolution_x = d["width"]
    scene.render.resolution_y = d["height"]
    scene.render.resolution_percentage = 100
    scene.render.film_transparent = False
    scene.view_settings.view_transform = "Standard"
    scene.render.image_settings.file_format = "OPEN_EXR"
    scene.render.image_settings.color_depth = "32"
    scene.render.image_settings.color_mode = "RGBA"


def build(d, out, spp, cpu):
    bpy.ops.wm.read_factory_settings(use_empty=True)
    setup_cycles(d, spp, cpu)
    scene = bpy.context.scene
    world = bpy.data.worlds.new("world")
    world.use_nodes = True
    bg = world.node_tree.nodes["Background"]
    bg.inputs["Color"].default_value = (d["env"], d["env"], d["env"], 1.0)
    bg.inputs["Strength"].default_value = 1.0
    scene.world = world

    for i, o in enumerate(d["objects"]):
        bpy.ops.wm.obj_import(filepath=str(out / o["obj"]), forward_axis="Y", up_axis="Z")
        obj = bpy.context.selected_objects[0]
        mat = bpy.data.materials.new(f"m{i}")
        mat.use_nodes = True
        nodes, links = mat.node_tree.nodes, mat.node_tree.links
        output = nodes["Material Output"]
        if max(o["emission"]) > 0:
            nodes.remove(nodes["Principled BSDF"])
            em = nodes.new("ShaderNodeEmission")
            em.inputs["Color"].default_value = (*o["emission"], 1.0)
            em.inputs["Strength"].default_value = 1.0
            links.new(em.outputs[0], output.inputs["Surface"])
        else:
            p = nodes["Principled BSDF"]
            p.subsurface_method = "RANDOM_WALK"
            p.distribution = "GGX"
            if o["principled"].get("Anisotropic", 0) > 0:
                tangent = nodes.new("ShaderNodeTangent")
                tangent.direction_type = "UV_MAP"
                tangent.uv_map = obj.data.uv_layers[0].name
                links.new(tangent.outputs["Tangent"], p.inputs["Tangent"])
            for name, value in o["principled"].items():
                p.inputs[name].default_value = value
        obj.data.materials.clear()
        obj.data.materials.append(mat)

    cam_data = bpy.data.cameras.new("cam")
    cam_data.sensor_fit = "VERTICAL"
    cam_data.angle = d["vfov"]
    cam = bpy.data.objects.new("cam", cam_data)
    scene.collection.objects.link(cam)
    eye, target = Vector(d["eye"]), Vector(d["target"])
    f = (target - eye).normalized()
    r = f.cross(Vector((0, 1, 0))).normalized()
    u = r.cross(f)
    cam.matrix_world = Matrix(
        ((r.x, u.x, -f.x, eye.x), (r.y, u.y, -f.y, eye.y), (r.z, u.z, -f.z, eye.z), (0, 0, 0, 1))
    )
    scene.camera = cam


def luminance(img):
    return img[..., 0] * 0.2126 + img[..., 1] * 0.7152 + img[..., 2] * 0.0722


def display(img):
    return np.clip((img / (1.0 + img)) ** (1 / 2.2), 0, 1)


def save_png(path, rgb):
    h, w, _ = rgb.shape
    img = bpy.data.images.new("compare", w, h, float_buffer=False)
    rgba = np.concatenate([rgb, np.ones((h, w, 1))], axis=2)
    img.pixels.foreach_set(rgba[::-1].astype(np.float32).ravel())
    img.filepath_raw = str(path)
    img.file_format = "PNG"
    img.save()


def main():
    args = sys.argv[sys.argv.index("--") + 1 :] if "--" in sys.argv else []
    cpu = "--cpu" in args
    reuse = "--reuse" in args
    args = [a for a in args if not a.startswith("--")]
    out = Path(args[0] if args else "out/cycles").resolve()
    spp = int(args[1]) if len(args) > 1 else 1024
    for desc in sorted(out.glob("*.json")):
        name = desc.stem
        d = json.loads(desc.read_text())
        w, h = d["width"], d["height"]
        rr = np.fromfile(out / f"{name}_rrender.f32", dtype=np.float32).reshape(h, w, 4)[..., :3]
        ids = np.fromfile(out / f"{name}_ids.u32", dtype=np.uint32).reshape(h, w)
        exr = out / f"{name}_cycles.exr"
        if not (reuse and exr.exists()):
            build(d, out, spp, cpu)
            bpy.context.scene.render.filepath = str(exr)
            bpy.ops.render.render(write_still=True)
        img = bpy.data.images.load(str(exr))
        cy = np.array(img.pixels[:], dtype=np.float32).reshape(h, w, 4)[::-1, :, :3]

        print(f"== {name} ({spp} spp in Cycles)")
        print(f"   image mean: rrender {rr.mean():.4f}  Cycles {cy.mean():.4f}  ({rr.mean() / cy.mean() - 1:+.2%})")
        for i, o in enumerate(d["objects"]):
            if max(o["emission"]) > 0:
                continue
            mask = ids == i + 1
            inner = mask.copy()
            inner[1:-1, 1:-1] = mask[1:-1, 1:-1] & mask[:-2, 1:-1] & mask[2:, 1:-1] & mask[1:-1, :-2] & mask[1:-1, 2:]
            if inner.sum() == 0:
                continue
            a, b = rr[inner].mean(axis=0), cy[inner].mean(axis=0)
            la, lb = luminance(rr[inner]), luminance(cy[inner])
            rel = np.abs(la - lb).mean() / lb.mean()
            print(
                f"   object {i} ({inner.sum()} px): rrender {np.round(a, 4)}  Cycles {np.round(b, 4)}  "
                f"mean {la.mean() / lb.mean() - 1:+.2%}  mean |diff| {rel:.2%}"
            )
        diff = (luminance(rr) - luminance(cy)) / np.maximum(luminance(cy), 1e-3)
        heat = np.stack([np.clip(diff * 5, 0, 1), np.zeros_like(diff), np.clip(-diff * 5, 0, 1)], axis=2)
        save_png(out / f"{name}_compare.png", np.concatenate([display(rr), display(cy), heat], axis=1))


if __name__ == "__main__":
    main()

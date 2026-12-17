"""Time Cycles on the scene that the `throughput render` example wrote, and compare with rrender.

    cargo run --release -p rrender-scenes --features oidn,physics --example throughput -- render <out>
    blender -b --python scripts/bench_cycles.py -- <out> [OPTIX|CUDA|METAL]

Both render the same meshes, textures, poses, lights and camera, with the same bounces and samples per pixel,
without denoising, clamping or adaptive sampling. The means differ under a low sun, because rrender takes the light
that plastic reflects out of its diffuse layer for both directions and Cycles only for the view; with an IOR of 1 in
both scenes they agree to within 0.5%.
"""
import json
import statistics
import sys
import time
from pathlib import Path

import bpy
import numpy as np
from mathutils import Matrix, Vector

Z_UP = Matrix(((1, 0, 0, 0), (0, 0, -1, 0), (0, 1, 0, 0), (0, 0, 0, 1)))


def use_gpu(backend):
    prefs = bpy.context.preferences.addons["cycles"].preferences
    prefs.compute_device_type = backend
    prefs.get_devices()
    for device in prefs.devices:
        device.use = device.type == backend
    print("devices:", [d.name for d in prefs.devices if d.use], flush=True)


def settings(d):
    scene = bpy.context.scene
    scene.render.engine = "CYCLES"
    scene.render.use_persistent_data = True
    scene.render.use_compositing = False
    scene.render.use_sequencer = False
    scene.render.resolution_percentage = 100
    c = scene.cycles
    c.device = "GPU"
    c.use_adaptive_sampling = False
    c.use_denoising = False
    for name in ["max", "diffuse", "glossy", "transmission"]:
        setattr(c, f"{name}_bounces", d["bounces"])
    c.sample_clamp_direct = c.sample_clamp_indirect = c.blur_glossy = 0.0
    c.pixel_filter_type = "BOX"
    c.filter_width = 1.0
    scene.render.image_settings.file_format = "OPEN_EXR"
    scene.render.image_settings.color_depth = "32"


def principled(material, color=None):
    p = material.node_tree.nodes["Principled BSDF"]
    for name, value in {"Roughness": 0.5, "IOR": 1.5, "Metallic": 0.0, "Specular IOR Level": 0.5}.items():
        p.inputs[name].default_value = value
    if color is not None:
        p.inputs["Base Color"].default_value = (*color, 1.0)


def plane(size, at, material, flip=False):
    bpy.ops.mesh.primitive_plane_add(size=size, location=Z_UP @ Vector(at), rotation=(np.pi if flip else 0.0, 0.0, 0.0))
    bpy.context.object.data.materials.append(material)


def build(d):
    bpy.ops.wm.read_factory_settings(use_empty=True)
    for o in d["objects"]:
        bpy.ops.wm.obj_import(filepath=o["obj"], forward_axis="Y", up_axis="Z")
        obj = bpy.context.selected_objects[0]
        columns = np.array(o["pose"]).reshape(4, 3)
        pose = Matrix([[*columns[:, row]] for row in range(3)] + [[0, 0, 0, 1]])
        obj.matrix_world = Z_UP @ pose
        principled(obj.data.materials[0])
    for image in bpy.data.images:
        if image.size[0] > d["texture_size"]:
            image.scale(d["texture_size"], d["texture_size"])
    grey = bpy.data.materials.new("grey")
    grey.use_nodes = True
    principled(grey, (0.4, 0.4, 0.4))
    plane(6.0, (0, 0, 0), grey)
    glow = bpy.data.materials.new("glow")
    glow.use_nodes = True
    nodes, links = glow.node_tree.nodes, glow.node_tree.links
    emission = nodes.new("ShaderNodeEmission")
    emission.inputs["Strength"].default_value = d["lamp"]["radiance"]
    links.new(emission.outputs[0], nodes["Material Output"].inputs["Surface"])
    plane(d["lamp"]["size"], d["lamp"]["at"], glow, flip=True)

    world = bpy.data.worlds.new("sky")
    world.use_nodes = True
    nodes, links = world.node_tree.nodes, world.node_tree.links
    sky = nodes.new("ShaderNodeTexEnvironment")
    sky.image = bpy.data.images.load(d["sky"])
    turn = nodes.new("ShaderNodeMapping")
    turn.inputs["Rotation"].default_value = (0.0, 0.0, -np.pi / 2)
    coordinates = nodes.new("ShaderNodeTexCoord")
    links.new(coordinates.outputs["Generated"], turn.inputs["Vector"])
    links.new(turn.outputs["Vector"], sky.inputs["Vector"])
    links.new(sky.outputs["Color"], nodes["Background"].inputs["Color"])
    bpy.context.scene.world = world

    data = bpy.data.cameras.new("camera")
    data.sensor_fit = "VERTICAL"
    data.angle = d["vfov"]
    camera = bpy.data.objects.new("camera", data)
    bpy.context.scene.collection.objects.link(camera)
    eye, target = Z_UP @ Vector(d["eye"]), Z_UP @ Vector(d["target"])
    camera.matrix_world = Matrix.Translation(eye) @ (target - eye).to_track_quat("-Z", "Y").to_matrix().to_4x4()
    bpy.context.scene.camera = camera


def saved(path, width, height):
    bpy.data.images["Render Result"].save_render(str(path))
    image = bpy.data.images.load(str(path))
    pixels = np.array(image.pixels[:], dtype=np.float32).reshape(height, width, 4)[::-1, :, :3]
    bpy.data.images.remove(image)
    return pixels


def luminance(rgb):
    return rgb @ np.array([0.2126, 0.7152, 0.0722], dtype=np.float32)


def noise(a, b):
    a, b = luminance(a), luminance(b)
    return float(np.sqrt(np.mean((a - b) ** 2) / 2) / (0.5 * (a.mean() + b.mean())))


def main():
    args = sys.argv[sys.argv.index("--") + 1 :]
    out = Path(args[0]).resolve()
    d = json.loads((out / "scene.json").read_text())
    build(d)
    settings(d)
    use_gpu(args[1] if len(args) > 1 else "OPTIX")
    scene = bpy.context.scene
    for width, height in d["sizes"]:
        scene.render.resolution_x, scene.render.resolution_y = width, height
        for spp in d["samples"]:
            scene.cycles.samples = spp
            bpy.ops.render.render()
            times, images = [], []
            for seed in range(1, d["rounds"] + 1):
                scene.cycles.seed = seed
                start = time.perf_counter()
                bpy.ops.render.render()
                times.append(time.perf_counter() - start)
                if seed <= 2:
                    images.append(saved(out / f"cycles_{width}_{spp}_{seed}.exr", width, height))
            ours = [np.fromfile(out / f"rrender_{width}_{spp}_{s}.f32", dtype=np.float32).reshape(height, width, 3) for s in (1, 2)]
            brighter = luminance(ours[0]).mean() / luminance(images[0]).mean() - 1
            print(f"RESULT cycles {width} {height} {spp} {statistics.median(times):.6f}")
            print(f"NOISE {width} {height} {spp} rrender {noise(*ours):.5f} cycles {noise(*images):.5f} rrender/cycles mean {brighter:+.2%}", flush=True)


main()

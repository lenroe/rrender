import blenderproc as bproc

# SPDX-License-Identifier: GPL-3.0-only
"""Time BlenderProc on BOP scenes of the 21 YCB objects, to compare with rrender's `throughput dataset` example.

    blenderproc run scripts/bench_blenderproc.py <third_party> <out> [--scenes n] [--images n] [--spp n]

This follows BlenderProc's own examples/datasets/bop_challenge/main_ycbv_random.py: its room, lights, materials,
physics settings, cameras and BOP writer. It differs in three ways: the objects are loaded from third_party/ycb,
there are no distractors from other datasets, and the room textures come from third_party/polyhaven.
"""
import argparse
import time
from pathlib import Path

import bpy
import numpy as np

parser = argparse.ArgumentParser()
parser.add_argument("assets", type=Path)
parser.add_argument("out")
parser.add_argument("--scenes", type=int, default=8)
parser.add_argument("--images", type=int, default=25)
parser.add_argument("--spp", type=int, default=50)
parser.add_argument("--denoiser", default="INTEL", choices=["INTEL", "OPTIX"])
args = parser.parse_args()
np.random.seed(1)

start = time.perf_counter()
bproc.init()
bproc.renderer.set_denoiser(args.denoiser)

objects = []
for k, path in enumerate(sorted((args.assets / "ycb").glob("*/google_16k/textured.obj"))):
    obj = bproc.loader.load_obj(str(path), forward_axis="Y", up_axis="Z")[0]
    obj.set_cp("category_id", k + 1)
    obj.set_cp("bop_dataset_name", "ycbv")
    obj.set_shading_mode("auto")
    objects.append(obj)
for image in bpy.data.images:
    if image.size[0] > 1024:
        image.scale(1024, 1024)

focal = 320 / np.tan(np.radians(30))
bproc.camera.set_intrinsics_from_K_matrix([[focal, 0, 320], [0, focal, 240], [0, 0, 1]], 640, 480)

wall = {"scale": [2, 2, 1]}
room = [
    bproc.object.create_primitive("PLANE", **wall),
    bproc.object.create_primitive("PLANE", **wall, location=[0, -2, 2], rotation=[-1.570796, 0, 0]),
    bproc.object.create_primitive("PLANE", **wall, location=[0, 2, 2], rotation=[1.570796, 0, 0]),
    bproc.object.create_primitive("PLANE", **wall, location=[2, 0, 2], rotation=[0, -1.570796, 0]),
    bproc.object.create_primitive("PLANE", **wall, location=[-2, 0, 2], rotation=[0, 1.570796, 0]),
]
for plane in room:
    plane.enable_rigidbody(False, collision_shape="BOX", mass=1.0, friction=100.0, linear_damping=0.99, angular_damping=0.99)
ceiling = bproc.object.create_primitive("PLANE", scale=[3, 3, 1], location=[0, 0, 10])
ceiling_material = bproc.material.create("light_material")
lamp = bproc.types.Light()
lamp.set_energy(200)

textures = []
for path in sorted((args.assets / "polyhaven" / "textures").glob("*/diff.jpg")):
    textures.append(bproc.material.create_material_from_texture(str(path), path.parent.name))


def place(obj):
    low = np.random.uniform([-0.3, -0.3, 0.0], [-0.2, -0.2, 0.0])
    high = np.random.uniform([0.2, 0.2, 0.4], [0.3, 0.3, 0.6])
    obj.set_location(np.random.uniform(low, high))
    obj.set_rotation_euler(bproc.sampler.uniformSO3())


bproc.renderer.enable_depth_output(activate_antialiasing=False)
bproc.renderer.set_max_amount_of_samples(args.spp)
print(f"RESULT load {time.perf_counter() - start:.3f}", flush=True)

for s in range(args.scenes):
    start = time.perf_counter()
    for obj in objects:
        material = obj.get_materials()[0]
        material.set_principled_shader_value("Roughness", np.random.uniform(0, 1.0))
        material.set_principled_shader_value("Specular IOR Level", np.random.uniform(0, 1.0))
        obj.enable_rigidbody(True, mass=1.0, friction=100.0, linear_damping=0.99, angular_damping=0.99)
    ceiling_material.make_emissive(
        emission_strength=np.random.uniform(3, 6), emission_color=np.random.uniform([0.5, 0.5, 0.5, 1.0], [1.0, 1.0, 1.0, 1.0])
    )
    ceiling.replace_materials(ceiling_material)
    lamp.set_color(np.random.uniform([0.5, 0.5, 0.5], [1, 1, 1]))
    lamp.set_location(bproc.sampler.shell(center=[0, 0, 0], radius_min=1, radius_max=1.5, elevation_min=5, elevation_max=89))
    texture = np.random.choice(textures)
    for plane in room:
        plane.replace_materials(texture)

    bproc.object.sample_poses(objects_to_sample=objects, sample_pose_func=place, max_tries=1000)
    bproc.object.simulate_physics_and_fix_final_poses(
        min_simulation_time=3, max_simulation_time=10, check_object_interval=1, substeps_per_frame=20, solver_iters=25
    )
    tree = bproc.object.create_bvh_tree_multi_objects(objects)
    bproc.utility.reset_keyframes()
    views = 0
    while views < args.images:
        location = bproc.sampler.shell(center=[0, 0, 0], radius_min=0.61, radius_max=1.24, elevation_min=5, elevation_max=89)
        target = bproc.object.compute_poi(np.random.choice(objects, size=15, replace=False))
        rotation = bproc.camera.rotation_from_forward_vec(target - location, inplane_rot=np.random.uniform(-3.14159, 3.14159))
        pose = bproc.math.build_transformation_mat(location, rotation)
        if bproc.camera.perform_obstacle_in_view_check(pose, {"min": 0.3}, tree):
            bproc.camera.add_camera_pose(pose, frame=views)
            views += 1
    built = time.perf_counter()
    data = bproc.renderer.render()
    rendered = time.perf_counter()
    bproc.writer.write_bop(
        args.out,
        target_objects=objects,
        dataset="ycbv",
        depth_scale=0.1,
        depths=data["depth"],
        colors=data["colors"],
        color_file_format="JPEG",
        ignore_dist_thres=10,
    )
    written = time.perf_counter()
    print(
        f"RESULT scene {s} build {built - start:.3f} render {rendered - built:.3f} write {written - rendered:.3f} "
        f"count {args.images} objects {len(objects)}",
        flush=True,
    )
    for obj in objects:
        obj.disable_rigidbody()

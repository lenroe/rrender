# Using rrender

Run `scripts/setup.sh` first, as described in the [README](../README.md#quick-start).

## Commands

| Command | What it does |
|---|---|
| `cargo viewer [file ...] [--scene <name\|list>] [--count n] [--z-up] [--hdri path] [--view <mode>] [--sensor]` | Interactive preview of a glTF, OBJ or USD file, several OBJ files on a table, or a built-in scene |
| `cargo usd <file> [--out dir] [--frames a:b] [--step n] [--spp n] [--px WxH] [--camera n] [--still] [--info]` | Render a USD stage, or the frames of its animation |
| `cargo render [spp] [out] [scene] [WxH]` | Render one frame of a built-in scene, with depth and IDs; `cargo render list` lists the scenes |
| `cargo bop [scenes] [images] [spp] [out] [stages]` | Generate a BOP dataset; choose stages with e.g. `table:0.6,bin:0.4`. A run replaces `train_pbr/` and `models/` in `out` and leaves the rest |
| `cargo bop-models [dataset]` | Write the model files a dataset leaves out because they can be derived from others |
| `cargo bop-stats <name=dir> ... [--json out]` | Compare statistics across BOP datasets; the first is the reference |
| `cargo gallery <stage\|list> [tiles] [out] [spp] [seed]` | Render a grid of random variations of a stage |
| `cargo gallery all [out] [spp] [width]` | Render the image of all stages in the README |
| `cargo hero <demos\|parts> [out] [spp] [width]` | Render the demo and parts images in the README |
| `cargo objaverse-check [dir] [out]` | Run the quality checks on downloaded Objaverse objects |
| `cargo test-all` | Run every test |

For the procedural parts catalog:

| Command | What it does |
|---|---|
| `cargo sheet <kind\|family\|parts\|assemblies\|all\|list> [--review] [--tiles n] [--variant first] [--out path] [--spp n] [--px n] [--drop n]` | Render a contact sheet of catalog parts; `--review` shows each variant from four fixed views under fixed lighting |
| `cargo part-check <kind\|family\|parts\|assemblies\|all> [--variants n] [--json]` | Validate catalog kinds and print their dimensions |
| `cargo catalog [render\|html]` | Build the parts gallery in `out/catalog` |
| `scripts/publish-gallery.sh [dir] [remote]` | Replace the gallery on the `gh-pages` branch of `origin` with the one in `out/catalog` |

Every command prints its usage with `--help`, and exits with code 2 and its usage on an argument it cannot parse. Commands find `third_party/` from any directory inside the repository; `out/` is relative to the current directory.

Stages: `table`, `room_table`, `shelf`, `bin`, `cell`, `counter`, `line`, `stores`, `machine`, `workbench`, `datacenter`.

[AGENTS.md](../AGENTS.md) describes how to add a part and check it.

## Environment variables

| Variable | Effect |
|---|---|
| `RRENDER_TIMING=1` | Print where the time went |
| `RRENDER_RAY_QUERY=0` | Use the software BVH instead of hardware ray tracing |
| `RRENDER_BOP_MASKS=per_object` | Write BOP's per-object mask PNGs instead of the default compact masks, which the BOP toolkit cannot read |
| `RRENDER_BOP_SHARD=<n>` | Set how many scenes share a pool of models (default 1000) |
| `OIDN_DIR=<path>` | Use another OIDN install |

## Optional downloads

```sh
scripts/fetch-objaverse.py --sample 600                  # Objaverse objects; --all for every one
scripts/fetch-bop-sample.py ycbv ycbv_test_bop19.zip 200 # a real BOP sample to compare with `cargo bop-stats`
```

## Library

| Crate | Contents |
|---|---|
| `rrender-model` | Meshes, materials, articulation and glTF/OBJ/USD import, as plain data |
| `rrender` | The path tracer, ground-truth outputs, sensors and denoising |
| `rrender-industrial` | The procedural part and assembly catalog, and its modeling toolkit |
| `rrender-scenes` | Stages, randomization, physics, BOP export, asset libraries and the command-line tools |
| `rrender-viewer` | The interactive viewer |

Render a scene:

```rust
use rrender::{glam::*, *};
use rrender_model::{Material, Mesh};

let ctx = Context::headless()?;
let mut scene = Scene::new();
let mesh = scene.add_mesh(Mesh::uv_sphere(1.0, 64, 32))?;
let material = scene.add_material(Material::glass(1.5));
scene.add_instance(mesh, material, Affine3A::from_translation(Vec3::new(0.0, 0.0, -3.0)));
scene.set_environment(Environment::Hdri { image: HdrImage::load("sky.hdr")?.into(), intensity: 1.0, rotation: 0.0 });

let camera = Camera::from_intrinsics(800.0, 800.0, 320.0, 240.0, 640, 480);
let mut renderer = Renderer::new(&ctx);
let frame = renderer.render(&scene, &camera, &RenderSettings::final_quality().spp(256))?;
frame.save_exr("frame.exr")?;
```

Generate a catalog part:

```rust
use rrender_model::Rng;

let part = rrender_industrial::find("hex_bolt").unwrap().generate(&mut Rng::new(1));
let model = part.to_model();
```

## USD files

rrender reads `.usda`, `.usdc` and `.usdz` files with its own reader, without Pixar's library. Time samples play back, so a simulation recorded to USD renders frame by frame, for example from NVIDIA Newton's `ViewerUSD`:

```sh
python -m newton.examples cloth_hanging --viewer usd --output-path cloth.usd --num-frames 120
cargo usd cloth.usd --step 2 --spp 64     # writes out/usd/cloth/cloth_0000.png, ...
cargo viewer cloth.usd                    # plays it back, with a frame slider
```

| Supported | Details |
|---|---|
| Layers | Text, binary crate files and usdz packages; a package reads assets from inside itself only, and a reference to a `.usdz` loads its first layer |
| Composition | Sublayers and their time offsets, references, payloads, variant sets and inherits, in USD's strength order; reference cycles are dropped with a warning |
| Geometry | Meshes with normals, UVs and display colors; spheres, cubes, cylinders, capsules, cones and planes; point instancers, whose children are drawn only as instances |
| Animation | Time-sampled transforms, visibility, mesh points and instancer data, interpolated between samples |
| Shading | `UsdPreviewSurface` with textures, including packed roughness and metallic, display colors, and a constant-input fallback for OmniPBR |
| Cameras and lights | Cameras, distant, sphere and dome lights; rect, disk and cylinder lights are approximated |
| Units | `upAxis` and `metersPerUnit` are converted to Y up in metres |
| Limits | 4,000,000 composed prims and instances, 1024 prim levels, usda nesting of 256, and a decoded size of 64 × the file size + 512 MiB for crate files; past a limit, loading returns an error |

Not supported: skinned meshes (`UsdSkel`), subdivision surfaces (the control cage is rendered), MDL beyond OmniPBR's constant inputs, value clips, specializes, relocates, splines, and point instancers nested inside prototypes. When a file has no camera or lights, `cargo usd` frames the moving objects and uses a sky.

```rust
let stage = rrender_model::usd::load("cloth.usd")?;
let pose = stage.animation.pose(30.0, true); // transforms, visibility and changed meshes at time code 30
```

## Validation and benchmarks

`scripts/validate_mitsuba.py` and `scripts/validate_cycles.py` compare rendered images against Mitsuba 3 and Blender Cycles, on scenes exported by the `validate` and `validate_cycles` examples. Each script lists its arguments at the top.

The `throughput` example of `rrender-scenes` times rrender, and `scripts/bench_cycles.py` and `scripts/bench_blenderproc.py` time Blender Cycles and BlenderProc on the same objects.

## Sharing a dataset

Redistributing CC BY assets, including in an exported BOP dataset, requires attribution and a note of changes. `cargo bop` writes the credits for Objaverse objects to `models/objaverse_attribution.md`; you need to add attribution for YCB and Google Scanned Objects yourself.

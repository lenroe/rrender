# rrender

A fast, lean GPU path tracer in Rust, with tooling for generating synthetic training data at high throughput.

### [▶ Browse the parts gallery](https://lenroe.github.io/rrender/)

![Seven demo scenes rendered with depth of field](docs/demos.jpg)

> [!NOTE]
> This is a personal, exploratory project. I started it to learn about realistic rendering by building a renderer from scratch, and to probe what frontier coding agents can do on a project like this. It was built with heavy use of agents, mainly Claude Opus 5.5.

- **Renderer:** unbiased path tracing with a principled BSDF, subsurface scattering, thin films and procedural surface wear.
- **Platforms:** runs headless on Metal, Vulkan and DX12 through `wgpu`, with hardware ray tracing where available.
- **Ground truth:** depth, normals, albedo, instance IDs, amodal masks and simulated depth sensors.
- **Datasets:** randomized scenes with physics drops, written in [BOP format](https://bop.felk.cvut.cz/datasets/).
- **Objects:** YCB-Video, Google Scanned Objects, Objaverse, and a procedural catalog of industrial parts. It also reads OBJ, glTF and USD files, including USD animations.

## Quick start

You need a [Rust toolchain](https://rustup.rs) and Python 3. The setup script downloads several GB of assets into `third_party/`.

```sh
scripts/setup.sh
cargo viewer --scene dataset  # interactive randomized scene
cargo bop 5 10                # 5 scenes of 10 images each in out/bop
```

See [docs/usage.md](docs/usage.md) for all commands, the library and USD support.

## Procedural parts

`rrender-industrial` generates 475 kinds of part and 55 kinds of assembly from code, from screws and bearings to robots and server racks. Each kind has repeatable random variants, with materials, collision hulls, symmetries and joints.

[![Hundreds of procedural industrial parts on a table, with depth of field](docs/parts.jpg)](https://lenroe.github.io/rrender/)

**[▶ See every part in the gallery](https://lenroe.github.io/rrender/)**

## Datasets

Scenes are built on eleven stages, from an open table to a robot cell or a data hall.

![One rendered view of each dataset stage](docs/stages.jpg)

## Performance

**rrender generates over 20,000 fully annotated images per hour on a single GPU, 5 times faster than BlenderProc with GPU denoising and 12 times faster than its default settings.** At 1920×1080, it also traces samples 2.6 times faster than Blender Cycles with OptiX.

| | rrender | Alternative | Speedup |
|---|---|---|---|
| BOP dataset, per 640×480 image | **0.17 s** | 2.03 s, BlenderProc | **12×** |
| | | 0.91 s, BlenderProc with the OptiX denoiser | **5.4×** |
| 1920×1080 render, 1024 samples per pixel | **4.0 s** | 10.6 s, Blender Cycles with OptiX | **2.6×** |

Measured on an NVIDIA RTX 6000 Ada with the 21 YCB-Video objects. The dataset time covers physics, rendering, denoising, masks and writing, with each tool using its own similar scene recipe. Cycles gets less noise from each sample, so for the same noise the two renderers are about level.

## License

The code is available under either the [MIT](LICENSE-MIT) or [Apache 2.0](LICENSE-APACHE) license, with two exceptions: `scripts/bench_blenderproc.py` follows an example from [BlenderProc](https://github.com/DLR-RM/BlenderProc) and is GPL-3.0, and the table in `crates/rrender/src/gpu/sheen_ltc.rs` comes from [ltc-sheen](https://github.com/tizian/ltc-sheen) (Zeltner et al. 2022) and is Apache 2.0.

Downloaded assets are not part of this repository and have their own licenses: CC0 for Poly Haven and ambientCG, CC BY 4.0 for the [YCB Object and Model Set](https://www.ycbbenchmarks.com) (Calli et al.) and [Google Scanned Objects](https://research.google/blog/scanned-objects-by-google-research-a-dataset-of-3d-scanned-common-household-items/) (Downs et al. 2022), both of which appear in the images above, and CC0 or CC BY 4.0 per object for [Objaverse](https://objaverse.allenai.org). Sharing CC BY assets, including in an exported dataset, requires attribution.

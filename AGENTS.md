# Working in rrender

## Adding or changing a part

Parts live in `crates/rrender-industrial/src/families/<family>/`. A part is a sampled spec with a `build` method, listed as a `Kind` in its family's `KINDS`. A new family also needs a `pub mod` in `families/mod.rs` and an entry in `FAMILIES` in `lib.rs`. Assemblies work the same way, under `assemblies/`, with `ASSEMBLIES`.

Loop:

```sh
cargo part-check fork                                 # dimensions and problems; exit code 1 on a problem
cargo sheet fork --review --out out/sheet/before.png  # save this before editing
# edit
cargo part-check fork
cargo sheet fork --review --out out/sheet/after.png   # compare with before.png, and look at the views
```

Both take a kind, a family, `parts`, `assemblies` or `all`. `cargo sheet list` lists the kinds. `cargo part-check all` takes about two minutes; prefer one kind or family while iterating, and check more seeds of what you changed with `--variants 36`.

Variant numbers are shared. A problem in `fork #3` is rendered by `cargo sheet fork --review --variant 3 --tiles 1`.

Reading a review sheet:

- Each row is one variant, at ISO, FRONT, SIDE and TOP, with fixed lighting and exposure. Assemblies are shown complete.
- Identical part and arguments give a byte-identical image, so `cmp` proves an edit changed nothing. Review sheets use the software BVH for this, because hardware ray tracing is not repeatable to the bit.
- The same RNG draws give the same variant. Adding a draw during sampling changes that kind's variants, which is expected.
- Joints are posed at a random but repeatable position, so the printed bounds, taken at rest, can differ from what is drawn.
- Use plain `cargo sheet <target>` to see random lighting and partly assembled variants.

## Rules for parts

- Units are metres, Y is up. Use `metric::MM` for millimetres.
- All randomness comes from the `Rng` passed in.
- Model real sizes from the relevant standard or datasheet, and put them in the spec, so that a test can check them.
- Use the toolkit: `mesh`, `hole`, `vessel`, `sdf`, `detail`, `text`, `hull`, and `finish` for materials.
- Give every part collision hulls, and a `symmetry` when it has one.
- Limits: 2 mm to 2 m and 300,000 triangles for a part; 1 cm to 3 m and 2,000,000 distinct triangles for a complete assembly. `check.rs` holds the rest.
- Add dimension tests to `crates/rrender-industrial/tests/specs_<family>.rs`, or `assemblies_<group>.rs` for assemblies. `part-check` runs the general checks only.

## Code style

- Write almost no comments; prefer clear names.
- Rendering stays unbiased. No clamping or other shortcuts in the integrator. Only `RenderSettings::preview()` turns on the clamp and roughness regularization.
- Before finishing, run `cargo test-all` and `cargo clippy --workspace --all-targets --features rrender-scenes/physics`.

use std::path::PathBuf;

use glam::{Quat, Vec3};
use rrender_model::usd::{self, Package, UsdScene};

struct Dir(PathBuf);

impl Dir {
    fn new(name: &str) -> Dir {
        let dir = std::env::temp_dir().join(format!("rrender-usd-{name}-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        Dir(dir)
    }

    fn write(&self, name: &str, text: &str) -> PathBuf {
        let path = self.0.join(name);
        std::fs::create_dir_all(path.parent().unwrap()).unwrap();
        std::fs::write(&path, text).unwrap();
        path
    }

    fn load(&self, name: &str, text: &str) -> UsdScene {
        usd::load(self.write(name, text)).unwrap()
    }
}

impl Drop for Dir {
    fn drop(&mut self) {
        let _ = std::fs::remove_dir_all(&self.0);
    }
}

fn piece(scene: &UsdScene, name: &str) -> usize {
    scene.names.iter().position(|n| n == name).unwrap_or_else(|| panic!("no piece {name} in {:?}", scene.names))
}

fn close(a: Vec3, b: Vec3) -> bool {
    (a - b).abs().max_element() < 1e-4
}

const HEADER: &str = "#usda 1.0\n(\n    upAxis = \"Y\"\n    metersPerUnit = 1\n)\n";

#[test]
fn transform_ops_compose_in_order_with_pivots_and_resets() {
    let dir = Dir::new("ops");
    let scene = dir.load(
        "ops.usda",
        &format!(
            r#"{HEADER}
def Xform "parent" {{
    double3 xformOp:translate = (10, 0, 0)
    uniform token[] xformOpOrder = ["xformOp:translate"]

    def Cube "turned" {{
        double size = 1
        double3 xformOp:translate = (0, 1, 0)
        float xformOp:rotateZ = 90
        float3 xformOp:scale = (2, 2, 2)
        uniform token[] xformOpOrder = ["xformOp:translate", "xformOp:rotateZ", "xformOp:scale"]
    }}

    def Cube "pivoted" {{
        double size = 1
        double3 xformOp:translate:pivot = (1, 0, 0)
        float xformOp:rotateY = 180
        uniform token[] xformOpOrder = ["xformOp:translate:pivot", "xformOp:rotateY", "!invert!xformOp:translate:pivot"]
    }}

    def Cube "reset" {{
        double size = 1
        double3 xformOp:translate = (0, 0, 5)
        uniform token[] xformOpOrder = ["!resetXformStack!", "xformOp:translate"]
    }}
}}
"#
        ),
    );
    let pose = scene.animation.pose(0.0, false);
    let turned = pose.transforms[piece(&scene, "/parent/turned")];
    assert!(close(turned.transform_point3(Vec3::X), Vec3::new(10.0, 3.0, 0.0)), "{turned:?}");
    let pivoted = pose.transforms[piece(&scene, "/parent/pivoted")];
    assert!(close(pivoted.transform_point3(Vec3::ZERO), Vec3::new(12.0, 0.0, 0.0)), "{pivoted:?}");
    let reset = pose.transforms[piece(&scene, "/parent/reset")];
    assert!(close(reset.translation.into(), Vec3::new(0.0, 0.0, 5.0)));
}

#[test]
fn z_up_and_centimetres_become_y_up_metres() {
    let dir = Dir::new("units");
    let scene = dir.load(
        "units.usda",
        "#usda 1.0\n(\n    upAxis = \"Z\"\n    metersPerUnit = 0.01\n)\ndef Sphere \"ball\" {\n    double radius = 10\n    double3 xformOp:translate = (0, 0, 100)\n    uniform token[] xformOpOrder = [\"xformOp:translate\"]\n}\n",
    );
    let t = scene.animation.pose(0.0, false).transforms[0];
    assert!(close(t.translation.into(), Vec3::new(0.0, 1.0, 0.0)), "{t:?}");
    let b = scene.model.bounds();
    assert!(close(b.max - b.min, Vec3::splat(0.2)), "{b:?}");
}

#[test]
fn time_samples_interpolate_and_hold() {
    let dir = Dir::new("time");
    let scene = dir.load(
        "time.usda",
        &format!(
            r#"{HEADER}
def Cube "box" {{
    double3 xformOp:translate.timeSamples = {{ 0: (0, 0, 0), 10: (10, 0, 0) }}
    quatf xformOp:orient.timeSamples = {{ 0: (1, 0, 0, 0), 10: (0, 0, 1, 0) }}
    token visibility.timeSamples = {{ 0: "inherited", 6: "invisible" }}
    uniform token[] xformOpOrder = ["xformOp:translate", "xformOp:orient"]
}}
"#
        ),
    );
    let a = &scene.animation;
    assert!(a.is_animated());
    assert_eq!((a.start, a.end), (0.0, 10.0));
    let half = a.pose(5.0, false);
    assert!(close(half.transforms[0].translation.into(), Vec3::new(5.0, 0.0, 0.0)));
    let (_, rotation, _) = half.transforms[0].to_scale_rotation_translation();
    assert!(rotation.angle_between(Quat::from_rotation_y(std::f32::consts::FRAC_PI_2)) < 1e-3, "slerp halfway: {rotation:?}");
    assert!(half.visible[0]);
    assert!(!a.pose(7.0, false).visible[0], "tokens hold the earlier sample");
    assert!(close(a.pose(20.0, false).transforms[0].translation.into(), Vec3::new(10.0, 0.0, 0.0)), "clamped past the end");
}

#[test]
fn references_sublayers_variants_and_inherits_compose() {
    let dir = Dir::new("compose");
    dir.write(
        "asset.usda",
        "#usda 1.0\n(\n    defaultPrim = \"thing\"\n)\ndef Xform \"thing\" {\n    def Sphere \"ball\" {\n        double radius = 2\n        rel material:binding = </thing/Looks/red>\n    }\n    def Scope \"Looks\" {\n        def Material \"red\" {\n            token outputs:surface.connect = </thing/Looks/red/s.outputs:surface>\n            def Shader \"s\" {\n                uniform token info:id = \"UsdPreviewSurface\"\n                color3f inputs:diffuseColor = (1, 0, 0)\n                token outputs:surface\n            }\n        }\n    }\n}\n",
    );
    dir.write(
        "weak.usda",
        "#usda 1.0\ndef Xform \"world\" {\n    double3 xformOp:translate.timeSamples = { 0: (0, 0, 0), 10: (10, 0, 0) }\n    uniform token[] xformOpOrder = [\"xformOp:translate\"]\n}\n",
    );
    let scene = dir.load(
        "root.usda",
        r#"#usda 1.0
(
    upAxis = "Y"
    metersPerUnit = 1
    subLayers = [@weak.usda@ (offset = 10)]
)
class "Tall" {
    double height = 6
}
over "world" {
    def "copy" (
        prepend references = @asset.usda@
    ) {
        double3 xformOp:translate = (0, 3, 0)
        uniform token[] xformOpOrder = ["xformOp:translate"]
    }
    def Cylinder "pillar" (
        prepend inherits = </Tall>
        variants = { string size = "wide" }
        prepend variantSets = "size"
    ) {
        variantSet "size" = {
            "thin" {
                double radius = 0.1
            }
            "wide" {
                double radius = 2
            }
        }
    }
}
"#,
    );
    let ball = piece(&scene, "/world/copy/ball");
    let pose = scene.animation.pose(15.0, false);
    assert!(
        close(pose.transforms[ball].translation.into(), Vec3::new(5.0, 3.0, 0.0)),
        "sublayer offset shifts the samples: {:?}",
        pose.transforms[ball]
    );
    let mesh = &scene.model.pieces[ball].mesh;
    assert!(close(mesh.bounds().max, Vec3::splat(2.0)), "referenced radius");
    let material = &scene.model.materials[scene.model.pieces[ball].material];
    assert_eq!(material.base_color, Vec3::new(1.0, 0.0, 0.0), "binding mapped into the referencing namespace");
    let pillar = &scene.model.pieces[piece(&scene, "/world/pillar")].mesh.bounds();
    assert!(
        close(pillar.max - pillar.min, Vec3::new(4.0, 4.0, 6.0)),
        "variant radius and inherited height, along the default Z axis: {pillar:?}"
    );
}

#[test]
fn point_instancers_place_prototypes_per_instance() {
    let dir = Dir::new("instancer");
    let scene = dir.load(
        "points.usda",
        &format!(
            r#"{HEADER}
def PointInstancer "points" {{
    point3f[] positions.timeSamples = {{ 0: [(0, 0, 0), (1, 0, 0), (2, 0, 0)], 10: [(0, 1, 0), (1, 1, 0)] }}
    int[] protoIndices.timeSamples = {{ 0: [0, 1, 0], 10: [1, 1] }}
    quath[] orientations = [(1, 0, 0, 0), (0.70710677, 0, 0, 0.70710677), (1, 0, 0, 0)]
    float3[] scales = [(1, 1, 1), (2, 2, 2), (1, 1, 1)]
    rel prototypes = [</points/a>, </points/b>]
    def Cube "a" {{
        double size = 1
    }}
    def Xform "b" {{
        double3 xformOp:translate = (1, 0, 0)
        uniform token[] xformOpOrder = ["xformOp:translate"]
        def Sphere "s" {{
            double radius = 0.25
        }}
    }}
}}
"#
        ),
    );
    let at0 = scene.animation.pose(0.0, false);
    let shown: Vec<&str> = scene.names.iter().zip(&at0.visible).filter(|(_, v)| **v).map(|(n, _)| n.as_str()).collect();
    assert_eq!(shown, ["/points/a[0]", "/points/b/s[1]", "/points/a[2]"]);
    let s1 = at0.transforms[piece(&scene, "/points/b/s[1]")];
    assert!(close(s1.translation.into(), Vec3::new(1.0, 2.0, 0.0)), "prototype offset is scaled and turned: {s1:?}");
    let at10 = scene.animation.pose(10.0, false);
    let shown: Vec<&str> = scene.names.iter().zip(&at10.visible).filter(|(_, v)| **v).map(|(n, _)| n.as_str()).collect();
    assert_eq!(shown, ["/points/b/s[0]", "/points/b/s[1]"], "count and prototypes change over time");
}

#[test]
fn meshes_triangulate_split_face_varying_and_deform() {
    let dir = Dir::new("mesh");
    let scene = dir.load(
        "mesh.usda",
        &format!(
            r#"{HEADER}
def Mesh "quad" {{
    int[] faceVertexCounts = [4]
    int[] faceVertexIndices = [0, 1, 2, 3]
    point3f[] points.timeSamples = {{ 0: [(0, 0, 0), (1, 0, 0), (1, 1, 0), (0, 1, 0)], 2: [(0, 0, 0), (1, 0, 0), (1, 1, 2), (0, 1, 2)] }}
    texCoord2f[] primvars:st = [(0, 0), (1, 0)] (interpolation = "faceVarying")
    int[] primvars:st:indices = [0, 1, 1, 0]
}}
def Mesh "left" {{
    uniform token orientation = "leftHanded"
    int[] faceVertexCounts = [3]
    int[] faceVertexIndices = [0, 1, 2]
    point3f[] points = [(0, 0, 0), (1, 0, 0), (0, 1, 0)]
}}
def Mesh "left_with_normals" {{
    uniform token orientation = "leftHanded"
    int[] faceVertexCounts = [3]
    int[] faceVertexIndices = [0, 1, 2]
    point3f[] points = [(0, 0, 0), (1, 0, 0), (0, 1, 0)]
    normal3f[] normals = [(0, 0, -1), (0, 0, -1), (0, 0, -1)]
}}
"#
        ),
    );
    let quad = &scene.model.pieces[piece(&scene, "/quad")].mesh;
    assert_eq!(quad.indices.len(), 6);
    assert_eq!(quad.positions.len(), 4, "face-varying data gets a vertex per corner");
    assert_eq!(quad.uvs[2], glam::Vec2::new(1.0, 0.0), "indexed primvar");
    assert!(quad.normals[0].z > 0.99);
    let left = &scene.model.pieces[piece(&scene, "/left")].mesh;
    assert_eq!(left.indices, [0, 2, 1], "left-handed winding is flipped");
    assert!(left.normals[0].z < -0.99, "computed normals follow the flipped winding");
    let authored = &scene.model.pieces[piece(&scene, "/left_with_normals")].mesh;
    assert_eq!((authored.indices.clone(), authored.normals[0]), (vec![0, 2, 1], Vec3::NEG_Z), "authored normals are kept as written");
    assert!(scene.animation.has_deforming_meshes());
    let pose = scene.animation.pose(1.0, true);
    assert_eq!(pose.meshes.len(), 1);
    assert!((pose.meshes[0].1.positions[2].z - 1.0).abs() < 1e-5, "points interpolate");
}

#[test]
fn cameras_and_lights_come_through() {
    let dir = Dir::new("camera");
    let scene = dir.load(
        "camera.usda",
        &format!(
            r#"{HEADER}
def Camera "cam" {{
    float focalLength = 25
    float verticalAperture = 20
    float horizontalAperture = 40
    double3 xformOp:translate = (0, 0, 5)
    uniform token[] xformOpOrder = ["xformOp:translate"]
}}
def DistantLight "sun" {{
    float inputs:intensity = 3
    float inputs:exposure = 1
    float xformOp:rotateX = -90
    uniform token[] xformOpOrder = ["xformOp:rotateX"]
}}
def Cube "box" {{}}
"#
        ),
    );
    let camera = &scene.cameras[0].camera;
    assert!((camera.yfov - 2.0 * (0.4f32).atan()).abs() < 1e-5);
    assert_eq!(camera.aspect, Some(2.0));
    assert!(close(camera.pose.translation.into(), Vec3::new(0.0, 0.0, 5.0)));
    let sun = &scene.lights[0];
    assert!((sun.intensity - 6.0).abs() < 1e-5);
    assert!(close(sun.direction, Vec3::NEG_Y), "{:?}", sun.direction);
    assert!(scene.model.pieces[0].mesh.bounds().max.x == 1.0, "a cube without size has edge 2");
    assert!(!scene.animation.is_animated());
}

#[test]
fn hidden_and_inactive_prims_are_skipped() {
    let dir = Dir::new("hidden");
    let scene = dir.load(
        "hidden.usda",
        &format!(
            r#"{HEADER}
def Xform "gone" {{
    token visibility = "invisible"
    def Cube "a" {{}}
}}
def Cube "inactive" (active = false) {{}}
def Cube "guide" {{
    uniform token purpose = "guide"
}}
over "undefined" {{
    def Cube "b" {{}}
}}
def Cube "kept" {{}}
"#
        ),
    );
    assert_eq!(scene.names, ["/kept"]);
}

#[test]
fn payloads_and_textures_load_from_files_and_usdz_packages() {
    let fixtures = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("tests/fixtures/usd_scene");
    for file in ["textured.usda", "textured.usdz"] {
        let scene = usd::load(fixtures.join(file)).unwrap();
        assert_eq!(scene.names, ["/board/quad"], "{file}: the payload brings the mesh");
        assert!(scene.warnings.is_empty(), "{file}: {:?}", scene.warnings);
        let material = &scene.model.materials[scene.model.pieces[0].material];
        let color = material.base_color_texture.expect("diffuse texture");
        let texture = &scene.model.textures[color.0 as usize];
        assert_eq!((texture.width, texture.height), (4, 4), "{file}");
        let roughness = &scene.model.textures[material.metallic_roughness_texture.expect("roughness texture").0 as usize];
        assert_ne!(texture.data, roughness.data, "{file}: roughness comes from the green channel alone");
        assert_eq!(scene.model.pieces[0].mesh.uvs.len(), 4);
    }
}

fn fixture(name: &str) -> Vec<u8> {
    std::fs::read(PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("tests/fixtures/usd_scene").join(name)).unwrap()
}

#[test]
fn the_usdz_fixture_packages_the_loose_fixture_files() {
    let package = Package::open(fixture("textured.usdz")).unwrap();
    let names = ["textured.usda", "part.usda", "textures/checker.png"];
    assert_eq!(package.names().collect::<Vec<_>>(), names);
    for name in names {
        assert_eq!(package.get(name), Some(&fixture(name)[..]), "{name}");
    }
}

fn stored_zip(entries: &[(&str, &[u8])]) -> Vec<u8> {
    let mut zip = Vec::new();
    let mut directory = Vec::new();
    for (name, data) in entries {
        let mut fields = Vec::new();
        fields.extend([20u16, 0, 0, 0, 0].iter().flat_map(|v| v.to_le_bytes()));
        fields.extend([0, data.len() as u32, data.len() as u32].iter().flat_map(|v| v.to_le_bytes()));
        fields.extend([name.len() as u16, 0].iter().flat_map(|v| v.to_le_bytes()));
        directory.extend(0x0201_4b50u32.to_le_bytes());
        directory.extend(20u16.to_le_bytes());
        directory.extend(&fields);
        directory.extend([0u8; 10]);
        directory.extend((zip.len() as u32).to_le_bytes());
        directory.extend(name.as_bytes());
        zip.extend(0x0403_4b50u32.to_le_bytes());
        zip.extend(&fields);
        zip.extend(name.as_bytes());
        zip.extend(*data);
    }
    let directory_at = zip.len();
    zip.extend(&directory);
    zip.extend(0x0605_4b50u32.to_le_bytes());
    zip.extend([0u8; 4]);
    zip.extend([entries.len() as u16; 2].iter().flat_map(|v| v.to_le_bytes()));
    zip.extend((directory.len() as u32).to_le_bytes());
    zip.extend((directory_at as u32).to_le_bytes());
    zip.extend(0u16.to_le_bytes());
    zip
}

fn png(dir: &Dir, name: &str, width: u32, height: u32, colour: [u8; 4]) -> PathBuf {
    let path = dir.0.join(name);
    image::RgbaImage::from_pixel(width, height, image::Rgba(colour)).save(&path).unwrap();
    path
}

fn textured_ball(texture: &str, reference: &str) -> String {
    format!(
        r#"{HEADER}
def Sphere "ball" {{
    rel material:binding = </look>
}}
def Material "look" {{
    token outputs:surface.connect = </look/surface.outputs:surface>
    def Shader "surface" {{
        uniform token info:id = "UsdPreviewSurface"
        color3f inputs:diffuseColor.connect = </look/image.outputs:rgb>
        token outputs:surface
    }}
    def Shader "image" {{
        uniform token info:id = "UsdUVTexture"
        asset inputs:file = @{texture}@
        float3 outputs:rgb
    }}
}}
def "outside" (
    references = @{reference}@
) {{
}}
"#
    )
}

#[test]
fn a_package_reads_assets_from_inside_itself_only() {
    let dir = Dir::new("escape");
    let secret = png(&dir, "secret.png", 2, 2, [255, 0, 0, 255]);
    dir.write("outside.usda", "#usda 1.0\n(\n    defaultPrim = \"cube\"\n)\ndef Cube \"cube\" {}\n");
    let absolute = dir.0.join("outside.usda");
    let layers = [
        textured_ball("../secret.png", "../outside.usda"),
        textured_ball(secret.to_str().unwrap(), absolute.to_str().unwrap()),
        textured_ball("../pkg/../secret.png", "./../outside.usda"),
    ];
    for (k, layer) in layers.iter().enumerate() {
        let loose = dir.load(&format!("pkg/loose{k}.usda"), layer);
        assert_eq!(loose.names, ["/ball", "/outside"], "a loose layer reaches {k}");
        assert_eq!((loose.model.textures.len(), loose.warnings.len()), (1, 0), "{:?}", loose.warnings);

        let package = dir.0.join(format!("pkg/box{k}.usdz"));
        std::fs::write(&package, stored_zip(&[("root.usda", layer.as_bytes())])).unwrap();
        let packaged = usd::load(&package).unwrap();
        assert_eq!(packaged.names, ["/ball"], "a package does not reach {k}");
        assert!(packaged.model.textures.is_empty());
        assert!(packaged.warnings.iter().any(|w| w.contains("cannot load texture")), "{:?}", packaged.warnings);
        assert!(packaged.warnings.iter().any(|w| w.contains("/outside: cannot load")), "{:?}", packaged.warnings);
    }
}

#[test]
fn a_reference_to_a_package_loads_its_first_layer() {
    let dir = Dir::new("package-reference");
    std::fs::write(dir.0.join("board.usdz"), fixture("textured.usdz")).unwrap();
    let scene = dir.load("root.usda", &format!("{HEADER}def \"copy\" (\n    references = @board.usdz@\n) {{\n}}\n"));
    assert_eq!(scene.names, ["/copy/quad"]);
    assert!(scene.warnings.is_empty(), "{:?}", scene.warnings);
    let material = &scene.model.materials[scene.model.pieces[0].material];
    assert!(material.base_color_texture.is_some(), "the texture is read from inside the package");
}

#[test]
fn reference_cycles_are_dropped_with_a_warning() {
    let dir = Dir::new("cycle");
    let scene = dir.load(
        "cycle.usda",
        &format!("{HEADER}def Xform \"A\" {{\n    def Xform \"B\" (\n        references = </A>\n    ) {{\n        def Sphere \"ball\" {{}}\n    }}\n}}\n"),
    );
    assert_eq!(scene.names, ["/A/B/ball"]);
    assert!(scene.warnings.iter().any(|w| w.contains("cycle")), "{:?}", scene.warnings);
}

#[test]
fn prims_nested_too_deeply_are_an_error() {
    let dir = Dir::new("deep");
    let mut text = String::from(HEADER);
    for level in 0..1100 {
        text += &format!("def \"L{level}\" {{\n    def \"c\" (references = </L{}>) {{}}\n}}\n", level + 1);
    }
    text += "def Sphere \"L1100\" {}\n";
    let error = usd::load(dir.write("deep.usda", &text)).err().expect("too deep").to_string();
    assert!(error.contains("nest deeper than 1024 levels"), "{error}");
}

#[test]
fn hostile_values_do_not_crash_the_loader() {
    let dir = Dir::new("hostile");
    let faces = dir.load(
        "faces.usda",
        &format!(
            r#"{HEADER}
def Mesh "overflow" {{
    int[] faceVertexCounts = [9223372036854775807, 9223372036854775807, 5]
    int[] faceVertexIndices = [0, 1, 2]
    point3f[] points = [(0, 0, 0), (1, 0, 0), (0, 1, 0)]
}}
def Mesh "negative" {{
    int[] faceVertexCounts = [-3, 3]
    int[] faceVertexIndices = [0, 1, 2]
    point3f[] points = [(0, 0, 0), (1, 0, 0), (0, 1, 0)]
}}
def Sphere "ball" {{
    float18446744073709551615[] huge = [0]
    float0 none = 0
}}
"#
        ),
    );
    assert_eq!(faces.names, ["/negative", "/ball"]);
    assert_eq!(faces.warnings, ["/overflow: no triangles"]);

    let nan_times = format!(
        "{HEADER}def Sphere \"ball\" {{\n    double3 xformOp:translate.timeSamples = {{ nan : (0, 0, 0), nan : (1, 0, 0) }}\n    uniform token[] xformOpOrder = [\"xformOp:translate\"]\n}}\n"
    );
    let error = usd::load(dir.write("nan.usda", &nan_times)).err().expect("nan time").to_string();
    assert!(error.contains("finite times"), "{error}");

    let deep = format!("#usda 1.0\n(\n    x = {}\n", "[".repeat(200_000));
    let error = usd::load(dir.write("nested.usda", &deep)).err().expect("deep value").to_string();
    assert!(error.contains("nested too deeply"), "{error}");
}

#[test]
fn time_codes_that_are_not_finite_fall_back_to_the_samples() {
    let dir = Dir::new("codes");
    let scene = dir.load(
        "codes.usda",
        "#usda 1.0\n(\n    upAxis = \"Y\"\n    metersPerUnit = 1\n    startTimeCode = nan\n    endTimeCode = inf\n    timeCodesPerSecond = inf\n)\ndef Cube \"box\" {\n    double3 xformOp:translate.timeSamples = { 2: (0, 0, 0), 8: (6, 0, 0) }\n    uniform token[] xformOpOrder = [\"xformOp:translate\"]\n}\n",
    );
    let a = &scene.animation;
    assert_eq!((a.start, a.end, a.time_codes_per_second), (2.0, 8.0, 24.0));
    assert_eq!(a.frames().count(), 7);
}

#[test]
fn metallic_and_roughness_textures_share_one_texture() {
    let dir = Dir::new("metal");
    png(&dir, "orm.png", 2, 1, [10, 200, 50, 255]);
    png(&dir, "rough.png", 2, 2, [120, 0, 0, 255]);
    png(&dir, "metal.png", 4, 4, [0, 0, 0, 90]);
    let look = |name: &str, roughness: &str, metallic: &str| {
        format!(
            r#"
def Sphere "{name}" {{
    rel material:binding = </{name}_look>
}}
def Material "{name}_look" {{
    token outputs:surface.connect = </{name}_look/surface.outputs:surface>
    def Shader "surface" {{
        uniform token info:id = "UsdPreviewSurface"
        float inputs:roughness{roughness}
        float inputs:metallic{metallic}
        token outputs:surface
    }}
    def Shader "orm" {{
        uniform token info:id = "UsdUVTexture"
        asset inputs:file = @orm.png@
    }}
    def Shader "rough" {{
        uniform token info:id = "UsdUVTexture"
        asset inputs:file = @rough.png@
    }}
    def Shader "metal" {{
        uniform token info:id = "UsdUVTexture"
        asset inputs:file = @metal.png@
    }}
}}
"#
        )
    };
    let scene = dir.load(
        "metal.usda",
        &[
            HEADER.to_string(),
            look("packed", ".connect = </packed_look/orm.outputs:g>", ".connect = </packed_look/orm.outputs:b>"),
            look("split", ".connect = </split_look/rough.outputs:r>", ".connect = </split_look/metal.outputs:a>"),
            look("metal_only", " = 0.3", ".connect = </metal_only_look/metal.outputs:a>"),
            look("rough_only", ".connect = </rough_only_look/rough.outputs:r>", " = 0.7"),
            look("lost", ".connect = </lost_look/missing.outputs:r>", " = 0.7"),
        ]
        .concat(),
    );
    let material = |name: &str| &scene.model.materials[scene.model.pieces[piece(&scene, name)].material];
    let texture = |name: &str| {
        let texture = &scene.model.textures[material(name).metallic_roughness_texture.expect(name).0 as usize];
        (texture.width, texture.height, texture.data[..4].to_vec())
    };
    assert_eq!(texture("/packed"), (2, 1, vec![0, 200, 50, 255]), "roughness in green and metalness in blue");
    assert_eq!((material("/packed").roughness, material("/packed").metallic), (1.0, 1.0));
    assert_eq!(texture("/split"), (2, 2, vec![0, 120, 90, 255]), "the metalness is resized to the roughness");
    assert_eq!(texture("/metal_only"), (4, 4, vec![0, 255, 90, 255]));
    assert_eq!((material("/metal_only").roughness, material("/metal_only").metallic), (0.3, 1.0));
    assert_eq!(texture("/rough_only"), (2, 2, vec![0, 120, 255, 255]));
    assert_eq!((material("/rough_only").roughness, material("/rough_only").metallic), (1.0, 0.7));
    assert_eq!(material("/lost").metallic_roughness_texture, None);
}

#[test]
fn nearer_arcs_and_variants_are_stronger_than_inherited_references() {
    let dir = Dir::new("strength");
    let scene = dir.load(
        "strength.usda",
        &format!(
            r#"{HEADER}
class "Ref" {{
    def Cube "child" {{
        double size = 1
    }}
}}
def "Other" {{
    double size = 3
}}
class "Soft" {{
    double radius = 5
}}
def "Asset" {{
    def Sphere "ball" {{
    }}
}}
over "inheriting" (
    inherits = </Soft>
    references = </Asset/ball>
) {{
}}
def Xform "A" (
    variants = {{ string v = "x" }}
    prepend variantSets = "v"
) {{
    variantSet "v" = {{
        "x" {{
            over "child" {{
                double size = 4
            }}
        }}
    }}
    def "child" (
        references = </Ref/child>
    ) {{
    }}
}}
def Xform "B" (
    references = </Ref>
) {{
    over "child" (
        references = </Other>
    ) {{
    }}
}}
"#
        ),
    );
    let size = |name: &str| scene.model.pieces[piece(&scene, name)].mesh.bounds().max.x * 2.0;
    assert_eq!(size("/A/child"), 4.0, "a variant of the parent is stronger than the prim's own reference");
    assert_eq!(size("/B/child"), 3.0, "the prim's own reference is stronger than its parent's");
    assert_eq!(size("/inheriting"), 10.0, "inheriting a class does not make the prim one");
}

#[test]
fn prims_below_a_point_instancer_are_only_drawn_as_instances() {
    let dir = Dir::new("nested-prototypes");
    let scene = dir.load(
        "nested.usda",
        &format!(
            r#"{HEADER}
def PointInstancer "points" {{
    point3f[] positions = [(0, 0, 0), (1, 0, 0)]
    int[] protoIndices = [0, 0]
    int64[] invisibleIds.timeSamples = {{ 0: [], 5: [1] }}
    rel prototypes = </points/Prototypes/a>
    def Scope "Prototypes" {{
        def Cube "a" {{
            double size = 1
        }}
        def Cube "unused" {{
        }}
    }}
}}
"#
        ),
    );
    assert_eq!(scene.names, ["/points/Prototypes/a[0]", "/points/Prototypes/a[1]"]);
    assert!(scene.animation.is_animated(), "hiding instances over time is animation");
    assert_eq!(scene.animation.pose(5.0, false).visible, [true, false]);
}

#[test]
fn each_reference_keeps_its_own_time_offset() {
    let dir = Dir::new("offsets");
    dir.write(
        "anim.usda",
        "#usda 1.0\n(\n    defaultPrim = \"box\"\n)\ndef Cube \"box\" {\n    double3 xformOp:translate.timeSamples = { 0: (0, 0, 0), 10: (10, 0, 0) }\n    uniform token[] xformOpOrder = [\"xformOp:translate\"]\n}\n",
    );
    let scene = dir.load(
        "root.usda",
        &format!("{HEADER}def \"now\" (\n    references = @anim.usda@\n) {{\n}}\ndef \"later\" (\n    references = @anim.usda@ (offset = 10)\n) {{\n}}\n"),
    );
    let x = |time: f64, name: &str| scene.animation.pose(time, false).transforms[piece(&scene, name)].translation.x;
    assert_eq!((x(10.0, "/now"), x(10.0, "/later")), (10.0, 0.0));
    assert_eq!((x(15.0, "/now"), x(15.0, "/later")), (10.0, 5.0));
    assert_eq!(scene.animation.end, 20.0);
}

#[test]
fn relationship_edits_apply_across_references() {
    let dir = Dir::new("targets");
    dir.write(
        "asset.usda",
        "#usda 1.0\n(\n    defaultPrim = \"inst\"\n)\ndef PointInstancer \"inst\" {\n    point3f[] positions = [(0, 0, 0), (1, 0, 0), (2, 0, 0)]\n    int[] protoIndices = [0, 1, 2]\n    rel prototypes = [</inst/a>, </inst/dropped>]\n    def Cube \"a\" {}\n    def Sphere \"b\" {}\n    def Cone \"c\" {}\n    def Cube \"dropped\" {}\n}\n",
    );
    let scene = dir.load(
        "root.usda",
        &format!(
            "{HEADER}def \"copy\" (\n    references = @asset.usda@\n) {{\n    prepend rel prototypes = </copy/b>\n    append rel prototypes = </copy/c>\n    delete rel prototypes = </copy/dropped>\n}}\n"
        ),
    );
    assert_eq!(scene.names, ["/copy/b[0]", "/copy/a[1]", "/copy/c[2]"]);
}

#[test]
fn point_instancers_prefer_the_float_orientations() {
    let dir = Dir::new("orientations");
    let quarter_turn = "(0.70710677, 0, 0, 0.70710677)";
    let instancer = |name: &str, half: &str, float: &str| {
        format!(
            "def PointInstancer \"{name}\" {{\n    point3f[] positions = [(0, 0, 0)]\n    int[] protoIndices = [0]\n    quath[] orientations = [{half}]\n    quatf[] orientationsf = [{float}]\n    rel prototypes = </{name}/a>\n    def Cube \"a\" {{}}\n}}\n"
        )
    };
    let scene = dir.load(
        "orientations.usda",
        &[HEADER.to_string(), instancer("float", "(1, 0, 0, 0)", quarter_turn), instancer("half", quarter_turn, "")].concat(),
    );
    for name in ["/float/a[0]", "/half/a[0]"] {
        let turned = scene.animation.pose(0.0, false).transforms[piece(&scene, name)].transform_vector3(Vec3::X);
        assert!(close(turned, Vec3::Y), "{name}: {turned:?}");
    }
}

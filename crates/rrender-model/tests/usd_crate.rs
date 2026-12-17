use std::path::PathBuf;

use rrender_model::usd::{Package, Value, read_crate};

fn fixture(name: &str) -> Vec<u8> {
    let path = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("tests/fixtures/usd").join(name);
    std::fs::read(&path).unwrap_or_else(|e| panic!("{}: {e}", path.display()))
}

fn expected(name: &str) -> String {
    String::from_utf8(fixture(name)).unwrap()
}

fn assert_dump(file: &str, dump: &str) {
    let layer = read_crate(&fixture(file)).unwrap_or_else(|e| panic!("{file}: {e}"));
    let actual = layer.dump();
    let wanted = expected(dump);
    if actual != wanted {
        let line = actual.lines().zip(wanted.lines()).position(|(a, b)| a != b).unwrap_or(0);
        panic!(
            "{file} differs from {dump} at line {}:\n  read:     {}\n  expected: {}",
            line + 1,
            actual.lines().nth(line).unwrap_or(""),
            wanted.lines().nth(line).unwrap_or("")
        );
    }
}

const CRATE_FIXTURES: [&str; 6] = [
    "features_0.4.0.usdc",
    "features_0.5.0.usdc",
    "features_0.6.0.usdc",
    "features_0.7.0.usdc",
    "features_0.16.0.usdc",
    "extras_0.16.0.usdc",
];

#[test]
fn legacy_crate_versions_match_pxr() {
    for version in ["0.4.0", "0.5.0", "0.6.0", "0.7.0"] {
        assert_dump(&format!("features_{version}.usdc"), "features_legacy.dump");
    }
}

#[test]
fn current_crate_version_matches_pxr() {
    assert_dump("features_0.16.0.usdc", "features_0.16.0.dump");
}

#[test]
fn splines_array_edits_and_big_compressed_arrays_match_pxr() {
    assert_dump("extras_0.16.0.usdc", "extras_0.16.0.dump");
}

#[test]
fn decodes_values_into_the_shared_model() {
    let layer = read_crate(&fixture("features_0.16.0.usdc")).unwrap();
    let field = |path: &str, name: &str| layer.spec(path).unwrap_or_else(|| panic!("{path}")).field(name).cloned();
    assert_eq!(field("/World/Scalars.qf", "default"), Some(Value::Quat([-1.0, 2.0, 3.0, 0.25])));
    assert_eq!(field("/World/Scalars.u64_big", "default"), Some(Value::Int((1 << 40) + 3)));
    assert_eq!(field("/World/Scalars.uniform_token", "variability"), Some(Value::Token("uniform".into())));
    let Some(Value::Ints(ints)) = field("/World/Arrays.ints_runs", "default") else { panic!() };
    assert_eq!(ints, (0..300).map(|i| i / 3).collect::<Vec<i64>>());
    let Some(Value::Floats(floats)) = field("/World/Arrays.floats_lut", "default") else { panic!() };
    assert_eq!(floats.len(), 120);
    assert_eq!(floats[4], 0.25);
    let Some(Value::References(refs)) = field("/World/Composed", "references") else { panic!() };
    let refs = refs.explicit.unwrap();
    assert_eq!((refs[0].asset.as_str(), refs[0].prim.as_str(), refs[0].offset.offset, refs[0].offset.scale), ("./a.usd", "/A", 5.0, 0.5));
    assert!(layer.spec("/World/Variants{shape=ball}Geom_ball").is_some());
    let Some(Value::TimeSamples(samples)) = field("/World/Animated.weights", "timeSamples") else { panic!() };
    assert_eq!(samples.iter().map(|s| s.0).collect::<Vec<_>>(), vec![-1.0, 0.0, 10.0]);
    assert_eq!(samples[1].1, Value::Blocked);
}

#[test]
fn reads_a_usdz_package() {
    let package = Package::open(fixture("package.usdz")).unwrap();
    assert_eq!(package.names().collect::<Vec<_>>(), vec!["package_root.usdc", "parts/part.usda", "textures/texture.bin"]);
    assert_eq!(package.first_layer(), Some("package_root.usdc"));
    let texture: Vec<u8> = (0..4).flat_map(|_| 0..=255u8).collect();
    assert_eq!(package.get("textures/texture.bin"), Some(&texture[..]));
    assert!(package.get("parts/part.usda").unwrap().starts_with(b"#usda 1.0"));
    assert!(package.get("missing").is_none());
    let layer = read_crate(package.get("package_root.usdc").unwrap()).unwrap();
    assert_eq!(layer.dump(), expected("package.dump"));
}

fn stored_zip(name: &str, data: &[u8], method: u16) -> Vec<u8> {
    let mut zip = Vec::new();
    let header = |zip: &mut Vec<u8>, signature: u32| {
        zip.extend(signature.to_le_bytes());
        if signature == 0x0201_4b50 {
            zip.extend(20u16.to_le_bytes());
        }
        zip.extend(20u16.to_le_bytes());
        zip.extend(0u16.to_le_bytes());
        zip.extend(method.to_le_bytes());
        zip.extend([0u8; 8]);
        zip.extend((data.len() as u32).to_le_bytes());
        zip.extend((data.len() as u32).to_le_bytes());
        zip.extend((name.len() as u16).to_le_bytes());
        zip.extend(0u16.to_le_bytes());
    };
    header(&mut zip, 0x0403_4b50);
    zip.extend(name.as_bytes());
    zip.extend(data);
    let directory = zip.len();
    header(&mut zip, 0x0201_4b50);
    zip.extend([0u8; 14]);
    zip.extend(name.as_bytes());
    let directory_size = zip.len() - directory;
    zip.extend(0x0605_4b50u32.to_le_bytes());
    zip.extend([0u8; 4]);
    zip.extend(1u16.to_le_bytes());
    zip.extend(1u16.to_le_bytes());
    zip.extend((directory_size as u32).to_le_bytes());
    zip.extend((directory as u32).to_le_bytes());
    zip.extend(0u16.to_le_bytes());
    zip
}

#[test]
fn rejects_compressed_package_entries() {
    let stored = Package::open(stored_zip("a.usda", b"#usda 1.0\n", 0)).unwrap();
    assert_eq!(stored.get("a.usda"), Some(&b"#usda 1.0\n"[..]));
    let error = Package::open(stored_zip("a.usda", b"#usda 1.0\n", 8)).unwrap_err();
    assert!(error.to_string().contains("compressed"), "{error}");
    assert!(Package::open(b"not a zip at all, just some text".to_vec()).is_err());
}

#[test]
fn truncated_crate_files_are_errors() {
    for name in CRATE_FIXTURES {
        let bytes = fixture(name);
        let step = if name == "features_0.16.0.usdc" { 1 } else { 13 };
        for len in (0..bytes.len()).step_by(step) {
            assert!(read_crate(&bytes[..len]).is_err(), "{name} truncated to {len} bytes was accepted");
        }
    }
}

#[test]
fn corrupted_crate_files_do_not_panic() {
    let mut state = 0x2545_f491_4f6c_dd1du64;
    let mut next = move || {
        state ^= state << 13;
        state ^= state >> 7;
        state ^= state << 17;
        state
    };
    for name in CRATE_FIXTURES {
        let original = fixture(name);
        for _ in 0..1500 {
            let mut bytes = original.clone();
            for _ in 0..1 + next() % 4 {
                let at = (next() % bytes.len() as u64) as usize;
                bytes[at] = match next() % 3 {
                    0 => bytes[at] ^ (1 << (next() % 8)),
                    1 => 0xff,
                    _ => next() as u8,
                };
            }
            let _ = read_crate(&bytes).map(|layer| layer.dump());
        }
    }
}

#[test]
fn damaged_packages_do_not_panic() {
    let original = fixture("package.usdz");
    for len in 0..original.len() {
        let _ = Package::open(original[..len].to_vec());
    }
    for at in 0..original.len() {
        for value in [0x00, 0xff, original[at] ^ 0x10] {
            let mut bytes = original.clone();
            bytes[at] = value;
            if let Ok(package) = Package::open(bytes) {
                for name in package.names() {
                    let _ = package.get(name).map(read_crate);
                }
            }
        }
    }
}

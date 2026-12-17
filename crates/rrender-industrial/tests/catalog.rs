use rrender_industrial::check::{self, VARIANTS};
use rrender_industrial::{Kind, kinds};

#[test]
fn every_kind_passes_its_checks() {
    let all: Vec<&Kind> = kinds().collect();
    let problems = check::parallel_map(&all, |kind| {
        let variants: Vec<_> = (0..VARIANTS).map(|v| check::part_variant(kind, v)).collect();
        check::kind_problems(kind, &variants)
    });
    let problems = problems.concat();
    assert!(problems.is_empty(), "{}", problems.join("\n"));
}

#[test]
fn names_are_unique() {
    let mut seen = std::collections::HashSet::new();
    for kind in kinds() {
        assert!(seen.insert(kind.name), "{} twice", kind.name);
    }
}

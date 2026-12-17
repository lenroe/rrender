use rrender_industrial::assemblies::kinds;
use rrender_industrial::assembly::{Assembly, AssemblyKind};
use rrender_industrial::check::{self, ASSEMBLY_VARIANTS};
use rrender_model::Rng;

#[test]
fn every_assembly_kind_passes_its_checks() {
    let all: Vec<&AssemblyKind> = kinds().collect();
    let problems = check::parallel_map(&all, |kind| {
        let variants: Vec<_> = (0..ASSEMBLY_VARIANTS).map(|v| check::assembly_variant(kind, v)).collect();
        check::assembly_kind_problems(kind, &variants)
    });
    let problems = problems.concat();
    assert!(problems.is_empty(), "{}", problems.join("\n"));
}

#[test]
fn assembly_names_are_unique() {
    let mut names: Vec<&str> = kinds().map(|k| k.name).collect();
    names.sort_unstable();
    let before = names.len();
    names.dedup();
    assert_eq!(names.len(), before, "duplicate assembly kind names");
}

#[test]
fn nested_joints_follow_their_host_and_absent_links_go() {
    use glam::{Affine3A, Vec3};
    use rrender_industrial::{Joint, find};
    let mut rng = Rng::new(3);
    let hinge = find("hinge").unwrap().generate(&mut rng);
    let nut = find("hex_nut").unwrap().generate(&mut rng);
    let hinge_joints = hinge.articulation.joints.len();
    assert!(hinge_joints > 0);
    let mut a = Assembly::new("test_box", "Test box");
    let (h, n) = (a.part(hinge), a.part(nut));
    let lid = a.joint("lid", Joint::revolute("lid", 0, 0, Vec3::X, Vec3::new(0.0, 0.1, 0.0), 0.0..1.5));
    let base = a.place(n, Affine3A::IDENTITY, &[]);
    let on_lid = a.place_on(lid, h, Affine3A::from_translation(Vec3::new(0.0, 0.1, 0.05)), &[base]);
    a.validate().unwrap();

    let all = a.build(&a.complete());
    let part = &all.part;
    assert_eq!(part.articulation.joints.len(), 1 + hinge_joints);
    part.articulation.validate().unwrap();
    let member = all.members.iter().find(|m| m.member == on_lid).unwrap();
    assert_eq!(member.link, 1);
    assert!(part.articulation.joints[member.joints[0]].name.starts_with(&format!("m{on_lid}_")));
    let mut q = vec![0.0; part.articulation.joints.len()];
    q[0] = 1.0;
    let t = part.articulation.link_transforms(&q);
    let child = part.articulation.joints[member.joints[0]].child;
    assert!(t[child].abs_diff_eq(t[1], 1e-5), "the hinge's leaf follows the lid");
    assert!(!t[1].abs_diff_eq(Affine3A::IDENTITY, 1e-3));

    let mut present = vec![false; a.members.len()];
    present[base] = true;
    let some = a.build(&present);
    assert_eq!(some.part.articulation.links.len(), 1);
    assert!(some.part.articulation.joints.is_empty());
    assert!(!some.complete);
}

#[test]
fn inserted_sub_assemblies_share_parts_and_follow_their_host() {
    use glam::{Affine3A, Vec3};
    use rrender_industrial::{Joint, find};
    let nut = find("hex_nut").unwrap().generate(&mut Rng::new(1));
    let hinge = find("hinge").unwrap().generate(&mut Rng::new(2));
    let mut sub = Assembly::new("sub", "Sub");
    let (n, h) = (sub.part(nut.clone()), sub.part(hinge));
    let s0 = sub.place(n, Affine3A::IDENTITY, &[]);
    let flap = sub.joint("flap", Joint::revolute("flap", 0, 0, Vec3::Z, Vec3::ZERO, 0.0..1.0));
    sub.place_on(flap, h, Affine3A::from_translation(Vec3::X * 0.05), &[s0]);
    sub.validate().unwrap();

    let mut a = Assembly::new("host", "Host");
    let host_nut = a.part(nut);
    assert_eq!(a.part(find("hex_nut").unwrap().generate(&mut Rng::new(1))), host_nut, "an identical part is shared");
    let base = a.place(host_nut, Affine3A::IDENTITY, &[]);
    let lid = a.joint("lid", Joint::revolute("lid", 0, 0, Vec3::X, Vec3::Y * 0.1, 0.0..1.5));
    let on_lid = a.place_on(lid, host_nut, Affine3A::from_translation(Vec3::Y * 0.1), &[base]);
    let members = a.insert(sub, Affine3A::from_translation(Vec3::Y * 0.12), lid, &[on_lid]);
    a.validate().unwrap();
    assert_eq!(a.parts.len(), 2, "the sub-assembly's nut is the host's");
    assert_eq!(members.len(), 2);
    assert_eq!(a.members[members[0]].after, vec![on_lid]);
    assert_eq!(a.members[members[1]].after, vec![members[0]]);
    let flap = a.articulation.joints.iter().find(|j| j.name == "sub_flap").unwrap();
    assert_eq!(flap.parent, lid);
    assert!((flap.origin - Vec3::Y * 0.12).length() < 1e-6);
    let built = a.build(&a.complete());
    built.part.articulation.validate().unwrap();
}

#[test]
fn members_ride_on_other_members_links() {
    use glam::{Affine3A, Vec3};
    use rrender_industrial::find;
    let hinge = find("hinge").unwrap().generate(&mut Rng::new(4));
    let nut = find("hex_nut").unwrap().generate(&mut Rng::new(5));
    let mut a = Assembly::new("ride", "Ride");
    let (h, n) = (a.part(hinge), a.part(nut));
    let host = a.place(h, Affine3A::IDENTITY, &[]);
    let rider = a.place_on_member(host, 1, n, Affine3A::from_translation(Vec3::X * 0.03), &[host]);
    a.validate().unwrap();
    let built = a.build(&a.complete());
    let part = &built.part;
    let (hb, rb) = (&built.members[0], built.members.iter().find(|m| m.member == rider).unwrap());
    let leaf = part.articulation.joints[hb.joints[0]].child;
    assert_eq!(rb.link, leaf, "the nut rides on the leaf");
    assert!(part.pieces.iter().enumerate().filter(|(i, _)| rb.pieces.contains(i)).all(|(_, p)| p.link == leaf));
    let mut bad = a.clone();
    bad.members[rider].after.clear();
    assert!(bad.validate().is_err());
}

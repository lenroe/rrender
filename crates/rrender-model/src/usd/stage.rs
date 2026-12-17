use std::cell::RefCell;
use std::collections::{HashMap, HashSet};
use std::path::{Path, PathBuf};
use std::rc::Rc;
use std::sync::Arc;

use super::layer::{child, property, variant};
use super::{Layer, LayerOffset, ListOp, Package, Reference, Spec, SpecKind, Specifier, Value, read_crate, read_text};
use crate::{Error, Result};

const MAX_SUBLAYER_DEPTH: usize = 32;
const MAX_ARC_DEPTH: usize = 64;

#[derive(Clone)]
pub enum Location {
    File(PathBuf),
    Packaged { package: Arc<PackageFile>, entry: String },
}

impl Location {
    pub fn name(&self) -> String {
        match self {
            Location::File(path) => path.display().to_string(),
            Location::Packaged { package, entry } => format!("{}[{entry}]", package.path.display()),
        }
    }

    pub fn read(&self) -> Result<Vec<u8>> {
        match self {
            Location::File(path) => Ok(std::fs::read(path)?),
            Location::Packaged { package, entry } => package
                .package
                .get(entry)
                .map(<[u8]>::to_vec)
                .ok_or_else(|| Error::Usd(format!("{} has no entry {entry}", package.path.display()))),
        }
    }
}

pub struct PackageFile {
    path: PathBuf,
    package: Package,
}

struct LoadedLayer {
    layer: Layer,
    location: Location,
}

fn is_package(path: &Path) -> bool {
    path.extension().is_some_and(|e| e.eq_ignore_ascii_case("usdz"))
}

fn normalize(path: &Path) -> String {
    normalize_path(path).to_string_lossy().replace('\\', "/")
}

fn normalize_path(path: &Path) -> PathBuf {
    let mut out = PathBuf::new();
    for c in path.components() {
        match c {
            std::path::Component::CurDir => {}
            std::path::Component::ParentDir if out.file_name().is_some() => {
                out.pop();
            }
            other => out.push(other),
        }
    }
    out
}

fn parse_layer(bytes: &[u8], name: &str) -> Result<Layer> {
    let tag = |e: Error| match e {
        Error::Usd(m) => Error::Usd(format!("{name}: {m}")),
        e => e,
    };
    if bytes.starts_with(b"PXR-USDC") {
        read_crate(bytes).map_err(tag)
    } else if bytes.starts_with(b"PK\x03\x04") {
        Err(Error::Usd(format!("{name}: a .usdz package cannot be used as a layer here")))
    } else {
        let text = std::str::from_utf8(bytes).map_err(|_| Error::Usd(format!("{name}: neither usdc nor UTF-8 usda")))?;
        read_text(text).map_err(tag)
    }
}

fn dependencies(layer: &Layer) -> Vec<String> {
    let mut assets = Vec::new();
    for spec in layer.specs.values() {
        for field in ["references", "payload"] {
            if let Some(Value::References(op) | Value::Payloads(op)) = spec.field(field) {
                for list in [op.explicit.as_deref().unwrap_or(&[]), &op.added, &op.prepended, &op.appended] {
                    assets.extend(list.iter().map(|r| r.asset.clone()).filter(|a| !a.is_empty()));
                }
            }
        }
        if let Some(Value::Strings(sublayers)) = spec.field("subLayers") {
            assets.extend(sublayers.iter().cloned());
        }
    }
    assets.sort();
    assets.dedup();
    assets
}

#[derive(Clone, Debug)]
struct Mapping {
    from: String,
    to: String,
    internal: bool,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
enum ArcKind {
    Root,
    Inherit,
    Variant,
    Reference,
    Payload,
}

#[derive(Clone, Debug)]
struct Node {
    stack: usize,
    path: String,
    offset: LayerOffset,
    maps: Rc<Vec<Mapping>>,
    arc: ArcKind,
    parent: usize,
    direct: bool,
    empty: bool,
}

struct PrimIndex {
    nodes: Vec<Node>,
    ancestral: usize,
    sites: HashSet<(usize, String)>,
}

fn nests(a: &str, b: &str) -> bool {
    let (short, long) = if a.len() <= b.len() { (a, b) } else { (b, a) };
    long.strip_prefix(short).is_some_and(|rest| rest.is_empty() || rest.starts_with('/'))
}

impl PrimIndex {
    fn makes_cycle(&self, node: &Node) -> bool {
        let path = strip_variants(&node.path);
        let mut n = node.parent;
        loop {
            let ancestor = &self.nodes[n];
            if ancestor.stack == node.stack && nests(&strip_variants(&ancestor.path), &path) {
                return true;
            }
            if n == 0 {
                return false;
            }
            n = ancestor.parent;
        }
    }

    fn strongest_first(&self, keep: impl Fn(usize) -> bool) -> Vec<usize> {
        let mut children = vec![Vec::new(); self.nodes.len()];
        for (n, node) in self.nodes.iter().enumerate().skip(1).filter(|&(n, _)| keep(n)) {
            children[node.parent].push(n);
        }
        for siblings in &mut children {
            siblings.sort_by_key(|&n| (self.nodes[n].arc, n < self.ancestral, n));
            siblings.reverse();
        }
        let mut order = Vec::with_capacity(self.nodes.len());
        let mut pending = vec![0];
        while let Some(n) = pending.pop() {
            order.push(n);
            pending.extend(&children[n]);
        }
        order
    }
}

pub struct Stage {
    layers: Vec<LoadedLayer>,
    layer_of: HashMap<String, usize>,
    packages: RefCell<HashMap<PathBuf, Option<Arc<PackageFile>>>>,
    stacks: Vec<Vec<(usize, LayerOffset)>>,
    stack_of_layer: HashMap<usize, usize>,
    root_layer: usize,
    pub warnings: Vec<String>,
}

#[derive(Clone, Debug)]
pub struct Prim {
    pub path: String,
    nodes: Vec<Node>,
}

impl Prim {
    fn sites(&self) -> impl DoubleEndedIterator<Item = (usize, &Node)> {
        self.nodes.iter().enumerate().filter(|(_, node)| !node.empty)
    }

    fn inherits(&self, mut n: usize) -> bool {
        loop {
            let node = &self.nodes[n];
            if node.direct && node.arc == ArcKind::Inherit {
                return true;
            }
            if n == 0 {
                return false;
            }
            n = node.parent;
        }
    }
}

#[derive(Clone, Debug)]
pub struct Opinion<'a> {
    spec: &'a Spec,
    offset: LayerOffset,
    layer: usize,
}

impl Stage {
    pub fn open(path: impl AsRef<Path>) -> Result<Stage> {
        let path = path.as_ref();
        let mut stage = Stage {
            layers: Vec::new(),
            layer_of: HashMap::new(),
            packages: RefCell::new(HashMap::new()),
            stacks: Vec::new(),
            stack_of_layer: HashMap::new(),
            root_layer: 0,
            warnings: Vec::new(),
        };
        let location = if is_package(path) {
            let package = Arc::new(PackageFile { path: path.to_path_buf(), package: Package::open(std::fs::read(path)?)? });
            stage.packages.get_mut().insert(path.to_path_buf(), Some(package.clone()));
            Self::default_layer(package).ok_or_else(|| Error::Usd(format!("{}: no layer in the package", path.display())))?
        } else {
            Location::File(path.to_path_buf())
        };
        stage.root_layer = stage.load(&location)?;
        stage.load_dependencies();
        stage.stack(stage.root_layer);
        Ok(stage)
    }

    fn default_layer(package: Arc<PackageFile>) -> Option<Location> {
        let entry = package.package.first_layer()?.to_string();
        Some(Location::Packaged { package, entry })
    }

    fn package(&self, path: &Path) -> Option<Arc<PackageFile>> {
        let open = || Some(Arc::new(PackageFile { path: path.to_path_buf(), package: Package::open(std::fs::read(path).ok()?).ok()? }));
        self.packages.borrow_mut().entry(path.to_path_buf()).or_insert_with(open).clone()
    }

    pub fn resolve(&self, layer: usize, asset: &str) -> Option<Location> {
        let from = &self.layers[layer].location;
        if asset.is_empty() || asset.contains("://") {
            return None;
        }
        if let Some((outer, entry)) = asset.strip_suffix(']').and_then(|a| a.split_once('[')) {
            let Location::File(path) = Self::anchored(from, outer)? else { return None };
            return Some(Location::Packaged { package: self.package(&path)?, entry: entry.to_string() });
        }
        match Self::anchored(from, asset)? {
            Location::File(path) if is_package(&path) => Self::default_layer(self.package(&path)?),
            location => Some(location),
        }
    }

    fn anchored(from: &Location, asset: &str) -> Option<Location> {
        match from {
            Location::Packaged { package, entry } => {
                let beside = normalize(&Path::new(entry).parent().unwrap_or(Path::new("")).join(asset));
                let from_root = normalize(Path::new(asset));
                let entry = [beside, from_root].into_iter().find(|e| package.package.get(e).is_some())?;
                Some(Location::Packaged { package: package.clone(), entry })
            }
            Location::File(path) => {
                let asset = Path::new(asset);
                if asset.is_absolute() {
                    return Some(Location::File(asset.to_path_buf()));
                }
                Some(Location::File(normalize_path(&path.parent().unwrap_or(Path::new(".")).join(asset))))
            }
        }
    }

    fn load(&mut self, location: &Location) -> Result<usize> {
        let name = location.name();
        let layer = parse_layer(&location.read()?, &name)?;
        self.layers.push(LoadedLayer { layer, location: location.clone() });
        self.layer_of.insert(name, self.layers.len() - 1);
        Ok(self.layers.len() - 1)
    }

    fn load_dependencies(&mut self) {
        let mut pending = vec![self.root_layer];
        while let Some(index) = pending.pop() {
            for asset in dependencies(&self.layers[index].layer) {
                let Some(location) = self.resolve(index, &asset) else { continue };
                if self.layer_of.contains_key(&location.name()) {
                    continue;
                }
                match self.load(&location) {
                    Ok(loaded) => pending.push(loaded),
                    Err(e) => self.warnings.push(format!("{asset}: {e}")),
                }
            }
        }
    }

    fn stack(&mut self, layer: usize) -> usize {
        if let Some(&s) = self.stack_of_layer.get(&layer) {
            return s;
        }
        let mut members = Vec::new();
        self.collect_stack(layer, LayerOffset::default(), &mut members, 0);
        self.stacks.push(members);
        let s = self.stacks.len() - 1;
        self.stack_of_layer.insert(layer, s);
        s
    }

    fn collect_stack(&self, layer: usize, offset: LayerOffset, out: &mut Vec<(usize, LayerOffset)>, depth: usize) {
        if depth > MAX_SUBLAYER_DEPTH || out.iter().any(|&(l, _)| l == layer) {
            return;
        }
        out.push((layer, offset));
        let root = self.layers[layer].layer.root();
        let Some(Value::Strings(subs)) = root.and_then(|r| r.field("subLayers")) else { return };
        let offsets = match root.and_then(|r| r.field("subLayerOffsets")) {
            Some(Value::LayerOffsets(o)) => o.clone(),
            _ => Vec::new(),
        };
        for (k, asset) in subs.iter().enumerate() {
            let Some(sub) = self.resolve(layer, asset).and_then(|location| self.layer_of.get(&location.name()).copied()) else { continue };
            let inner = offsets.get(k).copied().unwrap_or_default();
            self.collect_stack(sub, inner.then(offset), out, depth + 1);
        }
    }

    pub fn metadata(&self, name: &str) -> Option<&Value> {
        let stack = self.stacks.first()?;
        stack.iter().find_map(|&(l, _)| self.layers[l].layer.metadata(name))
    }

    fn specs<'a>(&'a self, node: &'a Node, path: &'a str) -> impl Iterator<Item = Opinion<'a>> + 'a {
        self.stacks[node.stack].iter().filter_map(move |&(l, offset)| {
            self.layers[l].layer.spec(path).map(|spec| Opinion { spec, offset: offset.then(node.offset), layer: l })
        })
    }

    fn has_specs(&self, node: &Node) -> bool {
        self.specs(node, &node.path).next().is_some()
    }

    pub fn pseudo_root(&self) -> Prim {
        let root = Node {
            stack: self.stack_of_layer[&self.root_layer],
            path: "/".into(),
            offset: LayerOffset::default(),
            maps: Rc::new(Vec::new()),
            arc: ArcKind::Root,
            parent: 0,
            direct: false,
            empty: false,
        };
        Prim { path: "/".into(), nodes: vec![root] }
    }

    fn prim_opinions<'a>(&'a self, prim: &'a Prim) -> impl Iterator<Item = Opinion<'a>> + 'a {
        prim.sites().flat_map(move |(_, n)| self.specs(n, &n.path))
    }

    pub fn children(&mut self, prim: &Prim) -> Vec<Prim> {
        let mut seen = HashSet::new();
        let mut names: Vec<String> = Vec::new();
        for opinion in self.prim_opinions(prim) {
            for name in opinion.spec.names("primChildren") {
                if seen.insert(name.as_str()) {
                    names.push(name.clone());
                }
            }
        }
        names.into_iter().filter_map(|name| self.child(prim, &name)).collect()
    }

    pub fn child(&mut self, prim: &Prim, name: &str) -> Option<Prim> {
        let mut nodes: Vec<Node> = prim.nodes.iter().map(|n| Node { path: child(&n.path, name), direct: false, ..n.clone() }).collect();
        for node in &mut nodes {
            node.empty = node.empty || !self.has_specs(node);
        }
        if nodes.iter().all(|n| n.empty) {
            return None;
        }
        let sites = nodes.iter().filter(|n| !n.empty).map(|n| (n.stack, n.path.clone())).collect();
        let mut index = PrimIndex { ancestral: nodes.len(), nodes, sites };
        for n in 0..index.ancestral {
            self.add_arcs(&mut index, n, 0);
        }
        let mut n = 0;
        while n < index.nodes.len() {
            self.add_variants(&mut index, n);
            n += 1;
        }
        let mut used: Vec<bool> = index.nodes.iter().map(|n| !n.empty).collect();
        used[0] = true;
        for n in (1..index.nodes.len()).rev() {
            used[index.nodes[n].parent] |= used[n];
        }
        let order = index.strongest_first(|n| used[n]);
        let mut place = vec![0; index.nodes.len()];
        for (at, &n) in order.iter().enumerate() {
            place[n] = at;
        }
        let nodes = order.iter().map(|&n| Node { parent: place[index.nodes[n].parent], ..index.nodes[n].clone() }).collect();
        Some(Prim { path: child(&prim.path, name), nodes })
    }

    pub fn prim_at(&mut self, path: &str) -> Option<Prim> {
        let mut prim = self.pseudo_root();
        for name in path.split('/').filter(|s| !s.is_empty()) {
            prim = self.child(&prim, name)?;
        }
        Some(prim)
    }

    fn composed_list<T: Clone + PartialEq>(
        &self,
        node: &Node,
        field: &str,
        pick: impl Fn(&Value) -> Option<&ListOp<T>>,
    ) -> Vec<(T, usize)> {
        let opinions: Vec<Opinion> = self.specs(node, &node.path).collect();
        let mut items: Vec<T> = Vec::new();
        for o in opinions.iter().rev() {
            if let Some(op) = o.spec.field(field).and_then(&pick) {
                items = op.apply(&items);
            }
        }
        items
            .into_iter()
            .map(|item| {
                let layer = opinions
                    .iter()
                    .find(|o| o.spec.field(field).and_then(&pick).is_some_and(|op| op.items().contains(&item)))
                    .map_or(self.stacks[node.stack][0].0, |o| o.layer);
                (item, layer)
            })
            .collect()
    }

    fn add_arcs(&mut self, index: &mut PrimIndex, n: usize, depth: usize) {
        if index.nodes[n].empty {
            return;
        }
        let node = index.nodes[n].clone();
        let inherits = self.composed_list(&node, "inheritPaths", |v| if let Value::PathList(l) = v { Some(l) } else { None });
        for (class, _) in inherits {
            let mut maps = (*node.maps).clone();
            maps.push(Mapping { from: class.clone(), to: node.path.clone(), internal: true });
            let inherit = Node { path: class, maps: Rc::new(maps), arc: ArcKind::Inherit, parent: n, direct: true, ..node.clone() };
            self.add_arc(index, inherit, depth);
        }
        for (field, arc) in [("references", ArcKind::Reference), ("payload", ArcKind::Payload)] {
            let arcs = self.composed_list(&node, field, |v| if let Value::References(l) | Value::Payloads(l) = v { Some(l) } else { None });
            for (reference, layer) in arcs {
                if let Some(target) = self.reference_target(&node, &reference, layer) {
                    self.add_arc(index, Node { arc, parent: n, ..target }, depth);
                }
            }
        }
    }

    fn add_variants(&mut self, index: &mut PrimIndex, n: usize) {
        if index.nodes[n].empty {
            return;
        }
        let node = index.nodes[n].clone();
        let sets = self.composed_list(&node, "variantSetNames", |v| if let Value::StringList(l) = v { Some(l) } else { None });
        for (set, _) in sets {
            let Some(selection) = self.variant_selection(index, &set) else { continue };
            let path = variant(&node.path, &set, &selection);
            let mut selected = Node { path, arc: ArcKind::Variant, parent: n, direct: true, ..node.clone() };
            selected.empty = !self.has_specs(&selected);
            if index.sites.insert((selected.stack, selected.path.clone())) {
                index.nodes.push(selected);
                self.add_arcs(index, index.nodes.len() - 1, 0);
            }
        }
    }

    fn add_arc(&mut self, index: &mut PrimIndex, mut node: Node, depth: usize) {
        node.empty = !self.has_specs(&node);
        let from = &index.nodes[node.parent].path;
        if depth >= MAX_ARC_DEPTH {
            self.warnings.push(format!("{from}: composition arcs nest deeper than {MAX_ARC_DEPTH} levels"));
        } else if index.makes_cycle(&node) {
            self.warnings.push(format!("{from}: ignoring the arc to {}, which makes a cycle", node.path));
        } else if index.sites.insert((node.stack, node.path.clone())) {
            index.nodes.push(node);
            self.add_arcs(index, index.nodes.len() - 1, depth + 1);
        }
    }

    fn reference_target(&mut self, node: &Node, reference: &Reference, layer: usize) -> Option<Node> {
        let internal = reference.asset.is_empty();
        let (stack, target_layer) = if internal {
            (node.stack, self.stacks[node.stack][0].0)
        } else {
            let loaded = self.resolve(layer, &reference.asset).and_then(|location| self.layer_of.get(&location.name()).copied());
            let Some(target) = loaded else {
                self.warnings.push(format!("{}: cannot load {}", node.path, reference.asset));
                return None;
            };
            (self.stack(target), target)
        };
        let path = if reference.prim.is_empty() {
            match self.layers[target_layer].layer.metadata("defaultPrim").and_then(Value::as_str) {
                Some(p) if p.starts_with('/') => p.to_string(),
                Some(p) => format!("/{p}"),
                None => {
                    self.warnings.push(format!("{}: {} has no defaultPrim", node.path, reference.asset));
                    return None;
                }
            }
        } else {
            reference.prim.clone()
        };
        let mut maps = (*node.maps).clone();
        maps.push(Mapping { from: path.clone(), to: strip_variants(&node.path), internal });
        let offset = reference.offset.then(node.offset);
        Some(Node { stack, path, offset, maps: Rc::new(maps), arc: ArcKind::Reference, parent: 0, direct: true, empty: false })
    }

    fn variant_selection(&self, index: &PrimIndex, set: &str) -> Option<String> {
        let selected = |n: usize| {
            let node = &index.nodes[n];
            self.specs(node, &node.path).find_map(|o| match o.spec.field("variantSelection") {
                Some(Value::VariantSelection(pairs)) => pairs.iter().find(|(k, _)| k == set).map(|(_, v)| v.clone()),
                _ => None,
            })
        };
        let filled = |n: &usize| !index.nodes[*n].empty;
        index.strongest_first(|_| true).into_iter().filter(filled).find_map(selected).filter(|selection| !selection.is_empty())
    }

    pub fn prim_field<'a>(&'a self, prim: &'a Prim, name: &str) -> Option<&'a Value> {
        self.prim_opinions(prim).find_map(|o| o.spec.field(name))
    }

    pub fn type_name(&self, prim: &Prim) -> String {
        self.prim_opinions(prim)
            .find_map(|o| o.spec.field("typeName").and_then(Value::as_str).filter(|s| !s.is_empty()))
            .unwrap_or_default()
            .to_string()
    }

    pub fn is_defined(&self, prim: &Prim) -> bool {
        for (n, node) in prim.sites() {
            for opinion in self.specs(node, &node.path) {
                match opinion.spec.field("specifier") {
                    Some(Value::Specifier(Specifier::Def)) => return true,
                    Some(Value::Specifier(Specifier::Class)) if !prim.inherits(n) => return false,
                    _ => {}
                }
            }
        }
        prim.path == "/"
    }

    pub fn attribute<'a>(&'a self, prim: &'a Prim, name: &str) -> Attribute<'a> {
        let opinions = prim
            .sites()
            .flat_map(|(_, n)| {
                let path = property(&n.path, name);
                self.stacks[n.stack]
                    .iter()
                    .filter_map(|&(l, offset)| {
                        self.layers[l].layer.spec(&path).filter(|s| s.kind == SpecKind::Attribute).map(|spec| Opinion {
                            spec,
                            offset: offset.then(n.offset),
                            layer: l,
                        })
                    })
                    .collect::<Vec<_>>()
            })
            .collect();
        Attribute { opinions }
    }

    pub fn targets(&self, prim: &Prim, name: &str, field: &str) -> Vec<String> {
        let mut targets = Vec::new();
        for (_, node) in prim.sites().rev() {
            let path = property(&node.path, name);
            for &(layer, _) in self.stacks[node.stack].iter().rev() {
                if let Some(Value::PathList(op)) = self.layers[layer].layer.spec(&path).and_then(|spec| spec.field(field)) {
                    targets = op.filter_map(|target| map_path(node, target)).apply(&targets);
                }
            }
        }
        targets
    }
}

fn map_path(node: &Node, target: &str) -> Option<String> {
    let absolute = if target.starts_with('/') { target.to_string() } else { format!("{}/{}", strip_variants(&node.path), target) };
    let mut path = strip_variants(&absolute);
    for m in node.maps.iter().rev() {
        let from = strip_variants(&m.from);
        if let Some(rest) = path.strip_prefix(&from).filter(|r| r.is_empty() || r.starts_with(['/', '.'])) {
            path = format!("{}{rest}", m.to);
        } else if !m.internal {
            return None;
        }
    }
    Some(path)
}

fn strip_variants(path: &str) -> String {
    let mut out = String::with_capacity(path.len());
    let mut depth = 0;
    let mut after_variant = false;
    for c in path.chars() {
        match c {
            '{' => depth += 1,
            '}' => {
                depth -= 1;
                after_variant = true;
            }
            _ if depth > 0 => {}
            c => {
                if after_variant && c != '/' && c != '.' {
                    out.push('/');
                }
                after_variant = false;
                out.push(c);
            }
        }
    }
    out
}

pub type TrackKey = (usize, u64, u64);

pub struct Attribute<'a> {
    opinions: Vec<Opinion<'a>>,
}

impl<'a> Attribute<'a> {
    pub fn exists(&self) -> bool {
        !self.opinions.is_empty()
    }

    pub fn field(&self, name: &str) -> Option<&'a Value> {
        self.opinions.iter().find_map(|o| o.spec.field(name))
    }

    fn source(&self) -> Option<(&Opinion<'a>, Source<'a>)> {
        for o in &self.opinions {
            if let Some(Value::TimeSamples(s)) = o.spec.field("timeSamples")
                && !s.is_empty()
            {
                return Some((o, Source::Samples(s)));
            }
            if let Some(v) = o.spec.field("default") {
                return Some((o, Source::Default(v)));
            }
        }
        None
    }

    pub fn identity(&self) -> Option<TrackKey> {
        match self.source()? {
            (o, Source::Samples(s)) => Some((Arc::as_ptr(s) as usize, o.offset.offset.to_bits(), o.offset.scale.to_bits())),
            (_, Source::Default(v)) => Some((v as *const Value as usize, 0, 0)),
        }
    }

    pub fn get(&self, time: f64) -> Option<Value> {
        let (o, source) = self.source()?;
        let value = match source {
            Source::Default(v) => v.clone(),
            Source::Samples(samples) => {
                let local = (time - o.offset.offset) / o.offset.scale;
                sample(samples, local)
            }
        };
        (!matches!(value, Value::Blocked)).then_some(value)
    }

    pub fn get_default(&self) -> Option<Value> {
        self.get(f64::NAN)
    }

    pub fn track(&self) -> Option<Track> {
        match self.source()? {
            (o, Source::Samples(s)) => Some(Track::new(s.clone(), o.offset)),
            (_, Source::Default(v)) => Some(Track::constant(v.clone())),
        }
    }

    pub fn layer(&self) -> Option<usize> {
        self.source().map(|(o, _)| o.layer)
    }
}

enum Source<'a> {
    Samples(&'a Arc<Vec<(f64, Value)>>),
    Default(&'a Value),
}

fn sample(samples: &[(f64, Value)], time: f64) -> Value {
    if time.is_nan() || samples.len() == 1 || time <= samples[0].0 {
        return samples[0].1.clone();
    }
    let last = samples.len() - 1;
    if time >= samples[last].0 {
        return samples[last].1.clone();
    }
    let i = samples.partition_point(|(t, _)| *t <= time).clamp(1, last);
    let (t0, v0) = &samples[i - 1];
    let (t1, v1) = &samples[i];
    if *t0 == time {
        return v0.clone();
    }
    let u = (time - t0) / (t1 - t0);
    lerp(v0, v1, u).unwrap_or_else(|| v0.clone())
}

fn lerp(a: &Value, b: &Value, u: f64) -> Option<Value> {
    let mix = |x: f64, y: f64| x + (y - x) * u;
    let mix32 = |x: f32, y: f32| x + (y - x) * u as f32;
    Some(match (a, b) {
        (Value::Float(x), Value::Float(y)) => Value::Float(mix(*x, *y)),
        (Value::Vector(x), Value::Vector(y)) if x.len() == y.len() => Value::Vector(x.iter().zip(y).map(|(x, y)| mix(*x, *y)).collect()),
        (Value::Matrix(x), Value::Matrix(y)) if x.len() == y.len() => Value::Matrix(x.iter().zip(y).map(|(x, y)| mix(*x, *y)).collect()),
        (Value::Quat(x), Value::Quat(y)) => {
            let q =
                slerp([x[0] as f32, x[1] as f32, x[2] as f32, x[3] as f32], [y[0] as f32, y[1] as f32, y[2] as f32, y[3] as f32], u as f32);
            Value::Quat(q.map(f64::from))
        }
        (Value::Floats(x), Value::Floats(y)) if x.len() == y.len() => Value::Floats(x.iter().zip(y).map(|(x, y)| mix32(*x, *y)).collect()),
        (Value::Floats64(x), Value::Floats64(y)) if x.len() == y.len() => {
            Value::Floats64(x.iter().zip(y).map(|(x, y)| mix(*x, *y)).collect())
        }
        (Value::Vectors { width, data: x }, Value::Vectors { width: w2, data: y }) if width == w2 && x.len() == y.len() => {
            Value::Vectors { width: *width, data: x.iter().zip(y).map(|(x, y)| mix32(*x, *y)).collect() }
        }
        (Value::Quats(x), Value::Quats(y)) if x.len() == y.len() => {
            Value::Quats(x.iter().zip(y).map(|(x, y)| slerp(*x, *y, u as f32)).collect())
        }
        _ => return None,
    })
}

fn slerp(a: [f32; 4], b: [f32; 4], u: f32) -> [f32; 4] {
    let qa = glam::Quat::from_array(a);
    let qb = glam::Quat::from_array(b);
    let (la, lb) = (qa.length(), qb.length());
    if la == 0.0 || lb == 0.0 {
        return a;
    }
    qa.normalize().slerp(qb.normalize(), u).to_array()
}

#[derive(Clone, Debug, PartialEq)]
pub struct Track {
    samples: Arc<Vec<(f64, Value)>>,
    offset: LayerOffset,
    varying: bool,
}

impl Track {
    pub fn new(samples: Arc<Vec<(f64, Value)>>, offset: LayerOffset) -> Track {
        let varying = samples.len() > 1 && samples.windows(2).any(|w| w[0].1 != w[1].1);
        Track { samples, offset, varying }
    }

    pub fn constant(value: Value) -> Track {
        Track::new(Arc::new(vec![(0.0, value)]), LayerOffset::default())
    }

    pub fn at(&self, time: f64) -> Option<Value> {
        if self.samples.is_empty() {
            return None;
        }
        let v = sample(&self.samples, (time - self.offset.offset) / self.offset.scale);
        (!matches!(v, Value::Blocked)).then_some(v)
    }

    pub fn first(&self) -> Option<&Value> {
        self.samples.first().map(|s| &s.1).filter(|v| !matches!(v, Value::Blocked))
    }

    pub fn is_varying(&self) -> bool {
        self.varying
    }

    pub fn len(&self) -> usize {
        self.samples.len()
    }

    pub fn values(&self) -> impl Iterator<Item = &Value> + '_ {
        self.samples.iter().map(|s| &s.1)
    }

    pub fn times(&self) -> impl Iterator<Item = f64> + '_ {
        self.samples.iter().map(|s| self.offset.apply(s.0))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn samples_with_unordered_times_do_not_panic() {
        let samples = Arc::new(vec![(f64::NAN, Value::Float(1.0)), (f64::NAN, Value::Float(2.0)), (4.0, Value::Float(3.0))]);
        let track = Track::new(samples, LayerOffset::default());
        for time in [f64::NEG_INFINITY, 0.0, 4.0, 9.0, f64::INFINITY, f64::NAN] {
            assert!(track.at(time).is_some(), "{time}");
        }
    }

    #[test]
    fn a_packaged_location_names_its_package_and_entry() {
        let package = Arc::new(PackageFile {
            path: "dir/box.usdz".into(),
            package: Package::open(vec![0x50, 0x4b, 5, 6, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0]).unwrap(),
        });
        let location = Location::Packaged { package, entry: "textures/wood.png".into() };
        assert_eq!(location.name(), "dir/box.usdz[textures/wood.png]");
        assert!(location.read().is_err());
    }
}

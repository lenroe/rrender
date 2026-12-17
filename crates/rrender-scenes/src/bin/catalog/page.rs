use std::fmt::Write as _;
use std::path::Path;

use rrender_industrial::FAMILIES;
use rrender_industrial::assembly::Assembly;

use crate::{Drawn, Family, Source, families, joint_kind, joint_name, joint_text, joints_of, made_of};

pub struct Card {
    item: Source,
    variants: Vec<String>,
    detail: Detail,
}

enum Detail {
    Part {
        joints: String,
    },
    Assembly {
        members: usize,
        present: usize,
        parts: Vec<(usize, &'static str, String)>,
        kinds: Vec<(&'static str, usize)>,
        joints: String,
    },
}

impl Card {
    pub fn new(item: Source, drawn: &Drawn) -> Self {
        match drawn {
            Drawn::Part(parts) => {
                let Source::Part(k) = item else { unreachable!("parts are drawn of a part kind") };
                let (joints, share) = joints_of(k);
                Card {
                    item,
                    variants: parts.iter().map(|p| p.name.clone()).collect(),
                    detail: Detail::Part { joints: joint_text(&joints, share) },
                }
            }
            Drawn::Assembly { a, partial, other } => {
                let mut parts: Vec<(usize, &'static str, String)> = a.parts.iter().map(|p| (0, p.kind, p.name.clone())).collect();
                let mut order = Vec::new();
                for m in &a.members {
                    parts[m.part].0 += 1;
                    if !order.contains(&m.part) {
                        order.push(m.part);
                    }
                }
                Card {
                    item,
                    variants: vec![a.name.clone(), other.name.clone()],
                    detail: Detail::Assembly {
                        members: a.members.len(),
                        present: partial.iter().filter(|&&p| p).count(),
                        parts: order.iter().map(|&p| parts[p].clone()).collect(),
                        kinds: made_of(a),
                        joints: assembly_joints(a),
                    },
                }
            }
        }
    }
}

fn assembly_joints(a: &Assembly) -> String {
    let mut joints: Vec<(String, &'static str, usize)> = Vec::new();
    for j in &a.build(&a.complete()).part.articulation.joints {
        let name = match j.name.strip_prefix('m').and_then(|rest| rest.split_once('_')) {
            Some((n, rest)) if !n.is_empty() && n.bytes().all(|b| b.is_ascii_digit()) => rest,
            _ => j.name.as_str(),
        };
        let (name, kind) = (joint_name(name), joint_kind(j));
        match joints.iter_mut().find(|(n, k, _)| *n == name && *k == kind) {
            Some((_, _, count)) => *count += 1,
            None => joints.push((name, kind, 1)),
        }
    }
    if joints.is_empty() {
        return "rigid".into();
    }
    let list: Vec<String> = joints.iter().map(|(n, k, c)| if *c > 1 { format!("{c} × {n} ({k})") } else { format!("{n} ({k})") }).collect();
    list.join(", ")
}

fn escape(s: &str) -> String {
    s.replace('&', "&amp;").replace('<', "&lt;").replace('>', "&gt;").replace('"', "&quot;")
}

fn js_string(s: &str) -> String {
    let mut out = String::from("\"");
    for c in s.chars() {
        match c {
            '"' => out.push_str("\\\""),
            '\\' => out.push_str("\\\\"),
            '<' => out.push_str("\\u003c"),
            c if (c as u32) < 0x20 => {
                let _ = write!(out, "\\u{:04x}", c as u32);
            }
            c => out.push(c),
        }
    }
    out.push('"');
    out
}

fn family_of(kind: &str) -> Option<&'static str> {
    FAMILIES.iter().find(|(_, kinds)| kinds.iter().any(|k| k.name == kind)).map(|(f, _)| *f)
}

fn head(title: &str) -> String {
    format!(
        "<!doctype html>\n<html lang=\"en\"><head><meta charset=\"utf-8\"><meta name=\"viewport\" content=\"width=device-width, initial-scale=1\">\
         <title>{}</title><link rel=\"stylesheet\" href=\"catalog.css\"></head><body>\n",
        escape(title)
    )
}

const TAIL: &str = "<dialog id=\"lightbox\"><form method=\"dialog\"><button aria-label=\"Close\">×</button></form><img alt=\"\"><p></p></dialog>\n\
                    <script src=\"catalog.js\"></script>\n</body></html>\n";

pub fn write_index(out: &Path) -> std::io::Result<()> {
    std::fs::write(out.join("catalog.css"), CSS)?;
    std::fs::write(out.join("catalog.js"), JS)?;
    let families = families();
    let rendered = |f: &str| out.join(format!("{f}.html")).exists();
    let mut groups = String::new();
    let mut search = String::new();
    for (group, title, id) in [(false, "Parts", "parts"), (true, "Assemblies", "assemblies")] {
        let these: Vec<&Family> = families.iter().filter(|f| f.is_assembly() == group).collect();
        let kinds: usize = these.iter().map(|f| f.kinds.len()).sum();
        let _ = write!(
            groups,
            "<section class=\"group\" id=\"{id}\"><h2>{title} <span class=\"muted\">{kinds} kinds in {} families</span></h2><div class=\"families\">",
            these.len()
        );
        for f in these {
            let count = format!("{} kind{}", f.kinds.len(), if f.kinds.len() == 1 { "" } else { "s" });
            if rendered(f.name) {
                let _ = write!(
                    groups,
                    "<a class=\"family\" href=\"{name}.html\"><img src=\"{name}.jpg\" alt=\"\" loading=\"lazy\"><span><b>{name}</b> <em>{count}</em></span></a>",
                    name = f.name
                );
            } else {
                let _ = write!(
                    groups,
                    "<div class=\"family missing\"><div class=\"blank\">not rendered</div><span><b>{}</b> <em>{count}</em></span></div>",
                    f.name
                );
            }
            for k in &f.kinds {
                let _ = writeln!(
                    search,
                    "[{},{},{},{}],",
                    js_string(k.name()),
                    js_string(f.name),
                    js_string(k.description()),
                    rendered(f.name)
                );
            }
        }
        groups.push_str("</div></section>\n");
    }
    let count = |group: bool| families.iter().filter(|f| f.is_assembly() == group).map(|f| f.kinds.len()).sum::<usize>();
    let html = format!(
        "{head}<header class=\"top\"><div class=\"wrap\"><h1>Industrial parts catalog</h1>\
         <p class=\"lede\">{parts} kinds of procedural parts and {asm} kinds of assemblies built from them, rendered by rrender. \
         Pick a family, or search every kind by name or description.</p>\
         <input type=\"search\" id=\"search\" placeholder=\"Search kinds, e.g. hex nut, gear, robot\" autocomplete=\"off\" aria-label=\"Search kinds\">\
         <nav class=\"jump\">Jump to <a href=\"#parts\">parts</a> · <a href=\"#assemblies\">assemblies</a></nav></div></header>\n\
         <main class=\"wrap\"><section id=\"results\" hidden><h2 id=\"found\"></h2><ol class=\"results\"></ol></section>\n\
         <div id=\"groups\">{groups}</div></main>\n<script>const KINDS = [\n{search}];</script>\n{TAIL}",
        head = head("Industrial Parts Catalog"),
        parts = count(false),
        asm = count(true),
    );
    std::fs::write(out.join("index.html"), html)
}

pub fn write_family(out: &Path, family: &Family, cards: &[Card]) -> std::io::Result<()> {
    let families = families();
    let group: Vec<&Family> = families.iter().filter(|f| f.is_assembly() == family.is_assembly()).collect();
    let at = group.iter().position(|f| f.name == family.name).unwrap_or(0);
    let step = |i: usize, label: String| format!("<a href=\"{}.html\">{label}</a>", group[i].name);
    let prev = if at > 0 { step(at - 1, format!("← {}", group[at - 1].name)) } else { String::new() };
    let next = if at + 1 < group.len() { step(at + 1, format!("{} →", group[at + 1].name)) } else { String::new() };
    let (group_name, group_id) = if family.is_assembly() { ("Assemblies", "assemblies") } else { ("Parts", "parts") };
    let mut toc = String::new();
    let mut body = String::new();
    for card in cards {
        let name = card.item.name();
        let _ = write!(toc, "<li><a href=\"#{name}\">{name}</a></li>");
        let search = escape(&format!("{name} {}", card.item.description()).to_lowercase());
        match &card.detail {
            Detail::Part { joints } => {
                let variants: Vec<String> = card.variants.iter().map(|v| format!("<li>{}</li>", escape(v))).collect();
                let _ = writeln!(
                    body,
                    "<article class=\"card\" id=\"{name}\" data-search=\"{search}\">\
                     <img class=\"zoom\" src=\"kinds/{name}.jpg\" alt=\"Three variants of {name}\" loading=\"lazy\" data-caption=\"{caption}\">\
                     <div class=\"body\"><h3><a href=\"#{name}\">{name}</a></h3><p>{desc}</p><p class=\"meta\">Joints: {joints}</p>\
                     <ul class=\"variants\">{variants}</ul></div></article>",
                    desc = escape(card.item.description()),
                    caption = escape(&format!("{name}: {}", card.variants.join(" · "))),
                    joints = escape(joints),
                    variants = variants.join("")
                );
            }
            Detail::Assembly { members, present, parts, kinds, joints } => {
                let made: Vec<String> = kinds
                    .iter()
                    .map(|(kind, n)| match family_of(kind) {
                        Some(f) => format!("<a href=\"{f}.html#{kind}\">{kind}</a> ×{n}"),
                        None => format!("{kind} ×{n}"),
                    })
                    .collect();
                let mut bom = String::new();
                for (n, kind, part) in parts {
                    let _ = write!(bom, "<tr><td>{n}</td><td>{}<small>{kind}</small></td></tr>", escape(part));
                }
                let shown = escape(&card.variants[0]);
                let _ = writeln!(
                    body,
                    "<article class=\"card assembly\" id=\"{name}\" data-search=\"{search}\"><div class=\"views\">\
                     <figure><img class=\"zoom\" src=\"kinds/{name}.jpg\" alt=\"{name} complete and exploded\" loading=\"lazy\" \
                     data-caption=\"{name}, complete and exploded: {shown}\"><figcaption><span>Complete</span><span>Exploded</span></figcaption></figure>\
                     <figure><img class=\"zoom\" src=\"kinds/{name}-states.jpg\" alt=\"{name} partly assembled, and another variant\" loading=\"lazy\" \
                     data-caption=\"{name}, partly assembled ({present} of {members} members), and another variant: {other}\">\
                     <figcaption><span>Partly assembled: {present} of {members} members</span><span>Another variant</span></figcaption></figure></div>\
                     <div class=\"body\"><h3><a href=\"#{name}\">{name}</a></h3><p>{desc}</p><dl>\
                     <dt>Shown</dt><dd>{shown}</dd><dt>Other</dt><dd>{other}</dd>\
                     <dt>Members</dt><dd>{members} of {distinct} distinct parts</dd>\
                     <dt>Made of</dt><dd>{made}</dd><dt>Joints</dt><dd>{joints}</dd></dl>\
                     <details><summary>Bill of materials</summary><table><thead><tr><th>Qty</th><th>Part</th></tr></thead>\
                     <tbody>{bom}</tbody></table></details></div></article>",
                    desc = escape(card.item.description()),
                    other = escape(&card.variants[1]),
                    distinct = parts.len(),
                    made = made.join(", "),
                    joints = escape(joints),
                );
            }
        }
    }
    let about = if family.is_assembly() {
        "One of each kind, complete. Each card shows a variant complete next to its exploded view (every member moved \
         off where it mounts, from the same camera), the same variant partly assembled, and a second variant; \
         then what it is made of. Click an image to enlarge it."
    } else {
        "One of each kind side by side. Each card shows three variants with their designations and joints. \
         Click an image to enlarge it."
    };
    let n = family.kinds.len();
    let html = format!(
        "{head}<header class=\"bar\"><div class=\"wrap\"><nav class=\"crumbs\"><a href=\"index.html\">Catalog</a> › \
         <a href=\"index.html#{group_id}\">{group_name}</a> › <b>{name}</b></nav><nav class=\"step\">{prev}{next}</nav>\
         <input type=\"search\" id=\"filter\" placeholder=\"Filter {n} kinds\" autocomplete=\"off\" aria-label=\"Filter kinds\"></div></header>\n\
         <main class=\"wrap\"><section class=\"intro\"><img class=\"hero zoom\" src=\"{name}.jpg\" alt=\"The {name} family\" data-caption=\"{name}: {about_short}\">\
         <div><h1>{name} <span class=\"muted\">{n} kind{s}</span></h1><p class=\"muted\">{about}</p><ol class=\"toc\">{toc}</ol></div></section>\n\
         <div class=\"cards\">\n{body}</div><p id=\"none\" class=\"muted\" hidden>No kind matches.</p></main>\n{TAIL}",
        head = head(&format!("{} — Industrial Parts Catalog", family.name)),
        name = family.name,
        about_short = if family.is_assembly() { "one of each kind, complete" } else { "one of each kind" },
        s = if n == 1 { "" } else { "s" },
    );
    std::fs::write(out.join(format!("{}.html", family.name)), html)
}

const CSS: &str = r#":root { --bg: #f5f5f2; --fg: #1d1d1b; --muted: #66665f; --card: #ffffff; --line: #dcdcd5; --accent: #2f5d93; --chip: #ecece6; }
@media (prefers-color-scheme: dark) { :root { --bg: #141413; --fg: #ececea; --muted: #a3a39c; --card: #1e1e1c; --line: #34342f; --accent: #8fb4e0; --chip: #2a2a27; } }
* { box-sizing: border-box; }
[hidden] { display: none !important; }
html { color-scheme: light dark; }
body { margin: 0; background: var(--bg); color: var(--fg); font: 15px/1.5 system-ui, -apple-system, sans-serif; }
a { color: var(--accent); text-decoration: none; }
a:hover { text-decoration: underline; }
img { display: block; max-width: 100%; height: auto; }
.wrap { max-width: 1400px; margin: 0 auto; padding: 0 16px; }
.muted { color: var(--muted); font-weight: normal; }
h1, h2, h3 { overflow-wrap: anywhere; }
input[type=search] { font: inherit; color: var(--fg); background: var(--card); border: 1px solid var(--line); border-radius: 8px; padding: 8px 12px; width: 100%; max-width: 420px; }
input[type=search]:focus { outline: 2px solid var(--accent); outline-offset: 1px; }
.top { padding: 28px 0 12px; }
.top h1 { margin: 0 0 4px; font-size: 28px; }
.lede { margin: 0 0 14px; color: var(--muted); max-width: 70ch; }
.jump { margin-top: 10px; font-size: 14px; color: var(--muted); }
.group { padding-top: 22px; }
h2 { font-size: 21px; margin: 0 0 12px; }
.families { display: grid; grid-template-columns: repeat(auto-fill, minmax(min(100%, 220px), 1fr)); gap: 12px; }
.family { display: block; background: var(--card); border: 1px solid var(--line); border-radius: 10px; overflow: hidden; color: var(--fg); }
.family:hover { border-color: var(--accent); text-decoration: none; }
.family img, .family .blank { width: 100%; aspect-ratio: 18 / 11; object-fit: cover; }
.family .blank { display: grid; place-items: center; color: var(--muted); background: var(--chip); font-size: 13px; }
.family span { display: flex; justify-content: space-between; gap: 8px; padding: 8px 12px; }
.family em, .results em { color: var(--muted); font-style: normal; font-size: 13px; }
.missing { opacity: 0.7; }
.results { list-style: none; margin: 0; padding: 0; display: grid; gap: 8px; }
.results a { display: flex; gap: 12px; align-items: center; background: var(--card); border: 1px solid var(--line); border-radius: 8px; padding: 6px; color: var(--fg); }
.results a:hover { border-color: var(--accent); text-decoration: none; }
.results img { width: 96px; height: 96px; flex: none; object-fit: cover; object-position: left; border-radius: 6px; background: var(--chip); }
.results span { min-width: 0; overflow-wrap: anywhere; font-size: 14px; }
.results b { font-family: ui-monospace, Menlo, monospace; font-size: 13px; }
.bar { position: sticky; top: 0; z-index: 2; background: var(--bg); border-bottom: 1px solid var(--line); }
.bar .wrap { display: flex; flex-wrap: wrap; align-items: center; gap: 8px 16px; padding-top: 10px; padding-bottom: 10px; }
.crumbs { flex: 1 1 auto; min-width: 0; overflow-wrap: anywhere; }
.step { display: flex; gap: 12px; font-size: 14px; }
.bar input { flex: 1 1 220px; }
.intro { display: grid; grid-template-columns: minmax(0, 3fr) minmax(0, 2fr); gap: 20px; padding: 20px 0; align-items: start; }
.hero { width: 100%; border-radius: 10px; cursor: zoom-in; }
.intro h1 { margin: 0 0 6px; font-size: 26px; }
.intro p { margin: 0 0 12px; }
.toc { list-style: none; margin: 0; padding: 0; display: flex; flex-wrap: wrap; gap: 6px; }
.toc a { display: inline-block; padding: 2px 9px; border-radius: 999px; background: var(--chip); color: var(--fg); font: 12px ui-monospace, Menlo, monospace; overflow-wrap: anywhere; }
.toc a:hover { color: var(--accent); text-decoration: none; }
.cards { display: grid; grid-template-columns: repeat(auto-fill, minmax(min(100%, 440px), 1fr)); gap: 16px; padding-bottom: 64px; }
.card { background: var(--card); border: 1px solid var(--line); border-radius: 10px; overflow: hidden; scroll-margin-top: 72px; min-width: 0; }
.card:target { outline: 2px solid var(--accent); }
.card .zoom { width: 100%; cursor: zoom-in; background: var(--chip); }
.card .body { padding: 10px 14px 14px; min-width: 0; }
.card h3 { margin: 0; font: 600 15px ui-monospace, Menlo, monospace; }
.card h3 a { color: var(--fg); }
.card p { margin: 4px 0; }
.meta, .variants { color: var(--muted); font-size: 13px; }
.variants { margin: 6px 0 0; padding-left: 18px; font-size: 12px; overflow-wrap: anywhere; }
.assembly { grid-column: 1 / -1; display: grid; grid-template-columns: minmax(0, 3fr) minmax(0, 2fr); }
.views { display: grid; gap: 2px; align-content: start; }
.views figure { margin: 0; }
figcaption { display: grid; grid-template-columns: 1fr 1fr; font-size: 12px; color: var(--muted); }
figcaption span { padding: 3px 10px; }
dl { display: grid; grid-template-columns: max-content minmax(0, 1fr); gap: 4px 12px; margin: 10px 0; font-size: 13px; }
dt { color: var(--muted); }
dd { margin: 0; overflow-wrap: anywhere; }
details { font-size: 13px; }
summary { cursor: pointer; color: var(--accent); }
table { border-collapse: collapse; width: 100%; margin-top: 6px; }
td, th { text-align: left; padding: 3px 6px; border-top: 1px solid var(--line); vertical-align: top; overflow-wrap: anywhere; }
td:first-child, th:first-child { text-align: right; width: 3em; }
td small { display: block; color: var(--muted); font-family: ui-monospace, Menlo, monospace; }
dialog { border: none; border-radius: 10px; padding: 12px; max-width: min(96vw, 1800px); background: var(--card); color: var(--fg); }
dialog::backdrop { background: rgb(0 0 0 / 0.75); }
dialog img { max-width: 100%; max-height: 82vh; margin: 0 auto; cursor: zoom-out; }
dialog p { margin: 8px 4px 0; font-size: 13px; color: var(--muted); overflow-wrap: anywhere; }
dialog form { position: absolute; top: 6px; right: 6px; }
dialog button { font: 22px/1 system-ui, sans-serif; border: none; border-radius: 999px; width: 34px; height: 34px; background: var(--chip); color: var(--fg); cursor: pointer; }
@media (max-width: 900px) { .intro, .assembly { grid-template-columns: minmax(0, 1fr); } }
"#;

const JS: &str = r##"// The catalog's pages: enlarge images, filter a family's kinds, search every kind.
const lightbox = document.getElementById("lightbox");
document.addEventListener("click", (e) => {
  const img = e.target.closest("img.zoom");
  if (img) {
    lightbox.querySelector("img").src = img.src;
    lightbox.querySelector("p").textContent = img.dataset.caption || img.alt;
    lightbox.showModal();
  } else if (e.target.closest("dialog img")) {
    lightbox.close();
  }
});
lightbox.addEventListener("click", (e) => { if (e.target === lightbox) lightbox.close(); });

const terms = (s) => s.toLowerCase().split(/\s+/).filter(Boolean);
const filter = document.getElementById("filter");
if (filter) {
  filter.addEventListener("input", () => {
    const want = terms(filter.value);
    let shown = 0;
    for (const card of document.querySelectorAll(".card")) {
      const hit = want.every((t) => card.dataset.search.includes(t));
      card.hidden = !hit;
      shown += hit;
      const link = document.querySelector(`.toc a[href="#${card.id}"]`);
      if (link) link.parentElement.hidden = !hit;
    }
    document.getElementById("none").hidden = shown > 0;
  });
}

const search = document.getElementById("search");
if (search) {
  const results = document.getElementById("results");
  const list = results.querySelector("ol");
  const LIMIT = 120;
  const escape = (s) => s.replace(/[&<>"]/g, (c) => ({ "&": "&amp;", "<": "&lt;", ">": "&gt;", '"': "&quot;" })[c]);
  const run = () => {
    const want = terms(search.value);
    document.getElementById("groups").hidden = want.length > 0;
    results.hidden = want.length === 0;
    if (!want.length) return;
    const hits = KINDS.filter(([name, family, desc]) => {
      const text = `${name} ${name.replace(/_/g, " ")} ${family} ${desc}`.toLowerCase();
      return want.every((t) => text.includes(t));
    });
    document.getElementById("found").textContent =
      hits.length === 1 ? "1 kind" : `${hits.length} kinds` + (hits.length > LIMIT ? `, the first ${LIMIT} shown` : "");
    list.innerHTML = hits.slice(0, LIMIT).map(([name, family, desc, rendered]) => {
      const href = rendered ? `${family}.html#${name}` : "#";
      const img = rendered ? `<img src="kinds/${name}.jpg" alt="" loading="lazy">` : "";
      return `<li><a href="${href}">${img}<span><b>${escape(name)}</b> <em>${escape(family)}</em><br>${escape(desc)}</span></a></li>`;
    }).join("");
  };
  search.addEventListener("input", run);
  run();
}
"##;

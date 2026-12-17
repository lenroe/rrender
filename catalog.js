// The catalog's pages: enlarge images, filter a family's kinds, search every kind.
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

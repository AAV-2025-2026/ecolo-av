"use strict";
// The Tests tab's results (TODO 0.9 row 1; docs/designs/2026-12-21_results-website.md): every
// test run from the one store, through GET /api/results/*. Asked only when a results
// sub-tab opens or REFRESH is pressed: never polled. A worse number is a question ("?"),
// never a failure (scores, not gates). Uses the page's own $ and esc.
(() => {
  // Each sub-tab: its tools, and what it says first.
  const GROUPS = {
    scores: {tools: ["nightly", "ladder"], says: "The nightly drives and the ladder's rungs, run after run. A filled dot passed, a hollow one did not."},
    perception: {tools: ["perception"], says: "What perception found, kept and named, against the simulator's truth, run after run."},
    safety: {tools: ["hard-stop", "sim-check"], says: "The hard stop and sim-check's checks, run after run (1 = passed)."},
    carfits: {tools: ["run-all"], says: "RUN ALL on a virtual car with hidden numbers: hidden against found, run after run."},
    performance: {tools: ["profile", "benchmark", "latency"], says: "Run everything on this computer; when a number moves, ask why. CPU by program, the benchmarks package ▸ file ▸ function, the latency chain."},
  };
  const FLAG = {worse: ["?", "#c0392b", "worse than its last runs: why?"], better: ["✓", "#2e8b57", "better than its last runs"], moved: ["~", "#b8860b", "moved"]};
  const box = $("tg-results");
  let open = null, tests = null;

  const get = path => fetch("/api/results/" + path).then(r => r.ok ? r.json() : r.json().then(j => Promise.reject(j.error || r.status)));
  const q = o => Object.entries(o).map(([k, v]) => k + "=" + encodeURIComponent(v)).join("&");
  const num = (v, unit) => {
    if (v == null) return "-";
    if (unit === "ns") return v >= 1e6 ? (v / 1e6).toFixed(2) + " ms" : v >= 1e3 ? (v / 1e3).toFixed(1) + " µs" : v.toFixed(0) + " ns";
    const a = Math.abs(v);
    return (a >= 100 ? v.toFixed(0) : a >= 1 ? v.toFixed(2) : v.toPrecision(2)) + (unit && unit !== "share" ? " " + unit : "");
  };
  const flag = f => FLAG[f] ? `<b title="${FLAG[f][2]}" style="color:${FLAG[f][1]}">${FLAG[f][0]}</b>` : "";
  const day = t => String(t || "").slice(0, 16).replace("T", " ");

  // One number over time: a line, a dot a run (hollow: changes not committed or not passed),
  // a flagged dot in its colour; the commit under the pointer.
  function line(points, unit) {
    if (!points.length) return `<p class="note">No runs with this number.</p>`;
    const w = 420, h = 90, pad = 6, vs = points.map(p => p.value);
    const lo = Math.min(...vs), hi = Math.max(...vs), span = hi - lo || 1;
    const x = i => pad + (points.length < 2 ? (w - 2 * pad) / 2 : i * (w - 2 * pad) / (points.length - 1));
    const y = v => h - pad - (v - lo) / span * (h - 2 * pad);
    const path = points.map((p, i) => (i ? "L" : "M") + x(i).toFixed(1) + "," + y(p.value).toFixed(1)).join("");
    const dots = points.map((p, i) => {
      const c = (FLAG[p.flag] || [, "#333"])[1];
      return `<circle cx="${x(i).toFixed(1)}" cy="${y(p.value).toFixed(1)}" r="3.5" fill="${p.dirty ? "white" : c}" stroke="${c}"><title>${esc(day(p.time))} ${esc(p.commit)}${p.dirty ? "+" : ""}: ${esc(num(p.value, unit))}</title></circle>`;
    }).join("");
    return `<svg viewBox="0 0 ${w} ${h}" width="${w}" height="${h}" role="img" aria-label="history"><path d="${path}" fill="none" stroke="#999"/>${dots}</svg>
      <small>${esc(num(lo, unit))} to ${esc(num(hi, unit))}, ${points.length} runs; last ${esc(num(vs[vs.length - 1], unit))} ${flag(points[points.length - 1].flag)}</small>`;
  }

  // A number's history, asked when its row opens (<details>), once.
  function lazy(row, name, unit) {
    return `<details data-of='${esc(JSON.stringify({tool: row.tool, test: row.test, machine: row.machine, name}))}' data-unit="${esc(unit || "")}"><summary>${esc(name)}</summary><div>…</div></details>`;
  }
  box.addEventListener("toggle", e => {
    const d = e.target;
    if (!d.open || !d.dataset.of || d.dataset.got) return;
    d.dataset.got = "1";
    get("series?" + q(JSON.parse(d.dataset.of)))
      .then(j => { d.lastElementChild.innerHTML = line(j.points, d.dataset.unit); })
      .catch(why => { d.lastElementChild.textContent = "Not read: " + why; });
  }, true);

  // A test's card: its runs, its last run, each number to open.
  function card(row) {
    const l = row.last, pass = l.passed == null ? "" : l.passed ? `<span class="st ok">PASS</span>` : `<span class="st bad">FAIL</span>`;
    const names = l.names.slice(0, 40).map(n => lazy(row, n)).join("");
    const more = l.names.length > 40 ? `<p class="note">and ${l.names.length - 40} more</p>` : "";
    return `<div class="card"><h2>${esc(row.tool)}: ${esc(row.test)} ${pass}</h2>
      <p class="note">${row.runs} runs on ${esc(row.machine)}; the last ${esc(day(l.time))}, commit ${esc(l.commit)}</p>${names || `<p class="note">No numbers: passed or not only.</p>`}${more}</div>`;
  }

  // Performance: CPU stacked by program over the last runs (a new program, a new band).
  function stacked(s, title) {
    if (!s.runs.length) return "";
    const w = 420, h = 140, bw = Math.max(4, (w - 10) / s.runs.length - 2);
    const tops = s.runs.map(r => r.values.reduce((a, b) => a + b, 0)), most = Math.max(...tops, 1);
    const hue = i => `hsl(${(i * 47) % 360} 55% 55%)`;
    const bars = s.runs.map((r, i) => {
      let y = h;
      return r.values.map((v, b) => {
        const bh = v / most * (h - 10); y -= bh;
        return `<rect x="${5 + i * (bw + 2)}" y="${y.toFixed(1)}" width="${bw.toFixed(1)}" height="${bh.toFixed(1)}" fill="${hue(b)}"><title>${esc(s.bands[b])}: ${v.toFixed(1)} (${esc(r.commit)}, ${esc(day(r.time))})</title></rect>`;
      }).join("");
    }).join("");
    const key = s.bands.map((b, i) => `<span style="color:${hue(i)}">■</span> ${esc(b)}`).join(" · ");
    return `<h3>${esc(title)}</h3><svg viewBox="0 0 ${w} ${h}" width="${w}" height="${h}" role="img" aria-label="${esc(title)}">${bars}</svg><p class="note">${key}</p>`;
  }

  // What changed between a test's last two runs: the biggest moves, new and gone, the commits.
  function changes(c) {
    const pct = m => m.share == null ? "from 0" : (m.share > 0 ? "+" : "") + (m.share * 100).toFixed(0) + " %";
    const worse = m => (m.better === "lower" && m.to > m.from) || (m.better === "higher" && m.to < m.from);
    const rows = c.moves.slice(0, 5).map(m => `<tr><td>${esc(m.name)}</td><td>${esc(num(m.from))}</td><td>${esc(num(m.to))}</td><td>${esc(pct(m))} ${worse(m) ? flag("worse") : ""}</td></tr>`).join("");
    const commits = c.commits == null ? "the commits between: start aav_web with --ladder REPO" : c.commits.length ? c.commits.map(esc).join("<br>") : "no commits between";
    return `<table><tr><th>Biggest moves</th><th>Was</th><th>Now</th><th></th></tr>${rows || "<tr><td colspan=4>nothing moved</td></tr>"}</table>
      ${c.new.length ? `<p>New: ${c.new.map(esc).join(", ")}</p>` : ""}${c.gone.length ? `<p>Gone: ${c.gone.map(esc).join(", ")}</p>` : ""}
      <p class="note">${esc(c.from_commit)} → ${esc(c.to_commit)}: ${commits}</p>`;
  }

  // The benchmarks' tree: package ▸ file ▸ function, each leaf its last value and flag.
  function tree(node, row, path) {
    if (!node.children.length) {
      return `<li>${lazy(row, path.join("/"), "ns").replace(`<summary>${esc(path.join("/"))}</summary>`, `<summary>${esc(node.name)}: ${esc(num(node.last, "ns"))} ${flag(node.flag)}</summary>`)}</li>`;
    }
    return `<li><details open><summary>${esc(node.name)}</summary><ul>${node.children.map(c => tree(c, row, path.concat(c.name))).join("")}</ul></details></li>`;
  }

  async function performance(rows) {
    let out = "";
    for (const r of rows.filter(r => r.tool === "profile")) {
      const of = {tool: "profile", test: r.test, machine: r.machine};
      const [cpu, runs] = await Promise.all([get("stacked?" + q({...of, prefix: "cpu/", n: 20})), get("runs?" + q({tool: "profile", n: 200}))]);
      const mine = runs.runs.filter(x => x.test === r.test && x.machine === r.machine);
      const last2 = mine.length > 1 ? await get("changed?" + q({from: mine[1].id, to: mine[0].id})) : null;
      out += `<div class="card"><h2>CPU by program: ${esc(r.test)} on ${esc(r.machine)}</h2>${stacked(cpu, "% of a core, the last 20 runs")}
        <h3>What changed since the run before</h3>${last2 ? changes(last2) : `<p class="note">One run so far.</p>`}</div>`;
    }
    for (const machine of [...new Set(rows.filter(r => r.tool === "benchmark").map(r => r.machine))]) {
      const t = await get("tree?" + q({tool: "benchmark", machine}));
      const row = test => ({tool: "benchmark", test, machine});
      const packages = t.children.map(p => `<ul class="tree">${tree(p, row(p.name), [p.name])}</ul>`).join("");
      out += `<div class="card"><h2>Benchmarks on ${esc(machine)}: package ▸ file ▸ function</h2>${packages}</div>`;
    }
    for (const r of rows.filter(r => r.tool === "latency")) out += card(r);
    return out;
  }

  async function draw(group) {
    const g = GROUPS[group];
    box.innerHTML = `<div class="row"><button id="res-refresh">REFRESH</button> <span class="note">${esc(g.says)}</span></div><div id="res-body"><p class="note">Reading…</p></div>`;
    $("res-refresh").onclick = () => { tests = null; draw(group); };
    try {
      tests = tests || await get("tests");
      const rows = tests.tests.filter(r => g.tools.includes(r.tool));
      const body = !rows.length
        ? `<p class="note">No runs yet on this computer's store (~/aav-tests/results). Each test tool adds its own; <code>pixi run results-import</code> reads the old ones in.</p>`
        : group === "performance" ? await performance(rows) : rows.map(card).join("");
      if (open === group) $("res-body").innerHTML = body;
    } catch (why) {
      if (open === group) $("res-body").innerHTML = `<p class="warn">The results weren't read: ${esc(why)}</p>`;
    }
  }

  // A results sub-tab hides the Bench, Hall and Lot; theirs hides this.
  function pick(group) {
    const mine = group in GROUPS;
    box.hidden = !mine;
    if (mine) for (const n of ["bench", "hall", "lot"]) $("tg-" + n).hidden = true;
    if (mine && open !== group) { open = group; draw(group); }
    if (!mine) open = null;
  }
  document.querySelectorAll("[data-tgroup]").forEach(b => b.addEventListener("click", () => pick(b.dataset.tgroup)));
})();

// ---- The Health tab (0.9 row 2, step 7): /api/health once a second while it is open ----
// Each watched node's last /system/<node>/health (aav_watch), as health.rs groups it.
(() => {
  const v = (part, key) => (part && part.values && part.values[key]) ?? "-";
  const row = (cells, warn) => `<tr${warn ? ' class="v-STALE"' : ""}>${cells.map(c => `<td>${esc(c)}</td>`).join("")}</tr>`;
  const table = (head, rows) => rows.length
    ? `<table><thead><tr>${head.map(h => `<th>${esc(h)}</th>`).join("")}</tr></thead><tbody>${rows.join("")}</tbody></table>`
    : "";
  function node(n) {
    const p = n.process;
    const state = n.quiet ? `QUIET ${n.age_s.toFixed(0)} s` : n.warn ? "WARN" : "OK";
    const topics = n.topics.map(t => row([t.name, v(t, "hz"), v(t, "gap_max_ms"), v(t, "age_mean_ms"), v(t, "age_max_ms"), v(t, "lost")], t.level > 0));
    const cbs = n.callbacks.map(c => row([c.name, v(c, "count"), v(c, "run_mean_ms"), v(c, "run_max_ms"), v(c, "budget_ms"), v(c, "overruns")], c.level > 0));
    const sent = n.sent.map(s => row([s.name, v(s, "count")], false));
    return `<details class="card" open${n.quiet ? ' style="opacity:.55"' : ""}><summary><b>${esc(n.node)}</b> · ${esc(state)}`
      + (p ? ` · CPU ${esc(v(p, "cpu_pct"))} % · ${esc(v(p, "rss_mb"))} MB` : "") + `</summary>`
      + table(["Topic taken", "Hz", "Longest gap ms", "Delay ms", "Delay max ms", "Lost"], topics)
      + table(["Callback", "Runs", "Mean ms", "Max ms", "Budget ms", "Overruns"], cbs)
      + table(["Sent on", "Count"], sent)
      + `</details>`;
  }
  async function poll() {
    if (typeof tab !== "undefined" && tab === "health") {
      try {
        const r = await fetch("/api/health", {cache: "no-store"});
        const j = await r.json();
        const n = j.nodes || [];
        $("healthline").textContent = n.length
          ? `${n.length} node${n.length === 1 ? "" : "s"} watching themselves; ${n.filter(x => x.warn && !x.quiet).length} with a warning, ${n.filter(x => x.quiet).length} quiet.`
          : "No node is watching itself: start one with watch:=true (ros2 run ... --ros-args -p watch:=true).";
        $("healthlist").innerHTML = n.map(node).join("");
      } catch (e) {
        $("healthline").textContent = "The page's server didn't answer: " + e;
      }
    }
    setTimeout(poll, 1000);
  }
  poll();
})();

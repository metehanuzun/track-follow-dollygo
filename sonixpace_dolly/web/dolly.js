/* edelkrone Dolly GO card + map overlay (server side: track_daemon/dolly.py).
 *
 * The card is built once and then only its values are updated: the device
 * cards are rebuilt at the 10 Hz snapshot rate, which would close an open
 * <select> or wipe a half-typed number here. */
(() => {
  let D = null;           // latest snapshot.dolly
  let built = false;
  let jogTimer = null;

  async function dpost(action, body) {
    try {
      const r = await fetch(`/api/dolly/${action}`, {
        method: "POST", headers: { "Content-Type": "application/json" }, body: JSON.stringify(body || {}),
      });
      const j = await r.json();
      if (!j.ok) alert(j.error || r.status);
    } catch (e) { console.error(action, e); }
  }

  // horizontal field of view in 16:9 video (stabilisation crops ~10 % more)
  const CAMERAS = [
    ["iPhone 16 Pro · 1× · dikey", 44], ["iPhone 16 Pro · 1× · yatay", 70],
    ["iPhone 16 Pro · 2× · dikey", 23], ["iPhone 16 Pro · 2× · yatay", 39],
    ["iPhone 16 Pro · 5× · dikey", 9], ["iPhone 16 Pro · 5× · yatay", 16],
    ["iPhone 16 Pro · 0.5× · dikey", 75], ["iPhone 16 Pro · 0.5× · yatay", 106],
  ];
  const fmt = (v, d = 1, u = "") => (v === null || v === undefined ? "–" : (+v).toFixed(d) + u);

  function build(box) {
    box.innerHTML = `
    <div class="card dolly-card">
      <div class="card-head">
        <span id="dl-dot" class="dot off"></span>
        <span class="card-name">Dolly GO</span>
        <span class="role-pill listener">🎥 Kamera</span>
      </div>
      <div class="card-row"><span class="label">Durum</span><span id="dl-state" class="dl-grow"></span>
        <button id="dl-active" class="act dl-small">Aktif et</button></div>
      <div class="card-row"><span class="label">Batarya</span>
        <div class="bar"><div id="dl-batt" class="bar-fill batt-ok" style="width:0%"></div></div>
        <span id="dl-batt-v" class="value">–</span></div>
      <div class="dl-sec">Yerleşim — dolly iki anchor'ın arasında, sürüş ekseni A→B boyunca, kamera odaya bakar</div>
      <div class="card-row"><span class="label">Anchor A</span><select id="dl-a" class="dl-grow"></select></div>
      <div class="card-row"><span class="label">Anchor B</span><select id="dl-b" class="dl-grow"></select></div>
      <div class="card-row"><span class="label">A'dan</span>
        <input id="dl-dist" type="number" step="0.05" min="0" placeholder="orta" class="dl-num"> m
        <span id="dl-ab" class="dl-grow dl-dim"></span></div>
      <div class="card-actions"><button id="dl-place" class="act">📍 Yerleştirdim</button></div>
      <div class="dl-sec">Elle döndür (basılı tut)</div>
      <div class="card-actions">
        <button class="act dl-jog" data-rate="25">◀ sola</button>
        <button class="act dl-jog" data-rate="6">◁</button>
        <button class="act dl-jog" data-rate="-6">▷</button>
        <button class="act dl-jog" data-rate="-25">sağa ▶</button>
      </div>
      <div class="card-row"><label class="dl-grow"><input id="dl-hand" type="checkbox"> yön ters
        <span class="dl-dim">("sola" kamerayı sağa çeviriyorsa işaretleyin)</span></label></div>
      <div class="dl-sec">Takip</div>
      <div class="card-row"><span class="label">Hedef</span><select id="dl-target" class="dl-grow"></select></div>
      <div class="card-row"><span class="label">Kamera</span><select id="dl-cam" class="dl-grow"></select></div>
      <div class="card-row"><span class="label">Görüş</span>
        <input id="dl-hfov" type="number" min="5" max="150" step="1" class="dl-num"> °
        <span class="dl-grow dl-dim">görüntünün <b>eni</b> (soldan sağa) — telefon dikeyken de; dolly yalnız sağa-sola döner</span></div>
      <div class="card-actions"><button id="dl-aim" class="act" title="Kamera şu an tam hedef tag'e bakıyorsa basın: kalan açı farkını düzeltir">🎯 Tag'e hizala</button></div>
      <div class="card-row"><span class="label">Bekleme</span>
        <input id="dl-hold" type="number" min="1" max="40" step="1" class="dl-num"> % kadraj
        <span id="dl-hold-deg" class="dl-grow dl-dim"></span></div>
      <div class="card-row"><span class="label">Sahne</span><span id="dl-scene" class="dl-grow dl-dim"></span></div>
      <div class="card-actions"><button id="dl-follow" class="act">▶ Takibi başlat</button></div>
      <div class="card-row"><span class="label">Sapma</span><span id="dl-err" class="dl-grow"></span></div>
      <div id="dl-note" class="dl-note"></div>
      <div class="card-actions"><button id="dl-stop" class="act dl-stop">■ DURDUR</button></div>
      <details class="dl-logbox"><summary>Gönderilen komutlar</summary><pre id="dl-log"></pre></details>
    </div>`;
    const $ = (id) => document.getElementById(id);
    $("dl-active").onclick = () => dpost(D && D.active ? "deactivate" : "activate");
    $("dl-a").onchange = () => dpost("config", { anchor_a: $("dl-a").value });
    $("dl-b").onchange = () => dpost("config", { anchor_b: $("dl-b").value });
    $("dl-dist").onchange = () => dpost("config", { dist_m: $("dl-dist").value === "" ? null : +$("dl-dist").value });
    $("dl-place").onclick = () => dpost("place");
    $("dl-hand").onchange = () => dpost("config", { hand: $("dl-hand").checked ? -1 : 1 });
    $("dl-target").onchange = () => dpost("config", { target: $("dl-target").value });
    $("dl-hfov").onchange = () => dpost("config", { hfov: +$("dl-hfov").value });
    $("dl-cam").innerHTML = `<option value="">Özel (elle girilen açı)</option>` +
      CAMERAS.map(([n, h]) => `<option value="${h}">${n} — ${h}°</option>`).join("");
    $("dl-cam").onchange = () => { if ($("dl-cam").value) dpost("config", { hfov: +$("dl-cam").value }); };
    $("dl-hold").onchange = () => dpost("config", { hold_pct: +$("dl-hold").value });
    $("dl-aim").onclick = () => dpost("aim_target");
    $("dl-follow").onclick = () => dpost("follow", { on: !(D && D.mode === "follow") });
    $("dl-stop").onclick = () => { jogStop(); dpost("stop"); };
    document.querySelectorAll(".dl-jog").forEach((b) => {
      b.addEventListener("pointerdown", () => jogStart(+b.dataset.rate));
      ["pointerup", "pointerleave", "pointercancel"].forEach((ev) => b.addEventListener(ev, jogStop));
    });
    built = true;
  }

  function jogStart(rate) {
    jogStop();
    const send = () => dpost("jog", { rate });
    send(); jogTimer = setInterval(send, 150);
  }
  function jogStop() {
    if (jogTimer) { clearInterval(jogTimer); jogTimer = null; dpost("jog", { rate: 0 }); }
  }

  function fill(sel, items, value, blank) {
    const sig = items.map((i) => i[0] + i[1]).join("|");
    if (sel.dataset.sig !== sig) {
      sel.innerHTML = (blank ? `<option value="">— seçin —</option>` : "") +
        items.map(([v, t]) => `<option value="${v}">${t}</option>`).join("");
      sel.dataset.sig = sig;
    }
    if (document.activeElement !== sel && sel.value !== (value || "")) sel.value = value || "";
  }

  window.dollyRender = function (s) {
    const box = document.getElementById("dolly-card");
    if (!box) return;
    D = s.dolly || null;
    if (!D) { box.innerHTML = ""; built = false; return; }
    if (!built) build(box);
    const $ = (id) => document.getElementById(id);
    const c = D.config;
    $("dl-dot").className = "dot " + (D.connected ? "on" : D.connecting ? "warn" : "off");
    $("dl-state").textContent = !D.available ? D.reason
      : D.connected ? `bağlı · fw ${D.info.firmware || "?"} · yön ${fmt(D.heading)}°`
      : D.connecting ? "bağlanıyor…" : D.active ? (D.err || "bağlanıyor…") : "pasif";
    $("dl-active").textContent = D.active ? "Pasif et" : "Aktif et";
    $("dl-active").classList.toggle("primary", D.active);
    $("dl-active").disabled = !D.available;
    const b = D.battery;
    $("dl-batt").style.width = (b == null ? 0 : b) + "%";
    $("dl-batt").className = "bar-fill " + (b == null || b > 50 ? "batt-ok" : b > 20 ? "batt-low" : "batt-crit");
    $("dl-batt-v").textContent = b == null ? "–" : Math.round(b) + "%";
    const anchors = s.nodes.filter((n) => n.role === "anchor").map((n) => [n.uuid, n.name]);
    fill($("dl-a"), anchors, c.anchor_a, true);
    fill($("dl-b"), anchors, c.anchor_b, true);
    const tags = ((s.layout && s.layout.positions) || []).filter((p) => p.role !== "anchor").map((p) => [p.uuid, p.name]);
    fill($("dl-target"), tags, c.target, true);
    if (document.activeElement !== $("dl-dist")) $("dl-dist").value = c.dist_m == null ? "" : c.dist_m;
    if (document.activeElement !== $("dl-hfov")) $("dl-hfov").value = c.hfov;
    if (document.activeElement !== $("dl-cam")) {
      const hit = CAMERAS.find(([, h]) => h === c.hfov);
      $("dl-cam").value = hit ? String(hit[1]) : "";
    }
    if (document.activeElement !== $("dl-hold")) $("dl-hold").value = c.hold_pct;
    const fr = D.frame, gg = D.geometry;
    $("dl-hold-deg").textContent = fr ? `= ${fr.hold_deg.toFixed(1)}° · tag ${fr.dist_m.toFixed(2)} m · kadraj orada ${fr.width_m.toFixed(2)} m` : "";
    $("dl-scene").textContent = gg ? (gg.pan_lo <= gg.pan_hi
      ? `sahne ${(gg.scene_hi - gg.scene_lo).toFixed(0)}° · kamera tarar ${gg.pan_lo.toFixed(0)}°…${gg.pan_hi.toFixed(0)}° (kadraj sahne dışına taşmaz)`
      : `sahne ${(gg.scene_hi - gg.scene_lo).toFixed(0)}° görüş açısından dar: kamera ortada sabit`) : "";
    $("dl-hand").checked = c.hand < 0;
    const g = D.geometry;
    $("dl-ab").textContent = g ? `A–B ${g.ab_m.toFixed(2)} m · A'dan ${g.d_m.toFixed(2)} m` : "";
    $("dl-place").textContent = D.placed ? "📍 Yerleştirildi (yeniden)" : "📍 Yerleştirdim";
    $("dl-place").classList.toggle("primary", D.placed);
    const f = $("dl-follow");
    f.textContent = D.mode === "follow" ? "■ Takibi durdur" : "▶ Takibi başlat";
    f.classList.toggle("primary", D.mode === "follow");
    const L = D.last;
    $("dl-err").textContent = D.mode === "follow"
      ? `${fmt(L.err, 1, "°")} · ${fmt(L.rate, 1, " °/s")} · ${L.tracking ? "dönüyor" : "bekliyor"}`
      : D.mode === "jog" ? "elle döndürülüyor" : "–";
    $("dl-note").textContent = D.note || "";
    $("dl-log").textContent = D.log.join("\n");
  };

  /* map overlay: camera, its field of view, the A–B line */
  window.dollyDraw = function (ctx, sx, sy, W, H) {
    if (!D || !D.geometry) return;
    const g = D.geometry, cx = sx(g.x), cy = sy(g.y);
    ctx.save();
    if (D.yaw !== null && D.yaw !== undefined) {
      const R = Math.hypot(W, H);
      const a0 = (D.yaw - D.config.hfov / 2) * Math.PI / 180, a1 = (D.yaw + D.config.hfov / 2) * Math.PI / 180;
      ctx.fillStyle = D.mode === "follow" ? "rgba(52,211,153,.12)" : "rgba(245,166,35,.10)";
      ctx.beginPath(); ctx.moveTo(cx, cy);
      ctx.lineTo(cx + R * Math.cos(a0), cy - R * Math.sin(a0));
      ctx.lineTo(cx + R * Math.cos(a1), cy - R * Math.sin(a1)); ctx.closePath(); ctx.fill();
      const a = D.yaw * Math.PI / 180;
      ctx.strokeStyle = D.mode === "follow" ? "rgba(52,211,153,.8)" : "rgba(245,166,35,.8)";
      ctx.lineWidth = 1.5; ctx.setLineDash([6, 5]);
      ctx.beginPath(); ctx.moveTo(cx, cy); ctx.lineTo(cx + R * Math.cos(a), cy - R * Math.sin(a)); ctx.stroke();
      ctx.setLineDash([]);
    }
    // pan limits: the camera's centre line stays between these
    if (g.pan_lo !== undefined) {
      const R = Math.hypot(W, H);
      ctx.strokeStyle = "rgba(139,152,172,.45)"; ctx.lineWidth = 1; ctx.setLineDash([2, 4]);
      [g.pan_lo, g.pan_hi].forEach((rel) => {
        const a = (g.dir0 + rel) * Math.PI / 180;
        ctx.beginPath(); ctx.moveTo(cx, cy); ctx.lineTo(cx + R * Math.cos(a), cy - R * Math.sin(a)); ctx.stroke();
      });
      ctx.setLineDash([]);
    }
    ctx.fillStyle = D.connected ? "#f5a623" : "#8b98ac";
    ctx.strokeStyle = "#0b1020"; ctx.lineWidth = 2;
    ctx.beginPath(); ctx.rect(cx - 8, cy - 6, 16, 12); ctx.fill(); ctx.stroke();
    ctx.font = "600 12px -apple-system, sans-serif"; ctx.fillStyle = "#ffd28a";
    ctx.fillText("🎥 Dolly GO", cx + 12, cy + 18);
    ctx.restore();
  };
})();

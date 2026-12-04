// Minimal dependency-free time-series chart for live telemetry.
class LiveChart {
  constructor(canvas, { seconds = 20, series = [], yLabel = "" } = {}) {
    this.canvas = canvas;
    this.seconds = seconds;
    this.series = series;      // [{key, label, color}]
    this.yLabel = yLabel;
    this.data = [];            // [{t, values: {key: v}}]
    this.palette = ["#4fb3ff", "#3ccf7a", "#f2b84b", "#ff5d5d", "#b48cff", "#5de0e6", "#ff9ed2"];
  }
  push(t, values) {
    this.data.push({ t, values });
    const cutoff = t - this.seconds;
    while (this.data.length && this.data[0].t < cutoff) this.data.shift();
  }
  draw() {
    const c = this.canvas, dpr = window.devicePixelRatio || 1;
    const w = c.clientWidth, h = c.clientHeight;
    if (!w || !h) return;
    if (c.width !== w * dpr) { c.width = w * dpr; c.height = h * dpr; }
    const g = c.getContext("2d");
    g.setTransform(dpr, 0, 0, dpr, 0, 0);
    g.clearRect(0, 0, w, h);
    if (this.data.length < 2) return;
    let lo = Infinity, hi = -Infinity;
    for (const d of this.data) for (const s of this.series) {
      const v = d.values[s.key];
      if (typeof v === "number" && isFinite(v)) { lo = Math.min(lo, v); hi = Math.max(hi, v); }
    }
    if (!isFinite(lo)) return;
    if (hi - lo < 1e-6) { hi += 0.5; lo -= 0.5; }
    const pad = (hi - lo) * 0.1; lo -= pad; hi += pad;
    const t1 = this.data[this.data.length - 1].t, t0 = t1 - this.seconds;
    const L = 46, R = 8, T = 8, B = 18;
    const x = t => L + (t - t0) / this.seconds * (w - L - R);
    const y = v => T + (1 - (v - lo) / (hi - lo)) * (h - T - B);
    g.strokeStyle = "#2b3643"; g.fillStyle = "#8a99a8"; g.font = "10px monospace"; g.lineWidth = 1;
    for (let i = 0; i <= 4; i++) {
      const v = lo + (hi - lo) * i / 4, yy = y(v);
      g.beginPath(); g.moveTo(L, yy); g.lineTo(w - R, yy); g.stroke();
      const s = v.toFixed(Math.abs(hi - lo) < 5 ? 2 : 0); g.fillText(/^-0(\.0*)?$/.test(s) ? s.slice(1) : s, 2, yy + 3);
    }
    g.fillText(`-${this.seconds}s`, L, h - 4); g.fillText("now", w - R - 22, h - 4);
    this.series.forEach((s, i) => {
      g.strokeStyle = s.color || this.palette[i % this.palette.length]; g.lineWidth = 1.6;
      g.beginPath(); let started = false;
      for (const d of this.data) {
        const v = d.values[s.key];
        if (typeof v !== "number") continue;
        if (!started) { g.moveTo(x(d.t), y(v)); started = true; } else g.lineTo(x(d.t), y(v));
      }
      g.stroke();
      g.fillStyle = g.strokeStyle; g.fillText(s.label, L + 6 + i * 78, T + 10);
    });
  }
}

// 最短通路：把每一層的可走範圍切成 6 px（約 3.4 m）的小格，樓梯、電扶梯、電梯、同層高差梯、出口當作格子之間的連結，跑 Dijkstra。
// 規則：
//   1. 只走區域內（停車場不走）；同一層內樓板高度不同的兩區（K、Z、捷運連通層與臺鐵 B1）不能直接跨，要經過同層高差梯。
//   2. 臺鐵、高鐵的付費區與月台（paid）只有在起點或終點本身在付費區時才能進去，不會被拿來抄近路。捷運的付費區沒有另外分出來。
//      臺鐵與高鐵是兩個付費系統（sys 1／2），月台與付費區之間不能直接互通。
//   3. 預設只走地下。勾「允許走地面」時，出口之間可以走地面，距離用直線 ×1.25 估算（沒有道路與紅綠燈資料）。
//   4. 距離是沿路徑的公尺數（0.57 m／px、一層 7 m）；電梯另加 15 m 當等待。位置為估計的樓梯，算出來的距離也只是估計。
import { LEVELS, ZONES, EXITS, STAIRS, STEPS, inZone } from "./data.js";

const C = 6, MPP = 0.57, FLOOR = 7, UL = LEVELS.filter(l => l !== "G"), LI = Object.fromEntries(UL.map((l, i) => [l, i]));
const X0 = -20, Y0 = -1780, W = Math.ceil((2120 - X0) / C), H = Math.ceil((1010 - Y0) / C), N = W * H, NL = UL.length;
const walk = new Uint8Array(N * NL), zidx = new Int16Array(N * NL).fill(-1), dzv = new Float32Array(N * NL), sysv = new Uint8Array(N * NL);   // 0 不可走／1 公共／2 付費
const cx = i => X0 + (i + .5) * C, cy = j => Y0 + (j + .5) * C;
const bbox = z => { const P = z.rect ? [[z.rect[0], z.rect[1]], [z.rect[2], z.rect[3]]] : z.poly || z.path, m = (z.w || 0) / 2 + 6; const xs = P.map(p => p[0]), ys = P.map(p => p[1]); return [Math.min(...xs) - m, Math.min(...ys) - m, Math.max(...xs) + m, Math.max(...ys) + m]; };
const sysOf = z => !z.paid ? 0 : /^T-(B1-H|HSR|B3-H)/.test(z.id) ? 2 : 1;
ZONES.forEach((z, zi) => { if (z.parking) return; const L = LI[z.level], [a, b, c, d] = bbox(z);
  for (let j = Math.max(0, Math.floor((b - Y0) / C)); j <= Math.min(H - 1, Math.floor((d - Y0) / C)); j++) for (let i = Math.max(0, Math.floor((a - X0) / C)); i <= Math.min(W - 1, Math.floor((c - X0) / C)); i++) {
    const k = L * N + j * W + i; if (walk[k] === 2 || (walk[k] === 1 && !z.paid)) continue;   // 付費區優先；其餘先到先得
    if (inZone(z, cx(i), cy(j), 3)) { walk[k] = z.paid ? 2 : 1; zidx[k] = zi; dzv[k] = z.dz || 0; sysv[k] = sysOf(z); } } });
const levelDepth = (l, dz = 0) => l === "G" ? 0 : -FLOOR * (LI[l] + 1) + dz;

// 把一個點貼到最近的可走格（可指定要落在哪個區域）
function snap(level, x, y, zi = -1, R = 8) {
  const L = LI[level], i0 = Math.floor((x - X0) / C), j0 = Math.floor((y - Y0) / C); let best = -1, bd = 1e9;
  for (let j = j0 - R; j <= j0 + R; j++) for (let i = i0 - R; i <= i0 + R; i++) { if (i < 0 || j < 0 || i >= W || j >= H) continue; const k = L * N + j * W + i;
    if (!walk[k] || (zi >= 0 && zidx[k] !== zi)) continue; const d = Math.hypot(cx(i) - x, cy(j) - y); if (d < bd) { bd = d; best = k; } }
  return best;
}
// 連結：樓梯、電梯、同層高差梯、出口。地面節點編號接在格子後面（每個出口一個）
const GBASE = N * NL, links = new Map(), addLink = (a, b, cost, via, kind) => { if (a < 0 || b < 0) return; for (const [p, q] of [[a, b], [b, a]]) { if (!links.has(p)) links.set(p, []); links.get(p).push({ to: q, cost, via, kind }); } };
export const unlinked = [];
for (const s of STAIRS) for (let i = 0; i < s.levels.length - 1; i++) { const la = s.levels[i], lb = s.levels[i + 1]; if (la === "G") continue;
  const a = snap(la, ...s.pts[la]), b = snap(lb, ...s.pts[lb]); if (a < 0 || b < 0) { unlinked.push(s.id); continue; }
  const run = Math.hypot(s.pts[la][0] - s.pts[lb][0], s.pts[la][1] - s.pts[lb][1]) * MPP, rise = Math.abs(levelDepth(la, dzv[a]) - levelDepth(lb, dzv[b]));
  addLink(a, b, s.elev ? rise + 15 : Math.hypot(run, rise), s.id, s.elev ? "elev" : "stair"); }
for (const h of STEPS) { const a = snap(h.level, h.x, h.y), b = snap(h.level, h.x2, h.y2); if (a < 0 || b < 0 || dzv[a] === dzv[b]) { unlinked.push(h.id); continue; }
  addLink(a, b, Math.hypot(Math.hypot(h.x - h.x2, h.y - h.y2) * MPP, dzv[a] - dzv[b]), h.id, "step"); }
const gpos = [];   // 每個出口在地面的位置
EXITS.forEach((e, ei) => { const g = GBASE + ei, R = e.ramps || [[e.x, e.y, e.x, e.y]]; gpos.push([R[0][2], R[0][3]]);
  for (const [fx, fy, tx, ty] of R) { const f = snap(e.level, fx, fy); if (f < 0) { unlinked.push(e.id); continue; } const rise = -levelDepth(e.level, dzv[f]), run = Math.hypot(fx - tx, fy - ty) * MPP;
    addLink(g, f, e.ramps ? Math.hypot(run, rise) : rise * 2, e.id, "exit"); } });

// 可選的點：月台、區域中心、出口
const centre = z => z.lab || (z.rect ? [(z.rect[0] + z.rect[2]) / 2, (z.rect[1] + z.rect[3]) / 2] : z.poly ? [z.poly.reduce((t, q) => t + q[0], 0) / z.poly.length, z.poly.reduce((t, q) => t + q[1], 0) / z.poly.length]
  : (() => { const k = Math.floor(z.path.length / 2) - 1, a = z.path[k], b = z.path[k + 1]; return [(a[0] + b[0]) / 2, (a[1] + b[1]) / 2]; })());
export const POINTS = [];
ZONES.forEach((z, zi) => { if (z.parking) return; const [x, y] = centre(z), n = snap(z.level, x, y, zi, 40); if (n < 0) return;
  POINTS.push({ key: "Z:" + z.id, type: /月台/.test(z.name) ? "platform" : "zone", name: z.name, level: z.level, group: z.group, node: n, paid: !!z.paid }); });
EXITS.forEach((e, ei) => POINTS.push({ key: "E:" + e.id, type: "exit", name: `${e.id}（${e.to}）`, level: "G", group: e.group, node: GBASE + ei, paid: false }));
export const pointByKey = Object.fromEntries(POINTS.map(p => [p.key, p]));

const nodeInfo = n => { if (n >= GBASE) { const [x, y] = gpos[n - GBASE]; return { level: "G", x, y, dz: 0, zone: null, exit: EXITS[n - GBASE] }; }
  const L = Math.floor(n / N), r = n % N; return { level: UL[L], x: cx(r % W), y: cy(Math.floor(r / W)), dz: dzv[n], zone: ZONES[zidx[n]] }; };
// 二元堆
class Heap { constructor() { this.a = []; } push(k, v) { const a = this.a; a.push([k, v]); let i = a.length - 1; while (i > 0) { const p = (i - 1) >> 1; if (a[p][0] <= a[i][0]) break; [a[p], a[i]] = [a[i], a[p]]; i = p; } }
  pop() { const a = this.a, t = a[0], l = a.pop(); if (a.length) { a[0] = l; let i = 0; for (;;) { let c = 2 * i + 1; if (c >= a.length) break; if (c + 1 < a.length && a[c + 1][0] < a[c][0]) c++; if (a[i][0] <= a[c][0]) break; [a[i], a[c]] = [a[c], a[i]]; i = c; } } return t; }
  get size() { return this.a.length; } }
const DIRS = [[1, 0, 1], [-1, 0, 1], [0, 1, 1], [0, -1, 1], [1, 1, Math.SQRT2], [1, -1, Math.SQRT2], [-1, 1, Math.SQRT2], [-1, -1, Math.SQRT2]];

export function route(keyA, keyB, { ground = false } = {}) {
  const A = pointByKey[keyA], B = pointByKey[keyB]; if (!A || !B) return null; if (A === B) return { ok: false, why: "起點和終點相同" };
  const paidOK = A.paid || B.paid, TOTAL = GBASE + EXITS.length, dist = new Float64Array(TOTAL).fill(Infinity), prev = new Int32Array(TOTAL).fill(-1), via = new Array(TOTAL), heap = new Heap();
  const ok = k => walk[k] === 1 || (walk[k] === 2 && paidOK);
  dist[A.node] = 0; heap.push(0, A.node);
  while (heap.size) { const [d, n] = heap.pop(); if (d > dist[n]) continue; if (n === B.node) break;
    const relax = (m, c, v) => { if (d + c < dist[m]) { dist[m] = d + c; prev[m] = n; via[m] = v; heap.push(d + c, m); } };
    if (n < GBASE) { const L = Math.floor(n / N), r = n % N, i = r % W, j = Math.floor(r / W);
      for (const [di, dj, w] of DIRS) { const a = i + di, b = j + dj; if (a < 0 || b < 0 || a >= W || b >= H) continue; const m = L * N + b * W + a; if (!ok(m) || dzv[m] !== dzv[n] || (sysv[m] && sysv[n] && sysv[m] !== sysv[n])) continue;
        if (di && dj && (!ok(L * N + j * W + a) || !ok(L * N + b * W + i))) continue;   // 不穿過牆角
        relax(m, w * C * MPP, null); } }
    else if (ground) for (let e = 0; e < EXITS.length; e++) { const m = GBASE + e; if (m !== n) relax(m, Math.hypot(gpos[e][0] - gpos[n - GBASE][0], gpos[e][1] - gpos[n - GBASE][1]) * MPP * 1.25, { via: "地面", kind: "ground" }); }
    for (const l of links.get(n) || []) relax(l.to, l.cost, l);
  }
  if (!isFinite(dist[B.node])) return { ok: false, why: paidOK ? "找不到通路" : "找不到通路（不進臺鐵、高鐵付費區，也不走地面的條件下）" };
  const nodes = []; for (let n = B.node; n >= 0; n = prev[n]) nodes.push(n); nodes.reverse();
  // 整理成一段一段：同一區連續的格子併成一段步行；連結各自一段
  // 整理成一段一段：兩個連結之間的格子併成一段步行（記下依序經過的區域）；樓梯、出口等連結各自一段
  const legs = []; let cur = null;
  for (let i = 0; i < nodes.length; i++) { const n = nodes[i], info = nodeInfo(n), v = i ? via[n] : null;
    if (v) { legs.push({ kind: v.kind, via: v.via, m: dist[n] - dist[nodes[i - 1]], pts: [nodeInfo(nodes[i - 1]), info] }); cur = null; }
    if (n >= GBASE) continue;
    if (!cur) { cur = { kind: "walk", level: info.level, zones: [], pts: [] }; legs.push(cur); }
    if (info.zone && cur.zones[cur.zones.length - 1] !== info.zone) cur.zones.push(info.zone);
    cur.pts.push(info); }
  for (const l of legs) if (l.kind === "walk") { l.pts = simplify(l.pts, paidOK); l.m = 0; for (let i = 1; i < l.pts.length; i++) l.m += Math.hypot(l.pts[i].x - l.pts[i - 1].x, l.pts[i].y - l.pts[i - 1].y) * MPP; }
  const sum = f => legs.filter(f).reduce((t, l) => t + l.m, 0), walkM = sum(l => l.kind === "walk" || l.kind === "ground"), stairM = sum(l => l.kind !== "walk" && l.kind !== "ground");
  return { ok: true, from: A, to: B, m: walkM + stairM, walkM, stairM, minutes: walkM / 75 + stairM / 35, legs, levels: [...new Set(legs.flatMap(l => l.pts.map(p => p.level)))] };
}
// 把格子路徑拉直：兩點之間整條都可走、樓板同高，就省掉中間的點
function clear(a, b, paidOK) { let s0 = 0; const L = LI[a.level], n = Math.ceil(Math.hypot(b.x - a.x, b.y - a.y) / (C / 2));
  for (let t = 1; t < n; t++) { const x = a.x + (b.x - a.x) * t / n, y = a.y + (b.y - a.y) * t / n, k = L * N + Math.floor((y - Y0) / C) * W + Math.floor((x - X0) / C);
    if (!(walk[k] === 1 || (walk[k] === 2 && paidOK)) || dzv[k] !== a.dz || (sysv[k] && s0 && sysv[k] !== s0)) return false; if (sysv[k]) s0 = sysv[k]; } return true; }
function simplify(p, paidOK) { if (p.length < 3) return p; const out = [p[0]]; let i = 0;
  while (i < p.length - 1) { let j = p.length - 1; while (j > i + 1 && !clear(p[i], p[j], paidOK)) j--; out.push(p[j]); i = j; } return out; }
export const gridStats = () => UL.map((l, L) => { let n = 0; for (let k = L * N; k < (L + 1) * N; k++) if (walk[k]) n++; return [l, n]; });

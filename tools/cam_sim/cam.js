// 카메라 프레임 → BEV → 노란 마스크 → 선 묶기 → waypoint. perception/core/camera.py, lane.py 를 JS 로 옮겼다.
(function (root) {
  const S = root.LaneSim || require('./sim.js');
  const D2R = Math.PI / 180;
  // ost.yaml 을 480×300 으로 줄인 K 와 왜곡 계수 (plumb_bob k1 k2 p1 p2 k3)
  const K = { fx: 261.07772125, fy: 260.18145625, cx: 241.821374, cy: 148.00867, w: 480, h: 300,
    d: [-0.326346, 0.114363, -0.000872, -0.000147, -0.019324] };

  // BEV 칸마다 이미지 좌표를 미리 계산한다 (bev_maps 와 같은 식, 왜곡은 이미 폈다)
  function bevMap(p) {
    const W = Math.round((p.bevY[1] - p.bevY[0]) / p.res), H = Math.round((p.bevX[1] - p.bevX[0]) / p.res);
    const map = new Float32Array(W * H * 2).fill(-1), cp = Math.cos(p.pitch * D2R), sp = Math.sin(p.pitch * D2R);
    for (let r = 0; r < H; r++) for (let c = 0; c < W; c++) {
      const x = p.bevX[1] - (r + 0.5) * p.res, y = p.bevY[1] - (c + 0.5) * p.res, dx = x - p.camX;
      const xc = -y, yc = cp * p.height - sp * dx, zc = sp * p.height + cp * dx;
      if (zc <= 0) continue;
      const xn = xc / zc, yn = yc / zc, iu = K.fx * xn + K.cx, iv = K.fy * yn + K.cy;
      if (iu < 0 || iu > K.w - 1 || iv < 0 || iv > K.h - 1) continue;   // 왜곡 없는 투영이 영상 안인 칸만 (bev_maps 와 같다)
      const [k1, k2, p1, p2, k3] = K.d, r2 = xn * xn + yn * yn, rad = 1 + k1 * r2 + k2 * r2 * r2 + k3 * r2 * r2 * r2;
      const xd = xn * rad + 2 * p1 * xn * yn + p2 * (r2 + 2 * xn * xn), yd = yn * rad + p1 * (r2 + 2 * yn * yn) + 2 * p2 * xn * yn;
      const u = K.fx * xd + K.cx, v = K.fy * yd + K.cy;
      if (u < 0 || u > K.w - 1 || v < 0 || v > K.h - 1) continue;
      map[(r * W + c) * 2] = u; map[(r * W + c) * 2 + 1] = v;
    }
    return { W, H, map, key: [p.pitch, p.height, p.camX, p.bevX, p.bevY, p.res].join() };
  }

  // RGBA 이미지 → BEV RGB (노출 배율 적용, 255 에서 잘림)
  function toBev(rgba, M, gain) {
    const out = new Uint8ClampedArray(M.W * M.H * 3), m = M.map;
    for (let i = 0; i < M.W * M.H; i++) {
      const u = m[2 * i]; if (u < 0) continue; const v = m[2 * i + 1];
      const u0 = Math.floor(u), v0 = Math.floor(v), a = u - u0, b = v - v0, u1 = Math.min(u0 + 1, K.w - 1), v1 = Math.min(v0 + 1, K.h - 1);
      const i00 = (v0 * K.w + u0) * 4, i10 = (v0 * K.w + u1) * 4, i01 = (v1 * K.w + u0) * 4, i11 = (v1 * K.w + u1) * 4;
      for (let k = 0; k < 3; k++) {
        const val = (rgba[i00 + k] * (1 - a) + rgba[i10 + k] * a) * (1 - b) + (rgba[i01 + k] * (1 - a) + rgba[i11 + k] * a) * b;
        out[i * 3 + k] = val * gain;
      }
    }
    return out;
  }

  // OpenCV 8bit HSV (H 0~179) 로 inRange
  function mask(bev, M, lo, hi) {
    const n = M.W * M.H, out = new Uint8Array(n);
    for (let i = 0; i < n; i++) {
      const R = bev[3 * i], G = bev[3 * i + 1], B = bev[3 * i + 2], V = Math.max(R, G, B);
      if (V < lo[2] || V > hi[2]) continue;
      const mn = Math.min(R, G, B), d = V - mn, Sv = V ? Math.round(255 * d / V) : 0;
      if (Sv < lo[1] || Sv > hi[1]) continue;
      let h = 0; if (d) { if (V === R) h = 60 * (G - B) / d; else if (V === G) h = 120 + 60 * (B - R) / d; else h = 240 + 60 * (R - G) / d; if (h < 0) h += 360; }
      const H = Math.round(h / 2) % 180;
      if (H >= lo[0] && H <= hi[0]) out[i] = 1;
    }
    return out;
  }

  // _group_components: 큰 조각부터, 가까운 선(lane_width/2 이내)에 붙인다
  function groups(mk, M, p) {
    const lab = new Int32Array(mk.length), comps = [], stack = [];
    for (let i = 0; i < mk.length; i++) {
      if (!mk[i] || lab[i]) continue; const id = comps.length + 1, pts = []; lab[i] = id; stack.push(i);
      while (stack.length) { const j = stack.pop(), r = (j / M.W) | 0, c = j - r * M.W; pts.push(j);
        for (let dr = -1; dr <= 1; dr++) for (let dc = -1; dc <= 1; dc++) { const rr = r + dr, cc = c + dc;
          if (rr < 0 || cc < 0 || rr >= M.H || cc >= M.W) continue; const k = rr * M.W + cc; if (mk[k] && !lab[k]) { lab[k] = id; stack.push(k); } } }
      comps.push(pts);
    }
    comps.sort((a, b) => b.length - a.length);
    const G = [];
    const fit1 = pts => { const xs = pts.map(q => q.x), ys = pts.map(q => q.y); let lo = Infinity, hi = -Infinity; for (const v of xs) { if (v < lo) lo = v; if (v > hi) hi = v; }
      if (hi - lo <= 0) return [ys.reduce((a, b) => a + b, 0) / ys.length, 0]; const c = S.polyfit(xs, ys, 1); return c || [ys[0], 0]; };
    for (const comp of comps) {
      const pts = comp.map(j => { const r = (j / M.W) | 0, c = j - r * M.W; return { x: p.bevX[1] - (r + 0.5) * p.res, y: p.bevY[1] - (c + 0.5) * p.res }; });
      let cx = 0, cy = 0; for (const q of pts) { cx += q.x; cy += q.y; } cx /= pts.length; cy /= pts.length;
      let best = null, bd = p.laneW / 2;
      for (const g of G) { const d = Math.abs(g.c[0] + (g.c[1] || 0) * cx - cy); if (d < bd) { best = g; bd = d; } }
      if (!best) G.push({ pts, c: fit1(pts) }); else { best.pts = best.pts.concat(pts); best.c = fit1(best.pts); }
    }
    return G.map(g => g.pts).filter(l => l.length >= p.minPixels).sort((a, b) => b.length - a.length);
  }

  function process(rgba, p, cache) {
    let M = cache && cache.M; const key = [p.pitch, p.height, p.camX, p.bevX, p.bevY, p.res].join();
    if (!M || M.key !== key) { M = bevMap(p); if (cache) cache.M = M; }
    const bev = toBev(rgba, M, p.exposure), mk = mask(bev, M, p.hsvLow, p.hsvHigh), lines = groups(mk, M, p);
    const wp = S.waypointsFromLines(lines, p);
    const st = wp.n ? S.steer(wp, Object.assign({}, p, { lookahead: p.lookahead })).delta / D2R : null;
    return { M, bev, mk, wp, steer: st, tapePx: mk.reduce((a, b) => a + b, 0) };
  }

  const api = { K, bevMap, toBev, mask, groups, process };
  if (typeof module !== 'undefined') module.exports = api; else root.CamSim = api;
})(this);

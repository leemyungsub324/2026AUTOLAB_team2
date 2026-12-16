// 차선 주행 근사 시뮬레이터. 브라우저와 node 둘 다에서 돈다.
// perception/core/lane.py 의 lane_waypoints, control/core/lane_ctrl.py 의 pure_pursuit 를 JS 로 옮겼다.
(function (root) {
  const D2R = Math.PI / 180;

  // 1210_1724 bag 에서 잰 값: 테이프 픽셀(H 20~35, S>=80, V>=30) 중 V 하한을 넘는 비율
  const PASS = {
    dark:   { 80: 0.45, 50: 0.80 },
    bright: { 80: 0.95, 50: 0.99 },
  };

  const DEFAULTS = {
    // 트랙
    trackW: 7.0, trackH: 4.5, cornerR: 0.7, laneW: 1.17, dir: 'cw',
    dark: [true, false, true, false],         // 직선 4개(시작 직선부터 진행 순서)의 바닥: true = 어두운 매트
    // lane_detector (safe.yaml)
    vLow: 50, vHigh: 255, minPixels: 200, bevX: [0.2, 4.0], bevY: [-1.5, 1.5],
    camX: 0.231, fovDeg: 85, nearX: 0.6, tapeW: 0.05,
    dists: [1.0, 1.25, 1.5, 1.75, 2.0, 2.25, 2.5],
    // lane_follow (fast.yaml)
    wheelbase: 0.323, lookahead: 1.4, maxSteer: 25, speed: 1.5, lostHold: 2.0, lostSpeed: 0.45,
    // 후보
    fixA: false, headingGain: 0.15, fixB: false,
    // 차
    steerTau: 0.08, latAccMax: 2.5, camHz: 20, seed: 7,
  };

  function rng(seed) { let s = seed % 2147483647 || 1; return () => (s = s * 16807 % 2147483647) / 2147483647; }

  // 둥근 모서리 직사각형 중심선. 시작은 아래 직선 왼쪽, 진행 방향 +x. cw 면 오른쪽으로 돈다.
  function buildTrack(p) {
    const R = Math.min(p.cornerR, p.trackW / 2 - 0.05, p.trackH / 2 - 0.05);
    const turn = p.dir === 'cw' ? -1 : 1;
    const lens = [p.trackW - 2 * R, p.trackH - 2 * R, p.trackW - 2 * R, p.trackH - 2 * R];
    const ds = 0.02, pts = [];
    let x = 0, y = 0, h = 0, s = 0;
    for (let k = 0; k < 4; k++) {
      for (let d = 0; d < lens[k]; d += ds) { pts.push({ x, y, h, s, seg: k, corner: false }); x += ds * Math.cos(h); y += ds * Math.sin(h); s += ds; }
      const n = Math.max(2, Math.round((Math.PI / 2 * R) / ds));
      for (let i = 0; i < n; i++) {
        pts.push({ x, y, h, s, seg: k, corner: true });
        const dh = turn * (Math.PI / 2) / n;
        x += ds * Math.cos(h + dh / 2); y += ds * Math.sin(h + dh / 2); h += dh; s += (Math.PI / 2 * R) / n;
      }
    }
    // 테이프 점과 바닥 밝기 무늬 (공간적으로 매끈한 난수, 0~1 균등)
    const r = rng(p.seed), half = p.laneW / 2, tape = [];
    for (const side of [1, -1]) {
      let a = r(), b = r(), c = r();
      for (const q of pts) {
        a = 0.85 * a + 0.15 * r(); b = 0.85 * b + 0.15 * r(); c = 0.6 * c + 0.4 * r();
        const u = Math.min(1, Math.max(0, (a + b + c) / 3 * 2.2 - 0.6));
        const nx = -Math.sin(q.h), ny = Math.cos(q.h);
        tape.push({ x: q.x + side * half * nx, y: q.y + side * half * ny, side, dark: !!p.dark[q.seg], u });
      }
    }
    // 같은 분포가 되도록 u 를 순위로 다시 매긴다
    const ord = tape.map((t, i) => i).sort((i, j) => tape[i].u - tape[j].u);
    ord.forEach((i, k) => { tape[i].u = (k + 0.5) / ord.length; });
    return { pts, tape, length: s, half };
  }

  // 테이프 픽셀이 V 하한을 넘는 비율. p.vhist(1724 에서 잰 V 분포, 4 단위 64칸)가 있으면 노출 배율까지 반영한다
  function passFrac(p, dark) {
    if (!p.vhist) return PASS[dark ? 'dark' : 'bright'][p.vLow] ?? 0.5;
    const h = p.vhist[dark ? 'dark' : 'bright'], g = p.exposure || 1; let a = 0, b = 0;
    h.forEach((c, i) => { const v = Math.min(255, (i * 4 + 2) * g); b += c; if (v >= p.vLow && v <= p.vHigh) a += c; });
    return b ? a / b : 0;
  }

  function polyfit(xs, ys, deg) {
    const n = deg + 1, A = Array.from({ length: n }, () => new Array(n + 1).fill(0));
    for (let k = 0; k < xs.length; k++) {
      const pw = [1]; for (let i = 1; i < 2 * n; i++) pw.push(pw[i - 1] * xs[k]);
      for (let i = 0; i < n; i++) { for (let j = 0; j < n; j++) A[i][j] += pw[i + j]; A[i][n] += pw[i] * ys[k]; }
    }
    for (let i = 0; i < n; i++) {
      let m = i; for (let k = i + 1; k < n; k++) if (Math.abs(A[k][i]) > Math.abs(A[m][i])) m = k;
      [A[i], A[m]] = [A[m], A[i]];
      if (Math.abs(A[i][i]) < 1e-12) return null;
      for (let k = 0; k < n; k++) if (k !== i) { const f = A[k][i] / A[i][i]; for (let j = i; j <= n; j++) A[k][j] -= f * A[i][j]; }
    }
    return A.map((row, i) => row[n] / row[i]);   // c0 + c1 x + c2 x^2
  }

  // lane.py _line_func: 보이는 x 범위 밖은 끝 기울기로 직선 연장
  function lineFunc(pts, p) {
    const xs = pts.map(q => q.x), ys = pts.map(q => q.y);
    let lo = Infinity, hi = -Infinity; for (const v of xs) { if (v < lo) lo = v; if (v > hi) hi = v; }
    const span = p.dists[p.dists.length - 1] - p.dists[0];
    let c;
    if (hi - lo <= 1e-9) c = [ys.reduce((a, b) => a + b, 0) / ys.length];
    else c = polyfit(xs, ys, hi - lo >= span ? 2 : 1) || polyfit(xs, ys, 1) || [ys[0]];
    const val = x => c.reduce((a, ci, i) => a + ci * x ** i, 0);
    const der = x => c.reduce((a, ci, i) => a + (i ? i * ci * x ** (i - 1) : 0), 0);
    const f = x => { const e = Math.min(hi, Math.max(lo, x)); return val(e) + der(e) * (x - e); };
    const df = x => der(Math.min(hi, Math.max(lo, x)));
    return { f, df, lo };
  }

  // 카메라가 보는 테이프 → 선 0~2개 → waypoint 7개
  function perceive(car, track, p) {
    const c = Math.cos(car.h), s = Math.sin(car.h);
    const fov = p.fovDeg / 2 * D2R, pxPerPt = 0.02 * p.tapeW / 1e-4;
    const lines = { 1: [], '-1': [] }, seen = [];
    for (const t of track.tape) {
      const dx = t.x - car.x, dy = t.y - car.y;
      if (dx * dx + dy * dy > 25) continue;
      const x = c * dx + s * dy, y = -s * dx + c * dy;
      if (x < p.bevX[0] || x > p.bevX[1] || y < p.bevY[0] || y > p.bevY[1]) continue;
      if (x < p.nearX || Math.abs(Math.atan2(y, x - p.camX)) > fov) continue;
      const ok = t.u < passFrac(p, t.dark);
      seen.push({ x, y, ok });
      if (ok) lines[t.side].push({ x, y });
    }
    const found = Object.values(lines).filter(l => l.length * pxPerPt >= p.minPixels).sort((a, b) => b.length - a.length);
    return Object.assign({ seen }, waypointsFromLines(found, p));
  }

  // lane.py lane_waypoints 의 3~5단계: 선(점 배열, 큰 것부터) → 중심선 → waypoint
  function waypointsFromLines(found, p) {
    found = found.slice(0, 2);
    const half = p.laneW / 2;
    const out = { n: found.length, xs: [], ys: [], center: [] };
    if (!found.length) return out;
    const fs = found.map(l => lineFunc(l, p));
    const reach = p.dists[p.dists.length - 1];
    let cx = [], cy = [];
    for (let x = -reach; x < 2 * reach; x += 0.01) {
      if (fs.length === 2) { cx.push(x); cy.push((fs[0].f(x) + fs[1].f(x)) / 2); continue; }
      const L = fs[0], y = L.f(x);
      if (!p.fixB) { cx.push(x); cy.push(y + (L.f(L.lo) > 0 ? -half : half)); continue; }
      // B: 선의 법선 방향으로, 차가 있는 쪽(원점 쪽)으로 옮긴다
      const k = L.df(x), nrm = Math.hypot(1, k);
      let nx = -k / nrm, ny = 1 / nrm;
      if (nx * (0 - x) + ny * (0 - y) < 0) { nx = -nx; ny = -ny; }
      cx.push(x + nx * half); cy.push(y + ny * half);
    }
    let st = 0, best = 1e9;
    cx.forEach((x, i) => { const d = Math.hypot(x, cy[i]); if (d < best) { best = d; st = i; } });
    cx = cx.slice(st); cy = cy.slice(st);
    const arc = [0]; for (let i = 1; i < cx.length; i++) arc.push(arc[i - 1] + Math.hypot(cx[i] - cx[i - 1], cy[i] - cy[i - 1]));
    for (const d of p.dists) {
      let i = arc.findIndex(a => a >= d); if (i < 1) i = i === 0 ? 1 : arc.length - 1;
      const w = (d - arc[i - 1]) / Math.max(1e-9, arc[i] - arc[i - 1]), ww = Math.min(1, Math.max(0, w));
      out.xs.push(cx[i - 1] + ww * (cx[i] - cx[i - 1])); out.ys.push(cy[i - 1] + ww * (cy[i] - cy[i - 1]));
    }
    out.center = cx.filter((_, i) => i % 5 === 0).map((x, i) => ({ x, y: cy[i * 5] }));
    return out;
  }

  // lane_ctrl.py pure_pursuit (+ 후보 A 의 경로 방향 항)
  function steer(per, p) {
    let i = 0, best = 1e9;
    per.xs.forEach((x, k) => { const d = Math.abs(Math.hypot(x, per.ys[k]) - p.lookahead); if (d < best) { best = d; i = k; } });
    const x = per.xs[i], y = per.ys[i];
    let d = Math.atan(p.wheelbase * 2 * y / (x * x + y * y));
    if (p.fixA) { const n = per.xs.length - 1; d += p.headingGain * Math.atan2(per.ys[n] - per.ys[0], per.xs[n] - per.xs[0]); }
    const m = p.maxSteer * D2R;
    return { delta: Math.max(-m, Math.min(m, d)), target: i };
  }

  // 차 중심(후륜축)이 중심선에서 얼마나 벗어났는지, 진행 거리
  function locate(car, track, hint) {
    const P = track.pts, N = P.length; let bi = hint || 0, bd = 1e9;
    for (let k = -60; k <= 200; k++) { const i = ((hint || 0) + k + N) % N, d = (P[i].x - car.x) ** 2 + (P[i].y - car.y) ** 2; if (d < bd) { bd = d; bi = i; } }
    const q = P[bi], off = -Math.sin(q.h) * (car.x - q.x) + Math.cos(q.h) * (car.y - q.y);
    return { i: bi, off, s: q.s };
  }

  function create(opts) {
    const p = Object.assign({}, DEFAULTS, opts);
    const track = buildTrack(p);
    const P0 = track.pts[Math.round(0.6 / 0.02)];
    const st = {
      p, track, t: 0, car: { x: P0.x, y: P0.y, h: P0.h, v: p.speed, delta: 0, cmd: 0 },
      per: null, ctl: null, lastValid: 0, status: 'run', reason: '', idx: 0, dist: 0, lostTotal: 0,
      maxOff: 0, trail: [], nextCam: 0, lapStart: P0.s, cmdLog: [],
    };
    return st;
  }

  function step(st, dt) {
    const p = st.p, car = st.car;
    if (st.status !== 'run') return st;
    if (st.t >= st.nextCam) {
      st.nextCam += 1 / p.camHz;
      st.per = perceive(car, st.track, p);
      if (st.per.n > 0) { st.ctl = steer(st.per, p); car.cmd = st.ctl.delta; car.v = p.speed; st.lastValid = st.t; }
      else if (st.t - st.lastValid <= p.lostHold) { car.v = p.lostSpeed; }
      else { st.status = 'stop'; st.reason = `차선을 ${p.lostHold}초 넘게 놓쳐 STOP`; car.v = 0; return st; }
      st.cmdLog.push({ s: st.dist, cmd: car.cmd, n: st.per.n, corner: st.track.pts[st.idx].corner });
    }
    if (st.per && st.per.n === 0) st.lostTotal += dt;
    car.delta += (car.cmd - car.delta) * Math.min(1, dt / p.steerTau);
    let k = Math.tan(car.delta) / p.wheelbase;
    const kMax = p.latAccMax / Math.max(0.1, car.v * car.v);
    k = Math.max(-kMax, Math.min(kMax, k));
    car.x += car.v * Math.cos(car.h) * dt; car.y += car.v * Math.sin(car.h) * dt; car.h += car.v * k * dt;
    st.t += dt; st.dist += car.v * dt;
    const loc = locate(car, st.track, st.idx); st.idx = loc.i;
    st.maxOff = Math.max(st.maxOff, Math.abs(loc.off));
    if (st.trail.length === 0 || st.t - st.trail[st.trail.length - 1].t > 0.05) st.trail.push({ x: car.x, y: car.y, t: st.t, lost: st.per && st.per.n === 0 });
    if (Math.abs(loc.off) > st.track.half) { st.status = 'out'; st.reason = '차선 밖으로 이탈'; }
    else if (st.dist >= st.track.length + 0.3) { st.status = 'done'; st.reason = '한 바퀴 완주'; }
    return st;
  }

  function runToEnd(opts, tMax) {
    const st = create(opts);
    while (st.status === 'run' && st.t < (tMax || 120)) step(st, 0.01);
    const corner = st.cmdLog.filter(l => l.corner && l.n > 0).map(l => Math.abs(l.cmd) / D2R).sort((a, b) => a - b);
    return { status: st.status, reason: st.reason, dist: st.dist, lost: st.lostTotal, maxOff: st.maxOff,
      cornerSteer: corner.length ? corner[Math.floor(corner.length / 2)] : NaN, length: st.track.length };
  }

  const api = { polyfit, DEFAULTS, PASS, passFrac, waypointsFromLines, steer, create, step, runToEnd, buildTrack, perceive, D2R };
  if (typeof module !== 'undefined') module.exports = api; else root.LaneSim = api;
})(this);

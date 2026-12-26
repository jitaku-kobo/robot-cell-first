// =============================================================
//  6軸垂直多関節ロボットの運動学（順運動学 FK / 逆運動学 IK）
//  寸法は 10kg 可搬クラスを想定した汎用モデル。
//  単位: mm, 度(deg)。ワールド座標は Z 上向き、X が前方。
//  関節の考え方:
//    J2+ : 上腕が前に倒れる
//    J3  : 水平基準（J2/J3 連動）。J3+ で前腕が上がる
//    J5  : J5=-90 でフランジ真下向き（ホーム姿勢）
//    姿勢 W,P,R : 固定角 X-Y-Z（R = Rz(R)·Ry(P)·Rx(W)）
//  ツール座標の Z はフランジから外向き。
// =============================================================
(function (global) {
  "use strict";
  const D2R = Math.PI / 180, R2D = 180 / Math.PI;

  // ---- ロボット寸法 (mm) ----
  const DIM = {
    a1: 150, // J1軸 → J2軸 の前方オフセット
    d1: 450, // 床 → J2軸 の高さ
    a2: 600, // 上腕長さ (J2 → J3)
    a3: 200, // J3軸 → J4軸 の上方オフセット
    d4: 640, // 前腕長さ (J3 → 手首中心)
    d6: 100, // 手首中心 → フランジ面
  };

  // ---- 関節可動範囲 (deg) ----
  const LIMITS = [
    [-170, 170], [-100, 160], [-100, 200],
    [-190, 190], [-140, 140], [-270, 270],
  ];

  // ---- 3x3 行列ユーティリティ ----
  function rx(t) { const c = Math.cos(t), s = Math.sin(t); return [[1, 0, 0], [0, c, -s], [0, s, c]]; }
  function ry(t) { const c = Math.cos(t), s = Math.sin(t); return [[c, 0, s], [0, 1, 0], [-s, 0, c]]; }
  function rz(t) { const c = Math.cos(t), s = Math.sin(t); return [[c, -s, 0], [s, c, 0], [0, 0, 1]]; }
  function mul(A, B) {
    const C = [[0, 0, 0], [0, 0, 0], [0, 0, 0]];
    for (let i = 0; i < 3; i++) for (let j = 0; j < 3; j++)
      C[i][j] = A[i][0] * B[0][j] + A[i][1] * B[1][j] + A[i][2] * B[2][j];
    return C;
  }
  function tr(A) { return [[A[0][0], A[1][0], A[2][0]], [A[0][1], A[1][1], A[2][1]], [A[0][2], A[1][2], A[2][2]]]; }
  function mv(A, v) {
    return [A[0][0] * v[0] + A[0][1] * v[1] + A[0][2] * v[2],
            A[1][0] * v[0] + A[1][1] * v[1] + A[1][2] * v[2],
            A[2][0] * v[0] + A[2][1] * v[1] + A[2][2] * v[2]];
  }
  function add(a, b) { return [a[0] + b[0], a[1] + b[1], a[2] + b[2]]; }
  function sub(a, b) { return [a[0] - b[0], a[1] - b[1], a[2] - b[2]]; }

  // フランジ局所座標（X が外向き）→ ツール座標（Z が外向き）への変換
  const M = [[0, 0, 1], [0, -1, 0], [1, 0, 0]];

  // ---- W,P,R ⇔ 回転行列 ----
  function fromWPR(w, p, r) { return mul(rz(r * D2R), mul(ry(p * D2R), rx(w * D2R))); }
  function toWPR(R) {
    const p = Math.atan2(-R[2][0], Math.hypot(R[0][0], R[1][0]));
    let w, r;
    if (Math.abs(Math.cos(p)) < 1e-9) { // ジンバルロック
      w = 0; r = Math.atan2(-R[0][1], R[1][1]);
    } else {
      w = Math.atan2(R[2][1], R[2][2]);
      r = Math.atan2(R[1][0], R[0][0]);
    }
    return [w * R2D, p * R2D, r * R2D];
  }
  // 位置姿勢 {x,y,z,w,p,r} ⇔ {R, p}
  function poseFromXYZWPR(v) { return { R: fromWPR(v[3], v[4], v[5]), p: [v[0], v[1], v[2]] }; }
  function poseToXYZWPR(T) { const a = toWPR(T.R); return [T.p[0], T.p[1], T.p[2], a[0], a[1], a[2]]; }
  // 座標系の掛け合わせ A·B と 逆変換
  function poseMul(A, B) { return { R: mul(A.R, B.R), p: add(A.p, mv(A.R, B.p)) }; }
  function poseInv(A) { const Rt = tr(A.R); return { R: Rt, p: mv(Rt, A.p).map((v) => -v) }; }
  const POSE_I = { R: [[1, 0, 0], [0, 1, 0], [0, 0, 1]], p: [0, 0, 0] };

  // ---- 順運動学 ----
  // q: [J1..J6] deg, tool: [x,y,z,w,p,r]（ツール座標 UT）
  function fk(q, tool) {
    const t = q.map((v) => v * D2R);
    const { a1, d1, a2, a3, d4, d6 } = DIM;
    const R1 = rz(t[0]);
    const p2 = mv(R1, [a1, 0, d1]);
    const R2 = mul(R1, ry(t[1]));
    const p3 = add(p2, mv(R2, [0, 0, a2]));
    const R3 = mul(R1, ry(-t[2]));             // J3 は水平基準
    const pw = add(p3, mv(R3, [d4, 0, a3]));    // 手首中心
    const Rw = mul(R3, mul(rx(t[3]), mul(ry(-t[4]), rx(t[5]))));
    const pf = add(pw, mv(Rw, [d6, 0, 0]));     // フランジ中心
    const Rf = mul(Rw, M);
    const flange = { R: Rf, p: pf };
    if (!tool) return { tcp: flange, flange, wrist: pw };
    const Tt = poseFromXYZWPR(tool);
    const tcp = { R: mul(Rf, Tt.R), p: add(pf, mv(Rf, Tt.p)) };
    return { tcp, flange, wrist: pw };
  }

  // 角度 v (deg) を 360 の倍数ずらしで「可動範囲内かつ ref に最も近い」値にする
  function fitAngle(v, ref, lim) {
    let best = null;
    for (let k = -2; k <= 2; k++) {
      const c = v + 360 * k;
      if (c < lim[0] - 1e-6 || c > lim[1] + 1e-6) continue;
      if (best === null || Math.abs(c - ref) < Math.abs(best - ref)) best = c;
    }
    return best;
  }

  // ---- 形態 (CONFIG) 文字列: 例 "N U T, 0, 0, 0" ----
  function config(q) {
    const { a1, a2, a3, d4 } = DIM;
    const t = q.map((v) => v * D2R);
    // J1 座標系で見た手首中心の前後
    const rFront = a1 + a2 * Math.sin(t[1]) + d4 * Math.cos(t[2]) - a3 * Math.sin(t[2]);
    const phi = Math.atan2(a3, d4);
    let g = (t[2] + phi) - (Math.PI / 2 - t[1]);
    g = Math.atan2(Math.sin(g), Math.cos(g));
    const wrist = q[4] <= 0 ? "N" : "F";
    const elbow = g < 0 ? "U" : "D";
    const front = rFront >= 0 ? "T" : "B";
    const turn = (v) => Math.floor((v + 180) / 360);
    return `${wrist} ${elbow} ${front}, ${turn(q[0])}, ${turn(q[3])}, ${turn(q[5])}`;
  }

  // ---- 逆運動学（解析解）----
  // target: {R,p} TCP の目標, tool: UT, current: 現在の関節角（最も近い解を選ぶ）
  // 戻り値: { q, all:[...], singular } / 解なしは null
  function ik(target, tool, current) {
    const { a1, d1, a2, a3, d4, d6 } = DIM;
    const Tt = poseFromXYZWPR(tool || [0, 0, 0, 0, 0, 0]);
    const Rf = mul(target.R, tr(Tt.R));
    const pf = sub(target.p, mv(Rf, Tt.p));
    const zf = [Rf[0][2], Rf[1][2], Rf[2][2]];
    const pw = sub(pf, [zf[0] * d6, zf[1] * d6, zf[2] * d6]);

    const rho = Math.hypot(pw[0], pw[1]);
    const cur = current || [0, 0, 0, 0, -90, 0];
    let singular = false;
    let base = Math.atan2(pw[1], pw[0]);
    if (rho < 1e-3) { base = cur[0] * D2R; singular = true; }

    const L2 = Math.hypot(d4, a3), phi = Math.atan2(a3, d4);
    const z = pw[2] - d1;
    const sols = [];

    for (const shoulder of [0, 1]) {
      const j1 = shoulder === 0 ? base : base + Math.PI;
      const r = shoulder === 0 ? rho - a1 : -rho - a1;
      const c = (r * r + z * z - a2 * a2 - L2 * L2) / (2 * a2 * L2);
      if (c > 1 + 1e-9 || c < -1 - 1e-9) continue;
      const cc = Math.max(-1, Math.min(1, c));
      for (const s of [-1, 1]) {
        const g = s * Math.acos(cc);
        const alpha = Math.atan2(z, r) - Math.atan2(L2 * Math.sin(g), a2 + L2 * Math.cos(g));
        const j2 = Math.PI / 2 - alpha;
        const j3 = alpha + g - phi;
        const R3 = mul(rz(j1), ry(-j3));
        const Rw = mul(tr(R3), mul(Rf, M));
        const cb = Math.max(-1, Math.min(1, Rw[0][0]));
        const b = Math.acos(cb);
        const wrists = [];
        if (Math.sin(b) > 1e-6) {
          const a = Math.atan2(Rw[1][0], -Rw[2][0]);
          const c6 = Math.atan2(Rw[0][1], Rw[0][2]);
          wrists.push([a, b, c6], [a + Math.PI, -b, c6 + Math.PI]);
        } else {
          singular = true; // J5 = 0 付近（手首特異点）
          const a = cur[3] * D2R;
          const c6 = Math.atan2(Rw[2][1], Rw[1][1]) - a;
          wrists.push([a, 0, c6]);
        }
        for (const w of wrists) {
          const raw = [j1, j2, j3, w[0], -w[1], w[2]].map((v) => v * R2D);
          const q = [];
          let ok = true;
          for (let i = 0; i < 6; i++) {
            const f = fitAngle(raw[i], cur[i], LIMITS[i]);
            if (f === null) { ok = false; break; }
            q.push(f);
          }
          if (ok) sols.push(q);
        }
      }
    }
    if (!sols.length) return null;
    const W = [1, 1, 1, 0.5, 0.5, 0.3];
    let best = sols[0], bestD = Infinity;
    for (const q of sols) {
      let d = 0;
      for (let i = 0; i < 6; i++) d += W[i] * (q[i] - cur[i]) ** 2;
      if (d < bestD) { bestD = d; best = q; }
    }
    return { q: best, all: sols, singular };
  }

  // ---- 姿勢の補間（R0 → R1 を回転軸まわりに一定割合で回す）----
  function axisAngle(k, th) {
    const c = Math.cos(th), s = Math.sin(th), v = 1 - c, [x, y, z] = k;
    return [[c + x * x * v, x * y * v - z * s, x * z * v + y * s],
            [y * x * v + z * s, c + y * y * v, y * z * v - x * s],
            [z * x * v - y * s, z * y * v + x * s, c + z * z * v]];
  }
  function rotInterp(R0, R1) {
    const Rr = mul(tr(R0), R1);
    const ang = Math.acos(Math.max(-1, Math.min(1, (Rr[0][0] + Rr[1][1] + Rr[2][2] - 1) / 2)));
    if (ang < 1e-9) return { angle: 0, at: () => R0 };
    let k;
    if (Math.PI - ang < 1e-6) { // 180°回転: 対角成分から軸を求める
      const d = [0, 1, 2].map((i) => Math.sqrt(Math.max(0, (Rr[i][i] + 1) / 2)));
      const m = d.indexOf(Math.max(...d));
      k = d.slice();
      for (let i = 0; i < 3; i++) if (i !== m) k[i] = Math.sign(Rr[m][i] || 1) * d[i];
    } else {
      const s2 = 2 * Math.sin(ang);
      k = [(Rr[2][1] - Rr[1][2]) / s2, (Rr[0][2] - Rr[2][0]) / s2, (Rr[1][0] - Rr[0][1]) / s2];
    }
    const n = Math.hypot(...k); k = k.map((v) => v / n);
    return { angle: ang, at: (s) => (s >= 1 ? R1 : mul(R0, axisAngle(k, ang * s))) };
  }

  // ---- 自己テスト（FK→IK→FK が一致するか）----
  function selfTest(n = 2000) {
    let maxPos = 0, maxRot = 0, fails = 0;
    let seed = 12345;
    const rnd = () => ((seed = (seed * 1103515245 + 12345) % 2147483648) / 2147483648);
    const tool = [0, 0, 150, 0, 0, 0];
    for (let k = 0; k < n; k++) {
      const q = LIMITS.map((l) => l[0] + 5 + rnd() * (l[1] - l[0] - 10));
      if (Math.abs(q[4]) < 3) q[4] = 10; // 特異点は除外
      const T = fk(q, tool).tcp;
      const s = ik(T, tool, q);
      if (!s) { fails++; continue; }
      const T2 = fk(s.q, tool).tcp;
      maxPos = Math.max(maxPos, Math.hypot(...sub(T.p, T2.p)));
      for (let i = 0; i < 3; i++) for (let j = 0; j < 3; j++)
        maxRot = Math.max(maxRot, Math.abs(T.R[i][j] - T2.R[i][j]));
    }
    return { n, fails, maxPos, maxRot, ok: fails === 0 && maxPos < 1e-6 && maxRot < 1e-9 };
  }

  global.RobotKin = {
    DIM, LIMITS, D2R, R2D,
    rx, ry, rz, mul, tr, mv, add, sub,
    fromWPR, toWPR, poseFromXYZWPR, poseToXYZWPR, poseMul, poseInv, POSE_I,
    fk, ik, config, selfTest, rotInterp,
  };
})(typeof window !== "undefined" ? window : globalThis);

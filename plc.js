// =============================================================
//  簡易 PLC（ラダーの代わりに 1 行 1 ルールで書く）
//    出力 = 条件式 [DELAY 秒 | OFFDELAY 秒]
//    出力:   DI[n]（ロボットへの入力）, M[n]（内部リレー）, CONV[n]（コンベア運転）
//    条件式: DI DO RI RO M SEN CONV の [n] と ON / OFF を AND OR NOT ( ) でつなぐ
//    DELAY    : 条件が続けて 指定秒 成立したら ON（オンディレイ）
//    OFFDELAY : 条件が切れても 指定秒 ON のまま（オフディレイ）
//    ! で始まる行はコメント。上から順に毎回評価（自己保持は M[1] = (A OR M[1]) AND NOT B）
// =============================================================
(function (global) {
  "use strict";

  function parseBool(src) {
    const toks = src.match(/\(|\)|(?:DI|DO|RI|RO|M|SEN|CONV)\[\s*\d+\s*\]|[A-Za-z_]+|\S/gi) || [];
    let i = 0;
    const peek = () => (toks[i] || "").toUpperCase(), next = () => toks[i++];
    function primary() {
      const t = next();
      if (t === undefined) throw new Error("式が途中で終わっています");
      if (t === "(") { const e = orE(); if (next() !== ")") throw new Error(") が足りません"); return e; }
      const T = t.toUpperCase();
      if (T === "ON") return () => true;
      if (T === "OFF") return () => false;
      const m = t.replace(/\s+/g, "").match(/^(DI|DO|RI|RO|M|SEN|CONV)\[(\d+)\]$/i);
      if (m) { const k = m[1].toUpperCase(), n = +m[2]; return (get) => !!get(k, n); }
      throw new Error(`「${t}」は使えません`);
    }
    function notE() { if (peek() === "NOT") { next(); const e = notE(); return (g) => !e(g); } return primary(); }
    function andE() { let e = notE(); while (peek() === "AND") { next(); const a = e, b = notE(); e = (g) => a(g) && b(g); } return e; }
    function orE() { let e = andE(); while (peek() === "OR") { next(); const a = e, b = andE(); e = (g) => a(g) || b(g); } return e; }
    const e = orE();
    if (i !== toks.length) throw new Error(`「${toks[i]}」の位置がおかしいです`);
    return e;
  }

  // 戻り値 { rules, errors }
  function parseRules(text) {
    const rules = [], errors = [];
    String(text).replace(/\r/g, "").split("\n").forEach((raw, i) => {
      const s = raw.trim();
      if (!s || s.startsWith("!")) return;
      const m = s.match(/^(DI|M|CONV)\[\s*(\d+)\s*\]\s*=\s*(.+?)(?:\s+(DELAY|OFFDELAY)\s+(\d+(?:\.\d+)?))?\s*;?$/i);
      if (!m) { errors.push({ line: i + 1, msg: "書式: 出力 = 条件式 [DELAY 秒]（出力は DI[n] / M[n] / CONV[n]）" }); return; }
      try {
        rules.push({ line: i + 1, kind: m[1].toUpperCase(), n: +m[2], fn: parseBool(m[3]),
          mode: m[4] ? m[4].toUpperCase() : null, delay: m[5] ? parseFloat(m[5]) : 0,
          t: m[4] && m[4].toUpperCase() === "OFFDELAY" ? Infinity : 0, out: false });
      } catch (e) { errors.push({ line: i + 1, msg: e.message }); }
    });
    return { rules, errors };
  }

  // 1 スキャン実行
  function scan(rules, dt, get, set) {
    for (const r of rules) {
      const c = r.fn(get);
      if (r.mode === "DELAY") { r.t = c ? r.t + dt : 0; r.out = c && r.t >= r.delay - 1e-9; }
      else if (r.mode === "OFFDELAY") { if (c) { r.out = true; r.t = 0; } else { r.t += dt; r.out = r.t < r.delay; } }
      else r.out = c;
      set(r.kind, r.n, r.out);
    }
  }

  global.RobotPLC = { parseRules, parseBool, scan };
})(typeof window !== "undefined" ? window : globalThis);

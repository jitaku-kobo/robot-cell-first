// =============================================================
//  LS（テキスト形式プログラム）の書き出し・読み込み
//  fr: { ufPose(n) -> pose|null, utArr(n) -> [6]|null }
// =============================================================
(function (global) {
  "use strict";
  const K = global.RobotKin, PG = global.RobotProg;
  const HOME = [0, 0, 0, 0, -90, 0];
  const f3 = (v) => (Math.abs(v) < 0.0005 ? 0 : v).toFixed(3).padStart(10);

  // ---------- 書き出し ----------
  function exportLS(name, prog, fr) {
    const L = [];
    L.push(`/PROG  ${name}`, "/ATTR", 'COMMENT\t\t= "RoboSim";', "DEFAULT_GROUP\t= 1,*,*,*,*;", "/MN");
    prog.lines.forEach((s, i) => L.push(`${String(i + 1).padStart(4)}:  ${s} ;`));
    L.push("/POS");
    for (const n of Object.keys(prog.pos).map(Number).sort((a, b) => a - b)) {
      const P = prog.pos[n];
      const uf = fr.ufPose(P.uf) || K.POSE_I, ut = fr.utArr(P.ut) || [0, 0, 0, 0, 0, 0];
      const c = K.poseToXYZWPR(K.poseMul(K.poseInv(uf), K.fk(P.q, ut).tcp));
      L.push(`P[${n}]{`, "   GP1:",
        `\tUF : ${P.uf}, UT : ${P.ut},\t\tCONFIG : '${K.config(P.q)}',`,
        `\tX = ${f3(c[0])}  mm,\tY = ${f3(c[1])}  mm,\tZ = ${f3(c[2])}  mm,`,
        `\tW = ${f3(c[3])} deg,\tP = ${f3(c[4])} deg,\tR = ${f3(c[5])} deg`,
        "};");
    }
    L.push("/END", "");
    return L.join("\r\n");
  }

  // ---------- 読み込み ----------
  // 戻り値 { name, lines, pos, notes[] }
  function importLS(text, fr) {
    const t = String(text).replace(/\r/g, "");
    const notes = [];
    const name = ((t.match(/\/PROG\s+([A-Za-z0-9_]+)/) || [])[1] || "IMPORT").toUpperCase();
    const iMN = t.indexOf("/MN"), iPOS = t.indexOf("/POS"), iEND = t.lastIndexOf("/END");
    if (iMN < 0) throw new Error("/MN（命令部）が見つかりません。LS 形式のファイルか確認してください");
    const mn = t.slice(iMN + 3, iPOS >= 0 ? iPOS : iEND >= 0 ? iEND : t.length);

    // 行番号付きの行を集める（":" で始まる行は前の行の続き）
    const raw = [];
    for (const line of mn.split("\n")) {
      let m;
      if ((m = line.match(/^\s*\d+\s*:(.*)$/))) raw.push(m[1]);
      else if ((m = line.match(/^\s*:(.*)$/)) && raw.length) raw[raw.length - 1] += " " + m[1];
    }
    const lines = raw.map((r, i) => {
      let s = r.replace(/;\s*$/, "").trim();
      if (s === "") return "";
      s = s.replace(/\b(PR|R|DI|DO|RI|RO)\[\s*(\d+)\s*:[^\]]*\]/gi, "$1[$2]"); // レジスタのコメントを外す
      let ins = PG.parseLine(s);
      if (ins.type !== "error") return PG.format(ins);
      if (/^[JL]\s/i.test(s)) { // ACC や TB などの動作オプションを外して再挑戦
        const cut = s.replace(/^(.*?\b(?:FINE|CNT\s*\d+)(?:\s+(?:Offset|Tool_Offset)\s*,\s*PR\[\s*\d+\s*\])?).*$/i, "$1");
        ins = PG.parseLine(cut);
        if (ins.type !== "error") { notes.push(`${i + 1}行目: 動作オプションを省略（${s.slice(cut.length).trim()}）`); return PG.format(ins); }
      }
      notes.push(`${i + 1}行目: 未対応のためコメント化（${s}）`);
      return "!?? " + s;
    });

    // 位置データ
    const pos = {};
    if (iPOS >= 0) {
      const body = t.slice(iPOS, iEND >= 0 ? iEND : t.length);
      const re = /\bP\[\s*(\d+)\s*(?::[^\]]*)?\]\s*\{([\s\S]*?)\};/g;
      let m;
      while ((m = re.exec(body))) {
        const n = +m[1], b = m[2];
        const g = (r) => { const x = b.match(r); return x ? parseFloat(x[1]) : null; };
        const uf = g(/UF\s*:\s*(\d+)/) ?? 0, ut = g(/UT\s*:\s*(\d+)/) ?? 1;
        const cfg = (b.match(/CONFIG\s*:\s*'([^']*)'/) || [])[1] || "";
        const J = [1, 2, 3, 4, 5, 6].map((k) => g(new RegExp(`J${k}\\s*=\\s*(-?[\\d.]+)`)));
        if (J.every((v) => v !== null)) { pos[n] = { q: J, uf, ut }; continue; }
        const C = ["X", "Y", "Z", "W", "P", "R"].map((k) => g(new RegExp(`\\b${k}\\s*=\\s*(-?[\\d.]+)`)));
        if (C.some((v) => v === null)) { notes.push(`P[${n}]: 位置データを読めませんでした`); continue; }
        const ufP = uf === 0 ? K.POSE_I : fr.ufPose(uf), tool = fr.utArr(ut);
        if (!ufP || !tool) { notes.push(`P[${n}]: UF${uf}/UT${ut} がこのシミュレータに未設定です`); continue; }
        const sol = K.ik(K.poseMul(ufP, K.poseFromXYZWPR(C)), tool, HOME);
        if (!sol) { notes.push(`P[${n}]: このロボットでは到達できない位置です（未教示扱い）`); continue; }
        // 形態（N U T）が同じ解を選び、回転数（turn）も合わせる
        const want = cfg.split(",")[0].replace(/\s+/g, "").toUpperCase();
        const turns = cfg.split(",").slice(1).map((v) => parseInt(v, 10) || 0);
        let q = sol.all.find((x) => K.config(x).split(",")[0].replace(/\s+/g, "") === want);
        if (!q) { q = sol.q; if (want) notes.push(`P[${n}]: 形態 ${cfg} の姿勢が取れないため ${K.config(q)} で代用`); }
        q = q.slice();
        [0, 3, 5].forEach((j, k) => {
          if (turns[k] === undefined) return;
          const base = ((q[j] + 180) % 360 + 360) % 360 - 180;
          const v = base + 360 * turns[k];
          if (v >= K.LIMITS[j][0] && v <= K.LIMITS[j][1]) q[j] = v;
        });
        pos[n] = { q, uf, ut };
      }
    }
    // 位置が無い P を参照している行を知らせる
    const missing = new Set();
    lines.forEach((s) => { const x = PG.parseLine(s); if (x.type === "motion" && x.target === "P" && !pos[x.p]) missing.add(x.p); });
    if (missing.size) notes.push(`未教示の位置: ${[...missing].sort((a, b) => a - b).map((n) => `P[${n}]`).join(", ")}`);
    return { name, lines, pos, notes };
  }

  global.RobotLS = { exportLS, importLS };
})(typeof window !== "undefined" ? window : globalThis);

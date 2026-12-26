// =============================================================
//  TP風プログラム: 命令の解釈 と 実行エンジン
//  動作:   J P[n] 100% FINE / L P[n] 500mm/sec CNT50
//          … Offset,PR[n] / Tool_Offset,PR[n]   J PR[n] … (PR へ直接移動)
//  入出力: RO[n]=ON/OFF, DO[n]=ON/OFF, DO[n]=PULSE,0.5sec
//  待ち:   WAIT 0.50(sec) / WAIT 条件 / WAIT 条件 TIMEOUT,LBL[n]
//  演算:   R[n]=式 （+ - * / MOD DIV）, PR[i,j]=式
//  分岐:   LBL[n] / JMP LBL[n] / IF 条件,JMP LBL[n] / IF 条件,CALL 名前 / CALL 名前 / END
//  座標:   UFRAME_NUM=n / UTOOL_NUM=n
//  条件:   R[1]>=3 , DI[1]=ON , RI[3]=OFF , R[1]<>R[2] … AND / OR でつなげる
//  コメント: !文字
// =============================================================
(function (global) {
  "use strict";
  const K = global.RobotKin;

  const JMAX = [210, 190, 210, 400, 400, 600]; // 各軸 100% 時の速度 deg/s
  const LMAX = 2000;                            // 直線動作の最高速度 mm/s
  const ROTMAX = 180;                           // 直線動作中の姿勢変化の最高速度 deg/s
  const TACC = 0.25;                            // 加減速時間 s
  const N_UF = 5, N_UT = 5, MAX_CALL = 16;

  // ---------- 式（右辺）----------
  const TOKEN = /PR\[\s*\d+\s*,\s*\d+\s*\]|R\[\s*\d+\s*\]|(?:DI|RI|DO|RO)\[\s*\d+\s*\]|\d+(?:\.\d+)?|MOD|DIV|ON|OFF|[+\-*\/()]/gi;
  function parseExpr(src) {
    const s = src.replace(/\s+/g, "");
    if (!s) return null;
    const toks = s.match(TOKEN) || [];
    if (toks.join("") !== s) return null;
    let i = 0;
    const peek = () => toks[i], next = () => toks[i++];
    function operand() {
      const t = next();
      if (t === undefined) throw 0;
      if (t === "(") { const e = add(); if (next() !== ")") throw 0; return e; }
      if (t === "-") { const e = operand(); return (v) => -e(v); }
      let m;
      if ((m = t.match(/^R\[(\d+)\]$/i))) { const n = +m[1]; return (v) => v.getR(n); }
      if ((m = t.match(/^PR\[(\d+),(\d+)\]$/i))) {
        const a = +m[1], j = +m[2]; if (j < 1 || j > 6) throw 0;
        return (v) => v.getPR(a)[j - 1];
      }
      if ((m = t.match(/^(DI|RI|DO|RO)\[(\d+)\]$/i))) { const k = m[1].toUpperCase(), n = +m[2]; return (v) => (v.getIO(k, n) ? 1 : 0); }
      if (/^ON$/i.test(t)) return () => 1;
      if (/^OFF$/i.test(t)) return () => 0;
      if (/^\d/.test(t)) { const c = parseFloat(t); return () => c; }
      throw 0;
    }
    function mulDiv() {
      let e = operand();
      while (peek() && /^(\*|\/|MOD|DIV)$/i.test(peek())) {
        const op = next().toUpperCase(), a = e, b = operand();
        e = (v) => {
          const x = a(v), y = b(v);
          if ((op !== "*") && y === 0) throw new Error("0 で割り算しました");
          return op === "*" ? x * y : op === "/" ? x / y : op === "MOD" ? x % y : Math.trunc(x / y);
        };
      }
      return e;
    }
    function add() {
      let e = mulDiv();
      while (peek() === "+" || peek() === "-") {
        const op = next(), a = e, b = mulDiv();
        e = op === "+" ? (v) => a(v) + b(v) : (v) => a(v) - b(v);
      }
      return e;
    }
    try { const e = add(); if (i !== toks.length) return null; return e; } catch (e) { return null; }
  }

  // ---------- 条件 ----------
  function parseCond(src) {
    let s = src.trim();
    if (s.startsWith("(") && s.endsWith(")")) s = s.slice(1, -1).trim();
    let parts = [s], join = null;
    if (/\sAND\s/i.test(s)) { parts = s.split(/\sAND\s/i); join = "AND"; }
    else if (/\sOR\s/i.test(s)) { parts = s.split(/\sOR\s/i); join = "OR"; }
    const fns = [];
    for (const p of parts) {
      const m = p.match(/^(.+?)(>=|<=|<>|=|>|<)(.+)$/);
      if (!m) return null;
      const a = parseExpr(m[1]), b = parseExpr(m[3]), op = m[2];
      if (!a || !b) return null;
      fns.push((v) => {
        const x = a(v), y = b(v);
        switch (op) {
          case ">=": return x >= y; case "<=": return x <= y; case "<>": return Math.abs(x - y) > 1e-9;
          case "=": return Math.abs(x - y) <= 1e-9; case ">": return x > y; default: return x < y;
        }
      });
    }
    return join === "OR" ? (v) => fns.some((f) => f(v)) : (v) => fns.every((f) => f(v));
  }

  // ---------- 1行を解釈 ----------
  function parseLine(raw) {
    const s = String(raw).trim().replace(/^\d+\s*:\s*/, "").replace(/\s*;\s*$/, "").replace(/\s+/g, " ").trim();
    const err = (msg) => ({ type: "error", msg, src: s });
    const ok = (o) => Object.assign(o, { src: s });
    let m;
    if (s === "") return ok({ type: "nop" });
    if ((m = s.match(/^!(.*)$/))) return ok({ type: "comment", text: m[1].trim() });

    if ((m = s.match(/^([JL]) (P|PR)\[ ?(\d+) ?(?::[^\]]*)?\] ?(\d+(?:\.\d+)?) ?(%|mm\/sec) (FINE|CNT ?(\d+))(?: (Offset|Tool_Offset) ?, ?PR\[ ?(\d+) ?\])?$/i))) {
      const mode = m[1].toUpperCase(), unit = m[5].toLowerCase(), speed = parseFloat(m[4]);
      if (mode === "J" && unit !== "%") return err("J動作の速度は % で指定します（例: J P[1] 100% FINE）");
      if (mode === "L" && unit !== "mm/sec") return err("L動作の速度は mm/sec で指定します（例: L P[1] 500mm/sec FINE）");
      if (mode === "J" && (speed <= 0 || speed > 100)) return err("J動作の速度は 1〜100% です");
      if (mode === "L" && (speed <= 0 || speed > LMAX)) return err(`L動作の速度は 1〜${LMAX}mm/sec です`);
      const cnt = m[7] !== undefined ? parseInt(m[7], 10) : null;
      if (cnt !== null && cnt > 100) return err("CNT は 0〜100 です");
      const offset = m[8] ? (m[8].toUpperCase() === "OFFSET" ? "Offset" : "Tool_Offset") : null;
      return ok({ type: "motion", mode, target: m[2].toUpperCase(), p: parseInt(m[3], 10), speed, cnt, offset, offPR: m[9] ? +m[9] : null });
    }
    if ((m = s.match(/^LBL\[ ?(\d+) ?(?::([^\]]*))?\]$/i))) return ok({ type: "lbl", n: +m[1], text: (m[2] || "").trim() });
    if ((m = s.match(/^JMP LBL\[ ?(\d+) ?\]$/i))) return ok({ type: "jmp", lbl: +m[1] });
    if ((m = s.match(/^CALL ([A-Z_][A-Z0-9_]*)$/i))) return ok({ type: "call", name: m[1].toUpperCase() });
    if (/^END$/i.test(s)) return ok({ type: "end" });
    if ((m = s.match(/^IF (.+?) ?, ?(?:JMP LBL\[ ?(\d+) ?\]|CALL ([A-Z_][A-Z0-9_]*))$/i))) {
      const cond = parseCond(m[1]);
      if (!cond) return err("IF の条件の書き方が正しくありません（例: IF R[1]<3,JMP LBL[1]）");
      return ok({ type: "if", cond, lbl: m[2] !== undefined ? +m[2] : null, call: m[3] ? m[3].toUpperCase() : null });
    }
    if ((m = s.match(/^(UFRAME_NUM|UTOOL_NUM) ?= ?(\d+)$/i))) {
      const kind = m[1].toUpperCase() === "UFRAME_NUM" ? "UF" : "UT", n = +m[2];
      if (kind === "UF" && n > N_UF) return err(`UFRAME_NUM は 0〜${N_UF} です`);
      if (kind === "UT" && (n < 1 || n > N_UT)) return err(`UTOOL_NUM は 1〜${N_UT} です`);
      return ok({ type: "frame", kind, n });
    }
    if ((m = s.match(/^(RO|DO)\[ ?(\d+) ?\] ?= ?(ON|OFF)$/i)))
      return ok({ type: "out", kind: m[1].toUpperCase(), idx: +m[2], value: m[3].toUpperCase() === "ON" });
    if ((m = s.match(/^(RO|DO)\[ ?(\d+) ?\] ?= ?PULSE ?(?:, ?(\d+(?:\.\d+)?) ?sec)?$/i)))
      return ok({ type: "pulse", kind: m[1].toUpperCase(), idx: +m[2], sec: m[3] !== undefined ? parseFloat(m[3]) : 0.5 });
    if ((m = s.match(/^WAIT (\d+(?:\.\d+)?) ?\( ?sec ?\)$/i))) return ok({ type: "wait", sec: parseFloat(m[1]) });
    if ((m = s.match(/^WAIT (.+?)(?: TIMEOUT ?, ?LBL\[ ?(\d+) ?\])?$/i))) {
      const cond = parseCond(m[1]);
      if (!cond) return err("WAIT の条件の書き方が正しくありません（例: WAIT DI[1]=ON）");
      return ok({ type: "waitc", cond, text: m[1].trim(), lbl: m[2] !== undefined ? +m[2] : null });
    }
    if ((m = s.match(/^R\[ ?(\d+) ?\] ?= ?(.+)$/i))) {
      const e = parseExpr(m[2]);
      if (!e) return err("式の書き方が正しくありません（例: R[1]=R[1]+1）");
      return ok({ type: "setr", n: +m[1], expr: e });
    }
    if ((m = s.match(/^PR\[ ?(\d+) ?, ?(\d+) ?\] ?= ?(.+)$/i))) {
      const j = +m[2], e = parseExpr(m[3]);
      if (j < 1 || j > 6) return err("PR[i,j] の j は 1〜6（X,Y,Z,W,P,R）です");
      if (!e) return err("式の書き方が正しくありません（例: PR[1,1]=R[1]*100）");
      return ok({ type: "setpr", i: +m[1], j, expr: e });
    }
    return err("書式が正しくありません");
  }

  // ---------- 正式な表記 ----------
  function format(ins) {
    switch (ins.type) {
      case "motion": {
        let s = `${ins.mode} ${ins.target}[${ins.p}] ${ins.speed}${ins.mode === "J" ? "%" : "mm/sec"} ${ins.cnt === null ? "FINE" : "CNT" + ins.cnt}`;
        if (ins.offset) s += ` ${ins.offset},PR[${ins.offPR}]`;
        return s;
      }
      case "comment": return `!${ins.text}`;
      case "out": return `${ins.kind}[${ins.idx}]=${ins.value ? "ON" : "OFF"}`;
      case "pulse": return `${ins.kind}[${ins.idx}]=PULSE,${ins.sec.toFixed(1)}sec`;
      case "wait": return `WAIT ${ins.sec.toFixed(2)}(sec)`;
      case "lbl": return `LBL[${ins.n}${ins.text ? ":" + ins.text : ""}]`;
      case "jmp": return `JMP LBL[${ins.lbl}]`;
      case "call": return `CALL ${ins.name}`;
      case "end": return "END";
      case "frame": return `${ins.kind === "UF" ? "UFRAME_NUM" : "UTOOL_NUM"}=${ins.n}`;
      case "nop": return "";
      default: return ins.src;
    }
  }

  // ---------- 台形速度の時間配分（距離 0→1 を正規化）----------
  function profile(Tc) {
    if (Tc < 1e-6) return { T: 0, td: 0, s: () => 1 };
    const v = 1 / Tc, a = v / TACC;
    let vp, T;
    if (Tc >= TACC) { vp = v; T = Tc + TACC; } else { vp = Math.sqrt(a); T = 2 * vp / a; }
    const t1 = vp / a;
    const s = (t) => {
      if (t <= 0) return 0;
      if (t >= T) return 1;
      if (t < t1) return 0.5 * a * t * t;
      if (t > T - t1) { const r = T - t; return 1 - 0.5 * a * r * r; }
      return 0.5 * a * t1 * t1 + vp * (t - t1);
    };
    return { T, td: t1, s };
  }
  const maxDiff = (a, b) => Math.max(...a.map((v, i) => Math.abs(v - b[i])));

  function jointSeg(q0, q1, pct, ovr) {
    const dq = q1.map((v, i) => v - q0[i]);
    let Tc = 0;
    for (let i = 0; i < 6; i++) Tc = Math.max(Tc, Math.abs(dq[i]) / (JMAX[i] * (pct / 100) * ovr));
    const pr = profile(Tc);
    return { q0, q1, T: pr.T, td: pr.td, error: null,
      qAt: (t) => { const s = pr.s(t); return q0.map((v, i) => v + dq[i] * s); } };
  }
  function linearSeg(q0, q1, speed, ovr, tool) {
    const A = K.fk(q0, tool).tcp, B = K.fk(q1, tool).tcp;
    const d = K.sub(B.p, A.p), dist = Math.hypot(...d);
    const ri = K.rotInterp(A.R, B.R);
    const Tc = Math.max(dist / (speed * ovr), (ri.angle * K.R2D) / (ROTMAX * ovr));
    const pr = profile(Tc);
    let last = q0.slice();
    const seg = { q0, q1, T: pr.T, td: pr.td, error: null };
    seg.qAt = (t) => {
      const s = pr.s(t);
      if (seg.error) return last.slice();
      if (s >= 1) {
        if (maxDiff(last, q1) > 10) seg.error = "教示した位置と形態（CONFIG）が違うため、直線動作で到達できません";
        else last = q1.slice();
        return last.slice();
      }
      const p = [A.p[0] + d[0] * s, A.p[1] + d[1] * s, A.p[2] + d[2] * s];
      const sol = K.ik({ R: ri.at(s), p }, tool, last);
      if (!sol) { seg.error = "直線動作の途中に、到達できない位置（または可動範囲外）があります"; return last.slice(); }
      if (maxDiff(sol.q, last) > 10) { seg.error = "直線動作の途中で特異点を通過します（J動作に変えるか経路を変更してください）"; return last.slice(); }
      last = sol.q;
      return sol.q.slice();
    };
    return seg;
  }

  // ---------- 実行エンジン ----------
  // env: getQ, setQ, getOvr, getProgram(name)->{lines,pos}, getR(n), setR(n,v), getPR(i)->[6], setPR(i,j,v),
  //      getIO(k,n), setOut(k,n,v), pulse(k,n,sec), getUF(n)->pose|null, getUT(n)->[6]|null,
  //      getFrameNum(kind), setFrameNum(kind,n), getTimeout(), onLine(name,i), onWait(msg|null), onHalt(msg,level), onEnd(time)
  class Executor {
    constructor(env) { this.env = env; this.running = false; this.stack = []; this.reset(); }
    reset() { this.cur = null; this.nxt = null; this.waitT = 0; this.waitC = null; this.time = 0; }
    get fr() { return this.stack[this.stack.length - 1]; }

    // プログラムを読み込み、文法・ラベルを確認
    load(name) {
      const P = this.env.getProgram(name);
      if (!P) return { error: `プログラム ${name} がありません` };
      const ins = P.lines.map(parseLine), labels = {};
      for (let i = 0; i < ins.length; i++) {
        const x = ins[i];
        if (x.type === "error") return { error: `${name} ${i + 1}行目: ${x.msg}`, line: i, name };
        if (x.type === "lbl") {
          if (labels[x.n] !== undefined) return { error: `${name} ${i + 1}行目: LBL[${x.n}] が2つあります`, line: i, name };
          labels[x.n] = i;
        }
      }
      for (let i = 0; i < ins.length; i++) {
        const l = ins[i].lbl;
        if ((ins[i].type === "jmp" || ins[i].type === "if" || ins[i].type === "waitc") && l != null && labels[l] === undefined)
          return { error: `${name} ${i + 1}行目: LBL[${l}] がありません`, line: i, name };
      }
      return { name, ins, pos: P.pos, labels, pc: 0 };
    }

    start(name, from, step) {
      const fr = this.load(name);
      if (fr.error) { if (fr.name) this.env.onLine(fr.name, fr.line); this.env.onHalt(fr.error, "err"); return false; }
      this.reset();
      fr.pc = from >= fr.ins.length ? 0 : from;
      this.stack = [fr];
      this.uf = this.env.getFrameNum("UF");
      this.ut = this.env.getFrameNum("UT");
      this.step = !!step;
      this.running = true;
      return true;
    }
    halt(msg, level = "") {
      this.running = false; this.cur = this.nxt = null; this.waitT = 0; this.waitC = null;
      if (this.fr) this.env.onLine(this.fr.name, this.fr.pc);
      this.env.onHalt(msg, level);
    }
    alarm(msg, fr, line) {
      if (fr) fr.pc = line;
      // アラームの出たプログラムまで呼び出し履歴を戻す
      if (fr) while (this.stack.length > 1 && this.fr !== fr) this.stack.pop();
      this.halt(`アラーム（${fr ? fr.name + " " + (line + 1) + "行目" : ""}）: ${msg}`, "err");
    }
    finish() { this.running = false; this.cur = this.nxt = null; this.env.onEnd(this.time); }
    vals() { return this.env; }

    // 動作の目標（関節角）を求める
    targetQ(ins, q0, fr) {
      const env = this.env;
      const tool = env.getUT(this.ut);
      if (!tool) { this.alarm(`ツール座標 UT${this.ut} が未設定です`, fr, fr.pc); return null; }
      const uf = env.getUF(this.uf);
      if (!uf) { this.alarm(`ユーザー座標 UF${this.uf} が未設定です`, fr, fr.pc); return null; }
      let base, ref;
      if (ins.target === "P") {
        const P = fr.pos[ins.p];
        if (!P) { this.alarm(`P[${ins.p}] は未教示です`, fr, fr.pc); return null; }
        if (P.ut !== this.ut) { this.alarm(`P[${ins.p}] はツール座標 UT${P.ut} で教示されています（実行中は UT${this.ut}）`, fr, fr.pc); return null; }
        if (P.uf !== this.uf) { this.alarm(`P[${ins.p}] はユーザー座標 UF${P.uf} で教示されています（実行中は UF${this.uf}）`, fr, fr.pc); return null; }
        if (!ins.offset) return P.q.slice();
        base = K.fk(P.q, tool).tcp; ref = P.q;
      } else {
        base = K.poseMul(uf, K.poseFromXYZWPR(env.getPR(ins.p)));
        ref = q0;
      }
      let target = base;
      if (ins.offset) {
        const off = env.getPR(ins.offPR);
        if (ins.offset === "Offset") {
          const v = K.poseToXYZWPR(K.poseMul(K.poseInv(uf), base)).map((x, i) => x + off[i]);
          target = K.poseMul(uf, K.poseFromXYZWPR(v));
        } else target = K.poseMul(base, K.poseFromXYZWPR(off));
      }
      const sol = K.ik(target, tool, ref);
      if (!sol) { this.alarm(`${ins.target}[${ins.p}]${ins.offset ? "（" + ins.offset + " 後）" : ""} の位置に到達できません`, fr, fr.pc); return null; }
      return sol.q;
    }
    makeSeg(ins, q0, fr, line) {
      const save = fr.pc; fr.pc = line;
      const q1 = this.targetQ(ins, q0, fr);
      if (!q1) return null;
      fr.pc = save;
      const ovr = this.env.getOvr();
      return ins.mode === "J" ? jointSeg(q0, q1, ins.speed, ovr) : linearSeg(q0, q1, ins.speed, ovr, this.env.getUT(this.ut));
    }

    // 1命令（動作以外）を実行。戻り値 "wait" で今回の更新を終える
    instant(ins, fr) {
      const env = this.env;
      switch (ins.type) {
        case "out": env.setOut(ins.kind, ins.idx, ins.value); break;
        case "pulse": env.pulse(ins.kind, ins.idx, ins.sec); break;
        case "wait": if (ins.sec > 0) { this.waitT = ins.sec; return "wait"; } break;
        case "waitc":
          if (!ins.cond(env)) { this.waitC = { ins, t: 0 }; env.onWait(`WAIT ${ins.text} 待ち`); return "wait"; }
          break;
        case "setr": env.setR(ins.n, ins.expr(env)); break;
        case "setpr": env.setPR(ins.i, ins.j, ins.expr(env)); break;
        case "frame":
          if (ins.kind === "UF") this.uf = ins.n; else this.ut = ins.n;
          env.setFrameNum(ins.kind, ins.n); break;
        case "jmp": fr.pc = fr.labels[ins.lbl]; return "jumped";
        case "if":
          if (ins.cond(env)) {
            if (ins.lbl !== null) { fr.pc = fr.labels[ins.lbl]; return "jumped"; }
            return this.call(ins.call, fr);
          }
          break;
        case "call": return this.call(ins.name, fr);
        case "end": return this.ret();
      }
      return null;
    }
    call(name, fr) {
      if (this.stack.length >= MAX_CALL) throw new Error(`CALL が深すぎます（${MAX_CALL}段まで）`);
      const nf = this.load(name);
      if (nf.error) throw new Error(nf.error);
      this.stack.push(nf);
      return "jumped";
    }
    ret() {
      if (this.stack.length > 1) { this.stack.pop(); this.fr.pc++; return "jumped"; }
      this.fr.pc = this.fr.ins.length;
      return "jumped";
    }

    update(dt) {
      if (!this.running) return;
      this.time += dt;

      if (this.waitT > 0) {
        this.waitT -= dt;
        if (this.waitT > 0) return;
        this.waitT = 0; this.fr.pc++;
        if (this.step) return this.halt("1行実行しました");
      }
      if (this.waitC) {
        const w = this.waitC; w.t += dt;
        let ok;
        try { ok = w.ins.cond(this.env); } catch (e) { return this.alarm(e.message, this.fr, this.fr.pc); }
        if (ok) { this.waitC = null; this.env.onWait(null); this.fr.pc++; }
        else if (w.ins.lbl !== null && w.t >= this.env.getTimeout()) {
          this.waitC = null; this.env.onWait(null); this.fr.pc = this.fr.labels[w.ins.lbl];
        } else return;
        if (this.step) return this.halt("1行実行しました");
      }

      // 動作命令が来るまで、ほかの命令をまとめて実行
      let guard = 2000;
      while (!this.cur) {
        if (--guard < 0) return; // 動作のない無限ループでも画面が固まらないよう一旦戻る
        const fr = this.fr;
        if (fr.pc >= fr.ins.length) {
          if (this.stack.length > 1) { this.stack.pop(); this.fr.pc++; continue; }
          return this.finish();
        }
        const ins = fr.ins[fr.pc];
        this.env.onLine(fr.name, fr.pc);
        if (ins.type === "motion") {
          const seg = this.makeSeg(ins, this.env.getQ(), fr, fr.pc);
          if (!seg) return;
          this.cur = { seg, t: 0, ins, fr, line: fr.pc };
          break;
        }
        let r;
        try { r = this.instant(ins, fr); } catch (e) { return this.alarm(e.message, fr, fr.pc); }
        if (r === "wait") return;
        if (r !== "jumped") fr.pc++;
        if (this.step) return this.halt("1行実行しました");
      }

      const c = this.cur;
      c.t += dt;
      if (this.nxt) this.nxt.t += dt;

      // CNT: 減速中に次の動作命令を重ねて角を丸める（すぐ次の行が動作命令のとき）
      if (!this.nxt && !this.step && c.ins.cnt) {
        const ni = c.fr.ins[c.line + 1];
        const tStart = c.seg.T - c.seg.td * (c.ins.cnt / 100);
        if (ni && ni.type === "motion" && c.t >= tStart) {
          const seg = this.makeSeg(ni, c.seg.q1, c.fr, c.line + 1);
          if (!seg) return;
          this.nxt = { seg, t: c.t - tStart, ins: ni, fr: c.fr, line: c.line + 1 };
          this.env.onLine(c.fr.name, c.line + 1);
        }
      }

      let q = c.seg.qAt(Math.min(c.t, c.seg.T));
      if (this.nxt) {
        const n = this.nxt, qn = n.seg.qAt(Math.min(n.t, n.seg.T));
        q = q.map((v, i) => v + qn[i] - n.seg.q0[i]);
      }
      if (c.seg.error) return this.alarm(c.seg.error, c.fr, c.line);
      if (this.nxt && this.nxt.seg.error) return this.alarm(this.nxt.seg.error, this.nxt.fr, this.nxt.line);
      const L = K.LIMITS, bad = q.findIndex((v, i) => v < L[i][0] - 1e-6 || v > L[i][1] + 1e-6);
      if (bad >= 0) return this.alarm(`J${bad + 1} が可動範囲を超えます`, c.fr, c.line);
      this.env.setQ(q);

      if (c.t >= c.seg.T) {
        if (this.nxt) { this.cur = this.nxt; this.nxt = null; c.fr.pc = this.cur.line; }
        else {
          this.cur = null; c.fr.pc = c.line + 1;
          if (this.step) return this.halt("1行実行しました");
        }
      }
    }
  }

  global.RobotProg = { parseLine, parseExpr, parseCond, format, Executor, JMAX, LMAX, N_UF, N_UT };
})(typeof window !== "undefined" ? window : globalThis);

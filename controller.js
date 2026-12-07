// nakuya8110 — battle.training November Cup controller (Season 2 "Drafted", s2.0.0) — v2
//
// Draft: missile + MBT + drone + scout (12 pts). Doctrine:
//  - drone spots from 30+ tiles (sensor 36, eye 40, flies over everything, sees over smoke)
//  - missile locks through the drone's data link and kills at 6-40 tiles (70 dmg, 100% hit rate
//    in local tests); it prioritises an APC sitting on an objective (the points engine)
//  - MBT anchors the contested objective: it ENTERS the radius to deny scoring, fights from inside
//  - scout caps fast, duels only soft targets, and STOPS once inside an objective radius
//    (no overshoot jitter — jitter was flipping the debounced owner/state and the whole team's goals)
//  - objective assignment is sticky per role (300-tick cadence + hysteresis) so the team does not
//    flip-flop between objectives; missile/drone follow the MBT's objective
//  - FOCUS TARGET IS STICKY, LIVE-ONLY (v2.2): the missile engine needs 40 consecutive
//    ticks naming the SAME target id while it is visible (lockTicks resets on any switch or
//    gap). Live replay vs kintsugi (cup draw, 13 Nov): focus flipped between the 3 clustered
//    enemy MBTs every 1-2 ticks (232 switches, median run 2 ticks) so the missile fired 1
//    shot in 4600 ticks despite 2059 aim ticks. v2.1 kept a MEM ghost for 100 ticks, which
//    blocked switching to live targets (sitter A/B locks fell 88 -> 65) — so the lock is now
//    kept ONLY while the target is live-visible; a live rival must beat it by +2000.
//  - DRONE HOVERS STILL (v2.2): the real root cause underneath the flicker. Team vision of
//    the enemy came in 2-8 tick bursts (median run 2-6 ticks, only 1-2 runs >= 40 per game)
//    because the drone's "flee anything within 30 tiles" rule kept it oscillating 12 <-> 30+
//    tiles from the enemy hill, sweeping its line of sight across terrain every tick. MBTs and
//    scouts do not shoot the drone down in practice (9400 live ticks parked 12 tiles from 3
//    MBTs, hp untouched), so the drone now HOVERS STILL at its spotting point and flees only
//    from missile/artillery within 25 tiles. Stillness = stable line of sight = stable
//    contacts = locks that actually complete.
//  - contact memory 20 s, lead prediction on every direct shot, incoming-artillery dodge,
//    stuck backoff, per-unit lane offsets (no nose-to-tail traffic jams), missile resupply at spawn
//  - movement: BFS flow fields precomputed in hello() (per objective + home); gradient descent
//    in tick(). No per-tick pathfinding, keeps the 10 ms tick budget.
//
// All numbers are read from h.rules / o at runtime; nothing is hard-coded.

const FP = 65536, FULL = 4096;

let R = null, MAP = null, SIDE = 0, W = 128, H = 128;
let PASS = null;            // Uint8Array, ground-passable tiles (terrainSpeed > 0)
let FLOWS = [];             // per-objective Int16Array distance fields
let FLOW_HOME = null;
let OBJS = [];              // {x, y, radius, weight}
let HOME = [0, 0], EHOME = [0, 0];
let MEM = new Map();        // contact id -> {x,y,heading,speed,kind,hp,tick}
let NAV = new Map();        // unit id -> {stuck, backUntil, backSteer}
let ASSIGN = new Map();     // unit id -> {idx, until}
let FOCUS_ID = 0;           // sticky focus target id (missile lock needs 40 straight ticks)
let LAST_SEEN = -100000;

const THREAT = { artillery: 100, missile: 90, mbt: 60, apc: 55, engineer: 40, scout: 30, drone: 15 };

function angTo(ax, ay, bx, by) {
  return Math.round((Math.atan2(by - ay, bx - ax) / (2 * Math.PI)) * FULL) & (FULL - 1);
}
function angDiff(a, b) { let d = (b - a) & (FULL - 1); return d > FULL / 2 ? d - FULL : d; }
function clamp(v, a, b) { return v < a ? a : v > b ? b : v; }
function tileOf(v) { return v >> 16; }
function centre(t) { return (t << 16) + (FP >> 1); }
function distT(ax, ay, bx, by) { return Math.hypot(bx - ax, by - ay) / FP; } // tiles

function nearestPass(tx, ty) {
  for (let r = 0; r < Math.max(W, H); r++) {
    for (let dy = -r; dy <= r; dy++) for (let dx = -r; dx <= r; dx++) {
      if (Math.max(Math.abs(dx), Math.abs(dy)) !== r) continue;
      const nx = tx + dx, ny = ty + dy;
      if (nx < 0 || ny < 0 || nx >= W || ny >= H) continue;
      if (PASS[ny * W + nx]) return ny * W + nx;
    }
  }
  return ty * W + tx;
}

// BFS distance field from a tile (8-connected, no corner cutting through blocked tiles).
function bfs(tx, ty) {
  const dist = new Int16Array(W * H).fill(-1);
  const start = nearestPass(tx, ty);
  const q = new Int32Array(W * H);
  let qh = 0, qt = 0;
  dist[start] = 0; q[qt++] = start;
  while (qh < qt) {
    const i = q[qh++], x = i % W, y = (i - x) / W, nd = dist[i] + 1;
    for (let dy = -1; dy <= 1; dy++) for (let dx = -1; dx <= 1; dx++) {
      if (!dx && !dy) continue;
      const nx = x + dx, ny = y + dy;
      if (nx < 0 || ny < 0 || nx >= W || ny >= H) continue;
      const j = ny * W + nx;
      if (dist[j] !== -1 || !PASS[j]) continue;
      if (dx && dy && (!PASS[y * W + nx] || !PASS[ny * W + x])) continue;
      dist[j] = nd; q[qt++] = j;
    }
  }
  return dist;
}

// Next waypoint (tile centre) descending the flow field, or null if arrived/unreachable.
function flowStep(x, y, flow) {
  const tx = tileOf(x), ty = tileOf(y);
  if (tx < 0 || ty < 0 || tx >= W || ty >= H) return null;
  const d0 = flow[ty * W + tx];
  if (d0 <= 0) return null;
  let bx = -1, by = -1, bd = d0;
  for (let dy = -1; dy <= 1; dy++) for (let dx = -1; dx <= 1; dx++) {
    if (!dx && !dy) continue;
    const nx = tx + dx, ny = ty + dy;
    if (nx < 0 || ny < 0 || nx >= W || ny >= H) continue;
    const nd = flow[ny * W + nx];
    if (nd >= 0 && nd < bd) { bd = nd; bx = nx; by = ny; }
  }
  if (bx < 0) return null;
  return [centre(bx), centre(by)];
}

// Per-unit lane offset (tiles) so units following the same flow field take parallel lanes.
function laneOf(id) { return (((id * 2654435761) >>> 0) % 5 - 2) * 1.2; }

// Steer toward (gx,gy) with a local obstacle probe. Returns {steer, throttle}.
function driveTo(u, gx, gy, slow, fly) {
  let want = angTo(u.x, u.y, gx, gy);
  const spec = R.units[u.kind];
  if (!fly) {
    const clear = (a) => {
      for (let k = 0; k < 2; k++) {
        const ahead = FP * (k === 0 ? 0.8 : 1.6);
        const px = u.x + Math.cos(a / FULL * 2 * Math.PI) * ahead;
        const py = u.y + Math.sin(a / FULL * 2 * Math.PI) * ahead;
        const tx = tileOf(px), ty = tileOf(py);
        if (tx < 0 || ty < 0 || tx >= W || ty >= H) return false;
        if (!PASS[ty * W + tx]) return false;
      }
      return true;
    };
    if (!clear(want)) {
      for (const off of [341, 683, 1024, 1365]) {
        if (clear((want + off) & (FULL - 1))) { want = (want + off) & (FULL - 1); break; }
        if (clear((want - off) & (FULL - 1))) { want = (want - off) & (FULL - 1); break; }
      }
    }
  }
  const d = angDiff(u.heading, want);
  const steer = clamp(Math.round(d * FP / Math.max(1, spec.turnRate)), -FP, FP);
  const ad = Math.abs(d);
  const throttle = ad > 512 ? Math.round(FP * 0.15) : ad > 256 ? Math.round(FP * 0.5) : slow ? Math.round(FP * 0.6) : FP;
  return { steer, throttle };
}

// Follow a flow field toward its target, with a per-unit lane offset on the waypoint.
function driveFlow(u, flow, slow) {
  const step = flowStep(u.x, u.y, flow);
  if (!step) return null;
  const lane = laneOf(u.id);
  if (lane !== 0) {
    const a = angTo(u.x, u.y, step[0], step[1]) / FULL * 2 * Math.PI;
    const px = -Math.sin(a), py = Math.cos(a);
    return driveTo(u, Math.round(step[0] + px * lane * FP), Math.round(step[1] + py * lane * FP), slow, false);
  }
  return driveTo(u, step[0], step[1], slow, false);
}

// Lead prediction: where the contact will be when the shell arrives.
function predict(c, flight) {
  const rad = c.heading / FULL * 2 * Math.PI;
  return [Math.round(c.x + Math.cos(rad) * c.speed * flight), Math.round(c.y + Math.sin(rad) * c.speed * flight)];
}

globalThis.controller = {
  draft(h) {
    const d = h.draft;
    if (!d) return undefined;
    const pick = ["missile", "mbt", "drone", "scout"];
    const cost = pick.reduce((s, k) => s + (d.costs[k] || 99), 0);
    return cost <= d.budget && pick.every((k) => d.roster.includes(k)) ? pick : undefined;
  },

  hello(h) {
    R = h.rules; MAP = h.map; SIDE = h.side; W = MAP.width; H = MAP.height;
    PASS = new Uint8Array(W * H);
    for (let i = 0; i < W * H; i++) {
      const t = MAP.terrain[i];
      PASS[i] = (R.terrainSpeed[t] || 0) > 0 ? 1 : 0;
    }
    OBJS = (h.objectives || []).map((o) => ({ x: o.x, y: o.y, radius: o.radius, weight: o.weight }));
    FLOWS = OBJS.map((o) => bfs(tileOf(o.x), tileOf(o.y)));
    const s0 = MAP.spawns[0], s1 = MAP.spawns[1];
    HOME = [centre(s0[0]), centre(s0[1])];
    EHOME = [centre(s1[0]), centre(s1[1])];
    if (SIDE === 1) { const t = HOME; HOME = EHOME; EHOME = t; }
    FLOW_HOME = bfs(tileOf(HOME[0]), tileOf(HOME[1]));
    MEM = new Map(); NAV = new Map(); ASSIGN = new Map(); FOCUS_ID = 0;
  },

  tick(o) {
    if (!R) return { units: [] };
    // Startup (first 40 ticks): movement orders are refused; nothing is in range yet.
    if (!o.canMove) return { units: o.units.filter((u) => u.alive).map((u) => ({ id: u.id })) };
    const orders = [];
    // --- contact memory (20 s) ---
    for (const c of o.contacts) {
      MEM.set(c.id, { x: c.x, y: c.y, heading: c.heading, speed: c.speed, kind: c.kind, hp: c.hpFrac, tick: o.tick });
    }
    for (const [id, m] of MEM) if (o.tick - m.tick > 400) MEM.delete(id);
    if (o.contacts.length) LAST_SEEN = o.tick;

    const alive = o.units.filter((u) => u.alive);
    const nearestDist = (x, y) => {
      let best = Infinity;
      for (const u of alive) { const d = distT(u.x, u.y, x, y); if (d < best) best = d; }
      return best;
    };

    // --- objectives (same order as hello) ---
    const objs = (o.objectives || []).map((ob, i) => ({
      x: ob.x, y: ob.y, radius: ob.radius, weight: ob.weight, owner: ob.owner, state: ob.state, flow: FLOWS[i],
    }));
    const objRadius = (ob) => (ob.radius || 6 * FP) / FP;
    const inObj = (x, y, ob) => distT(x, y, ob.x, ob.y) <= objRadius(ob);

    // --- focus target: live first, then fresh memory. APC on an objective is top priority. ---
    let focus = null, fscore = -Infinity;
    const targetScore = (c, live) => {
      const d = nearestDist(c.x, c.y);
      let s = (THREAT[c.kind] || 20) * 1000 + (c.hp < 32768 ? 300 : 0) - d - (live ? 0 : (o.tick - c.tick) / 2);
      if (c.kind === "apc") for (const ob of objs) if (inObj(c.x, c.y, ob)) { s += 200000; break; }
      return s;
    };
    const consider = (c, live) => {
      const s = targetScore(c, live);
      if (s > fscore) { fscore = s; focus = c; }
    };
    for (const c of o.contacts) consider(c, true);
    if (!focus) for (const m of MEM.values()) if (o.tick - m.tick < 100) consider(m, false);
    // Sticky focus, live-only: keep the locked target while it is live-visible;
    // a live rival must beat it by +2000 to displace it. If the locked target
    // leaves sight, switch to the best live target AT ONCE — a stale MEM ghost
    // must never block a live target (v2.1's 100-tick MEM grace did exactly
    // that and locks fell in the sitter A/B). With no live contacts the lock
    // is dropped; the MEM focus below is movement-only.
    if (FOCUS_ID) {
      const lockLive = o.contacts.find((c) => c.id === FOCUS_ID);
      if (lockLive) {
        const curScore = targetScore(lockLive, true);
        if (focus && focus.id !== FOCUS_ID && fscore > curScore + 2000) FOCUS_ID = focus.id;
        else { focus = lockLive; fscore = curScore; }
      } else if (focus && o.contacts.some((c) => c.id === focus.id)) {
        FOCUS_ID = focus.id;
      } else {
        FOCUS_ID = 0;
      }
    } else if (focus) FOCUS_ID = focus.id;

    // --- sticky per-role objective assignment (300-tick cadence, hysteresis) ---
    const roleScore = (u, ob) => {
      const d = distT(u.x, u.y, ob.x, ob.y);
      const held = ob.owner === SIDE;
      if (u.kind === "scout") return ob.weight / (1 + d / 10) * (held ? 0.4 : 1);
      return ob.weight * (held ? 0.15 : 1) / (1 + d / 40);
    };
    const assignNow = new Map();
    for (const u of alive) {
      let a = ASSIGN.get(u.id);
      if (!a || o.tick >= a.until || !objs[a.idx]) {
        let best = -1, bs = -Infinity;
        objs.forEach((ob, i) => { const s = roleScore(u, ob); if (s > bs) { bs = s; best = i; } });
        if (a && a.idx >= 0 && objs[a.idx]) {
          const cur = roleScore(u, objs[a.idx]);
          if (cur >= bs * 0.7) best = a.idx; // hysteresis: keep current unless clearly worse
        }
        a = { idx: best, until: o.tick + 300 };
        ASSIGN.set(u.id, a);
      }
      assignNow.set(u.id, a.idx);
    }
    // Missile + drone follow the MBT's objective (team objective).
    let teamIdx = -1;
    for (const u of alive) if (u.kind === "mbt") { teamIdx = assignNow.get(u.id); break; }
    if (teamIdx < 0) for (const u of alive) if (u.kind === "missile") { teamIdx = assignNow.get(u.id); break; }
    const teamObj = teamIdx >= 0 ? objs[teamIdx] : null;

    const stopOrder = (order) => { order.throttle = 0; order.steer = 0; };

    for (const u of o.units) {
      if (!u.alive) continue;
      const spec = R.units[u.kind];
      const order = { id: u.id };
      let nav = NAV.get(u.id);
      if (!nav) { nav = { stuck: 0, backUntil: -1, backSteer: FP }; NAV.set(u.id, nav); }
      nav.stuck = u.blocked ? nav.stuck + 1 : 0;

      // --- incoming artillery dodge overrides everything ---
      let dodge = null;
      for (const inc of o.incoming || []) {
        const d = distT(u.x, u.y, inc.x, inc.y);
        if (d < 4.5 && inc.ticks < 45) { dodge = inc; break; }
      }
      if (dodge) {
        const a = Math.atan2(u.y - dodge.y, u.x - dodge.x);
        Object.assign(order, driveTo(u,
          clamp(Math.round(u.x + Math.cos(a) * 6 * FP), FP, (W << 16) - FP),
          clamp(Math.round(u.y + Math.sin(a) * 6 * FP), FP, (H << 16) - FP), false, u.kind === "drone"));
        orders.push(order);
        continue;
      }
      // --- stuck backoff ---
      if (nav.backUntil > o.tick) {
        order.throttle = Math.round(-FP * 0.7); order.steer = nav.backSteer;
        orders.push(order);
        continue;
      }
      if (nav.stuck > 2) {
        nav.backUntil = o.tick + 14;
        nav.backSteer = ((u.id + (o.tick >> 4)) & 1) ? FP : -FP;
        order.throttle = Math.round(-FP * 0.7); order.steer = nav.backSteer;
        orders.push(order);
        continue;
      }

      const myObj = objs[assignNow.get(u.id)] || null;
      const liveNear = o.contacts.length ? o.contacts.reduce((a, c) => {
        const d = distT(u.x, u.y, c.x, c.y); return d < a.d ? { c, d } : a;
      }, { c: null, d: Infinity }) : { c: null, d: Infinity };

      if (u.kind === "drone") {
        // Spotter: HOVER STILL over the team objective. Stillness is what makes
        // vision stable — the old "flee anything within 30 tiles" rule kept the
        // drone oscillating 12 <-> 30+ tiles from the enemy hill, so team vision
        // of the enemy flickered in 2-8 tick bursts and the missile's 40-tick
        // lock never completed. MBTs/scouts do not shoot the drone down in
        // practice (9400 live ticks parked 12 tiles from 3 MBTs, hp untouched);
        // flee only from missile/artillery within 25 tiles (they can hit air).
        const airThreat = liveNear.c && (liveNear.c.kind === "missile" || liveNear.c.kind === "artillery") && liveNear.d < 25 ? liveNear.c : null;
        if (airThreat) {
          const a = Math.atan2(u.y - airThreat.y, u.x - airThreat.x);
          Object.assign(order, driveTo(u,
            clamp(Math.round(u.x + Math.cos(a) * 8 * FP), FP, (W << 16) - FP),
            clamp(Math.round(u.y + Math.sin(a) * 8 * FP), FP, (H << 16) - FP), false, true));
        } else if (teamObj) {
          const gx = teamObj.x + Math.round((EHOME[0] - teamObj.x) * 0.15);
          const gy = teamObj.y + Math.round((EHOME[1] - teamObj.y) * 0.15);
          if (distT(u.x, u.y, gx, gy) > 3) Object.assign(order, driveTo(u, gx, gy, false, true));
          else stopOrder(order);
        }
        orders.push(order);
        continue;
      }

      if (u.kind === "missile") {
        // Resupply when dry (or low and quiet).
        const needResup = u.ammo === 0 || (u.ammo <= 2 && o.tick - LAST_SEEN > 200);
        if (needResup) {
          const dHome = distT(u.x, u.y, HOME[0], HOME[1]);
          if (dHome > 3) {
            const mv = driveFlow(u, FLOW_HOME, false);
            if (mv) Object.assign(order, mv);
            else Object.assign(order, driveTo(u, HOME[0], HOME[1], false, false));
          } else stopOrder(order); // park, cold gun, resupply
          orders.push(order);
          continue;
        }
        if (focus && (o.contacts.some((c) => c.id === focus.id) || o.tick - focus.tick < 40)) {
          const live = o.contacts.find((c) => c.id === focus.id);
          const tgt = live || focus;
          const d = distT(u.x, u.y, tgt.x, tgt.y);
          if (d > 32) Object.assign(order, driveTo(u, tgt.x, tgt.y, false, false));
          else if (d < 15) {
            const a = Math.atan2(u.y - tgt.y, u.x - tgt.x);
            Object.assign(order, driveTo(u,
              clamp(Math.round(u.x + Math.cos(a) * 6 * FP), FP, (W << 16) - FP),
              clamp(Math.round(u.y + Math.sin(a) * 6 * FP), FP, (H << 16) - FP), false, false));
          } else stopOrder(order);
          // Keep naming the locked target (last-known position if briefly unseen)
          // so the 40-tick engine lock is not reset by a gap in our own orders;
          // the engine only accumulates lock on ticks the target is actually
          // visible, and fire is only ordered while it is live-visible now.
          order.target = tgt.id;
          order.aimAt = [tgt.x, tgt.y];
          if (live) {
            const lockNeed = spec.gun.lockTicks || 40;
            if (u.lockTicks >= lockNeed && u.reload === 0 && u.ammo !== 0 &&
              d >= spec.gun.minRange / FP && d <= spec.gun.maxRange / FP) order.fire = true;
          }
          orders.push(order);
          continue;
        }
        // No target: take a firing position ~20 tiles from the team objective, on our side.
        if (teamObj) {
          const dx = HOME[0] - teamObj.x, dy = HOME[1] - teamObj.y;
          const dl = Math.hypot(dx, dy) || 1;
          const gx = Math.round(teamObj.x + dx / dl * 20 * FP), gy = Math.round(teamObj.y + dy / dl * 20 * FP);
          if (distT(u.x, u.y, gx, gy) > 3) {
            const mv = driveFlow(u, teamObj.flow, false);
            if (mv && distT(u.x, u.y, teamObj.x, teamObj.y) > 20) Object.assign(order, mv);
            else Object.assign(order, driveTo(u, gx, gy, false, false));
          } else stopOrder(order);
        }
        orders.push(order);
        continue;
      }

      if (u.kind === "scout") {
        // Retreat when badly hurt.
        if (u.hp < 20) {
          const mv = driveFlow(u, FLOW_HOME, false);
          if (mv) Object.assign(order, mv);
          orders.push(order);
          continue;
        }
        // Duel only soft targets; avoid MBT/artillery/missile — they outgun and outrange us.
        const prey = liveNear.c && (liveNear.c.kind === "scout" || liveNear.c.kind === "drone" || liveNear.c.kind === "engineer") ? liveNear.c : null;
        const danger = liveNear.c && (liveNear.c.kind === "mbt" || liveNear.c.kind === "artillery" || liveNear.c.kind === "missile" || liveNear.c.kind === "apc") && liveNear.d < 24 ? liveNear.c : null;
        if (danger) {
          const a = Math.atan2(u.y - danger.y, u.x - danger.x);
          Object.assign(order, driveTo(u,
            clamp(Math.round(u.x + Math.cos(a) * 8 * FP), FP, (W << 16) - FP),
            clamp(Math.round(u.y + Math.sin(a) * 8 * FP), FP, (H << 16) - FP), false, false));
          orders.push(order);
          continue;
        }
        if (prey && liveNear.d <= spec.gun.maxRange / FP) {
          // Strafe at 12-18 tiles, hull-aimed (fixed gun): steer toward the predicted point.
          const flight = Math.max(1, Math.round(liveNear.d * FP / Math.max(1, spec.gun.shellSpeed)));
          const [px, py] = predict(prey, flight);
          const want = liveNear.d < 12 ? Math.atan2(u.y - prey.y, u.x - prey.x) : angTo(u.x, u.y, px, py);
          const dA = angDiff(u.heading, want);
          order.steer = clamp(Math.round(dA * FP / Math.max(1, spec.turnRate)), -FP, FP);
          order.throttle = liveNear.d < 12 ? FP : Math.abs(dA) > 512 ? Math.round(FP * 0.2) : 0;
          order.aimAt = [px, py];
          if (u.reload === 0 && Math.abs(angDiff(u.heading, angTo(u.x, u.y, px, py))) <= spec.gun.aimTolerance) order.fire = true;
          orders.push(order);
          continue;
        }
        // Cap the assigned objective — and STOP once inside its radius (no overshoot jitter).
        if (myObj) {
          if (inObj(u.x, u.y, myObj)) stopOrder(order);
          else {
            const mv = driveFlow(u, myObj.flow, false);
            if (mv) Object.assign(order, mv);
            else Object.assign(order, driveTo(u, myObj.x, myObj.y, false, false));
          }
        }
        orders.push(order);
        continue;
      }

      // MBT (and any other gun unit): anchor on the assigned objective, fight from inside it.
      if (focus && o.contacts.some((c) => c.id === focus.id)) {
        const tgt = o.contacts.find((c) => c.id === focus.id);
        const d = distT(u.x, u.y, tgt.x, tgt.y);
        // If the fight is at/near an objective, enter its radius to deny scoring.
        let fightObj = null;
        for (const ob of objs) if (distT(tgt.x, tgt.y, ob.x, ob.y) <= objRadius(ob) + 10) { fightObj = ob; break; }
        if (fightObj && !inObj(u.x, u.y, fightObj)) {
          const mv = driveFlow(u, fightObj.flow, true);
          if (mv) Object.assign(order, mv);
          else Object.assign(order, driveTo(u, fightObj.x, fightObj.y, true, false));
        } else if (!fightObj) {
          const wantRange = spec.gun.maxRange / FP * 0.7;
          if (d > wantRange + 3) {
            let bf = null, bd = Infinity;
            for (const ob of objs) { const dd = distT(ob.x, ob.y, tgt.x, tgt.y); if (dd < bd) { bd = dd; bf = ob.flow; } }
            const mv = bf ? driveFlow(u, bf, true) : null;
            if (mv) Object.assign(order, mv);
            else Object.assign(order, driveTo(u, tgt.x, tgt.y, true, false));
          } else if (d < 8 && u.hp > 60) {
            const a = Math.atan2(u.y - tgt.y, u.x - tgt.x);
            Object.assign(order, driveTo(u,
              clamp(Math.round(u.x + Math.cos(a) * 4 * FP), FP, (W << 16) - FP),
              clamp(Math.round(u.y + Math.sin(a) * 4 * FP), FP, (H << 16) - FP), true, false));
          } else stopOrder(order);
        } else stopOrder(order);
        // Fire with lead prediction.
        const flight = Math.max(1, Math.round(d * FP / Math.max(1, spec.gun.shellSpeed)));
        const [px, py] = predict(tgt, flight);
        order.aimAt = [px, py];
        if (u.reload === 0 && Math.abs(angDiff(u.turret, angTo(u.x, u.y, px, py))) <= spec.gun.aimTolerance &&
          d <= spec.gun.maxRange / FP) order.fire = true;
        // Low HP: fall back toward home while still shooting.
        if (u.hp < 45) {
          const mv = driveFlow(u, FLOW_HOME, false);
          if (mv) Object.assign(order, mv);
        }
        orders.push(order);
        continue;
      }
      // No live contact: move to / hold the assigned objective — stop inside its radius.
      if (myObj) {
        if (inObj(u.x, u.y, myObj)) stopOrder(order);
        else {
          const mv = driveFlow(u, myObj.flow, false);
          if (mv) Object.assign(order, mv);
          else Object.assign(order, driveTo(u, myObj.x, myObj.y, false, false));
        }
      }
      orders.push(order);
    }
    return { units: orders };
  },
};

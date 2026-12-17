// Original Season 3 (s3.0.1) Combined Arms Tank-Commander Controller for battle.training
// Runtime: QuickJS ES2023 | Fixed-point Q16.16 (FP = 65536) | 4096-unit angles | 20 Hz

"use strict";

const FP = 65536;
const HALF_FP = 32768;
const FULL_TURN = 4096;
const HALF_TURN = 2048;
const RAD_TO_ANG = FULL_TURN / (2 * Math.PI);
const ANG_TO_RAD = (2 * Math.PI) / FULL_TURN;

let G = null;

function clampInt(v, lo, hi) {
  const n = Math.round(v);
  if (n < lo) return lo;
  if (n > hi) return hi;
  return n | 0;
}

function normAngle(a) {
  let r = Math.round(a) % FULL_TURN;
  if (r < 0) r += FULL_TURN;
  return r | 0;
}

function angleDiff(target, current) {
  let d = (target - current) % FULL_TURN;
  if (d > HALF_TURN) d -= FULL_TURN;
  if (d < -HALF_TURN) d += FULL_TURN;
  return d | 0;
}

function angleTo(dx, dy) {
  if (dx === 0 && dy === 0) return 0;
  return normAngle(Math.atan2(dy, dx) * RAD_TO_ANG);
}

function isPassableTile(passable, w, h, tx, ty) {
  if (tx < 0 || ty < 0 || tx >= w || ty >= h) return false;
  return passable[ty * w + tx] === 1;
}

/**
 * Build a 4-connected BFS distance field from a target tile (or passable ring around it
 * if the exact center is impassable, such as a city plaza monument).
 */
function buildBFSField(passable, queue, w, h, goalTx, goalTy, radiusTiles) {
  const total = w * h;
  const dist = new Int16Array(total);
  dist.fill(-1);

  let head = 0;
  let tail = 0;

  const gx = clampInt(goalTx, 0, w - 1);
  const gy = clampInt(goalTy, 0, h - 1);
  const centerIdx = gy * w + gx;

  if (passable[centerIdx] === 1) {
    dist[centerIdx] = 0;
    queue[tail++] = centerIdx;
  } else {
    // Seed from nearest passable tiles within radius (handles plaza monuments / rock outcrops)
    const maxR = Math.max(2, Math.min(8, Math.ceil(radiusTiles || 3)));
    for (let r = 1; r <= maxR && tail === 0; r++) {
      for (let dy = -r; dy <= r; dy++) {
        for (let dx = -r; dx <= r; dx++) {
          if (Math.abs(dx) !== r && Math.abs(dy) !== r) continue;
          const nx = gx + dx;
          const ny = gy + dy;
          if (nx < 0 || ny < 0 || nx >= w || ny >= h) continue;
          const idx = ny * w + nx;
          if (passable[idx] === 1) {
            dist[idx] = 0;
            queue[tail++] = idx;
          }
        }
      }
    }
  }

  while (head < tail) {
    const idx = queue[head++];
    const cx = idx % w;
    const cy = (idx / w) | 0;
    const nd = dist[idx] + 1;

    // 4-connected cardinal neighbors only (strict Season 3 corner rule)
    if (cx + 1 < w) {
      const ni = idx + 1;
      if (dist[ni] === -1 && passable[ni] === 1) {
        dist[ni] = nd;
        queue[tail++] = ni;
      }
    }
    if (cx - 1 >= 0) {
      const ni = idx - 1;
      if (dist[ni] === -1 && passable[ni] === 1) {
        dist[ni] = nd;
        queue[tail++] = ni;
      }
    }
    if (cy + 1 < h) {
      const ni = idx + w;
      if (dist[ni] === -1 && passable[ni] === 1) {
        dist[ni] = nd;
        queue[tail++] = ni;
      }
    }
    if (cy - 1 >= 0) {
      const ni = idx - w;
      if (dist[ni] === -1 && passable[ni] === 1) {
        dist[ni] = nd;
        queue[tail++] = ni;
      }
    }
  }

  return dist;
}

/**
 * Check if a direct-fire shot from (ux, uy) to (ax, ay) risks hitting a friendly ground hull.
 */
function hasFriendlyInLineOfFire(shooter, aimX, aimY, units, rules) {
  const vx = aimX - shooter.x;
  const vy = aimY - shooter.y;
  const lenSq = vx * vx + vy * vy;
  if (lenSq < 1) return false;

  for (let i = 0; i < units.length; i++) {
    const f = units[i];
    if (!f.alive || f.id === shooter.id || f.kind === "drone") continue;
    const fx = f.x - shooter.x;
    const fy = f.y - shooter.y;
    const dot = fx * vx + fy * vy;
    if (dot <= 0 || dot >= lenSq) continue;

    // Perpendicular distance squared = |f x v|^2 / |v|^2
    const cross = fx * vy - fy * vx;
    const fSpec = rules.units && rules.units[f.kind];
    const fRad = (fSpec && fSpec.radius) ? fSpec.radius : Math.round(0.6 * FP);
    const margin = fRad + Math.round(0.75 * FP);
    if (cross * cross <= margin * margin * lenSq) {
      return true;
    }
  }
  return false;
}

/**
 * Lightweight tile-step line-of-fire check to avoid wasting finite MBT/direct shells
 * into buildings (class 8), ruins (class 6), or dense forest (>= forestStopsShellsAfter).
 */
function isDirectShotClearOfCover(ux, uy, ax, ay, map, rules) {
  const w = map.width;
  const h = map.height;
  const terrain = map.terrain;
  const maxForest = (rules && rules.forestStopsShellsAfter) ? rules.forestStopsShellsAfter : 4;

  const dx = ax - ux;
  const dy = ay - uy;
  const distTiles = Math.hypot(dx, dy) / FP;
  if (distTiles < 1.0) return true;

  const steps = Math.min(34, Math.ceil(distTiles * 1.15));
  const stepX = dx / steps;
  const stepY = dy / steps;

  let forestCount = 0;
  let lastIdx = -1;

  for (let s = 1; s < steps; s++) {
    const tx = ((ux + stepX * s) / FP) | 0;
    const ty = ((uy + stepY * s) / FP) | 0;
    if (tx < 0 || ty < 0 || tx >= w || ty >= h) return false;
    const idx = ty * w + tx;
    if (idx === lastIdx) continue;
    lastIdx = idx;

    const cls = terrain[idx];
    // Class 6 = ruin (blocks direct shells), Class 8 = building (blocks direct shells)
    if (cls === 6 || cls === 8) return false;
    if (cls === 1) {
      forestCount++;
      if (forestCount >= maxForest) return false;
    }
  }
  return true;
}

/**
 * Check if a point is inside any active smoke cloud.
 */
function isInsideSmoke(x, y, smokes) {
  if (!smokes || smokes.length === 0) return false;
  for (let i = 0; i < smokes.length; i++) {
    const sm = smokes[i];
    const r = sm.radius || 4 * FP;
    const dx = x - sm.x;
    const dy = y - sm.y;
    if (dx * dx + dy * dy <= r * r) return true;
  }
  return false;
}

/**
 * Check if a friendly mine already exists near (x, y).
 */
function hasNearbyMine(x, y, mines, minDistFP) {
  if (!mines || mines.length === 0) return false;
  const limSq = minDistFP * minDistFP;
  for (let i = 0; i < mines.length; i++) {
    const m = mines[i];
    const dx = x - m.x;
    const dy = y - m.y;
    if (dx * dx + dy * dy <= limSq) return true;
  }
  return false;
}

/**
 * Follow a 4-connected BFS distance field from (u.x, u.y) with 1-tile straight lookahead.
 */
function getBFSSteerAngle(u, field, passable, w, h, fallbackX, fallbackY) {
  const tx = clampInt((u.x / FP) | 0, 0, w - 1);
  const ty = clampInt((u.y / FP) | 0, 0, h - 1);
  const curIdx = ty * w + tx;
  let bestD = field[curIdx];
  let bestX = tx;
  let bestY = ty;
  let bestDirX = 0;
  let bestDirY = 0;

  // Check 4 cardinal neighbors
  const dxs = [1, -1, 0, 0];
  const dys = [0, 0, 1, -1];
  for (let i = 0; i < 4; i++) {
    const nx = tx + dxs[i];
    const ny = ty + dys[i];
    if (nx < 0 || ny < 0 || nx >= w || ny >= h) continue;
    const nd = field[ny * w + nx];
    if (nd >= 0 && (bestD < 0 || nd < bestD)) {
      bestD = nd;
      bestX = nx;
      bestY = ny;
      bestDirX = dxs[i];
      bestDirY = dys[i];
    }
  }

  if (bestD < 0) {
    return angleTo(fallbackX - u.x, fallbackY - u.y);
  }

  // Optional 1-tile straight lookahead if continuing in the same direction decreases distance
  if (bestDirX !== 0 || bestDirY !== 0) {
    const lx = bestX + bestDirX;
    const ly = bestY + bestDirY;
    if (lx >= 0 && ly >= 0 && lx < w && ly < h && passable[ly * w + lx] === 1) {
      const ld = field[ly * w + lx];
      if (ld >= 0 && ld < bestD) {
        bestX = lx;
        bestY = ly;
      }
    }
  }

  const targetX = bestX * FP + HALF_FP;
  const targetY = bestY * FP + HALF_FP;
  return angleTo(targetX - u.x, targetY - u.y);
}

/**
 * Compute 2-step iterative ballistic lead point for direct-fire weapons.
 */
function computeLeadPoint(shooter, target, mem, shellSpeed, mapW, mapH) {
  const vx = mem ? mem.vx : 0;
  const vy = mem ? mem.vy : 0;
  const speed = shellSpeed > 0 ? shellSpeed : 2 * FP;

  let dx = target.x - shooter.x;
  let dy = target.y - shooter.y;
  let dist = Math.hypot(dx, dy);
  let t = Math.min(20, dist / speed);

  let px = target.x + vx * t;
  let py = target.y + vy * t;

  // Refine once for moving targets
  const dist2 = Math.hypot(px - shooter.x, py - shooter.y);
  const t2 = Math.min(20, dist2 / speed);
  px = target.x + vx * t2;
  py = target.y + vy * t2;

  const maxX = mapW * FP - 1;
  const maxY = mapH * FP - 1;
  return [clampInt(px, 0, maxX), clampInt(py, 0, maxY)];
}

/**
 * Validate a candidate draft against h.draft rules.
 */
function validateDraft(candidate, draftRules) {
  if (!draftRules || !Array.isArray(candidate)) return undefined;
  const minN = draftRules.min || 3;
  const maxN = draftRules.max || 5;
  const budget = draftRules.budget || 12;
  const costs = draftRules.costs || {};
  const roster = draftRules.roster || [];

  if (candidate.length < minN || candidate.length > maxN) return undefined;
  let total = 0;
  for (let i = 0; i < candidate.length; i++) {
    const k = candidate[i];
    if (roster.length > 0 && roster.indexOf(k) === -1) return undefined;
    const c = costs[k];
    if (typeof c !== "number") return undefined;
    total += c;
  }
  if (total > budget) return undefined;
  return candidate;
}

const KIND_PRIORITY = {
  missile: 125,
  artillery: 118,
  apc: 110,
  mbt: 102,
  engineer: 90,
  drone: 86,
  scout: 76,
};

globalThis.controller = {
  draft(h) {
    if (!h || !h.draft) return undefined;
    const family = (h.map && h.map.family) ? h.map.family : "nature";

    let desired;
    if (family === "city" || family === "bridge") {
      // 4 + 3 + 3 + 2 = 12 pts: MBT anchor, 2x-cap AA APC, mine/smoke Engineer, AA Scout
      desired = ["mbt", "apc", "engineer", "scout"];
    } else {
      // Nature (70%): 4 + 4 + 2 + 2 = 12 pts: MBT + lofted Missile + Drone spotter + AA Scout
      desired = ["mbt", "missile", "drone", "scout"];
    }

    const valid = validateDraft(desired, h.draft);
    if (valid) return valid;

    // Safe fallback if costs ever shift
    const fallback = validateDraft(["mbt", "mbt", "scout", "scout"], h.draft);
    return fallback || h.draft.default;
  },

  hello(h) {
    const map = h.map;
    const rules = h.rules || {};
    const w = map.width;
    const hgt = map.height;
    const total = w * hgt;
    const terrain = map.terrain;
    const terrainSpeed = rules.terrainSpeed || [65536, 32768, 0, 39322, 0, 104858, 0, 65536, 0];

    // Precompute passability strictly from rules.terrainSpeed[cls] > 0
    const passable = new Uint8Array(total);
    for (let i = 0; i < total; i++) {
      const cls = terrain[i];
      passable[i] = (terrainSpeed[cls] || 0) > 0 ? 1 : 0;
    }

    // Reusable BFS queue to keep memory footprint tiny (<< 32 MiB)
    const queue = new Int32Array(total);

    // Precompute 4-connected BFS distance fields for every objective
    const objectives = h.objectives || [];
    const objFields = new Array(objectives.length);
    for (let i = 0; i < objectives.length; i++) {
      const obj = objectives[i];
      const gx = (obj.x / FP) | 0;
      const gy = (obj.y / FP) | 0;
      const radTiles = (obj.radius || 3 * FP) / FP;
      objFields[i] = buildBFSField(passable, queue, w, hgt, gx, gy, radTiles);
    }

    // Precompute 4-connected BFS distance field back to own spawn for ammo resupply
    const spawns = map.spawns || [[10, 10], [w - 10, hgt - 10]];
    const mySpawn = spawns[h.side] || spawns[0];
    const enemySpawn = spawns[1 - h.side] || spawns[1] || [w - mySpawn[0], hgt - mySpawn[1]];
    const spawnField = buildBFSField(passable, queue, w, hgt, mySpawn[0], mySpawn[1], 3);

    G = {
      side: h.side,
      family: map.family || "nature",
      rules,
      map,
      w,
      h: hgt,
      passable,
      objFields,
      spawnField,
      mySpawnFP: [mySpawn[0] * FP + HALF_FP, mySpawn[1] * FP + HALF_FP],
      enemySpawnFP: [enemySpawn[0] * FP + HALF_FP, enemySpawn[1] * FP + HALF_FP],
      memory: new Map(), // enemyId -> { id, kind, x, y, vx, vy, hpFrac, lastTick, seenNow }
      unstuck: new Map(), // unitId -> { untilTick, dir }
      resupplying: new Set(), // unitIds currently heading to spawn for ammo
      lastSayTick: -100,
    };
  },

  tick(o) {
    if (!G || !o || !o.units) return { units: [] };

    const { rules, map, w, h, passable, objFields, spawnField, memory, unstuck, resupplying } = G;
    const tick = o.tick | 0;
    const units = o.units;
    const contacts = o.contacts || [];
    const objectives = o.objectives || [];
    const incoming = o.incoming || [];
    const smokes = o.smokes || [];
    const mines = o.mines || [];
    const centreOpensAt = rules.centreOpensAt || 0;
    const centreOpen = tick >= centreOpensAt;
    const resupplyRadius = (rules.resupply && rules.resupply.radius) ? rules.resupply.radius : 3 * FP;

    // 1. Update contact memory with velocity estimation
    for (const entry of memory.values()) {
      entry.seenNow = false;
    }

    for (let i = 0; i < contacts.length; i++) {
      const c = contacts[i];
      const prev = memory.get(c.id);
      let vx = 0;
      let vy = 0;
      if (prev && tick > prev.lastTick && tick - prev.lastTick <= 4) {
        const dt = tick - prev.lastTick;
        vx = ((c.x - prev.x) / dt) | 0;
        vy = ((c.y - prev.y) / dt) | 0;
      } else if (c.speed) {
        const rad = c.heading * ANG_TO_RAD;
        vx = Math.round(Math.cos(rad) * c.speed);
        vy = Math.round(Math.sin(rad) * c.speed);
      }
      memory.set(c.id, {
        id: c.id,
        kind: c.kind,
        x: c.x,
        y: c.y,
        vx,
        vy,
        heading: c.heading,
        speed: c.speed,
        hpFrac: c.hpFrac,
        lastTick: tick,
        seenNow: true,
      });
    }

    // Prune stale memories (> 20s = 400 ticks)
    for (const [id, entry] of memory.entries()) {
      if (tick - entry.lastTick > 400) {
        memory.delete(id);
      }
    }

    // 2. Pre-score visible contacts for squad-wide focus-fire
    const contactScores = new Float64Array(contacts.length);
    for (let i = 0; i < contacts.length; i++) {
      const c = contacts[i];
      let sc = KIND_PRIORITY[c.kind] || 80;
      // Finish wounded targets first
      const missingHpFrac = 1 - (c.hpFrac / FP);
      sc += missingHpFrac * 85;

      // Boost enemies contesting or holding objectives
      for (let j = 0; j < objectives.length; j++) {
        const obj = objectives[j];
        const dObj = Math.hypot(c.x - obj.x, c.y - obj.y);
        if (dObj <= (obj.radius || 3 * FP) + 4 * FP) {
          sc += 35 + (obj.weight || 1) * 10;
          break;
        }
      }

      // Boost enemies within range of multiple friendly units (focus-fire multiplier)
      let inRangeCount = 0;
      for (let uIdx = 0; uIdx < units.length; uIdx++) {
        const u = units[uIdx];
        if (!u.alive || u.kind === "drone") continue;
        const spec = rules.units && rules.units[u.kind];
        if (!spec || !spec.gun) continue;
        if (c.kind === "drone" && !spec.gun.antiAir) continue;
        const d = Math.hypot(c.x - u.x, c.y - u.y);
        if (d <= (spec.gun.maxRange || 18 * FP)) inRangeCount++;
      }
      if (inRangeCount >= 2) sc += 28 * (inRangeCount - 1);
      contactScores[i] = sc;
    }

    // Determine primary heavy/open objective for squad coordination
    let primaryObjIdx = 0;
    let bestObjVal = -1e9;
    for (let i = 0; i < objectives.length; i++) {
      const obj = objectives[i];
      if (!centreOpen && obj.weight >= 3) continue;
      const heldFactor = (obj.owner === o.side && obj.state === "held") ? 0.35 : 1.0;
      const val = (obj.weight || 1) * heldFactor * 100 - Math.hypot(obj.x - G.mySpawnFP[0], obj.y - G.mySpawnFP[1]) / FP;
      if (val > bestObjVal) {
        bestObjVal = val;
        primaryObjIdx = i;
      }
    }

    // Track living APC position so engineer/MBT can support it
    let myApc = null;
    for (let i = 0; i < units.length; i++) {
      if (units[i].alive && units[i].kind === "apc") {
        myApc = units[i];
        break;
      }
    }

    const orders = [];

    for (let uIdx = 0; uIdx < units.length; uIdx++) {
      const u = units[uIdx];
      if (!u.alive) continue;

      const spec = (rules.units && rules.units[u.kind]) ? rules.units[u.kind] : {};
      const gun = spec.gun || null;
      const order = { id: u.id };

      // --- A. Check ammo resupply state (for finite-ammo units: missile, mbt, artillery) ---
      if (u.ammo === 0) {
        resupplying.add(u.id);
      } else if (resupplying.has(u.id)) {
        const minReady = u.kind === "missile" ? 3 : 6;
        if (u.ammo < 0 || u.ammo >= minReady) {
          resupplying.delete(u.id);
        }
      }
      const needResupply = resupplying.has(u.id);

      // --- B. Check incoming artillery threat ---
      let threat = null;
      let minThreatDist = 4.3 * FP;
      for (let i = 0; i < incoming.length; i++) {
        const inc = incoming[i];
        const d = Math.hypot(inc.x - u.x, inc.y - u.y);
        if (d < minThreatDist) {
          minThreatDist = d;
          threat = inc;
        }
      }

      // --- C. Select best combat target ---
      let bestTarget = null;
      let bestTargetDist = 1e12;
      let bestTargetScore = -1e9;

      if (u.kind !== "drone" && contacts.length > 0) {
        const minR = (gun && gun.minRange) ? gun.minRange : 0;
        const maxR = (gun && gun.maxRange) ? gun.maxRange : (u.kind === "engineer" ? 8 * FP : 18 * FP);
        const canHitAir = gun ? (gun.antiAir !== false) : true;

        for (let i = 0; i < contacts.length; i++) {
          const c = contacts[i];
          if (c.kind === "drone" && !canHitAir) continue;
          const d = Math.hypot(c.x - u.x, c.y - u.y);
          if (u.kind === "missile" && (d < minR || d > maxR)) continue;

          // Strongly preserve active missile lock so we don't reset lock progress
          let sc = contactScores[i] - (d / FP) * 1.4;
          if (u.kind === "missile" && u.lockTarget === c.id) {
            sc += 500;
          }
          if (d <= maxR) sc += 60;
          // Scouts and APCs prioritize enemy drones to blind enemy missile/artillery
          if ((u.kind === "scout" || u.kind === "apc") && c.kind === "drone" && d <= maxR + 4 * FP) {
            sc += 75;
          }

          if (sc > bestTargetScore) {
            bestTargetScore = sc;
            bestTarget = c;
            bestTargetDist = d;
          }
        }
      }

      // --- D. Choose objective for this unit ---
      let targetObjIdx = primaryObjIdx;
      if (objectives.length > 1) {
        let bestOScore = -1e9;
        for (let i = 0; i < objectives.length; i++) {
          const obj = objectives[i];
          // Don't camp locked heavy center too early (deploy/cap flanks first until tick 420)
          if (!centreOpen && obj.weight >= 3 && tick < centreOpensAt - 80) continue;
          const d = Math.hypot(obj.x - u.x, obj.y - u.y) / FP;
          const capWeight = u.kind === "apc" ? 2.2 : 1.0;
          const heldMult = (obj.owner === o.side && obj.state === "held") ? 0.25 : 1.0;
          // Scouts prefer faster flank caps; APC/MBT prefer heavier objectives
          const weightPow = (u.kind === "apc" || u.kind === "mbt") ? (obj.weight || 1) * 1.4 : (obj.weight || 1);
          const oScore = (weightPow * capWeight * heldMult * 120) / (3 + d);
          if (oScore > bestOScore) {
            bestOScore = oScore;
            targetObjIdx = i;
          }
        }
      }

      // --- E. Movement & Positioning ---
      let throttle = FP;
      let desiredAngle = u.heading;
      let holdStillForAim = false;

      // Update unstuck state if blocked
      let unstuckState = unstuck.get(u.id);
      if (u.blocked && o.canMove !== false) {
        if (!unstuckState || tick >= unstuckState.untilTick) {
          const dir = ((u.id + (tick >> 3)) & 1) === 0 ? 1 : -1;
          unstuckState = { untilTick: tick + 8, dir };
          unstuck.set(u.id, unstuckState);
        }
      }

      if (o.canMove === false) {
        throttle = 0;
      } else if (threat) {
        // Immediate artillery evasion
        desiredAngle = angleTo(u.x - threat.x, u.y - threat.y);
        throttle = FP;
      } else if (unstuckState && tick < unstuckState.untilTick) {
        // Reverse & turn out of obstacle/ally collision
        order.throttle = -Math.round(FP * 0.5);
        order.steer = unstuckState.dir * Math.round(FP * 0.85);
      } else if (needResupply) {
        const dSpawn = Math.hypot(G.mySpawnFP[0] - u.x, G.mySpawnFP[1] - u.y);
        if (dSpawn <= resupplyRadius - Math.round(0.4 * FP)) {
          throttle = 0;
          desiredAngle = u.heading;
        } else {
          desiredAngle = getBFSSteerAngle(u, spawnField, passable, w, h, G.mySpawnFP[0], G.mySpawnFP[1]);
          throttle = FP;
        }
      } else if (u.kind === "drone") {
        // Drone: flies over all terrain, scouts forward & spots for missile/MBT, kites enemy AA
        let aaThreat = null;
        let aaDist = 16 * FP;
        for (let i = 0; i < contacts.length; i++) {
          const c = contacts[i];
          if (c.kind === "scout" || c.kind === "apc" || c.kind === "missile") {
            const d = Math.hypot(c.x - u.x, c.y - u.y);
            if (d < aaDist) {
              aaDist = d;
              aaThreat = c;
            }
          }
        }
        if (aaThreat) {
          desiredAngle = angleTo(u.x - aaThreat.x, u.y - aaThreat.y);
          throttle = FP;
        } else if (objectives.length > 0) {
          // Orbit around primary objective / enemy approach to maximize sensor coverage
          const obj = objectives[primaryObjIdx];
          const orbitRad = 10 * FP;
          const phase = ((tick * 12) % FULL_TURN) * ANG_TO_RAD;
          const ox = clampInt(obj.x + Math.cos(phase) * orbitRad, 4 * FP, (w - 4) * FP);
          const oy = clampInt(obj.y + Math.sin(phase) * orbitRad, 4 * FP, (h - 4) * FP);
          desiredAngle = angleTo(ox - u.x, oy - u.y);
          throttle = FP;
        }
      } else if (u.kind === "missile") {
        // Missile carrier: maintain 24-35 tile standoff from nearest visible enemy
        let nearestEnemy = null;
        let nearestEDist = 1e12;
        for (let i = 0; i < contacts.length; i++) {
          const d = Math.hypot(contacts[i].x - u.x, contacts[i].y - u.y);
          if (d < nearestEDist) {
            nearestEDist = d;
            nearestEnemy = contacts[i];
          }
        }
        if (nearestEnemy && nearestEDist < 22 * FP) {
          // Kite back toward spawn via BFS
          desiredAngle = getBFSSteerAngle(u, spawnField, passable, w, h, G.mySpawnFP[0], G.mySpawnFP[1]);
          throttle = FP;
        } else if (bestTarget && bestTargetDist <= 36 * FP && bestTargetDist >= 10 * FP) {
          // Hold firing position while locking
          throttle = 0;
          desiredAngle = angleTo(bestTarget.x - u.x, bestTarget.y - u.y);
        } else if (objectives.length > 0) {
          const obj = objectives[primaryObjIdx];
          const dObj = Math.hypot(obj.x - u.x, obj.y - u.y);
          if (dObj <= 18 * FP) {
            throttle = 0;
          } else {
            desiredAngle = getBFSSteerAngle(u, objFields[primaryObjIdx], passable, w, h, obj.x, obj.y);
            throttle = FP;
          }
        }
      } else {
        // Ground combat units: MBT, APC, Scout, Engineer
        const obj = objectives[targetObjIdx];
        if (obj) {
          const dObj = Math.hypot(obj.x - u.x, obj.y - u.y);
          const capRad = obj.radius || 3 * FP;

          if (dObj <= capRad * 0.75) {
            // Inside objective: park and angle front armor toward nearest enemy/enemy spawn
            throttle = 0;
            const faceX = bestTarget ? bestTarget.x : G.enemySpawnFP[0];
            const faceY = bestTarget ? bestTarget.y : G.enemySpawnFP[1];
            desiredAngle = angleTo(faceX - u.x, faceY - u.y);
          } else {
            desiredAngle = getBFSSteerAngle(u, objFields[targetObjIdx], passable, w, h, obj.x, obj.y);
            throttle = FP;
          }
        }

        // Engineer MG aiming override if an enemy is within 8 tiles
        if (u.kind === "engineer" && bestTarget && bestTargetDist <= 8 * FP) {
          desiredAngle = angleTo(bestTarget.x - u.x, bestTarget.y - u.y);
          if (bestTargetDist <= 6 * FP) throttle = 0;
        }
      }

      // --- F. Combat, Aiming, Friendly-Fire & Dispersion Control ---
      if (!needResupply && bestTarget && u.kind !== "drone") {
        if (u.kind === "missile") {
          // Always send target every tick to build/maintain lock
          order.target = bestTarget.id | 0;
          const lockNeeded = (gun && gun.lockTicks) ? gun.lockTicks : 50;
          if (
            u.ammo !== 0 &&
            u.reload === 0 &&
            u.lockTarget === bestTarget.id &&
            u.lockTicks >= lockNeeded - 1
          ) {
            order.fire = true;
          }
        } else if (u.kind === "engineer") {
          // Engineer MG fires straight ahead along hull (reload2)
          if (bestTargetDist <= 8 * FP && (u.reload2 === 0 || u.reload === 0)) {
            const aimAng = angleTo(bestTarget.x - u.x, bestTarget.y - u.y);
            if (Math.abs(angleDiff(aimAng, u.heading)) <= 140) {
              if (!hasFriendlyInLineOfFire(u, bestTarget.x, bestTarget.y, units, rules)) {
                order.fire = true;
              }
            }
          }
        } else if (gun) {
          // Direct-fire guns: MBT, APC, Scout
          const maxR = gun.maxRange || 18 * FP;
          const mem = memory.get(bestTarget.id);
          const lead = computeLeadPoint(u, bestTarget, mem, gun.shellSpeed || 2 * FP, w, h);
          const aimX = lead[0];
          const aimY = lead[1];
          order.aimAt = [aimX, aimY];

          const leadDist = Math.hypot(aimX - u.x, aimY - u.y);
          const rangeCap = maxR * 1.05; // small allowance for height advantage

          if (leadDist <= rangeCap && u.ammo !== 0) {
            const aimAng = angleTo(aimX - u.x, aimY - u.y);
            const turErr = Math.abs(angleDiff(aimAng, u.turret));
            const tol = gun.aimTolerance || 102;

            // Season 3 moveDispersion: briefly halt MBT (or long-range APC) right before firing
            if (
              !threat &&
              u.reload <= 2 &&
              turErr <= tol * 2 &&
              (u.kind === "mbt" || (u.kind === "apc" && leadDist > 8 * FP))
            ) {
              holdStillForAim = true;
            }

            if (u.reload === 0 && turErr <= tol) {
              const ffBlocked = hasFriendlyInLineOfFire(u, aimX, aimY, units, rules);
              const coverClear =
                u.kind === "mbt"
                  ? isDirectShotClearOfCover(u.x, u.y, aimX, aimY, map, rules)
                  : true;
              if (!ffBlocked && coverClear) {
                order.fire = [aimX, aimY];
              }
            }
          }
        }
      }

      // --- G. Engineer Abilities (Mines & Smoke) ---
      if (u.kind === "engineer" && u.charges) {
        const nearObj = objectives.length > 0 &&
          Math.hypot(objectives[targetObjIdx].x - u.x, objectives[targetObjIdx].y - u.y) <= 5 * FP;
        const curTileCls = map.terrain[clampInt((u.y / FP) | 0, 0, h - 1) * w + clampInt((u.x / FP) | 0, 0, w - 1)];
        const onChoke = curTileCls === 3 || curTileCls === 7; // ford or bridge

        // Drop smoke if injured or enemy heavy is close while supporting APC/objective
        const enemyClose = bestTarget && bestTargetDist <= 22 * FP;
        const nearApc = myApc && Math.hypot(myApc.x - u.x, myApc.y - u.y) <= 6 * FP;
        if (
          u.charges.smoke > 0 &&
          enemyClose &&
          (u.hp < u.maxHp * 0.75 || nearObj || nearApc || onChoke) &&
          !isInsideSmoke(u.x, u.y, smokes)
        ) {
          order.ability = "smoke";
        } else if (
          u.charges.mine > 0 &&
          (nearObj || onChoke) &&
          !hasNearbyMine(u.x, u.y, mines, Math.round(3.2 * FP))
        ) {
          order.ability = "mine";
        }
      }

      // --- H. Finalize Steering & Throttle (strictly integers) ---
      if (order.throttle === undefined) {
        if (holdStillForAim) {
          order.throttle = 0;
          order.steer = 0;
        } else if (throttle === 0) {
          const err = angleDiff(desiredAngle, u.heading);
          order.throttle = 0;
          order.steer = Math.abs(err) > 40 ? clampInt(err * 48, -FP, FP) : 0;
        } else {
          const err = angleDiff(desiredAngle, u.heading);
          order.steer = clampInt(err * 64, -FP, FP);
          const absErr = Math.abs(err);
          if (absErr > 1200) {
            order.throttle = Math.round(FP * 0.2);
          } else if (absErr > 600) {
            order.throttle = Math.round(FP * 0.65);
          } else {
            order.throttle = clampInt(throttle, -FP, FP);
          }
        }
      }

      orders.push(order);
    }

    const res = { units: orders };
    if (tick === 20 && tick - G.lastSayTick >= 20) {
      res.say = `S3 ${G.family}: BFS+focus-fire active`;
      G.lastSayTick = tick;
    }
    return res;
  },
};

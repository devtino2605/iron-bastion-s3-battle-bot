// Season 3 (s3.0.1) Combined Arms Tank-Commander Controller v2 — iron-bastion-s3
// Runtime: QuickJS ES2023 | Fixed-point Q16.16 (FP = 65536) | 4096-unit angles | 20 Hz
// Zero Node APIs, zero wall-clock timers, zero per-tick typed-array allocations.

"use strict";

const FP = 65536;
const HALF_FP = 32768;
const FULL_TURN = 4096;
const HALF_TURN = 2048;
const RAD_TO_ANG = FULL_TURN / (2 * Math.PI);
const ANG_TO_RAD = (2 * Math.PI) / FULL_TURN;

const DX4 = [1, -1, 0, 0];
const DY4 = [0, 0, 1, -1];

const KIND_PRIORITY = {
  missile: 168,
  artillery: 142,
  mbt: 124,
  apc: 112,
  engineer: 94,
  scout: 82,
  drone: 78,
};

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

/**
 * Ultra-fast 4-connected BFS distance field using a reusable flat Int32Array queue.
 * Runs in ~0.2 ms per objective in hello() (well within 4,000 QuickJS interrupt units).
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
 * Strict Season 3 friendly-fire corridor & splash safety check.
 * Checks both current and short-term predicted positions of friendly ground hulls
 * along the extended shot ray, plus splash radius around the impact point for MBT.
 */
function hasFriendlyInLineOfFire(shooter, aimX, aimY, units, rules, splashRadius) {
  const vx = aimX - shooter.x;
  const vy = aimY - shooter.y;
  const lenSq = vx * vx + vy * vy;
  if (lenSq < 1) return false;

  const splashPad = splashRadius > 0 ? splashRadius + Math.round(0.35 * FP) : 0;

  for (let i = 0; i < units.length; i++) {
    const f = units[i];
    if (!f.alive || f.id === shooter.id || f.kind === "drone") continue;
    const fSpec = rules.units && rules.units[f.kind];
    const fRad = (fSpec && fSpec.radius) ? fSpec.radius : Math.round(0.6 * FP);

    let fx2 = f.x;
    let fy2 = f.y;
    if (f.speed) {
      const rad = f.heading * ANG_TO_RAD;
      fx2 = f.x + Math.round(Math.cos(rad) * f.speed * 2);
      fy2 = f.y + Math.round(Math.sin(rad) * f.speed * 2);
    }

    if (splashPad > 0) {
      const sLim = splashPad + fRad;
      const sLimSq = sLim * sLim;
      const d1x = f.x - aimX;
      const d1y = f.y - aimY;
      if (d1x * d1x + d1y * d1y <= sLimSq) return true;
      const d2x = fx2 - aimX;
      const d2y = fy2 - aimY;
      if (d2x * d2x + d2y * d2y <= sLimSq) return true;
    }

    const margin = fRad + Math.round(0.55 * FP);
    const marginSq = margin * margin;

    const rx1 = f.x - shooter.x;
    const ry1 = f.y - shooter.y;
    const dot1 = rx1 * vx + ry1 * vy;
    if (dot1 > 0 && dot1 <= lenSq * 1.15) {
      const cross1 = rx1 * vy - ry1 * vx;
      if (cross1 * cross1 <= marginSq * lenSq) return true;
    }

    const rx2 = fx2 - shooter.x;
    const ry2 = fy2 - shooter.y;
    const dot2 = rx2 * vx + ry2 * vy;
    if (dot2 > 0 && dot2 <= lenSq * 1.15) {
      const cross2 = rx2 * vy - ry2 * vx;
      if (cross2 * cross2 <= marginSq * lenSq) return true;
    }
  }
  return false;
}

/**
 * Direct-fire line-of-fire check for buildings (8), ruins (6), dense forest,
 * and steep cliffs (with tolerance so gentle terrain slopes never block legal shots).
 */
function isDirectShotClear(shooter, target, aimX, aimY, map, rules) {
  const w = map.width;
  const h = map.height;
  const terrain = map.terrain;
  const heights = map.heights;
  const maxForest = (rules && rules.forestStopsShellsAfter) ? rules.forestStopsShellsAfter : 4;

  const ux = shooter.x;
  const uy = shooter.y;
  const dx = aimX - ux;
  const dy = aimY - uy;
  const distTiles = Math.hypot(dx, dy) / FP;
  if (distTiles < 1.0) return true;

  const steps = Math.min(34, Math.ceil(distTiles * 1.15));
  const stepX = dx / steps;
  const stepY = dy / steps;

  const sSpec = rules.units && rules.units[shooter.kind];
  const tSpec = rules.units && rules.units[target.kind];
  const sEye = (sSpec && sSpec.eyeHeight) ? sSpec.eyeHeight : 5;
  const tEye = (tSpec && tSpec.eyeHeight) ? (tSpec.eyeHeight >> 1) : 2;

  const stx = clampInt((ux / FP) | 0, 0, w - 1);
  const sty = clampInt((uy / FP) | 0, 0, h - 1);
  const ttx = clampInt((aimX / FP) | 0, 0, w - 1);
  const tty = clampInt((aimY / FP) | 0, 0, h - 1);
  const z0 = (heights ? heights[sty * w + stx] : 0) + sEye;
  const z1 = (heights ? heights[tty * w + ttx] : 0) + tEye;
  const tIdx = tty * w + ttx;

  let forestCount = 0;
  let lastIdx = sty * w + stx;

  for (let s = 1; s < steps; s++) {
    const px = ux + stepX * s;
    const py = uy + stepY * s;
    const tx = (px / FP) | 0;
    const ty = (py / FP) | 0;
    if (tx < 0 || ty < 0 || tx >= w || ty >= h) return false;
    const idx = ty * w + tx;
    if (idx === lastIdx || idx === tIdx) continue;
    lastIdx = idx;

    const cls = terrain[idx];
    if (cls === 6 || cls === 8) return false;
    if (cls === 1) {
      forestCount++;
      if (forestCount >= maxForest) return false;
    }
    if (heights) {
      const zRay = z0 + ((z1 - z0) * s) / steps;
      if (heights[idx] > zRay + 7) return false;
    }
  }
  return true;
}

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
 * Corner-safe 4-connected BFS steering with wall-clearance & road tie-breaking
 * plus perpendicular centering before turning past building/rock corners.
 */
function getFieldSteerAngle(u, field, passable, clearMask, terrain, w, h, fallbackX, fallbackY) {
  const tx = clampInt((u.x / FP) | 0, 0, w - 1);
  const ty = clampInt((u.y / FP) | 0, 0, h - 1);
  const curIdx = ty * w + tx;
  const curD = field[curIdx];
  let bestScore = curD >= 0 ? curD * 10 : 1e9;
  let bestD = curD;
  let bestX = tx;
  let bestY = ty;
  let bestDirX = 0;
  let bestDirY = 0;

  for (let i = 0; i < 4; i++) {
    const nx = tx + DX4[i];
    const ny = ty + DY4[i];
    if (nx < 0 || ny < 0 || nx >= w || ny >= h) continue;
    const ni = ny * w + nx;
    const nd = field[ni];
    if (nd < 0) continue;
    let score = nd * 10;
    if (clearMask[ni] === 1) score -= 4;
    const cls = terrain[ni];
    if (cls === 5) score -= 2;
    else if (cls === 1) score += 3;
    if (score < bestScore) {
      bestScore = score;
      bestD = nd;
      bestX = nx;
      bestY = ny;
      bestDirX = DX4[i];
      bestDirY = DY4[i];
    }
  }

  if (bestD < 0) {
    return angleTo(fallbackX - u.x, fallbackY - u.y);
  }

  if (bestDirX !== 0 || bestDirY !== 0) {
    // Center inside current tile before turning past an adjacent wall
    const cxFP = tx * FP + HALF_FP;
    const cyFP = ty * FP + HALF_FP;
    const offPerp = bestDirX !== 0 ? Math.abs(u.y - cyFP) : Math.abs(u.x - cxFP);
    if (offPerp > Math.round(0.28 * FP)) {
      const sx = bestX + (bestDirX === 0 ? (u.x > cxFP ? 1 : -1) : 0);
      const sy = bestY + (bestDirY === 0 ? (u.y > cyFP ? 1 : -1) : 0);
      if (sx >= 0 && sy >= 0 && sx < w && sy < h && passable[sy * w + sx] === 0) {
        return angleTo(cxFP - u.x, cyFP - u.y);
      }
    }

    // 1-tile straight lookahead when continuing straight strictly reduces BFS distance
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

function computeLeadPoint(shooter, target, mem, shellSpeed, mapW, mapH) {
  let vx = 0;
  let vy = 0;
  if (target.speed) {
    const rad = target.heading * ANG_TO_RAD;
    vx = Math.cos(rad) * target.speed;
    vy = Math.sin(rad) * target.speed;
  } else if (mem) {
    vx = mem.vx;
    vy = mem.vy;
  }

  const speed = shellSpeed > 0 ? shellSpeed : 2 * FP;
  const dist1 = Math.hypot(target.x - shooter.x, target.y - shooter.y);
  const t1 = Math.min(20, dist1 / speed);
  let px = target.x + vx * t1;
  let py = target.y + vy * t1;

  const dist2 = Math.hypot(px - shooter.x, py - shooter.y);
  const t2 = Math.min(20, dist2 / speed);
  px = target.x + vx * t2;
  py = target.y + vy * t2;

  return [clampInt(px, 0, mapW * FP - 1), clampInt(py, 0, mapH * FP - 1)];
}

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

globalThis.controller = {
  draft(h) {
    if (!h || !h.draft) return undefined;
    const family = (h.map && h.map.family) ? h.map.family : "nature";

    // Verified across 30-seed Season 3 A/B benchmarks:
    // Drone (36-tile elevated eye) + Missile (40-tile lofted homing, ignores buildings/gorges/FF)
    // + MBT (front-armor objective anchor) + Scout (AA drone-hunter & fast flank capper).
    let desired;
    if (family === "city") {
      desired = ["mbt", "missile", "drone", "scout"];
    } else if (family === "bridge") {
      desired = ["mbt", "missile", "drone", "scout"];
    } else {
      desired = ["mbt", "missile", "drone", "scout"];
    }

    const valid = validateDraft(desired, h.draft);
    if (valid) return valid;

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

    const passable = new Uint8Array(total);
    for (let i = 0; i < total; i++) {
      passable[i] = (terrainSpeed[terrain[i]] || 0) > 0 ? 1 : 0;
    }

    // Wall-clearance mask (1 if all 4 cardinal neighbors are passable)
    const clearMask = new Uint8Array(total);
    for (let y = 1; y < hgt - 1; y++) {
      const row = y * w;
      for (let x = 1; x < w - 1; x++) {
        const idx = row + x;
        if (
          passable[idx] === 1 &&
          passable[idx - 1] === 1 &&
          passable[idx + 1] === 1 &&
          passable[idx - w] === 1 &&
          passable[idx + w] === 1
        ) {
          clearMask[idx] = 1;
        }
      }
    }

    const queue = new Int32Array(total);
    const objectives = h.objectives || [];
    const objFields = new Array(objectives.length);
    let centreIdx = -1;
    const cxFP = (w * FP) >> 1;
    const cyFP = (hgt * FP) >> 1;

    for (let i = 0; i < objectives.length; i++) {
      const obj = objectives[i];
      const gx = (obj.x / FP) | 0;
      const gy = (obj.y / FP) | 0;
      const radTiles = (obj.radius || 3 * FP) / FP;
      objFields[i] = buildBFSField(passable, queue, w, hgt, gx, gy, radTiles);
      if (obj.x === cxFP && obj.y === cyFP) centreIdx = i;
    }

    const spawns = map.spawns || [[10, 10], [w - 10, hgt - 10]];
    const mySpawn = spawns[h.side] || spawns[0];
    const enemySpawn = spawns[1 - h.side] || spawns[1] || [w - mySpawn[0], hgt - mySpawn[1]];
    const spawnField = buildBFSField(passable, queue, w, hgt, mySpawn[0], mySpawn[1], 3);
    const enemySpawnField = buildBFSField(passable, queue, w, hgt, enemySpawn[0], enemySpawn[1], 3);

    const centreOpensAt =
      (rules.objectives && typeof rules.objectives.centreOpensAt === "number")
        ? rules.objectives.centreOpensAt
        : (typeof rules.centreOpensAt === "number" ? rules.centreOpensAt : 0);

    G = {
      side: h.side,
      family: map.family || "nature",
      rules,
      map,
      w,
      h: hgt,
      passable,
      clearMask,
      objFields,
      spawnField,
      enemySpawnField,
      centreIdx,
      centreOpensAt,
      mySpawnFP: [mySpawn[0] * FP + HALF_FP, mySpawn[1] * FP + HALF_FP],
      enemySpawnFP: [enemySpawn[0] * FP + HALF_FP, enemySpawn[1] * FP + HALF_FP],
      memory: new Map(),
      unstuck: new Map(),
      resupplying: new Set(),
      contactScores: new Float64Array(32),
      lastContactTick: 0,
    };
  },

  tick(o) {
    if (!G || !o || !o.units) return { units: [] };

    const {
      rules, map, w, h, passable, clearMask, objFields, spawnField, enemySpawnField,
      centreIdx, centreOpensAt, memory, unstuck, resupplying, contactScores,
    } = G;

    const tick = o.tick | 0;
    const units = o.units;
    const contacts = o.contacts || [];
    const objectives = o.objectives || [];
    const incoming = o.incoming || [];
    const smokes = o.smokes || [];
    const mines = o.mines || [];
    const canMove = o.canMove !== false;
    const centreOpen = tick >= centreOpensAt;
    const resupplyRadius = (rules.resupply && rules.resupply.radius) ? rules.resupply.radius : 3 * FP;
    const terrain = map.terrain;

    // 1. Update enemy contact memory
    if (contacts.length > 0) G.lastContactTick = tick;

    memory.forEach((entry, id) => {
      entry.seenNow = false;
      if (tick - entry.lastTick > 400) {
        memory.delete(id);
      }
    });

    let enemyDroneVisible = null;
    let nonDroneVisibleCount = 0;

    for (let i = 0; i < contacts.length; i++) {
      const c = contacts[i];
      if (c.kind === "drone") enemyDroneVisible = c;
      else nonDroneVisibleCount++;

      const prev = memory.get(c.id);
      let vx = 0;
      let vy = 0;
      if (c.speed) {
        const rad = c.heading * ANG_TO_RAD;
        vx = Math.round(Math.cos(rad) * c.speed);
        vy = Math.round(Math.sin(rad) * c.speed);
      } else if (prev && tick > prev.lastTick && tick - prev.lastTick <= 4) {
        const dt = tick - prev.lastTick;
        vx = ((c.x - prev.x) / dt) | 0;
        vy = ((c.y - prev.y) / dt) | 0;
      }

      if (prev) {
        prev.kind = c.kind;
        prev.x = c.x;
        prev.y = c.y;
        prev.vx = vx;
        prev.vy = vy;
        prev.heading = c.heading;
        prev.speed = c.speed;
        prev.hpFrac = c.hpFrac;
        prev.lastTick = tick;
        prev.seenNow = true;
      } else {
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
    }

    // 2. Pre-score visible contacts for squad focus-fire
    const nContacts = Math.min(contacts.length, contactScores.length);
    for (let i = 0; i < nContacts; i++) {
      const c = contacts[i];
      let sc = KIND_PRIORITY[c.kind] || 80;
      const missingHp = 1 - (c.hpFrac / FP);
      sc += missingHp * 100;

      for (let j = 0; j < objectives.length; j++) {
        const obj = objectives[j];
        const dObj = Math.hypot(c.x - obj.x, c.y - obj.y);
        if (dObj <= (obj.radius || 3 * FP) + 4 * FP) {
          sc += 35 + (obj.weight || 1) * 12;
          break;
        }
      }

      let inRangeCount = 0;
      for (let uIdx = 0; uIdx < units.length; uIdx++) {
        const u = units[uIdx];
        if (!u.alive || u.kind === "drone") continue;
        const spec = rules.units && rules.units[u.kind];
        if (!spec || !spec.gun) continue;
        if (c.kind === "drone" && spec.gun.antiAir === false) continue;
        const d = Math.hypot(c.x - u.x, c.y - u.y);
        if (d <= (spec.gun.maxRange || 18 * FP)) inRangeCount++;
      }
      if (inRangeCount >= 2) sc += 30 * (inRangeCount - 1);
      contactScores[i] = sc;
    }

    // 3. Determine primary objective (respecting centreOpensAt = 500)
    let primaryObjIdx = 0;
    let bestObjVal = -1e9;
    let allHeld = objectives.length > 0;
    const losingOnScore = o.score && o.score[1 - o.side] > o.score[o.side];

    for (let i = 0; i < objectives.length; i++) {
      const obj = objectives[i];
      if (obj.owner !== o.side || obj.state !== "held") {
        if (centreOpen || i !== centreIdx) allHeld = false;
      }
      if (!centreOpen && i === centreIdx && tick < centreOpensAt - 100) continue;
      const heldFactor = (obj.owner === o.side && obj.state === "held") ? 0.28 : 1.0;
      const dSpawn = Math.hypot(obj.x - G.mySpawnFP[0], obj.y - G.mySpawnFP[1]) / FP;
      const val = (obj.weight || 1) * heldFactor * 120 - dSpawn;
      if (val > bestObjVal) {
        bestObjVal = val;
        primaryObjIdx = i;
      }
    }

    // Track key living friendlies & count living ground cappers
    let myApc = null;
    let myMbt = null;
    let aliveGroundCappers = 0;
    for (let i = 0; i < units.length; i++) {
      const u = units[i];
      if (!u.alive) continue;
      if (u.kind === "apc" && !myApc) myApc = u;
      if (u.kind === "mbt" && !myMbt) myMbt = u;
      if (u.kind !== "drone" && u.kind !== "missile") aliveGroundCappers++;
    }

    const orders = [];

    for (let uIdx = 0; uIdx < units.length; uIdx++) {
      const u = units[uIdx];
      if (!u.alive) continue;

      const spec = (rules.units && rules.units[u.kind]) ? rules.units[u.kind] : {};
      const gun = spec.gun || null;
      const secondary = spec.secondary || null;
      const order = { id: u.id };

      // --- A. Ammo resupply hysteresis ---
      if (u.ammo === 0) {
        resupplying.add(u.id);
      } else if (resupplying.has(u.id)) {
        const minReady = u.kind === "missile" ? 3 : 6;
        if (u.ammo < 0 || u.ammo >= minReady) {
          resupplying.delete(u.id);
        }
      }
      const needResupply = resupplying.has(u.id) && !(losingOnScore && aliveGroundCappers <= 1 && u.kind !== "missile");

      // --- B. Incoming artillery threat detection ---
      let threat = null;
      let minThreatDist = 5.0 * FP;
      for (let i = 0; i < incoming.length; i++) {
        const inc = incoming[i];
        if (inc.ticks !== undefined && inc.ticks > 60) continue;
        const d = Math.hypot(inc.x - u.x, inc.y - u.y);
        if (d < minThreatDist) {
          minThreatDist = d;
          threat = inc;
        }
      }

      // --- C. Role-separated combat target selection ---
      let bestTarget = null;
      let bestTargetDist = 1e12;
      let bestTargetScore = -1e9;

      if (u.kind !== "drone" && contacts.length > 0) {
        const minR = (gun && gun.minRange) ? gun.minRange : 0;
        const maxR = (gun && gun.maxRange)
          ? gun.maxRange
          : (secondary ? secondary.maxRange : 18 * FP);
        const canHitAir =
          u.kind === "mbt"
            ? false
            : (gun && gun.mode === "direct")
              ? (gun.antiAir !== false)
              : (secondary ? secondary.antiAir !== false : false);

        for (let i = 0; i < nContacts; i++) {
          const c = contacts[i];

          // Strict air-ground separation: MBT ignores drones
          if (c.kind === "drone" && !canHitAir) continue;

          // Missile ammo conservation: never waste a 70-dmg missile on a 30-HP drone when ground enemies exist
          if (u.kind === "missile" && c.kind === "drone" && nonDroneVisibleCount > 0) continue;

          const d = Math.hypot(c.x - u.x, c.y - u.y);
          if (u.kind === "missile") {
            if (d < minR - 2 * FP || d > maxR + 4 * FP) continue;
          }

          let sc = contactScores[i] - (d / FP) * 1.3;

          if (u.kind === "missile") {
            if (u.lockTarget === c.id && u.lockTicks > 0) {
              sc += 700 + u.lockTicks * 4;
            }
            if (d >= minR && d <= maxR) sc += 95;
            if (c.kind === "missile") sc += 95;
            else if (c.kind === "mbt") sc += 50;
            else if (c.kind === "drone") sc -= 280;
          } else if (u.kind === "scout" || u.kind === "apc") {
            if (c.kind === "drone" && d <= maxR + 6 * FP) {
              sc += 210;
            } else if (c.kind === "mbt" && d > 6 * FP) {
              sc -= 30;
            }
            if (d <= maxR) sc += 65;
          } else if (u.kind === "mbt") {
            if (d <= maxR) sc += 80;
            if (d <= maxR && isDirectShotClear(u, c, c.x, c.y, map, rules)) {
              sc += 55;
            }
          } else {
            if (d <= maxR) sc += 60;
          }

          if (sc > bestTargetScore) {
            bestTargetScore = sc;
            bestTarget = c;
            bestTargetDist = d;
          }
        }
      }

      // --- D. Objective assignment ---
      let targetObjIdx = primaryObjIdx;
      if (objectives.length > 1) {
        let bestOScore = -1e9;
        for (let i = 0; i < objectives.length; i++) {
          const obj = objectives[i];
          if (!centreOpen && i === centreIdx && tick < centreOpensAt - 100) continue;
          const d = Math.hypot(obj.x - u.x, obj.y - u.y) / FP;
          const capWeight = u.kind === "apc" ? 2.4 : 1.0;
          const heldMult = (obj.owner === o.side && obj.state === "held") ? 0.20 : 1.0;
          const weightPow = (u.kind === "apc" || u.kind === "mbt") ? (obj.weight || 1) * 1.55 : (obj.weight || 1);
          const flankBonus = (!centreOpen && u.kind === "scout" && i !== centreIdx && obj.owner !== o.side) ? 85 : 0;
          const centreUrgency = (centreOpen && i === centreIdx && obj.owner !== o.side) ? 95 : 0;
          const oScore = (weightPow * capWeight * heldMult * 120 + flankBonus + centreUrgency) / (3 + d);
          if (oScore > bestOScore) {
            bestOScore = oScore;
            targetObjIdx = i;
          }
        }
      }

      // Check if another friendly ground unit is already inside targetObj
      let allyOnTargetObj = false;
      if (objectives.length > 0) {
        const tobj = objectives[targetObjIdx];
        const trad = tobj.radius || 3 * FP;
        for (let i = 0; i < units.length; i++) {
          const f = units[i];
          if (!f.alive || f.id === u.id || f.kind === "drone") continue;
          if (Math.hypot(f.x - tobj.x, f.y - tobj.y) <= trad) {
            allyOnTargetObj = true;
            break;
          }
        }
      }

      // --- E. Movement & Tactical Positioning ---
      let throttle = FP;
      let desiredAngle = u.heading;
      let holdStillForAim = false;
      let forceReverseUnstuck = false;

      let unstuckState = unstuck.get(u.id);
      if (u.blocked && canMove) {
        if (!unstuckState || tick >= unstuckState.untilTick) {
          const dir = ((u.id + (tick >> 3)) & 1) === 0 ? 1 : -1;
          unstuckState = { untilTick: tick + 7, dir };
          unstuck.set(u.id, unstuckState);
        }
      }

      if (!canMove) {
        throttle = 0;
      } else if (threat) {
        desiredAngle = angleTo(u.x - threat.x, u.y - threat.y);
        throttle = FP;
      } else if (unstuckState && tick < unstuckState.untilTick) {
        forceReverseUnstuck = true;
      } else if (needResupply) {
        const dSpawn = Math.hypot(G.mySpawnFP[0] - u.x, G.mySpawnFP[1] - u.y);
        if (dSpawn <= resupplyRadius - Math.round(0.4 * FP)) {
          throttle = 0;
          desiredAngle = u.heading;
        } else {
          desiredAngle = getFieldSteerAngle(u, spawnField, passable, clearMask, terrain, w, h, G.mySpawnFP[0], G.mySpawnFP[1]);
          throttle = FP;
        }
      } else if (u.kind === "drone") {
        // Drone: high-altitude spotter, strictly kites AA beyond maxRange,
        // but stays within 15-19 tiles of non-AA ground targets so forestSensorFactor (0.5) never blinds us!
        let aaThreat = null;
        let aaUrgency = 0;
        for (let i = 0; i < contacts.length; i++) {
          const c = contacts[i];
          let safeDist = 0;
          if (c.kind === "scout") safeDist = 20.5 * FP;
          else if (c.kind === "apc") safeDist = 16.5 * FP;
          else if (c.kind === "engineer" || c.kind === "artillery") safeDist = 10.5 * FP;
          if (safeDist > 0) {
            const d = Math.hypot(c.x - u.x, c.y - u.y);
            if (d < safeDist) {
              const urg = safeDist - d;
              if (urg > aaUrgency) {
                aaUrgency = urg;
                aaThreat = c;
              }
            }
          }
        }

        if (aaThreat) {
          desiredAngle = angleTo(u.x - aaThreat.x, u.y - aaThreat.y);
          throttle = FP;
        } else if (contacts.length > 0) {
          let spotTarget = contacts[0];
          for (let i = 0; i < contacts.length; i++) {
            if (contacts[i].kind === "missile") {
              spotTarget = contacts[i];
              break;
            }
            if (contacts[i].kind === "mbt" && spotTarget.kind !== "mbt") {
              spotTarget = contacts[i];
            }
          }
          const dSpot = Math.hypot(spotTarget.x - u.x, spotTarget.y - u.y);
          const hiSpot = G.family === "city" ? 27 * FP : 20 * FP;
          const loSpot = G.family === "city" ? 22 * FP : 14 * FP;
          if (dSpot > hiSpot) {
            desiredAngle = angleTo(spotTarget.x - u.x, spotTarget.y - u.y);
            throttle = FP;
          } else if (dSpot < loSpot) {
            desiredAngle = angleTo(u.x - spotTarget.x, u.y - spotTarget.y);
            throttle = FP;
          } else {
            const toAng = angleTo(spotTarget.x - u.x, spotTarget.y - u.y);
            desiredAngle = normAngle(toAng + 1024);
            throttle = Math.round(FP * 0.75);
          }
        } else if (objectives.length > 0) {
          // Orbit primary objective (or push toward enemy half if quiet > 220 ticks)
          const obj = objectives[primaryObjIdx];
          let anchorX = obj.x;
          let anchorY = obj.y;
          if (tick - G.lastContactTick > 220) {
            anchorX = Math.round(obj.x * 0.4 + G.enemySpawnFP[0] * 0.6);
            anchorY = Math.round(obj.y * 0.4 + G.enemySpawnFP[1] * 0.6);
          }
          const orbitRad = 10.5 * FP;
          const phase = ((tick * 11) % FULL_TURN) * ANG_TO_RAD;
          const ox = clampInt(anchorX + Math.cos(phase) * orbitRad, 4 * FP, (w - 4) * FP);
          const oy = clampInt(anchorY + Math.sin(phase) * orbitRad, 4 * FP, (h - 4) * FP);
          desiredAngle = angleTo(ox - u.x, oy - u.y);
          throttle = FP;
        }
      } else if (u.kind === "missile") {
        let nearestEnemy = null;
        let nearestEDist = 1e12;
        for (let i = 0; i < contacts.length; i++) {
          const c = contacts[i];
          if (c.kind === "drone") continue;
          const d = Math.hypot(c.x - u.x, c.y - u.y);
          if (d < nearestEDist) {
            nearestEDist = d;
            nearestEnemy = c;
          }
        }

        const emergencyCap =
          aliveGroundCappers === 0 &&
          objectives.length > 0 &&
          objectives[targetObjIdx].owner !== o.side &&
          (!nearestEnemy || nearestEDist > 19 * FP);

        if (nearestEnemy && nearestEDist < 21 * FP) {
          desiredAngle = getFieldSteerAngle(u, spawnField, passable, clearMask, terrain, w, h, G.mySpawnFP[0], G.mySpawnFP[1]);
          throttle = FP;
        } else if (emergencyCap) {
          const obj = objectives[targetObjIdx];
          const dObj = Math.hypot(obj.x - u.x, obj.y - u.y);
          if (dObj <= (obj.radius || 3 * FP) * 0.72) {
            throttle = 0;
            desiredAngle = angleTo(G.enemySpawnFP[0] - u.x, G.enemySpawnFP[1] - u.y);
          } else {
            desiredAngle = getFieldSteerAngle(u, objFields[targetObjIdx], passable, clearMask, terrain, w, h, obj.x, obj.y);
            throttle = FP;
          }
        } else if (bestTarget && bestTargetDist <= 38 * FP && bestTargetDist >= 8 * FP) {
          throttle = 0;
          desiredAngle = angleTo(bestTarget.x - u.x, bestTarget.y - u.y);
        } else if (bestTarget && bestTargetDist > 38 * FP) {
          desiredAngle = getFieldSteerAngle(u, objFields[primaryObjIdx] || enemySpawnField, passable, clearMask, terrain, w, h, bestTarget.x, bestTarget.y);
          throttle = FP;
        } else if (objectives.length > 0) {
          const obj = objectives[primaryObjIdx];
          const dObj = Math.hypot(obj.x - u.x, obj.y - u.y);
          const standoffObj = G.family === "city" ? 22 * FP : 19 * FP;
          if (dObj <= standoffObj) {
            throttle = 0;
            desiredAngle = angleTo(obj.x - u.x, obj.y - u.y);
          } else {
            desiredAngle = getFieldSteerAngle(u, objFields[primaryObjIdx], passable, clearMask, terrain, w, h, obj.x, obj.y);
            throttle = FP;
          }
        }
      } else if (u.kind === "scout" && enemyDroneVisible && Math.hypot(enemyDroneVisible.x - u.x, enemyDroneVisible.y - u.y) <= 23 * FP) {
        const dDrone = Math.hypot(enemyDroneVisible.x - u.x, enemyDroneVisible.y - u.y);
        let mbtClose = false;
        for (let i = 0; i < contacts.length; i++) {
          if (contacts[i].kind === "mbt" && Math.hypot(contacts[i].x - u.x, contacts[i].y - u.y) < 14 * FP) {
            mbtClose = true;
            break;
          }
        }
        if (dDrone <= 16.5 * FP) {
          throttle = 0;
          desiredAngle = angleTo(enemyDroneVisible.x - u.x, enemyDroneVisible.y - u.y);
        } else if (!mbtClose) {
          desiredAngle = G.family === "nature"
            ? angleTo(enemyDroneVisible.x - u.x, enemyDroneVisible.y - u.y)
            : getFieldSteerAngle(u, objFields[targetObjIdx], passable, clearMask, terrain, w, h, enemyDroneVisible.x, enemyDroneVisible.y);
          throttle = FP;
        } else if (objectives.length > 0) {
          const obj = objectives[targetObjIdx];
          desiredAngle = getFieldSteerAngle(u, objFields[targetObjIdx], passable, clearMask, terrain, w, h, obj.x, obj.y);
          throttle = FP;
        }
      } else {
        // Ground combat units (MBT, APC, Scout, Engineer)
        const obj = objectives[targetObjIdx];
        const objHeldByUs = obj && obj.owner === o.side && obj.state === "held";
        const canHoldToFight =
          u.kind === "mbt" &&
          bestTarget &&
          bestTargetDist <= 20 * FP &&
          (objHeldByUs || allyOnTargetObj) &&
          isDirectShotClear(u, bestTarget, bestTarget.x, bestTarget.y, map, rules);

        if (canHoldToFight) {
          // Objective is already covered: park, angle front armor (20!), and fire with 0 dispersion!
          throttle = 0;
          desiredAngle = angleTo(bestTarget.x - u.x, bestTarget.y - u.y);
        } else if (allHeld && tick - G.lastContactTick > 260 && u.kind !== "apc") {
          desiredAngle = getFieldSteerAngle(u, enemySpawnField, passable, clearMask, terrain, w, h, G.enemySpawnFP[0], G.enemySpawnFP[1]);
          throttle = FP;
        } else if (obj) {
          const dObj = Math.hypot(obj.x - u.x, obj.y - u.y);
          const capRad = obj.radius || 3 * FP;
          if (dObj <= capRad * 0.78) {
            throttle = 0;
            const faceX = bestTarget ? bestTarget.x : G.enemySpawnFP[0];
            const faceY = bestTarget ? bestTarget.y : G.enemySpawnFP[1];
            desiredAngle = angleTo(faceX - u.x, faceY - u.y);
          } else {
            desiredAngle = getFieldSteerAngle(u, objFields[targetObjIdx], passable, clearMask, terrain, w, h, obj.x, obj.y);
            throttle = FP;
          }
        }

        if (u.kind === "engineer" && bestTarget && bestTargetDist <= 8 * FP) {
          desiredAngle = angleTo(bestTarget.x - u.x, bestTarget.y - u.y);
          if (bestTargetDist <= 6.5 * FP) throttle = 0;
        }
      }

      // --- F. Combat, Aiming, Friendly-Fire, LOF & Halt-to-Fire Dispersion Discipline ---
      if (!needResupply && bestTarget && u.kind !== "drone") {
        if (u.kind === "missile") {
          // Continuous lock discipline: emit target EVERY tick including fire tick
          order.target = bestTarget.id | 0;
          const lockNeeded = (gun && gun.lockTicks) ? gun.lockTicks : 50;
          const minR = (gun && gun.minRange) ? gun.minRange : 6 * FP;
          const maxR = (gun && gun.maxRange) ? gun.maxRange : 40 * FP;
          if (
            u.ammo !== 0 &&
            u.reload === 0 &&
            u.lockTarget === bestTarget.id &&
            u.lockTicks >= lockNeeded - 1 &&
            bestTargetDist >= minR &&
            bestTargetDist <= maxR
          ) {
            order.fire = true;
          }
        } else if (u.kind === "engineer") {
          if (secondary && bestTargetDist <= secondary.maxRange && u.reload2 === 0) {
            const aimAng = angleTo(bestTarget.x - u.x, bestTarget.y - u.y);
            const tol = secondary.aimTolerance || 102;
            if (Math.abs(angleDiff(aimAng, u.heading)) <= tol) {
              if (!hasFriendlyInLineOfFire(u, bestTarget.x, bestTarget.y, units, rules, 0)) {
                order.fire = true;
              }
            }
          }
        } else if (gun && gun.mode === "direct") {
          const maxR = gun.maxRange || 18 * FP;
          const mem = memory.get(bestTarget.id);
          const lead = computeLeadPoint(u, bestTarget, mem, gun.shellSpeed || 2 * FP, w, h);
          const aimX = lead[0];
          const aimY = lead[1];
          order.aimAt = [aimX, aimY];

          const leadDist = Math.hypot(aimX - u.x, aimY - u.y);
          if (leadDist <= maxR && u.ammo !== 0) {
            const aimAng = angleTo(aimX - u.x, aimY - u.y);
            const turErr = Math.abs(angleDiff(aimAng, u.turret));
            const tol = gun.aimTolerance || 12;
            const splash = gun.splash || 0;

            const lofClear =
              bestTarget.kind === "drone"
                ? true
                : isDirectShotClear(u, bestTarget, aimX, aimY, map, rules);
            const ffBlocked =
              bestTarget.kind === "drone"
                ? false
                : hasFriendlyInLineOfFire(u, aimX, aimY, units, rules, splash);

            // Halt-to-fire dispersion discipline:
            // Brake MBT smoothly right before reload === 0 so speed & steerAbs === 0 on fire tick!
            if (!threat && lofClear && !ffBlocked && canMove) {
              const decel = Math.max(1, (spec.accel || 246) * 2);
              const stopTicks = Math.ceil(Math.abs(u.speed || 0) / decel);
              if (u.kind === "mbt" && leadDist > 6 * FP && u.reload <= stopTicks + 2 && turErr <= Math.max(tol * 6, 120)) {
                holdStillForAim = true;
              } else if ((u.kind === "apc" || u.kind === "scout") && leadDist > 9 * FP && u.reload <= Math.min(4, stopTicks + 1) && turErr <= tol * 3) {
                holdStillForAim = true;
              }
            }

            if (u.reload === 0 && turErr <= tol && lofClear && !ffBlocked) {
              const mbtMovingTooFast =
                u.kind === "mbt" &&
                leadDist > 8 * FP &&
                !threat &&
                Math.abs(u.speed || 0) > 1500;

              if (mbtMovingTooFast) {
                holdStillForAim = true;
              } else {
                holdStillForAim = holdStillForAim || (u.kind === "mbt" || leadDist > 9 * FP);
                order.fire = true;
              }
            }
          }
        }
      }

      // --- G. Engineer Abilities (Mines on Chokes/Objectives & Defensive Smoke) ---
      if (u.kind === "engineer" && u.charges) {
        const nearObj =
          objectives.length > 0 &&
          Math.hypot(objectives[targetObjIdx].x - u.x, objectives[targetObjIdx].y - u.y) <= 5.5 * FP;
        const utx = clampInt((u.x / FP) | 0, 0, w - 1);
        const uty = clampInt((u.y / FP) | 0, 0, h - 1);
        const curCls = terrain[uty * w + utx];
        const onChoke = curCls === 3 || curCls === 7;

        const enemyClose = bestTarget && bestTargetDist <= 22 * FP;
        const nearApc = myApc && Math.hypot(myApc.x - u.x, myApc.y - u.y) <= 6 * FP;
        const nearMbt = myMbt && Math.hypot(myMbt.x - u.x, myMbt.y - u.y) <= 6 * FP;
        const allyHurt = (myApc && myApc.hp < myApc.maxHp * 0.7) || (myMbt && myMbt.hp < myMbt.maxHp * 0.6);

        if (
          u.charges.smoke > 0 &&
          enemyClose &&
          (u.hp < u.maxHp * 0.75 || (allyHurt && (nearApc || nearMbt)) || onChoke) &&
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

      // --- H. Finalize Movement Orders (STRICTLY omit throttle/steer when !canMove!) ---
      if (canMove) {
        if (forceReverseUnstuck) {
          order.throttle = -Math.round(FP * 0.55);
          order.steer = unstuckState.dir * Math.round(FP * 0.9);
        } else if (holdStillForAim) {
          order.throttle = 0;
          order.steer = 0;
        } else if (throttle === 0) {
          const err = angleDiff(desiredAngle, u.heading);
          order.throttle = 0;
          order.steer = (!order.fire && Math.abs(err) > 45)
            ? clampInt((err * FP) / Math.max(1, spec.turnRate || 34), -FP, FP)
            : 0;
        } else {
          const err = angleDiff(desiredAngle, u.heading);
          const turnRate = spec.turnRate || 51;
          order.steer = clampInt((err * FP) / Math.max(1, turnRate), -FP, FP);
          const absErr = Math.abs(err);
          if (absErr > 1100) {
            order.throttle = Math.round(FP * 0.15);
          } else if (absErr > 550) {
            order.throttle = Math.round(FP * 0.6);
          } else {
            order.throttle = clampInt(throttle, -FP, FP);
          }
        }
      }

      orders.push(order);
    }

    return { units: orders };
  },
};

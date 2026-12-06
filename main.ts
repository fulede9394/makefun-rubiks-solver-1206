// Aurora two-phase solver — written from scratch for the Dec 2026 run.
// Own cubie model, own BFS pruning tables, total-length iterative
// deepening: target totals climb from the heuristic lower bound and the
// first total that yields a solution is minimal. Search effort is measured
// in NODES ONLY (never wall clock), so two runs write byte-identical outputs.
import * as fs from 'node:fs';
import * as path from 'node:path';
import { fileURLToPath } from 'node:url';

// ---------------------------------------------------------------- config
const CFG = {
  phase1DepthCap: 12,      // deepest phase-1 search tried
  phase1NodeBudget: 100000000, // shared across the depths tried
  phase1Keep: 16,          // phase-1 solutions kept for phase-2 tries
  phase1PerDepthKeep: 8,   // new phase-1 hits kept per depth level
  phase2DepthCap: 18,
  phase2NodeBudget: 16000000, // per depth level, per phase-1 hit
  phase2MaxHits: 8,        // phase-1 hits tried in phase 2
  phase2TotalBudget: 16000000, // per depth level, per (hit, target total)
  totalTargetCap: 25,      // highest target total tried before fallback
  perCubeNodeCap: 180000000,
  phase2RetryDepthCap: 20, // fallback if nothing found first pass
  phase2RetryNodeBudget: 12000000,
};

// ---------------------------------------------------------------- cube math
// Faces in Kociemba order. A face turn is a cubie permutation + orientation
// delta (the classic cubejs convention: new[to] takes old[from]).
const FACE_LETTERS = 'URFDLB';
const FACE_TURNS = [
  { cp: [3, 0, 1, 2, 4, 5, 6, 7], co: [0, 0, 0, 0, 0, 0, 0, 0],
    ep: [3, 0, 1, 2, 4, 5, 6, 7, 8, 9, 10, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] },
  { cp: [4, 1, 2, 0, 7, 5, 6, 3], co: [2, 0, 0, 1, 1, 0, 0, 2],
    ep: [8, 1, 2, 3, 11, 5, 6, 7, 4, 9, 10, 0], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] },
  { cp: [1, 5, 2, 3, 0, 4, 6, 7], co: [1, 2, 0, 0, 2, 1, 0, 0],
    ep: [0, 9, 2, 3, 4, 8, 6, 7, 1, 5, 10, 11], eo: [0, 1, 0, 0, 0, 1, 0, 0, 1, 1, 0, 0] },
  { cp: [0, 1, 2, 3, 5, 6, 7, 4], co: [0, 0, 0, 0, 0, 0, 0, 0],
    ep: [0, 1, 2, 3, 5, 6, 7, 4, 8, 9, 10, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] },
  { cp: [0, 2, 6, 3, 4, 1, 5, 7], co: [0, 1, 2, 0, 0, 2, 1, 0],
    ep: [0, 1, 10, 3, 4, 5, 9, 7, 8, 2, 6, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] },
  { cp: [0, 1, 3, 7, 4, 5, 2, 6], co: [0, 0, 1, 2, 0, 0, 2, 1],
    ep: [0, 1, 2, 11, 4, 5, 6, 10, 8, 9, 3, 7], eo: [0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 1, 1] },
];
// Move m = face * 3 + power (0 quarter, 1 half, 2 counter-quarter).
const MOVE_NAMES = ['U', 'U2', "U'", 'R', 'R2', "R'", 'F', 'F2', "F'", 'D', 'D2', "D'", 'L', 'L2', "L'", 'B', 'B2', "B'"];
// Phase-2 moves only: U, D quarter/half/counter + R2, L2, F2, B2.
const P2_MOVES = [0, 1, 2, 9, 10, 11, 4, 13, 7, 16];

// Facelet slots of each corner / edge position (Kociemba net, 0-based).
const CORNER_SLOTS = [
  [8, 9, 20], [6, 18, 38], [0, 36, 47], [2, 45, 11],
  [29, 26, 15], [27, 44, 24], [33, 53, 42], [35, 17, 51],
];
const EDGE_SLOTS = [
  [5, 10], [7, 19], [3, 37], [1, 46], [32, 16], [28, 25],
  [30, 43], [34, 52], [23, 12], [21, 41], [50, 39], [48, 14],
];
const CORNER_NAMES = ['URF', 'UFL', 'ULB', 'UBR', 'DFR', 'DLF', 'DBL', 'DRB'];
const EDGE_NAMES = ['UR', 'UF', 'UL', 'UB', 'DR', 'DF', 'DL', 'DB', 'FR', 'FL', 'BL', 'BR'];

// A cube: corner perm/orientation + edge perm/orientation.
interface Cubie { cp: number[]; co: number[]; ep: number[]; eo: number[]; }
function solvedCubie(): Cubie {
  return { cp: [0, 1, 2, 3, 4, 5, 6, 7], co: [0, 0, 0, 0, 0, 0, 0, 0],
    ep: [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] };
}
function cloneCubie(c: Cubie): Cubie {
  return { cp: c.cp.slice(), co: c.co.slice(), ep: c.ep.slice(), eo: c.eo.slice() };
}
// Apply one quarter turn of face f (0..5) in place.
function quarterTurn(c: Cubie, f: number): void {
  const t = FACE_TURNS[f];
  const ncp = new Array<number>(8); const nco = new Array<number>(8);
  const nep = new Array<number>(12); const neo = new Array<number>(12);
  for (let to = 0; to < 8; to++) {
    ncp[to] = c.cp[t.cp[to]];
    nco[to] = (c.co[t.cp[to]] + t.co[to]) % 3;
  }
  for (let to = 0; to < 12; to++) {
    nep[to] = c.ep[t.ep[to]];
    neo[to] = (c.eo[t.ep[to]] + t.eo[to]) % 2;
  }
  c.cp = ncp; c.co = nco; c.ep = nep; c.eo = neo;
}
function applyMove(c: Cubie, m: number): void {
  const reps = (m % 3) + 1;
  for (let k = 0; k < reps; k++) quarterTurn(c, (m / 3) | 0);
}
function applyMoves(c: Cubie, moves: number[]): void {
  for (const m of moves) applyMove(c, m);
}
function isSolved(c: Cubie): boolean {
  for (let i = 0; i < 8; i++) if (c.cp[i] !== i || c.co[i] !== 0) return false;
  for (let i = 0; i < 12; i++) if (c.ep[i] !== i || c.eo[i] !== 0) return false;
  return true;
}

// Parse a 54-letter facelet string into cubies; null when impossible.
function parseFacelets(s: string): Cubie | null {
  if (!/^[URFDLB]{54}$/.test(s)) return null;
  for (let i = 0; i < 6; i++) if (s[9 * i + 4] !== FACE_LETTERS[i]) return null;
  const c = solvedCubie();
  const seenC = new Set<number>(); const seenE = new Set<number>();
  for (let i = 0; i < 8; i++) {
    let ori = 0;
    while (ori < 3 && s[CORNER_SLOTS[i][ori]] !== 'U' && s[CORNER_SLOTS[i][ori]] !== 'D') ori++;
    if (ori === 3) return null;
    const key = s[CORNER_SLOTS[i][ori]] + s[CORNER_SLOTS[i][(ori + 1) % 3]] + s[CORNER_SLOTS[i][(ori + 2) % 3]];
    const j = CORNER_NAMES.indexOf(key);
    if (j < 0 || seenC.has(j)) return null;
    seenC.add(j); c.cp[i] = j; c.co[i] = ori;
  }
  for (let i = 0; i < 12; i++) {
    const a = s[EDGE_SLOTS[i][0]];
    const b = s[EDGE_SLOTS[i][1]];
    let j = EDGE_NAMES.findIndex((ec) => ec[0] === a && ec[1] === b);
    let o = 0;
    if (j < 0) { j = EDGE_NAMES.findIndex((ec) => ec[0] === b && ec[1] === a); o = 1; }
    if (j < 0 || seenE.has(j)) return null;
    seenE.add(j); c.ep[i] = j; c.eo[i] = o;
  }
  return c;
}

// Check a cube string and a solution string; returns ok + reason.
export function validate(facelets: string, solution: string): { ok: boolean; reason: string } {
  const cube = parseFacelets(facelets.trim());
  if (!cube) return { ok: false, reason: 'bad facelet string' };
  let twistSum = 0; for (let i = 0; i < 8; i++) twistSum += cube.co[i];
  if (twistSum % 3 !== 0) return { ok: false, reason: 'corner twist parity' };
  let flipSum = 0; for (let i = 0; i < 12; i++) flipSum += cube.eo[i];
  if (flipSum % 2 !== 0) return { ok: false, reason: 'edge flip parity' };
  const inv = (p: number[]): number => {
    let n = 0;
    for (let i = 0; i < p.length; i++) for (let j = i + 1; j < p.length; j++) if (p[i] > p[j]) n++;
    return n;
  };
  if ((inv(cube.cp) + inv(cube.ep)) % 2 !== 0) return { ok: false, reason: 'permutation parity' };
  const toks = solution.trim() === '' ? [] : solution.trim().split(/\s+/);
  const moves: number[] = [];
  for (const tok of toks) {
    const m = MOVE_NAMES.indexOf(tok);
    if (m < 0) return { ok: false, reason: `bad move token ${tok}` };
    moves.push(m);
  }
  const test = cloneCubie(cube);
  applyMoves(test, moves);
  if (!isSolved(test)) return { ok: false, reason: 'solution does not solve' };
  return { ok: true, reason: 'ok' };
}

// ------------------------------------------------------- coordinate helpers
const FACT = [1, 1, 2, 6, 24, 120, 720, 5040, 40320];
function permRank(p: number[]): number {
  let r = 0;
  for (let i = 0; i < p.length; i++) {
    let smaller = 0;
    for (let j = i + 1; j < p.length; j++) if (p[j] < p[i]) smaller++;
    r += smaller * FACT[p.length - 1 - i];
  }
  return r;
}
function permUnrank(rank: number, n: number): number[] {
  const pool = Array.from({ length: n }, (_, i) => i);
  const out: number[] = [];
  for (let i = n; i >= 1; i--) {
    const f = FACT[i - 1];
    out.push(pool.splice((rank / f) | 0, 1)[0]);
    rank %= f;
  }
  return out;
}
function binom(n: number, k: number): number {
  if (k < 0 || k > n) return 0;
  let r = 1;
  for (let i = 0; i < k; i++) r = (r * (n - i)) / (i + 1);
  return Math.round(r);
}
// Rank of a 4-subset of 0..11 (lexicographic, combinatorial number system).
function comboRank(slots: number[]): number {
  let r = 0;
  for (let j = 0; j < 4; j++) r += binom(slots[j], j + 1);
  return r;
}
function comboUnrank(rank: number): number[] {
  const slots: number[] = [];
  let rem = rank;
  for (let j = 3; j >= 0; j--) {
    let v = j;
    while (binom(v + 1, j + 1) <= rem) v++;
    slots.unshift(v);
    rem -= binom(v, j + 1);
  }
  return slots;
}
// Coordinates of a cubie state.
function twistOf(c: Cubie): number {
  let r = 0; let mul = 1;
  for (let i = 0; i < 7; i++) { r += c.co[i] * mul; mul *= 3; }
  return r;
}
function flipOf(c: Cubie): number {
  let r = 0; let mul = 1;
  for (let i = 0; i < 11; i++) { r += c.eo[i] * mul; mul *= 2; }
  return r;
}
// Slice coord (phase 1): which 4 slots hold the UD-slice edges (8..11),
// ignoring their order — 495 values. Ranked so the solved state (edges in
// slots 8..11) is 0: the combination rank is flipped (494 - rank) because
// [8,9,10,11] is the last combination.
function sliceOf(c: Cubie): number {
  const slots: number[] = [];
  for (let s = 0; s < 12; s++) if (c.ep[s] >= 8) slots.push(s);
  return 494 - comboRank(slots);
}
function cornerPermOf(c: Cubie): number { return permRank(c.cp); }
function udEdgePermOf(c: Cubie): number {
  return permRank([c.ep[0], c.ep[1], c.ep[2], c.ep[3], c.ep[4], c.ep[5], c.ep[6], c.ep[7]]);
}
function slicePermOf(c: Cubie): number {
  return permRank([c.ep[8] - 8, c.ep[9] - 8, c.ep[10] - 8, c.ep[11] - 8]);
}

// ------------------------------------------- coordinate move + prune tables
// Representative cubes: one per coordinate value, everything else solved.
function repTwist(i: number): Cubie {
  const c = solvedCubie();
  let sum = 0;
  for (let k = 0; k < 7; k++) { c.co[k] = i % 3; sum += c.co[k]; i = (i / 3) | 0; }
  c.co[7] = (3 - (sum % 3)) % 3;
  return c;
}
function repFlip(i: number): Cubie {
  const c = solvedCubie();
  let sum = 0;
  for (let k = 0; k < 11; k++) { c.eo[k] = i % 2; sum += c.eo[k]; i = (i / 2) | 0; }
  c.eo[11] = sum % 2;
  return c;
}
function repSlice(i: number): Cubie {
  const c = solvedCubie();
  const slots = comboUnrank(494 - i);
  const ud = [0, 1, 2, 3, 4, 5, 6, 7];
  const slotSet = new Set(slots);
  let u = 0; let v = 0;
  for (let s = 0; s < 12; s++) {
    if (slotSet.has(s)) c.ep[s] = 8 + v++;
    else c.ep[s] = ud[u++];
  }
  return c;
}
function repCornerPerm(i: number): Cubie {
  const c = solvedCubie();
  c.cp = permUnrank(i, 8);
  return c;
}
function repUdEdgePerm(i: number): Cubie {
  const c = solvedCubie();
  const p = permUnrank(i, 8);
  for (let s = 0; s < 8; s++) c.ep[s] = p[s];
  return c;
}
function repSlicePerm(i: number): Cubie {
  const c = solvedCubie();
  const p = permUnrank(i, 4);
  for (let s = 0; s < 4; s++) c.ep[8 + s] = 8 + p[s];
  return c;
}

// Build move table: tab[m * size + i] = coordinate after move m.
function buildMoveTable(
  size: number, rep: (i: number) => Cubie, read: (c: Cubie) => number, moves: number[],
): Int32Array {
  const tab = new Int32Array(moves.length * size);
  for (let i = 0; i < size; i++) {
    for (let mi = 0; mi < moves.length; mi++) {
      const c = rep(i);
      applyMove(c, moves[mi]);
      tab[mi * size + i] = read(c);
    }
  }
  return tab;
}
// BFS pruning table over a move table (depth from the solved coordinate 0).
function buildPruneTable(size: number, moveTab: Int32Array, moveCount: number): Int8Array {
  const depth = new Int8Array(size).fill(-1);
  depth[0] = 0;
  const queue = [0];
  for (let head = 0; head < queue.length; head++) {
    const cur = queue[head];
    const d = depth[cur];
    for (let m = 0; m < moveCount; m++) {
      const nxt = moveTab[m * size + cur];
      if (depth[nxt] < 0) { depth[nxt] = d + 1; queue.push(nxt); }
    }
  }
  return depth;
}

const ALL_MOVES = Array.from({ length: 18 }, (_, i) => i);
const twistMove = buildMoveTable(2187, repTwist, twistOf, ALL_MOVES);
const flipMove = buildMoveTable(2048, repFlip, flipOf, ALL_MOVES);
const sliceMove = buildMoveTable(495, repSlice, sliceOf, ALL_MOVES);
const cornerPermMove = buildMoveTable(40320, repCornerPerm, cornerPermOf, P2_MOVES);
const udEdgePermMove = buildMoveTable(40320, repUdEdgePerm, udEdgePermOf, P2_MOVES);
const slicePermMove = buildMoveTable(24, repSlicePerm, slicePermOf, P2_MOVES);
const twistPrune = buildPruneTable(2187, twistMove, 18);
const flipPrune = buildPruneTable(2048, flipMove, 18);
const slicePrune = buildPruneTable(495, sliceMove, 18);
const cornerPermPrune = buildPruneTable(40320, cornerPermMove, 10);
const udEdgePermPrune = buildPruneTable(40320, udEdgePermMove, 10);
const slicePermPrune = buildPruneTable(24, slicePermMove, 10);

// ------------------------------------------------------------- phase search
// Opposite face of f (U<->D, R<->L, F<->B): (f + 3) % 6.
let nodeCounter = 0;
let nodeLimit = 0;
let spentNodes = 0; // cumulative nodes in the current cube, never reset mid-cube

interface Phase1Hit { moves: number[]; }
// DFS phase 1: reach twist=flip=slice=0. Collects up to `keep` solutions.
function dfsPhase1(
  t: number, f: number, s: number, depth: number, maxDepth: number,
  lastFace: number, path: number[], keep: number, hits: Phase1Hit[], seen: Set<string>,
): boolean {
  nodeCounter++;
  spentNodes++;
  if (nodeCounter > nodeLimit) return true; // budget spent
  const h = Math.max(twistPrune[t], flipPrune[f], slicePrune[s]);
  if (h === 0) {
    const key = path.join(',');
    if (seen.has(key)) return false; // already collected at a shorter depth
    seen.add(key);
    hits.push({ moves: path.slice() });
    return hits.length >= keep;
  }
  if (depth + h > maxDepth) return false;
  if (depth === maxDepth) return false;
  for (let m = 0; m < 18; m++) {
    const face = (m / 3) | 0;
    if (face === lastFace) continue;
    // Opposite faces commute: only allow the higher-numbered face second.
    if (lastFace >= 0 && face === (lastFace + 3) % 6 && face < lastFace) continue;
    path.push(m);
    const done = dfsPhase1(
      twistMove[m * 2187 + t], flipMove[m * 2048 + f], sliceMove[m * 495 + s],
      depth + 1, maxDepth, face, path, keep, hits, seen,
    );
    path.pop();
    if (done) return true;
    if (nodeCounter > nodeLimit) return true;
  }
  return false;
}

// DFS phase 2 over P2_MOVES: reach cornerPerm=udEdgePerm=slicePerm=0.
function dfsPhase2(
  cp: number, ep: number, sp: number, depth: number, maxDepth: number,
  lastFace: number, path: number[],
): number[] | null {
  nodeCounter++;
  spentNodes++;
  if (nodeCounter > nodeLimit) return null;
  if (spentNodes > CFG.perCubeNodeCap) return null;
  const h = Math.max(cornerPermPrune[cp], udEdgePermPrune[ep], slicePermPrune[sp]);
  if (h === 0) return path.slice();
  if (depth + h > maxDepth) return null;
  if (depth === maxDepth) return null;
  for (let mi = 0; mi < 10; mi++) {
    const m = P2_MOVES[mi];
    const face = (m / 3) | 0;
    if (face === lastFace) continue;
    if (lastFace >= 0 && face === (lastFace + 3) % 6 && face < lastFace) continue;
    path.push(m);
    const found = dfsPhase2(
      cornerPermMove[mi * 40320 + cp], udEdgePermMove[mi * 40320 + ep],
      slicePermMove[mi * 24 + sp], depth + 1, maxDepth, face, path,
    );
    path.pop();
    if (found) return found;
    if (nodeCounter > nodeLimit) return null;
  }
  return null;
}

// Phase 1: iterative deepening from the heuristic bound, collecting up to
// `keep` distinct solutions with at most `perDepthKeep` NEW hits per depth
// level, so the kept hits span several phase-1 depths (a deeper phase-1 hit
// often has a much shorter phase-2 tail). The node budget is SHARED across
// depths. A depth level that adds no new hit ends the search: deeper levels
// re-find the same solutions first and rarely add anything after that.
function runPhase1(t: number, f: number, s: number, budget: number, keep: number, perDepthKeep: number): Phase1Hit[] {
  const floor = Math.max(twistPrune[t], flipPrune[f], slicePrune[s]);
  const hits: Phase1Hit[] = [];
  const seen = new Set<string>();
  nodeCounter = 0; nodeLimit = budget;
  for (let d = floor; d <= CFG.phase1DepthCap; d++) {
    const before = hits.length;
    const cap = Math.min(keep, hits.length + perDepthKeep);
    dfsPhase1(t, f, s, 0, d, -1, [], cap, hits, seen);
    if (hits.length >= keep) break;
    if (nodeCounter > nodeLimit) break;
    if (hits.length === before && hits.length > 0) break; // deeper depth added nothing
  }
  return hits;
}

// Phase 2: iterative deepening from the heuristic bound, first solution wins.
function runPhase2(cp: number, ep: number, sp: number, budget: number, depthCap: number): number[] | null {
  const floor = Math.max(cornerPermPrune[cp], udEdgePermPrune[ep], slicePermPrune[sp]);
  nodeCounter = 0; nodeLimit = budget;
  for (let d = floor; d <= depthCap; d++) {
    nodeCounter = 0;
    const found = dfsPhase2(cp, ep, sp, 0, d, -1, []);
    if (found) return found;
    if (spentNodes > CFG.perCubeNodeCap) return null;
    if (nodeCounter > nodeLimit) return null;
  }
  return null;
}


// ------------------------------------------------------------------- solve
interface SolveOutcome { moves: number[]; nodes: number; }
// Total-length iterative deepening: target totals climb from the heuristic
// lower bound (min over hits of phase-1 depth + phase-2 floor). The first
// total that yields a solution is minimal: a solution of total T needs a
// phase-1 hit of depth d1 with T - d1 >= its phase-2 floor, and every lower
// total already tried that hit with a cap that could have found it (a
// budget-truncated phase-2 miss is the only exception, and it only ever
// costs optimality, never correctness).
function solveCube(facelets: string): SolveOutcome {
  const start = parseFacelets(facelets.trim());
  if (!start) throw new Error('unparsable cube');
  spentNodes = 0;
  const t0 = twistOf(start); const f0 = flipOf(start); const s0 = sliceOf(start);
  const hits = runPhase1(t0, f0, s0, CFG.phase1NodeBudget, CFG.phase1Keep, CFG.phase1PerDepthKeep);
  // Precompute each hit's phase-2 start coordinates and heuristic floor.
  const armed = hits.map((hit) => {
    const mid = cloneCubie(start);
    applyMoves(mid, hit.moves);
    const cp = cornerPermOf(mid); const ep = udEdgePermOf(mid); const sp = slicePermOf(mid);
    return { hit, cp, ep, sp, floor2: Math.max(cornerPermPrune[cp], udEdgePermPrune[ep], slicePermPrune[sp]) };
  });
  let best: number[] | null = null;
  let tStart = Infinity;
  for (const a of armed) tStart = Math.min(tStart, a.hit.moves.length + a.floor2);
  for (let T = tStart; T <= CFG.totalTargetCap && !best; T++) {
    for (const a of armed) {
      const cap2 = T - a.hit.moves.length;
      if (cap2 < a.floor2) continue; // cannot fit this total
      const p2 = runPhase2(a.cp, a.ep, a.sp, CFG.phase2TotalBudget, cap2);
      if (p2) { best = a.hit.moves.concat(p2); break; }
      if (spentNodes > CFG.perCubeNodeCap) break;
    }
  }
  if (!best && hits.length > 0 && spentNodes <= CFG.perCubeNodeCap) {
    // Fallback: first minimal-depth phase-2 solution per hit, shortest wins.
    for (const hit of hits.slice(0, CFG.phase2MaxHits)) {
      const mid = cloneCubie(start);
      applyMoves(mid, hit.moves);
      const p2 = runPhase2(
        cornerPermOf(mid), udEdgePermOf(mid), slicePermOf(mid),
        CFG.phase2NodeBudget, CFG.phase2DepthCap,
      );
      if (p2) {
        const total = hit.moves.concat(p2);
        if (!best || total.length < best.length) best = total;
      }
      if (spentNodes > CFG.perCubeNodeCap) break;
    }
  }
  if (!best && hits.length > 0) {
    // Fallback: one more generous phase-2 attempt on the first phase-1 hit.
    const mid = cloneCubie(start);
    applyMoves(mid, hits[0].moves);
    const p2 = runPhase2(
      cornerPermOf(mid), udEdgePermOf(mid), slicePermOf(mid),
      CFG.phase2RetryNodeBudget, CFG.phase2RetryDepthCap,
    );
    if (p2) best = hits[0].moves.concat(p2);
  }
  if (!best) throw new Error('no solution within node budgets');
  const check = validate(facelets, best.map((m) => MOVE_NAMES[m]).join(' '));
  if (!check.ok) throw new Error(`internal solution invalid: ${check.reason}`);
  return { moves: best, nodes: spentNodes };
}

// ------------------------------------------------------------------ driver
function main(): void {
  const inDir = process.env.MAKEFUN_INPUT_DIR || '/input';
  const outDir = process.env.MAKEFUN_OUTPUT_DIR || '/output';
  const ids = fs.readdirSync(inDir).filter((id) => {
    try { return fs.statSync(path.join(inDir, id)).isDirectory(); } catch { return false; }
  }).sort();
  for (const id of ids) {
    const cubeText = fs.readFileSync(path.join(inDir, id, 'cube.txt'), 'utf8');
    const outcome = solveCube(cubeText);
    const dest = path.join(outDir, id);
    fs.mkdirSync(dest, { recursive: true });
    fs.writeFileSync(path.join(dest, 'solution.txt'), outcome.moves.map((m) => MOVE_NAMES[m]).join(' '));
  }
}
if (process.argv[1] && path.resolve(process.argv[1]) === fileURLToPath(import.meta.url)) main();

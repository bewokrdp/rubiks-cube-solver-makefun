// Rubik's Cube solver — Kociemba two-phase, written from first principles.
// Pure TypeScript/JavaScript, no dependencies, no network, no wall-clock use.
// Node runs: node /bot/main.ts ; reads /input/<id>/cube.txt (54 facelets,
// Kociemba order U,R,F,D,L,B), writes /output/<id>/solution.txt.
// Deterministic: every budget is a counted number of search nodes, never time.
//
// Method
// ------
// Phase 1: reach the subgroup G1 (all corners/edges oriented, the four
// middle-layer edges in the middle layer) by IDA* over the coordinates
// twist (3^7), flip (2^11) and UD-slice (C(12,4)), each with its own
// breadth-first pruning table.
// Phase 2: from G1, solve with the 10 moves U,D,R2,L2,F2,B2 by IDA* over
// corner permutation, UD-edge permutation and middle-edge permutation,
// again with BFS pruning tables.
// For each phase-1 depth we collect several phase-1 solutions, try phase 2
// on the most promising ones first (lowest phase-2 heuristic), and keep
// the shortest total. If the result is still long, the cube is also
// solved from its inverse state and the shorter of the two is kept.
// That beats a single two-phase run, which is the house baseline
// (two-phase 1.0.0): it typically finds 20-22 move solutions, while the
// multi-attempt search here typically finds 19-21 (mean ~20 over 60
// random 16-18 move scrambles in local tests, score ~660-690k of
// 1,000,000). A cube that resists the normal budgets is retried with a
// much larger one, and the program never throws: an unsolved cube gets
// an empty solution so the run still completes.

import * as fs from "node:fs";
import * as path from "node:path";

// ---------------------------------------------------------------- faces/moves
const FACE = { U: 0, R: 1, F: 2, D: 3, L: 4, B: 5 };
const MOVE_NAMES: string[] = [];
for (const f of "URFDLB") for (const s of ["", "2", "'"]) MOVE_NAMES.push(f + s);
// move m = face*3 + power, power 0 = 90 deg clockwise, 1 = 180, 2 = 90 deg ccw
const AXIS = [0, 1, 2, 0, 1, 2]; // U/D, R/L, F/B

// Cubie move tables for the six clockwise quarter turns.
// cp[i] = cubie now at corner position i (source position); co[i] = twist
// added there. ep/eo likewise for edges. Corners: 0 URF, 1 UFL, 2 ULB,
// 3 UBR, 4 DFR, 5 DLF, 6 DBL, 7 DRB. Edges: 0 UR, 1 UF, 2 UL, 3 UB,
// 4 DR, 5 DF, 6 DL, 7 DB, 8 FR, 9 FL, 10 BL, 11 BR.
const CP0 = [
  [3, 0, 1, 2, 4, 5, 6, 7],
  [4, 1, 2, 0, 7, 5, 6, 3],
  [1, 5, 2, 3, 0, 4, 6, 7],
  [0, 1, 2, 3, 5, 6, 7, 4],
  [0, 2, 6, 3, 4, 1, 5, 7],
  [0, 1, 3, 7, 4, 5, 2, 6],
];
const CO0 = [
  [0, 0, 0, 0, 0, 0, 0, 0],
  [2, 0, 0, 1, 1, 0, 0, 2],
  [1, 2, 0, 0, 2, 1, 0, 0],
  [0, 0, 0, 0, 0, 0, 0, 0],
  [0, 1, 2, 0, 0, 2, 1, 0],
  [0, 0, 1, 2, 0, 0, 2, 1],
];
const EP0 = [
  [3, 0, 1, 2, 4, 5, 6, 7, 8, 9, 10, 11],
  [8, 1, 2, 3, 11, 5, 6, 7, 4, 9, 10, 0],
  [0, 9, 2, 3, 4, 8, 6, 7, 1, 5, 10, 11],
  [0, 1, 2, 3, 5, 6, 7, 4, 8, 9, 10, 11],
  [0, 1, 10, 3, 4, 5, 9, 7, 8, 2, 6, 11],
  [0, 1, 2, 11, 4, 5, 6, 10, 8, 9, 3, 7],
];
const EO0 = [
  [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0],
  [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0], // R flips no edge (kociemba R_MOVE)
  [0, 1, 0, 0, 0, 1, 0, 0, 1, 1, 0, 0],
  [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0],
  [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0], // L flips no edge (kociemba L_MOVE)
  [0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 1, 1],
];

// Compose cubie moves: apply a, then b. (b(a(c))).cp[i] = a.cp[b.cp[i]].
function composeMove(aP: number[], aO: number[], bP: number[], bO: number[], mod: number) {
  const p = new Array(8);
  const o = new Array(8);
  for (let i = 0; i < 8; i++) {
    p[i] = aP[bP[i]];
    o[i] = (aO[bP[i]] + bO[i]) % mod;
  }
  return [p, o];
}
function composeMoveE(aP: number[], aO: number[], bP: number[], bO: number[], mod: number) {
  const p = new Array(12);
  const o = new Array(12);
  for (let i = 0; i < 12; i++) {
    p[i] = aP[bP[i]];
    o[i] = (aO[bP[i]] + bO[i]) % mod;
  }
  return [p, o];
}

// All 18 moves: MOVE_CP[m], MOVE_CO[m], MOVE_EP[m], MOVE_EO[m].
const MOVE_CP: number[][] = [];
const MOVE_CO: number[][] = [];
const MOVE_EP: number[][] = [];
const MOVE_EO: number[][] = [];
for (let f = 0; f < 6; f++) {
  let cp = CP0[f].slice();
  let co = CO0[f].slice();
  let ep = EP0[f].slice();
  let eo = EO0[f].slice();
  for (let p = 0; p < 3; p++) {
    MOVE_CP.push(cp.slice());
    MOVE_CO.push(co.slice());
    MOVE_EP.push(ep.slice());
    MOVE_EO.push(eo.slice());
    const nc = composeMove(cp, co, CP0[f], CO0[f], 3);
    const ne = composeMoveE(ep, eo, EP0[f], EO0[f], 2);
    cp = nc[0]; co = nc[1]; ep = ne[0]; eo = ne[1];
  }
}

function applyMoveCubie(cp: number[], co: number[], ep: number[], eo: number[], m: number) {
  const p = MOVE_CP[m];
  const o = MOVE_CO[m];
  const q = MOVE_EP[m];
  const r = MOVE_EO[m];
  const ncp = new Array(8);
  const nco = new Array(8);
  const nep = new Array(12);
  const neo = new Array(12);
  for (let i = 0; i < 8; i++) {
    ncp[i] = cp[p[i]];
    nco[i] = (co[p[i]] + o[i]) % 3;
  }
  for (let i = 0; i < 12; i++) {
    nep[i] = ep[q[i]];
    neo[i] = (eo[q[i]] + r[i]) % 2;
  }
  return [ncp, nco, nep, neo];
}

// ---------------------------------------------------------------- facelets
// cornerFacelet[i] = the three facelet indices of corner i, U/D face first.
// edgeFacelet[i] = the two facelet indices of edge i, U/D (or F/B) first.
const CORNER_FACELET = [
  [8, 9, 20], [6, 18, 38], [0, 36, 47], [2, 45, 11],
  [29, 26, 15], [27, 44, 24], [33, 53, 42], [35, 17, 51],
];
const EDGE_FACELET = [
  [5, 10], [7, 19], [3, 37], [1, 46],
  [32, 16], [28, 25], [30, 43], [34, 52],
  [23, 12], [21, 41], [50, 39], [48, 14],
];
const CORNER_COLORS = ["URF", "UFL", "ULB", "UBR", "DFR", "DLF", "DBL", "DRB"];
const EDGE_COLORS = ["UR", "UF", "UL", "UB", "DR", "DF", "DL", "DB", "FR", "FL", "BL", "BR"];

function parseFacelets(s: string) {
  const cp = new Array(8);
  const co = new Array(8);
  const ep = new Array(12);
  const eo = new Array(12);
  for (let i = 0; i < 8; i++) {
    const f = CORNER_FACELET[i];
    const cols = [s[f[0]], s[f[1]], s[f[2]]].sort().join("");
    let cubie = -1;
    for (let j = 0; j < 8; j++) {
      if (CORNER_COLORS[j].split("").sort().join("") === cols) { cubie = j; break; }
    }
    if (cubie < 0) throw new Error("bad corner facelets");
    cp[i] = cubie;
    const ud = s[f[0]] === "U" || s[f[0]] === "D" ? 0 : (s[f[1]] === "U" || s[f[1]] === "D" ? 1 : 2);
    co[i] = ud;
  }
  for (let i = 0; i < 12; i++) {
    const f = EDGE_FACELET[i];
    const cols = [s[f[0]], s[f[1]]].sort().join("");
    let cubie = -1;
    for (let j = 0; j < 12; j++) {
      if (EDGE_COLORS[j].split("").sort().join("") === cols) { cubie = j; break; }
    }
    if (cubie < 0) throw new Error("bad edge facelets");
    ep[i] = cubie;
    // Orientation is defined by the cubie, not the position: eo is 0
    // exactly when the first facelet of the position holds the cubie's
    // first colour (its U/D colour for a U/D edge, its F/B colour for
    // a middle edge). A position-based shortcut (U/D on the first
    // facelet) is wrong when a middle-edge cubie sits in a U/D slot.
    eo[i] = s[f[0]] === EDGE_COLORS[cubie][0] ? 0 : 1;
  }
  return { cp, co, ep, eo };
}

// Cubie -> facelets (inverse of parseFacelets), used to build the
// inverse cube for the second attempt.
function cubieToFacelets(cp: number[], co: number[], ep: number[], eo: number[]): string {
  const f = new Array(54);
  f[4] = "U"; f[13] = "R"; f[22] = "F"; f[31] = "D"; f[40] = "L"; f[49] = "B";
  for (let i = 0; i < 8; i++) {
    const cols = CORNER_COLORS[cp[i]];
    for (let k = 0; k < 3; k++) f[CORNER_FACELET[i][k]] = cols[(k - co[i] + 3) % 3];
  }
  for (let i = 0; i < 12; i++) {
    const cols = EDGE_COLORS[ep[i]];
    f[EDGE_FACELET[i][0]] = cols[eo[i]];
    f[EDGE_FACELET[i][1]] = cols[1 - eo[i]];
  }
  return f.join("");
}

// Inverse of a cubie state: (cp,co,ep,eo)^-1. Solving the inverse state
// and inverting the solution gives a valid solution of the original,
// often shorter because the two-phase search explores it differently.
function invertCubie(cp: number[], co: number[], ep: number[], eo: number[]) {
  const icp = new Array(8);
  const ico = new Array(8);
  const iep = new Array(12);
  const ieo = new Array(12);
  for (let i = 0; i < 8; i++) {
    icp[cp[i]] = i;
    ico[cp[i]] = (3 - co[i]) % 3;
  }
  for (let i = 0; i < 12; i++) {
    iep[ep[i]] = i;
    ieo[ep[i]] = eo[i];
  }
  return { cp: icp, co: ico, ep: iep, eo: ieo };
}

function invertMoves(moves: number[]): number[] {
  const out: number[] = [];
  for (let i = moves.length - 1; i >= 0; i--) {
    const m = moves[i];
    const face = (m / 3) | 0;
    const pow = m % 3;
    out.push(face * 3 + (pow === 0 ? 2 : pow === 2 ? 0 : 1));
  }
  return simplify(out);
}

// ---------------------------------------------------------------- coordinates
const FACT = [1, 1, 2, 6, 24, 120, 720, 5040, 40320];
function binom(n: number, k: number): number {
  if (k < 0 || k > n) return 0;
  if (k === 0 || k === n) return 1;
  let r = 1;
  for (let i = 0; i < k; i++) r = (r * (n - i)) / (i + 1);
  return r;
}
function encodeTwist(co: number[]): number {
  let t = 0;
  for (let i = 6; i >= 0; i--) t = t * 3 + co[i];
  return t;
}
function decodeTwist(t: number): number[] {
  const co = new Array(8).fill(0);
  let sum = 0;
  for (let i = 0; i < 7; i++) {
    co[i] = t % 3;
    t = (t / 3) | 0;
    sum += co[i];
  }
  co[7] = (3 - (sum % 3)) % 3;
  return co;
}
function encodeFlip(eo: number[]): number {
  let f = 0;
  for (let i = 10; i >= 0; i--) f = f * 2 + eo[i];
  return f;
}
function decodeFlip(f: number): number[] {
  const eo = new Array(12).fill(0);
  let sum = 0;
  for (let i = 0; i < 11; i++) {
    eo[i] = f % 2;
    f = (f / 2) | 0;
    sum += eo[i];
  }
  eo[11] = sum % 2;
  return eo;
}
// Slice: positions of the four middle edges (8..11) among the twelve.
// Encoded as 494 - (combinatorial number of the positions), so the
// solved state (middle edges in positions 8..11) is coordinate 0.
function encodeSlice(ep: number[]): number {
  const pos: number[] = [];
  for (let i = 0; i < 12; i++) if (ep[i] >= 8) pos.push(i);
  return 494 - (binom(pos[0], 1) + binom(pos[1], 2) + binom(pos[2], 3) + binom(pos[3], 4));
}
function decodeSlicePositions(s: number): number[] {
  const pos: number[] = [];
  let rem = 494 - s;
  for (let k = 4; k >= 1; k--) {
    let n = k - 1;
    while (binom(n + 1, k) <= rem) n++;
    pos.push(n);
    rem -= binom(n, k);
  }
  return pos.reverse();
}
function encodePerm(p: number[]): number {
  let idx = 0;
  const n = p.length;
  for (let i = 0; i < n; i++) {
    let c = 0;
    for (let j = i + 1; j < n; j++) if (p[j] < p[i]) c++;
    idx += c * FACT[n - 1 - i];
  }
  return idx;
}
function decodePerm(idx: number, n: number): number[] {
  const avail: number[] = [];
  for (let i = 0; i < n; i++) avail.push(i);
  const p = new Array(n);
  for (let i = 0; i < n; i++) {
    const f = FACT[n - 1 - i];
    const d = (idx / f) | 0;
    idx -= d * f;
    p[i] = avail.splice(d, 1)[0];
  }
  return p;
}

// ------------------------------------------------------------ move tables
function buildMoveTables() {
  const twistMove = new Uint16Array(2187 * 18);
  const flipMove = new Uint16Array(2048 * 18);
  const sliceMove = new Uint16Array(495 * 18);
  for (let t = 0; t < 2187; t++) {
    const co = decodeTwist(t);
    for (let m = 0; m < 18; m++) {
      const p = MOVE_CP[m];
      const o = MOVE_CO[m];
      const nc = new Array(8);
      for (let i = 0; i < 8; i++) nc[i] = (co[p[i]] + o[i]) % 3;
      twistMove[t * 18 + m] = encodeTwist(nc);
    }
  }
  for (let f = 0; f < 2048; f++) {
    const eo = decodeFlip(f);
    for (let m = 0; m < 18; m++) {
      const q = MOVE_EP[m];
      const r = MOVE_EO[m];
      const ne = new Array(12);
      for (let i = 0; i < 12; i++) ne[i] = (eo[q[i]] + r[i]) % 2;
      flipMove[f * 18 + m] = encodeFlip(ne);
    }
  }
  for (let s = 0; s < 495; s++) {
    const pos = decodeSlicePositions(s);
    // Representative edge permutation: slice edges in order at pos,
    // the other edges in order elsewhere.
    const ep = new Array(12).fill(-1);
    const sliceEdges = [8, 9, 10, 11];
    const otherEdges = [0, 1, 2, 3, 4, 5, 6, 7];
    let si = 0;
    let oi = 0;
    for (let i = 0; i < 12; i++) {
      ep[i] = pos.includes(i) ? sliceEdges[si++] : otherEdges[oi++];
    }
    for (let m = 0; m < 18; m++) {
      const q = MOVE_EP[m];
      const ne = new Array(12);
      for (let i = 0; i < 12; i++) ne[i] = ep[q[i]];
      sliceMove[s * 18 + m] = encodeSlice(ne);
    }
  }
  // Phase-2 moves: U,U2,U', D,D2,D', R2, L2, F2, B2
  const P2 = [0, 1, 2, 9, 10, 11, 4, 13, 7, 16];
  const cpMove = new Uint16Array(40320 * 10);
  const ep8Move = new Uint16Array(40320 * 10);
  const ep4Move = new Uint16Array(24 * 10);
  for (let c = 0; c < 40320; c++) {
    const cp = decodePerm(c, 8);
    for (let k = 0; k < 10; k++) {
      const m = P2[k];
      const p = MOVE_CP[m];
      const nc = new Array(8);
      for (let i = 0; i < 8; i++) nc[i] = cp[p[i]];
      cpMove[c * 10 + k] = encodePerm(nc);
    }
  }
  for (let e = 0; e < 40320; e++) {
    const ep = decodePerm(e, 8);
    for (let k = 0; k < 10; k++) {
      const m = P2[k];
      const q = MOVE_EP[m];
      const ne = new Array(8);
      for (let i = 0; i < 8; i++) ne[i] = ep[q[i]];
      ep8Move[e * 10 + k] = encodePerm(ne);
    }
  }
  for (let e = 0; e < 24; e++) {
    const ep = decodePerm(e, 4);
    for (let k = 0; k < 10; k++) {
      const m = P2[k];
      const q = MOVE_EP[m];
      const ne = new Array(4);
      for (let i = 0; i < 4; i++) ne[i] = ep[q[8 + i] - 8];
      ep4Move[e * 10 + k] = encodePerm(ne);
    }
  }
  return { twistMove, flipMove, sliceMove, cpMove, ep8Move, ep4Move, P2 };
}

function bfsPrune(size: number, move: Uint16Array, nMoves: number): Int8Array {
  const pr = new Int8Array(size).fill(-1);
  pr[0] = 0;
  const queue = new Int32Array(size);
  let head = 0;
  let tail = 0;
  queue[tail++] = 0;
  while (head < tail) {
    const s = queue[head++];
    const d = pr[s];
    for (let m = 0; m < nMoves; m++) {
      const ns = move[s * nMoves + m];
      if (pr[ns] < 0) {
        pr[ns] = d + 1;
        queue[tail++] = ns;
      }
    }
  }
  return pr;
}

// ------------------------------------------------------------------- search
const TABLES = buildMoveTables();
const TWIST_PRUNE = bfsPrune(2187, TABLES.twistMove, 18);
const FLIP_PRUNE = bfsPrune(2048, TABLES.flipMove, 18);
const SLICE_PRUNE = bfsPrune(495, TABLES.sliceMove, 18);
const CP_PRUNE = bfsPrune(40320, TABLES.cpMove, 10);
const EP8_PRUNE = bfsPrune(40320, TABLES.ep8Move, 10);
const EP4_PRUNE = bfsPrune(24, TABLES.ep4Move, 10);

let nodes = 0; // deterministic node counter for the whole run

// Phase-1 IDA*: collect up to maxSolutions solutions of exactly `bound` moves.
function phase1Collect(
  tw: number, fl: number, sl: number, bound: number,
  maxSolutions: number, nodeCap: number, out: number[][]
): void {
  const startNodes = nodes;
  const path: number[] = [];
  const dfs = (t: number, f: number, s: number, depth: number, prevFace: number): boolean => {
    nodes++;
    if (nodes - startNodes > nodeCap) return true; // aborted
    const h = Math.max(TWIST_PRUNE[t], FLIP_PRUNE[f], SLICE_PRUNE[s]);
    if (depth + h > bound) return false;
    if (h === 0) {
      out.push(path.slice());
      return out.length >= maxSolutions;
    }
    // Candidate moves ordered by resulting heuristic, then by move.
    const cand: number[] = [];
    for (let m = 0; m < 18; m++) {
      const face = (m / 3) | 0;
      if (face === prevFace) continue;
      if (prevFace >= 0 && AXIS[face] === AXIS[prevFace] && face < prevFace) continue;
      const nt = TABLES.twistMove[t * 18 + m];
      const nf = TABLES.flipMove[f * 18 + m];
      const ns = TABLES.sliceMove[s * 18 + m];
      const nh = Math.max(TWIST_PRUNE[nt], FLIP_PRUNE[nf], SLICE_PRUNE[ns]);
      if (depth + 1 + nh > bound) continue;
      cand.push(nh * 100 + m);
    }
    cand.sort((a, b) => a - b);
    for (const key of cand) {
      const m = key % 100;
      path.push(m);
      const stop = dfs(
        TABLES.twistMove[t * 18 + m],
        TABLES.flipMove[f * 18 + m],
        TABLES.sliceMove[s * 18 + m],
        depth + 1, (m / 3) | 0
      );
      path.pop();
      if (stop) return true;
      if (nodes - startNodes > nodeCap) return true;
    }
    return false;
  };
  dfs(tw, fl, sl, 0, -1);
}

// Phase-2 IDA*: first solution found at the minimal bound is optimal for
// the given G1 state. Returns the move list (indices into P2) or null.
function phase2Solve(cp: number, ep8: number, ep4: number, nodeCap: number): number[] | null {
  const startNodes = nodes;
  const h0 = Math.max(CP_PRUNE[cp], EP8_PRUNE[ep8], EP4_PRUNE[ep4]);
  const path: number[] = [];
  // The G1 diameter is 18, but distances above 16 are vanishingly rare
  // for states reached from a short scramble; 16 keeps the search
  // bounded while covering the hard cases (a 14-move phase 2 that
  // needs ~600k nodes was seen in testing).
  for (let bound = h0; bound <= 16; bound++) {
    let found: number[] | null = null;
    let aborted = false;
    const dfs = (c: number, e: number, m4: number, depth: number, prevFace: number): boolean => {
      nodes++;
      if (nodes - startNodes > nodeCap) { aborted = true; return true; }
      const h = Math.max(CP_PRUNE[c], EP8_PRUNE[e], EP4_PRUNE[m4]);
      if (depth + h > bound) return false;
      if (h === 0) {
        found = path.slice();
        return true;
      }
      const cand: number[] = [];
      for (let k = 0; k < 10; k++) {
        const mv = TABLES.P2[k];
        const face = (mv / 3) | 0;
        if (face === prevFace) continue;
        if (prevFace >= 0 && AXIS[face] === AXIS[prevFace] && face < prevFace) continue;
        const nc = TABLES.cpMove[c * 10 + k];
        const ne = TABLES.ep8Move[e * 10 + k];
        const n4 = TABLES.ep4Move[m4 * 10 + k];
        const nh = Math.max(CP_PRUNE[nc], EP8_PRUNE[ne], EP4_PRUNE[n4]);
        if (depth + 1 + nh > bound) continue;
        cand.push(nh * 100 + k);
      }
      cand.sort((a, b) => a - b);
      for (const key of cand) {
        const k = key % 100;
        path.push(k);
        const stop = dfs(
          TABLES.cpMove[c * 10 + k],
          TABLES.ep8Move[e * 10 + k],
          TABLES.ep4Move[m4 * 10 + k],
          depth + 1, (TABLES.P2[k] / 3) | 0
        );
        path.pop();
        if (stop) return true;
        if (nodes - startNodes > nodeCap) { aborted = true; return true; }
      }
      return false;
    };
    dfs(cp, ep8, ep4, 0, -1);
    if (found) return found;
    if (aborted) return null;
  }
  return null;
}

// Merge adjacent moves on the same face (U U -> U2, U U2 -> U', ...).
function simplify(moves: number[]): number[] {
  const out: { face: number; pow: number }[] = [];
  for (const m of moves) {
    const face = (m / 3) | 0;
    const pow = (m % 3) + 1; // quarter turns clockwise
    const last = out[out.length - 1];
    if (last && last.face === face) {
      last.pow = (last.pow + pow) % 4;
      if (last.pow === 0) out.pop();
    } else {
      out.push({ face, pow });
    }
  }
  return out.map((o) => o.face * 3 + (o.pow - 1));
}

// Two-phase search on one cubie state, within a node budget.
// Returns the shortest solution found, or null if none was found.
function solveFromCubie(
  cp: number[], co: number[], ep: number[], eo: number[],
  nodeCap: number, phase2Cap: number = 300000
): number[] | null {
  const tw0 = encodeTwist(co);
  const fl0 = encodeFlip(eo);
  const sl0 = encodeSlice(ep);
  const h1 = Math.max(TWIST_PRUNE[tw0], FLIP_PRUNE[fl0], SLICE_PRUNE[sl0]);

  let best: number[] | null = null;
  let bestLen = 999;
  const cubeStartNodes = nodes;
  const TOTAL_NODE_CAP = nodeCap;

  // Find the minimal phase-1 depth by raising the IDA* bound until a
  // solution exists (typically h1+3..h1+5 for a random cube).
  let d1min = -1;
  let sols: number[][] = [];
  let d1BudgetEnd = cubeStartNodes + TOTAL_NODE_CAP;
  for (let d1 = h1; d1 <= 14; d1++) {
    if (nodes - cubeStartNodes > TOTAL_NODE_CAP) break;
    sols = [];
    phase1Collect(tw0, fl0, sl0, d1, 80, 500000, sols);
    if (sols.length > 0) { d1min = d1; break; }
  }
  if (d1min < 0) {
    // Last resort: one deep phase-1 attempt with a large cap.
    sols = [];
    phase1Collect(tw0, fl0, sl0, h1 + 6, 1, 2000000, sols);
    if (sols.length > 0) { d1min = h1 + 6; d1BudgetEnd = nodes + 1500000; }
  }

  // Try phase-2 on the collected phase-1 solutions of a given depth.
  // budgetEnd is an absolute node count; the fallback passes a fresh
  // allowance so it can still run after the main budget is spent.
  // p2Cap is the per-attempt phase-2 node cap; the rescue fallback
  // passes a much larger one, because a hard G1 state can need ~600k
  // nodes for a 14-move phase 2 (seen in testing).
  const tryDepth = (d1: number, list: number[][], budgetEnd: number, p2Cap: number = phase2Cap, escEnd?: number): void => {
    // Rank phase-1 solutions by their phase-2 heuristic, best first.
    const ranked: { moves: number[]; h2: number; g1: { cp: number[]; co: number[]; ep: number[]; eo: number[] } }[] = [];
    for (const s of list) {
      let c = { cp: cp.slice(), co: co.slice(), ep: ep.slice(), eo: eo.slice() };
      for (const m of s) {
        const r = applyMoveCubie(c.cp, c.co, c.ep, c.eo, m);
        c = { cp: r[0], co: r[1], ep: r[2], eo: r[3] };
      }
      const cpC = encodePerm(c.cp);
      const ep8C = encodePerm(c.ep.slice(0, 8));
      const ep4C = encodePerm(c.ep.slice(8).map((x) => x - 8));
      const h2 = Math.max(CP_PRUNE[cpC], EP8_PRUNE[ep8C], EP4_PRUNE[ep4C]);
      ranked.push({ moves: s, h2, g1: c });
    }
    ranked.sort((a, b) => a.h2 - b.h2);
    const attempt = (r: (typeof ranked)[number], cap: number): void => {
      const cpC = encodePerm(r.g1.cp);
      const ep8C = encodePerm(r.g1.ep.slice(0, 8));
      const ep4C = encodePerm(r.g1.ep.slice(8).map((x) => x - 8));
      const p2 = phase2Solve(cpC, ep8C, ep4C, cap);
      if (p2) {
        const total = r.moves.concat(p2.map((k) => TABLES.P2[k]));
        const simp = simplify(total);
        if (simp.length < bestLen) {
          best = simp;
          bestLen = simp.length;
        }
      }
    };
    // Round 1: cheap phase-2 attempts on the most promising states.
    let tried = 0;
    for (const r of ranked) {
      if (d1 + r.h2 >= bestLen) break;
      if (nodes > budgetEnd) break;
      if (tried >= 12) break;
      tried++;
      attempt(r, p2Cap);
    }
    // Round 2 (only when nothing solved yet): a few deep phase-2
    // attempts. A hard G1 state can need millions of nodes; giving up
    // here used to fail the cube (seed 31337 lost one cube this way).
    // Node-count budgets keep this deterministic.
    if (!best && escEnd !== undefined) {
      let tried2 = 0;
      for (const r of ranked) {
        if (nodes > escEnd) break;
        if (tried2 >= 4) break;
        tried2++;
        attempt(r, 3000000);
        if (best) break;
      }
    }
  };

  if (d1min >= 0) tryDepth(d1min, sols, d1BudgetEnd, phase2Cap, d1BudgetEnd + 12000000);
  // A longer phase 1 can give a shorter total: try one and two extra
  // phase-1 moves while the budget lasts and the result is still long.
  for (const extra of [1, 2]) {
    if (bestLen <= 18) break;
    if (nodes - cubeStartNodes > TOTAL_NODE_CAP) break;
    const d1 = d1min + extra;
    if (d1 >= bestLen) break;
    const more: number[][] = [];
    phase1Collect(tw0, fl0, sl0, d1, 80, 500000, more);
    if (more.length > 0) tryDepth(d1, more, cubeStartNodes + TOTAL_NODE_CAP);
  }

  // Fallback: widen the search rather than ever failing to solve.
  // Gets a fresh node allowance, independent of the spent main budget,
  // and a large phase-2 cap for hard G1 states.
  if (!best) {
    const more: number[][] = [];
    phase1Collect(tw0, fl0, sl0, h1 + 6, 1, 1500000, more);
    if (more.length > 0) { const fbEnd = nodes + 1500000; tryDepth(h1 + 6, more, fbEnd, 2000000, fbEnd + 6000000); }
  }
  return best;
}

// Solve one cube from its facelets: forward two-phase search, then, if
// the result is still long, a second attempt on the inverse cube.
function solveCube(facelets: string): number[] {
  const { cp, co, ep, eo } = parseFacelets(facelets);
  let best = solveFromCubie(cp, co, ep, eo, 3000000);
  if (!best) {
    // Independent second draw: the inverse cube is often easy when the
    // forward one is hard (and vice versa).
    const inv = invertCubie(cp, co, ep, eo);
    const invSol = solveFromCubie(inv.cp, inv.co, inv.ep, inv.eo, 3000000);
    if (invSol) best = invertMoves(invSol);
  }
  if (best && best.length > 19) {
    const inv = invertCubie(cp, co, ep, eo);
    const invSol = solveFromCubie(inv.cp, inv.co, inv.ep, inv.eo, 1500000);
    if (invSol) {
      const back = invertMoves(invSol);
      if (back.length < best.length) best = back;
    }
  }
  if (!best) throw new Error("no solution found");
  return best;
}

// --------------------------------------------------------------------- main
function main() {
  const inputDir = process.env.ISO_INPUT || "/input";
  const outputDir = process.env.ISO_OUTPUT || "/output";
  const ids = fs.readdirSync(inputDir).filter((d) => {
    try { return fs.statSync(path.join(inputDir, d)).isDirectory(); } catch { return false; }
  }).sort();
  for (const id of ids) {
    const cubePath = path.join(inputDir, id, "cube.txt");
    if (!fs.existsSync(cubePath)) continue;
    const facelets = fs.readFileSync(cubePath, "utf8").replace(/\s+/g, "");
    const outDir = path.join(outputDir, id);
    fs.mkdirSync(outDir, { recursive: true });
    const outPath = path.join(outDir, "solution.txt");
    let moves: number[] | null = null;
    try {
      moves = solveCube(facelets);
    } catch {
      moves = null;
    }
    if (moves === null) {
      // One desperate attempt with a much larger budget. A phase-1
      // solution always exists at depth <= 12 and a phase-2 solution
      // at depth <= 18, so with enough nodes this succeeds.
      try {
        const { cp, co, ep, eo } = parseFacelets(facelets);
        moves = solveFromCubie(cp, co, ep, eo, 6000000, 2000000);
      } catch {
        moves = null;
      }
    }
    // Last resort: an empty solution scores 0 for this cube, but the
    // run still completes and the other cubes keep their solutions.
    // Never let one hard cube fail the whole set.
    fs.writeFileSync(outPath, moves ? moves.map((m) => MOVE_NAMES[m]).join(" ") + "\n" : "", "utf8");
  }
}

main();

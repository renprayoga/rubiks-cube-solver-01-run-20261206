// Rubik's Cube solver — Kociemba two-phase, written from scratch.
//
// A single Node program (no dependencies) that answers a whole set of
// cubes in one run: it reads $MAKEFUN_INPUT_DIR/<id>/cube.txt (default
// /input) and writes $MAKEFUN_OUTPUT_DIR/<id>/solution.txt (default
// /output). Each answer is a space-separated move string in the half-turn
// metric (U, U2 and U' each count as one move).
//
// How it finds short solutions:
//   Phase one drives the cube into H = <U, D, R2, L2, F2, B2> — every
//   corner and edge oriented, the four middle-slice edges home — and phase
//   two finishes inside H with only the ten moves that stay there. Both
//   phases are depth-first IDA* over exact pruning tables (BFS distances
//   built once at startup), so a search that exhausts a depth proves no
//   solution exists at that depth.
//   For a target total T the solver walks the phase-one depth d1 from its
//   lower bound upward; at exactly depth d1, each prefix already in H is
//   handed to a phase-two search with T-d1 moves left. Trying phase two
//   at every H-node of an open search is a trap: a shallow H-node leaves
//   ~17 moves of phase-two room and one such call can eat millions of
//   nodes before it finds anything or gives up. Pinning the attempt to a
//   single d1 keeps the remaining depth small and the call cheap.
//   The driver first secures any solution of at most 22 moves, then
//   shortens it depth by depth (best-1, best-2, ...), then repeats the
//   whole shortening on twelve symmetric views of the cube (three axes,
//   inverse, mirror) — each view's optimum is a fresh draw, often a move
//   shorter — and keeps only candidates that replay to solved on the
//   original cube.
//   Everything is deterministic: searches stop on a fixed NODE count,
//   never on the clock (this file never reads the time), iteration order
//   is fixed and there is no randomness, so two runs write identical
//   bytes. Tables are built at startup from the six quarter turns, so the
//   repository ships no lookup data at all.

import { mkdirSync, readdirSync, readFileSync, statSync, writeFileSync } from 'node:fs';
import { join } from 'node:path';

/* ------------------------------------------------------------------ */
/* The cube itself. Faces U R F D L B; corners URF UFL ULB UBR DFR    */
/* DLF DBL DRB; edges UR UF UL UB DR DF DL DB FR FL BL BR. A quarter  */
/* turn is a cubie permutation plus an orientation delta, applied as  */
/* new[to] = old[perm[to]] (+ delta). The six quarter turns are stored */
/* as flat arrays, six faces back to back (8 corners, then 12 edges). */
/* ------------------------------------------------------------------ */
const FACE_CHARS = 'URFDLB';
const OPPOSITE = [3, 4, 5, 0, 1, 2]; // opposite face of U R F D L B

// Corner permutation of each quarter turn (U R F D L B, 8 entries each).
const CPQ = [
  3, 0, 1, 2, 4, 5, 6, 7,
  4, 1, 2, 0, 7, 5, 6, 3,
  1, 5, 2, 3, 0, 4, 6, 7,
  0, 1, 2, 3, 5, 6, 7, 4,
  0, 2, 6, 3, 4, 1, 5, 7,
  0, 1, 3, 7, 4, 5, 2, 6,
];
// Corner orientation delta (mod 3) of each quarter turn.
const COQ = [
  0, 0, 0, 0, 0, 0, 0, 0,
  2, 0, 0, 1, 1, 0, 0, 2,
  1, 2, 0, 0, 2, 1, 0, 0,
  0, 0, 0, 0, 0, 0, 0, 0,
  0, 1, 2, 0, 0, 2, 1, 0,
  0, 0, 1, 2, 0, 0, 2, 1,
];
// Edge permutation of each quarter turn (12 entries each).
const EPQ = [
  3, 0, 1, 2, 4, 5, 6, 7, 8, 9, 10, 11,
  8, 1, 2, 3, 11, 5, 6, 7, 4, 9, 10, 0,
  0, 9, 2, 3, 4, 8, 6, 7, 1, 5, 10, 11,
  0, 1, 2, 3, 5, 6, 7, 4, 8, 9, 10, 11,
  0, 1, 10, 3, 4, 5, 9, 7, 8, 2, 6, 11,
  0, 1, 2, 11, 4, 5, 6, 10, 8, 9, 3, 7,
];
// Edge orientation delta (mod 2) of each quarter turn.
const EOQ = [
  0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
  0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
  0, 1, 0, 0, 0, 1, 0, 0, 1, 1, 0, 0,
  0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
  0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
  0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 1, 1,
];

// Facelet slots of each corner (8 corners x 3) and each edge (12 x 2),
// flat, in the same corner/edge order as above. Faces are U R F D L B,
// nine facelets each, row-major; the solved cube reads U*9 R*9 F*9 D*9
// L*9 B*9.
const CORNER_SLOTS = [
  8, 9, 20, 6, 18, 38, 0, 36, 47, 2, 45, 11,
  29, 26, 15, 27, 44, 24, 33, 53, 42, 35, 17, 51,
];
const EDGE_SLOTS = [
  5, 10, 7, 19, 3, 37, 1, 46, 32, 16, 28, 25,
  30, 43, 34, 52, 23, 12, 21, 41, 50, 39, 48, 14,
];
const CNAMES = 'URF UFL ULB UBR DFR DLF DBL DRB'.split(' ');
const ENAMES = 'UR UF UL UB DR DF DL DB FR FL BL BR'.split(' ');

// A move is face * 3 + power: power 0 a quarter turn, 1 a half turn,
// 2 a counter-clockwise quarter turn.
const moveName = (m) => FACE_CHARS[(m / 3) | 0] + ['', '2', "'"][m % 3];

/* ------------------------------------------------------------------ */
/* Node budgets — counts, never wall time (determinism). Sized so the  */
/* whole set lands near 30 s of user time on one CPU, inside the 60 s  */
/* wall budget with room for a harder final set.                       */
/* ------------------------------------------------------------------ */
const FAST_BUDGET = 2500000; // fast pass: any solution of total <= 22
const FAST_RETRY = 8000000; // fast-pass retry when the first run ends
const MAIN_BUDGET = 20000000; // shortening pool per cube, plain view
const VIEW_BUDGET = 5000000; // shortening pool per symmetric view
const VIEW_POOL = 35000000; // node pool per cube, shared by all views
const FAST_CEILING = 22; // fast pass ceiling (house-baseline level)
const P1_MAX = 12; // every cube reaches H within 12 moves
const P2_MAX = 19;
// Phase-two moves only: U U2 U' D D2 D' R2 L2 F2 B2.
const P2_MOVES = [0, 1, 2, 9, 10, 11, 4, 13, 7, 16];

const FACT = [1, 1, 2, 6, 24, 120, 720, 5040, 40320];
const BINOM = [];
for (let n = 0; n <= 12; n++) {
  BINOM[n] = [];
  for (let k = 0; k <= 12; k++) {
    if (k === 0) BINOM[n][k] = 1;
    else if (k > n) BINOM[n][k] = 0;
    else BINOM[n][k] = BINOM[n - 1][k - 1] + BINOM[n - 1][k];
  }
}

const OUT_OF_NODES = new Error('node budget exhausted');
const DEBUG = process.env.RC_DEBUG === '1';
const dbg = (...a) => { if (DEBUG) console.error(...a); };

/* ------------------------------------------------------------------ */
/* Factorial number system: rank a permutation, unrank one back.      */
/* ------------------------------------------------------------------ */
function permRank(p, n) {
  let idx = 0;
  for (let i = 0; i < n; i++) {
    let smaller = 0;
    for (let j = i + 1; j < n; j++) if (p[j] < p[i]) smaller++;
    idx += smaller * FACT[n - 1 - i];
  }
  return idx;
}

function permUnrank(index, n, out) {
  const used = new Array(n).fill(false);
  for (let i = 0; i < n; i++) {
    const f = FACT[n - 1 - i];
    let q = (index / f) | 0;
    index -= q * f;
    let v = -1;
    for (let k = 0; k < n; k++) {
      if (used[k]) continue;
      if (q === 0) { v = k; break; }
      q--;
    }
    out[i] = v;
    used[v] = true;
  }
}

/* ------------------------------------------------------------------ */
/* Facelet string <-> cubie cube { cp, co, ep, eo }.                  */
/* ------------------------------------------------------------------ */
function faceletsOf(c) {
  const out = new Array(54);
  for (let i = 0; i < 6; i++) out[9 * i + 4] = FACE_CHARS[i];
  for (let i = 0; i < 8; i++) {
    for (let n = 0; n < 3; n++) {
      out[CORNER_SLOTS[i * 3 + ((n + c.co[i]) % 3)]] = CNAMES[c.cp[i]][n];
    }
  }
  for (let i = 0; i < 12; i++) {
    for (let n = 0; n < 2; n++) {
      out[EDGE_SLOTS[i * 2 + ((n + c.eo[i]) % 2)]] = ENAMES[c.ep[i]][n];
    }
  }
  return out.join('');
}

function cubeFromFacelets(s) {
  if (typeof s !== 'string' || !/^[URFDLB]{54}$/.test(s)) return null;
  for (let i = 0; i < 6; i++) if (s[9 * i + 4] !== FACE_CHARS[i]) return null;
  const cp = new Array(8), co = new Array(8), ep = new Array(12), eo = new Array(12);
  const seenC = new Set(), seenE = new Set();
  for (let i = 0; i < 8; i++) {
    // A corner's twist is fixed by which of its three facelets carries a
    // U or D colour.
    let ori = 0;
    while (ori < 3 && s[CORNER_SLOTS[i * 3 + ori]] !== 'U' && s[CORNER_SLOTS[i * 3 + ori]] !== 'D') ori++;
    if (ori === 3) return null;
    const c0 = s[CORNER_SLOTS[i * 3 + ori]];
    const c1 = s[CORNER_SLOTS[i * 3 + ((ori + 1) % 3)]];
    const c2 = s[CORNER_SLOTS[i * 3 + ((ori + 2) % 3)]];
    const j = CNAMES.findIndex((cc) => cc[0] === c0 && cc[1] === c1 && cc[2] === c2);
    if (j < 0 || seenC.has(j)) return null;
    seenC.add(j);
    cp[i] = j;
    co[i] = ori;
  }
  for (let i = 0; i < 12; i++) {
    const a = s[EDGE_SLOTS[i * 2]], b = s[EDGE_SLOTS[i * 2 + 1]];
    let j = ENAMES.findIndex((ec) => ec[0] === a && ec[1] === b);
    let o = 0;
    if (j < 0) {
      j = ENAMES.findIndex((ec) => ec[0] === b && ec[1] === a);
      o = 1;
    }
    if (j < 0 || seenE.has(j)) return null;
    seenE.add(j);
    ep[i] = j;
    eo[i] = o;
  }
  const cube = { cp, co, ep, eo };
  // A round trip also rejects impossible parities and permutations.
  if (faceletsOf(cube) !== s) return null;
  return cube;
}

/* ------------------------------------------------------------------ */
/* Tables, all derived once at startup from the six quarter turns.    */
/* ------------------------------------------------------------------ */
// The 18 moves as flat cubie transforms.
const MV_CP = new Int32Array(18 * 8);
const MV_CO = new Int32Array(18 * 8);
const MV_EP = new Int32Array(18 * 12);
const MV_EO = new Int32Array(18 * 12);
// Coordinate move tables and exact pruning tables (BFS distances).
let TW_TAB, FL_TAB, SL_TAB, CP_TAB, CP2_TAB, E8_TAB, SP_TAB;
let PR_ST, PR_SF, PR_SC, PR_SE;
// Slice coordinate <-> 12-bit mask of the slots holding slice edges.
const MASK_OF_SLICE = new Int32Array(495);
const SLICE_OF_MASK = new Int32Array(4096).fill(-1);

function buildMoveTables() {
  // Compose two cubie transforms: apply a, then b.
  const compose = (a, b) => {
    const cp = new Array(8), co = new Array(8), ep = new Array(12), eo = new Array(12);
    for (let i = 0; i < 8; i++) {
      cp[i] = a.cp[b.cp[i]];
      co[i] = (a.co[b.cp[i]] + b.co[i]) % 3;
    }
    for (let i = 0; i < 12; i++) {
      ep[i] = a.ep[b.ep[i]];
      eo[i] = (a.eo[b.ep[i]] + b.eo[i]) % 2;
    }
    return { cp, co, ep, eo };
  };
  for (let f = 0; f < 6; f++) {
    const q = {
      cp: CPQ.slice(f * 8, f * 8 + 8),
      co: COQ.slice(f * 8, f * 8 + 8),
      ep: EPQ.slice(f * 12, f * 12 + 12),
      eo: EOQ.slice(f * 12, f * 12 + 12),
    };
    const twice = compose(q, q);
    const thrice = compose(twice, q);
    for (const [p, t] of [[0, q], [1, twice], [2, thrice]]) {
      const m = f * 3 + p;
      for (let i = 0; i < 8; i++) { MV_CP[m * 8 + i] = t.cp[i]; MV_CO[m * 8 + i] = t.co[i]; }
      for (let i = 0; i < 12; i++) { MV_EP[m * 12 + i] = t.ep[i]; MV_EO[m * 12 + i] = t.eo[i]; }
    }
  }
}

function buildCoordTables() {
  const co = new Array(8), eo = new Array(12), cp = new Array(8);
  const ep8 = new Array(8), sp = new Array(4);
  // Twist: base-3 index over co[0..6] (co[7] follows from the sum rule).
  TW_TAB = new Uint16Array(2187 * 18);
  for (let t = 0; t < 2187; t++) {
    let x = t, sum = 0;
    for (let i = 6; i >= 0; i--) { co[i] = x % 3; x = (x / 3) | 0; sum += co[i]; }
    co[7] = (3 - (sum % 3)) % 3;
    for (let m = 0; m < 18; m++) {
      let idx = 0;
      for (let to = 0; to < 7; to++) idx = idx * 3 + ((co[MV_CP[m * 8 + to]] + MV_CO[m * 8 + to]) % 3);
      TW_TAB[t * 18 + m] = idx;
    }
  }
  // Flip: base-2 index over eo[0..10] (eo[11] follows from even parity).
  FL_TAB = new Uint16Array(2048 * 18);
  for (let f = 0; f < 2048; f++) {
    let x = f, sum = 0;
    for (let i = 10; i >= 0; i--) { eo[i] = x & 1; x >>= 1; sum += eo[i]; }
    eo[11] = sum % 2;
    for (let m = 0; m < 18; m++) {
      let idx = 0;
      for (let to = 0; to < 11; to++) idx = idx * 2 + ((eo[MV_EP[m * 12 + to]] + MV_EO[m * 12 + to]) % 2);
      FL_TAB[f * 18 + m] = idx;
    }
  }
  // Slice: combinadic rank of the 4 slots holding slice edges (ids 8..11);
  // the solved slice (slots 8, 9, 10, 11) ranks 0.
  for (let mask = 0; mask < 4096; mask++) {
    let bits = 0;
    for (let p = 0; p < 12; p++) if (mask & (1 << p)) bits++;
    if (bits !== 4) continue;
    const pos = [];
    for (let p = 0; p < 12; p++) if (mask & (1 << p)) pos.push(p);
    const q = [11 - pos[3], 11 - pos[2], 11 - pos[1], 11 - pos[0]];
    const idx = BINOM[q[0]][1] + BINOM[q[1]][2] + BINOM[q[2]][3] + BINOM[q[3]][4];
    MASK_OF_SLICE[idx] = mask;
    SLICE_OF_MASK[mask] = idx;
  }
  SL_TAB = new Uint16Array(495 * 18);
  for (let s = 0; s < 495; s++) {
    const mask = MASK_OF_SLICE[s];
    for (let m = 0; m < 18; m++) {
      let nmask = 0;
      for (let p = 0; p < 12; p++) if (mask & (1 << MV_EP[m * 12 + p])) nmask |= 1 << p;
      SL_TAB[s * 18 + m] = SLICE_OF_MASK[nmask];
    }
  }
  // Corner permutation, factorial number system.
  const npC = new Array(8);
  CP_TAB = new Uint16Array(40320 * 18);
  for (let c = 0; c < 40320; c++) {
    permUnrank(c, 8, cp);
    for (let m = 0; m < 18; m++) {
      for (let to = 0; to < 8; to++) npC[to] = cp[MV_CP[m * 8 + to]];
      CP_TAB[c * 18 + m] = permRank(npC, 8);
    }
  }
  // Phase-two corner moves, restricted to the 10 phase-two moves.
  CP2_TAB = new Uint16Array(40320 * 10);
  for (let c = 0; c < 40320; c++) {
    for (let j = 0; j < 10; j++) CP2_TAB[c * 10 + j] = CP_TAB[c * 18 + P2_MOVES[j]];
  }
  // Phase-two permutation of the 8 UD edges (ids 0..7); slice edges stay.
  const npE = new Array(8);
  E8_TAB = new Uint16Array(40320 * 10);
  for (let e = 0; e < 40320; e++) {
    permUnrank(e, 8, ep8);
    for (let j = 0; j < 10; j++) {
      const m = P2_MOVES[j];
      for (let to = 0; to < 8; to++) npE[to] = ep8[MV_EP[m * 12 + to]];
      E8_TAB[e * 10 + j] = permRank(npE, 8);
    }
  }
  // Phase-two permutation of the 4 slice edges (ids 8..11).
  const npS = new Array(4);
  SP_TAB = new Uint8Array(24 * 10);
  for (let s = 0; s < 24; s++) {
    permUnrank(s, 4, sp);
    for (let j = 0; j < 10; j++) {
      const m = P2_MOVES[j];
      for (let to = 0; to < 4; to++) npS[to] = sp[MV_EP[m * 12 + 8 + to] - 8];
      SP_TAB[s * 10 + j] = permRank(npS, 4);
    }
  }
}

// Exact BFS distances from the solved pair (0, 0) over the given moves.
// A state is a * nB + b; move tables are indexed [coord * nMoves + move].
function buildPruning(nA, nB, moveA, moveB, nMoves) {
  const total = nA * nB;
  const dist = new Int8Array(total).fill(-1);
  const queue = new Int32Array(total);
  dist[0] = 0;
  queue[0] = 0;
  let head = 0, tail = 1;
  while (head < tail) {
    const s = queue[head++];
    const d = dist[s];
    const a = (s / nB) | 0;
    const b = s - a * nB;
    const baseA = a * nMoves;
    const baseB = b * nMoves;
    for (let m = 0; m < nMoves; m++) {
      const ns = moveA[baseA + m] * nB + moveB[baseB + m];
      if (dist[ns] === -1) {
        dist[ns] = d + 1;
        queue[tail++] = ns;
      }
    }
  }
  return dist;
}

function buildAllTables() {
  buildMoveTables();
  buildCoordTables();
  PR_ST = buildPruning(495, 2187, SL_TAB, TW_TAB, 18);
  PR_SF = buildPruning(495, 2048, SL_TAB, FL_TAB, 18);
  PR_SC = buildPruning(24, 40320, SP_TAB, CP2_TAB, 10);
  PR_SE = buildPruning(24, 40320, SP_TAB, E8_TAB, 10);
}

// Phase-one heuristic: exact distance to H, the stronger of the two
// combined pruning tables.
function hPhase1(tw, fl, sl) {
  const a = PR_ST[sl * 2187 + tw];
  const b = PR_SF[sl * 2048 + fl];
  return a > b ? a : b;
}

/* ------------------------------------------------------------------ */
/* Cube operations used by the symmetric views.                        */
/* ------------------------------------------------------------------ */
function invert(c) {
  const cp = new Array(8), co = new Array(8), ep = new Array(12), eo = new Array(12);
  for (let i = 0; i < 8; i++) {
    cp[c.cp[i]] = i;
    co[c.cp[i]] = (3 - c.co[i]) % 3;
  }
  for (let i = 0; i < 12; i++) {
    ep[c.ep[i]] = i;
    eo[c.ep[i]] = c.eo[i];
  }
  return { cp, co, ep, eo };
}

function invertSeq(moves) {
  const out = new Array(moves.length);
  for (let i = 0; i < moves.length; i++) {
    const m = moves[moves.length - 1 - i];
    const f = (m / 3) | 0, p = m % 3;
    out[i] = f * 3 + (p === 0 ? 2 : p === 1 ? 1 : 0);
  }
  return out;
}

function applyMove(c, m) {
  const ncp = new Array(8), nco = new Array(8), nep = new Array(12), neo = new Array(12);
  for (let to = 0; to < 8; to++) {
    ncp[to] = c.cp[MV_CP[m * 8 + to]];
    nco[to] = (c.co[MV_CP[m * 8 + to]] + MV_CO[m * 8 + to]) % 3;
  }
  for (let to = 0; to < 12; to++) {
    nep[to] = c.ep[MV_EP[m * 12 + to]];
    neo[to] = (c.eo[MV_EP[m * 12 + to]] + MV_EO[m * 12 + to]) % 2;
  }
  return { cp: ncp, co: nco, ep: nep, eo: neo };
}

// Replay check: only a candidate that really solves the cube is kept.
function solves(cube, moves) {
  let c = { cp: cube.cp.slice(), co: cube.co.slice(), ep: cube.ep.slice(), eo: cube.eo.slice() };
  for (const m of moves) c = applyMove(c, m);
  for (let i = 0; i < 8; i++) if (c.cp[i] !== i || c.co[i] !== 0) return false;
  for (let i = 0; i < 12; i++) if (c.ep[i] !== i || c.eo[i] !== 0) return false;
  return true;
}

/* ------------------------------------------------------------------ */
/* Whole-cube symmetries (axis views + mirror): a symmetry moves each  */
/* facelet (point + face normal) by a signed permutation of (x, y, z); */
/* the sticker's letter is relabelled by the same face map, because    */
/* the colour follows its centre. Rotations keep the turn direction;   */
/* a reflection reverses it (quarter <-> counter).                     */
/* ------------------------------------------------------------------ */
const NORMALS = [[0, 1, 0], [1, 0, 0], [0, 0, 1], [0, -1, 0], [-1, 0, 0], [0, 0, -1]];

function pointOf(i) {
  const face = (i / 9) | 0, j = i % 9, r = (j / 3) | 0, c = j % 3;
  switch (face) {
    case 0: return [c - 1, 1, r - 1]; // U
    case 1: return [1, 1 - r, 1 - c]; // R
    case 2: return [c - 1, 1 - r, 1]; // F
    case 3: return [c - 1, -1, 1 - r]; // D
    case 4: return [-1, 1 - r, c - 1]; // L
    default: return [1 - c, 1 - r, -1]; // B
  }
}

// fwd maps a point/normal of the NEW cube to the OLD cube's; returns
// perm[new slot] = old slot (which old facelet's colour lands there).
function symmetryPerm(fwd) {
  const byKey = new Map();
  for (let i = 0; i < 54; i++) {
    const p = pointOf(i);
    const n = NORMALS[(i / 9) | 0];
    byKey.set(p[0] + ',' + p[1] + ',' + p[2] + ',' + n[0] + ',' + n[1] + ',' + n[2], i);
  }
  const perm = new Array(54);
  for (let j = 0; j < 54; j++) {
    const p = pointOf(j);
    const n = NORMALS[(j / 9) | 0];
    const p2 = fwd(p), n2 = fwd(n);
    const k = p2[0] + ',' + p2[1] + ',' + p2[2] + ',' + n2[0] + ',' + n2[1] + ',' + n2[2];
    perm[j] = byKey.get(k);
    if (perm[j] === undefined) throw new Error('symmetry does not map facelets');
  }
  return perm;
}

// Turn old R into new U (90 deg about the F axis).
const PERM_A = symmetryPerm(([x, y, z]) => [y, -x, z]);
const LET_A = [4, 0, 2, 1, 3, 5]; // letters[old face] = new face
const FACE_A = [1, 3, 2, 4, 0, 5]; // faces[new face] = old face
// Turn old F into new U (90 deg about the R axis).
const PERM_B = symmetryPerm(([x, y, z]) => [x, -z, y]);
const LET_B = [5, 1, 0, 2, 4, 3];
const FACE_B = [2, 1, 3, 5, 4, 0];
// Reflect through the x = 0 plane (R <-> L); turn direction flips.
const PERM_M = symmetryPerm(([x, y, z]) => [-x, y, z]);
const LET_M = [0, 4, 2, 3, 1, 5];
const FACE_M = [0, 4, 2, 3, 1, 5];

function relabel(cube, perm, letters) {
  const s = faceletsOf(cube);
  let ns = '';
  for (let i = 0; i < 54; i++) ns += FACE_CHARS[letters[FACE_CHARS.indexOf(s[perm[i]])]];
  return cubeFromFacelets(ns);
}

function remapMoves(moves, faces, flip) {
  const out = new Array(moves.length);
  for (let i = 0; i < moves.length; i++) {
    const m = moves[i];
    const p = m % 3;
    out[i] = faces[(m / 3) | 0] * 3 + (flip ? (p === 0 ? 2 : p === 1 ? 1 : 0) : p);
  }
  return out;
}

// Compose two relabellings: apply the first, then the second. Both are
// (new <- old) facelet perms and old->new letter maps.
function joinSym(perm1, let1, perm2, let2) {
  const perm = new Array(54);
  for (let i = 0; i < 54; i++) perm[i] = perm1[perm2[i]];
  const letters = new Array(6);
  for (let f = 0; f < 6; f++) letters[f] = let2[let1[f]];
  const faces = new Array(6);
  for (let f = 0; f < 6; f++) faces[letters[f]] = f;
  return { perm, letters, faces };
}

const SYM_ID = { perm: Array.from({ length: 54 }, (_, i) => i), letters: [0, 1, 2, 3, 4, 5], faces: [0, 1, 2, 3, 4, 5] };
const SYM_A = { perm: PERM_A, letters: LET_A, faces: FACE_A };
const SYM_B = { perm: PERM_B, letters: LET_B, faces: FACE_B };
const SYM_M = { perm: PERM_M, letters: LET_M, faces: FACE_M, flip: true };

// A view: { name, to(cube) -> cube, from(moves) -> moves }.
function makeViews() {
  const out = [];
  const syms = [
    ['id', SYM_ID, false],
    ['rotA', SYM_A, false],
    ['rotB', SYM_B, false],
    ['mir', SYM_M, true],
    ['rotA+mir', joinSym(SYM_A.perm, SYM_A.letters, SYM_M.perm, SYM_M.letters), true],
    ['rotB+mir', joinSym(SYM_B.perm, SYM_B.letters, SYM_M.perm, SYM_M.letters), true],
  ];
  for (const [name, sym, flip] of syms) {
    const s2 = { ...sym, flip };
    out.push({
      name,
      to: (c) => relabel(c, s2.perm, s2.letters),
      from: (m) => remapMoves(m, s2.faces, !!s2.flip),
    });
    out.push({
      name: name + '+inv',
      to: (c) => invert(relabel(c, s2.perm, s2.letters)),
      from: (m) => remapMoves(invertSeq(m), s2.faces, !!s2.flip),
    });
  }
  return out;
}
const VIEWS = makeViews();

/* ------------------------------------------------------------------ */
/* Search. Phase-one stacks keep (twist, flip, slice, corner-perm)    */
/* and the move path; the edge permutation is recovered by replaying   */
/* the path at H-nodes only, which keeps the hot loop to table         */
/* lookups. Move pruning: never repeat a face, and opposite faces only */
/* in canonical order (the two orders commute, so one order is         */
/* enough).                                                            */
/* ------------------------------------------------------------------ */
let nodes = 0;
let nodeLimit = 0;
let totalNodes = 0;

// Phase-one stacks (depth <= P1_MAX) and phase-two stacks (depth <= P2_MAX).
const S_TW = new Int32Array(P1_MAX + 2);
const S_FL = new Int32Array(P1_MAX + 2);
const S_SL = new Int32Array(P1_MAX + 2);
const S_CP = new Int32Array(P1_MAX + 2);
const S_MV = new Int32Array(P1_MAX + 2);
const T_CP = new Int32Array(P2_MAX + 2);
const T_EP = new Int32Array(P2_MAX + 2);
const T_SP = new Int32Array(P2_MAX + 2);
const T_MV = new Int32Array(P2_MAX + 2);
let foundLen = 0;

// Replay the phase-one move path (depth d) from the start edge order to
// recover (UD-edge perm index, slice perm index) at an H-node.
function edgeCoordsAt(ep0, depth) {
  const ep = ep0.slice();
  for (let d = 1; d <= depth; d++) {
    const m = S_MV[d];
    const base = m * 12;
    const next = new Array(12);
    for (let t = 0; t < 12; t++) next[t] = ep[MV_EP[base + t]];
    for (let t = 0; t < 12; t++) ep[t] = next[t];
  }
  const ep8 = new Array(8), sp = new Array(4);
  for (let i = 0; i < 8; i++) ep8[i] = ep[i];
  for (let i = 0; i < 4; i++) sp[i] = ep[8 + i] - 8;
  return { ep8: permRank(ep8, 8), sp: permRank(sp, 4) };
}

function searchP2(depth, maxD2, lastFace) {
  if (++nodes > nodeLimit) throw OUT_OF_NODES;
  const cp = T_CP[depth], ep = T_EP[depth], sp = T_SP[depth];
  const h = Math.max(PR_SC[sp * 40320 + cp], PR_SE[sp * 40320 + ep]);
  if (h === 0) {
    foundLen = depth;
    return true;
  }
  if (depth + h > maxD2) return false;
  for (let j = 0; j < 10; j++) {
    const m = P2_MOVES[j];
    const face = (m / 3) | 0;
    if (face === lastFace) continue;
    if (lastFace >= 0 && face === OPPOSITE[lastFace] && face < lastFace) continue;
    T_CP[depth + 1] = CP_TAB[cp * 18 + m];
    T_EP[depth + 1] = E8_TAB[ep * 10 + j];
    T_SP[depth + 1] = SP_TAB[sp * 10 + j];
    T_MV[depth + 1] = m;
    if (searchP2(depth + 1, maxD2, face)) return true;
  }
  return false;
}

function solveP2(cp, ep8, sp, maxD2) {
  // Phase two never needs more than 18 moves (its diameter); cap so the
  // fixed stacks cannot overflow.
  if (maxD2 > 18) maxD2 = 18;
  T_CP[0] = cp;
  T_EP[0] = ep8;
  T_SP[0] = sp;
  foundLen = -1;
  if (!searchP2(0, maxD2, -1)) return null;
  const out = new Array(foundLen);
  for (let i = 0; i < foundLen; i++) out[i] = T_MV[i + 1];
  return out;
}

// Phase-one search that tries phase two only at exactly depth d1.
let p1Answer = null;

function searchP1(depth, d1, totalD, lastFace, ep0) {
  if (++nodes > nodeLimit) throw OUT_OF_NODES;
  const tw = S_TW[depth], fl = S_FL[depth], sl = S_SL[depth];
  const h = hPhase1(tw, fl, sl);
  if (depth + h > d1) return false;
  if (depth === d1) {
    if (h === 0) {
      const { ep8, sp } = edgeCoordsAt(ep0, depth);
      const tail = solveP2(S_CP[depth], ep8, sp, totalD - depth);
      if (tail !== null) {
        const head = new Array(depth);
        for (let i = 0; i < depth; i++) head[i] = S_MV[i + 1];
        p1Answer = head.concat(tail);
        return true;
      }
    }
    return false;
  }
  const cp = S_CP[depth];
  for (let m = 0; m < 18; m++) {
    const face = (m / 3) | 0;
    if (face === lastFace) continue;
    if (lastFace >= 0 && face === OPPOSITE[lastFace] && face < lastFace) continue;
    S_TW[depth + 1] = TW_TAB[tw * 18 + m];
    S_FL[depth + 1] = FL_TAB[fl * 18 + m];
    S_SL[depth + 1] = SL_TAB[sl * 18 + m];
    S_CP[depth + 1] = CP_TAB[cp * 18 + m];
    S_MV[depth + 1] = m;
    if (searchP1(depth + 1, d1, totalD, face, ep0)) return true;
  }
  return false;
}

// First solution of total length <= totalD, or null when the whole tree
// was searched without one. Throws OUT_OF_NODES when the node budget
// ends. Phase-one depth is walked from its lower bound upward: for each
// d1 the search enumerates prefixes of exactly that length, and phase
// two gets the largest remaining depth.
function solveUpTo(totalD, init, budget) {
  nodes = 0;
  nodeLimit = budget;
  const maxD1 = Math.min(P1_MAX, totalD);
  const lb1 = hPhase1(init.tw, init.fl, init.sl);
  S_TW[0] = init.tw;
  S_FL[0] = init.fl;
  S_SL[0] = init.sl;
  S_CP[0] = init.cp;
  try {
    for (let d1 = lb1; d1 <= maxD1; d1++) {
      p1Answer = null;
      if (searchP1(0, d1, totalD, -1, init.ep)) {
        totalNodes += nodes;
        return p1Answer;
      }
    }
  } catch (e) {
    if (e !== OUT_OF_NODES) throw e;
    totalNodes += nodes;
    return null;
  }
  totalNodes += nodes;
  return null;
}

// Shortening: try total depths D = bestLen-1, bestLen-2, ... with a
// shared node pool. Returns { moves, poolLeft }: moves is the best
// solution found (shorter than bestLen, or null when nothing shorter was
// found). Stops early when a depth is proven empty (best is two-phase
// optimal for this view) or the pool runs out.
function improve(init, bestLen, pool) {
  const lb = hPhase1(init.tw, init.fl, init.sl);
  let best = null;
  let D = bestLen - 1;
  while (D >= lb && D >= 1 && pool > 0) {
    const before = totalNodes;
    let r = null;
    let threw = false;
    try {
      r = solveUpTo(D, init, pool);
    } catch (e) {
      if (e !== OUT_OF_NODES) throw e;
      threw = true;
    }
    pool -= totalNodes - before;
    if (threw) break;
    if (r === null) break; // proven: no solution of length <= D
    best = r;
    D = r.length - 1;
  }
  return { moves: best, poolLeft: pool };
}

function coordsOf(cube) {
  let tw = 0;
  for (let i = 0; i < 7; i++) tw = tw * 3 + cube.co[i];
  let fl = 0;
  for (let i = 0; i < 11; i++) fl = fl * 2 + cube.eo[i];
  let mask = 0;
  for (let p = 0; p < 12; p++) if (cube.ep[p] >= 8) mask |= 1 << p;
  const sl = SLICE_OF_MASK[mask];
  const cp = permRank(cube.cp, 8);
  let done = tw === 0 && fl === 0 && sl === 0 && cp === 0;
  if (done) for (let p = 0; p < 12; p++) if (cube.ep[p] !== p) { done = false; break; }
  return { tw, fl, sl, cp, ep: cube.ep.slice(), solved: done };
}

// Solve one cube. Returns the best move list found.
function solveOne(cube) {
  const init = coordsOf(cube);
  if (init.solved) return [];
  const lb = hPhase1(init.tw, init.fl, init.sl);
  // 1. Fast pass: any solution of total <= 22 (guarantees a valid answer).
  let best = solveUpTo(FAST_CEILING, init, FAST_BUDGET);
  if (best === null) best = solveUpTo(FAST_CEILING, init, FAST_RETRY);
  if (best === null) best = solveUpTo(FAST_CEILING + 2, init, FAST_RETRY);
  if (best === null) return null;
  // 2. Shortening on the plain view.
  const d0 = improve(init, best.length, MAIN_BUDGET);
  if (d0.moves !== null && d0.moves.length < best.length) best = d0.moves;
  // 3. Symmetric views: each is an independent draw; only a strictly
  //    shorter solution is accepted (verified by replay on the cube).
  let viewNodes = 0;
  for (const v of VIEWS) {
    if (best.length <= lb) break; // cannot improve on the lower bound
    if (viewNodes >= VIEW_POOL) break;
    const vcube = v.to(cube);
    if (vcube === null) continue;
    const vinit = coordsOf(vcube);
    if (vinit.solved) continue;
    const budget = Math.min(VIEW_BUDGET, VIEW_POOL - viewNodes);
    const before = totalNodes;
    const vr = improve(vinit, best.length, budget);
    viewNodes += totalNodes - before;
    if (vr.moves !== null) {
      const cand = v.from(vr.moves);
      if (solves(cube, cand) && cand.length < best.length) best = cand;
    }
  }
  return best;
}

/* ------------------------------------------------------------------ */
/* Entry point: one run over the whole set.                           */
/* ------------------------------------------------------------------ */
const I = process.env.MAKEFUN_INPUT_DIR ?? '/input';
const O = process.env.MAKEFUN_OUTPUT_DIR ?? '/output';

buildAllTables();
dbg('tables built');
const ids = readdirSync(I).sort().filter((id) => {
  try { return statSync(join(I, id)).isDirectory(); } catch { return false; }
});
for (const id of ids) {
  try {
    const text = readFileSync(join(I, id, 'cube.txt'), 'utf8');
    const cube = cubeFromFacelets(text.trim());
    const before = totalNodes;
    const moves = cube === null ? null : solveOne(cube);
    dbg(id, 'moves', moves === null ? null : moves.length, 'nodes', totalNodes - before);
    mkdirSync(join(O, id), { recursive: true });
    writeFileSync(join(O, id, 'solution.txt'), (moves ?? []).map(moveName).join(' ') + '\n');
  } catch {
    // One bad instance must never kill the run: answer it in valid format.
    try {
      mkdirSync(join(O, id), { recursive: true });
      writeFileSync(join(O, id, 'solution.txt'), '\n');
    } catch {
      // Nothing more can be done for this instance.
    }
  }
}
dbg('total nodes', totalNodes);

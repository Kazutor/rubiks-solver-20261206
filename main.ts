// Rubik's Cube solver — my own implementation of Herbert Kociemba's two-phase
// algorithm, written from scratch for this bounty. One run answers all 10 cubes
// of a set, each in the half-turn metric, deterministically: the search is
// budgeted by counted nodes, never by the wall clock, so two runs produce
// byte-identical output.
//
// Method:
//   Phase 1 reaches the subgroup G1 (all corners and edges oriented, the four
//   middle-slice edges in the middle slice) with coordinates twist (3^7),
//   flip (2^11) and slice (C(12,4) x 4!, the middle edges' places and order),
//   pruned by three pair tables (twist x flip, twist x slice, flip x slice)
//   built once by BFS. Phase 2 solves inside G1 with corner permutation (8!),
//   U/D-edge permutation (8!) and middle-edge permutation (4!), pruned by two
//   pair tables (corner x middle, edge x middle), also built once by BFS.
//   The search iterates phase-1 depth upward and, for every phase-1 path that
//   lands in G1, runs a phase-2 depth-first search, keeping the shortest total
//   solution found within the per-cube node budget. Shorter solutions score
//   more: a cube solved in `moves` against `par` earns
//   200 + 800 * min(1, par/moves)^2 of 1,000 points.
//
//   The two-phase length depends on which pair of faces is the orientation
//   axis, so each cube is also solved with the R/L pair and the F/B pair as
//   the axis (the cube's facelet string rotated, the solution's moves mapped
//   back), and the shortest of the three is kept. The extra axes only run
//   while they can still beat the best length found so far, and stop once a
//   cube is solved in 17 moves. Every candidate solution is replayed on the
//   original cube before it is kept, so a bad axis can never cost a cube.
//
// Node 22, standard library only. No network, no clock, no environment reads.
import { mkdirSync, readdirSync, readFileSync, writeFileSync } from 'node:fs';
import { join } from 'node:path';

// ---------------------------------------------------------------- cube model
// The facelet string is Kociemba's order (faces U, R, F, D, L, B, nine
// facelets each, row by row as seen from outside with U up). The six basic
// quarter turns below are the cube's definition: the same turns the kit's
// checker replays, so a solution verified here verifies there.
const FACES = 'URFDLB';
const f = (face, n) => 9 * FACES.indexOf(face) + n - 1;
const CORNER_FACELET = [
  [f('U', 9), f('R', 1), f('F', 3)], [f('U', 7), f('F', 1), f('L', 3)],
  [f('U', 1), f('L', 1), f('B', 3)], [f('U', 3), f('B', 1), f('R', 3)],
  [f('D', 3), f('F', 9), f('R', 7)], [f('D', 1), f('L', 9), f('F', 7)],
  [f('D', 7), f('B', 9), f('L', 7)], [f('D', 9), f('R', 9), f('B', 7)],
];
const EDGE_FACELET = [
  [f('U', 6), f('R', 2)], [f('U', 8), f('F', 2)], [f('U', 4), f('L', 2)], [f('U', 2), f('B', 2)],
  [f('D', 6), f('R', 8)], [f('D', 2), f('F', 8)], [f('D', 4), f('L', 8)], [f('D', 8), f('B', 8)],
  [f('F', 6), f('R', 4)], [f('F', 4), f('L', 6)], [f('B', 6), f('L', 4)], [f('B', 4), f('R', 6)],
];
const CORNER_COLOR = ['URF', 'UFL', 'ULB', 'UBR', 'DFR', 'DLF', 'DBL', 'DRB'];
const EDGE_COLOR = ['UR', 'UF', 'UL', 'UB', 'DR', 'DF', 'DL', 'DB', 'FR', 'FL', 'BL', 'BR'];
// Six face quarter turns, U R F D L B: corner/edge permutation + orientation.
// cp[i]/ep[i] is the cubie that moves into position i; co/eo the twist it gains.
const BASIC = [
  { cp: [3, 0, 1, 2, 4, 5, 6, 7], co: [0, 0, 0, 0, 0, 0, 0, 0], ep: [3, 0, 1, 2, 4, 5, 6, 7, 8, 9, 10, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] },
  { cp: [4, 1, 2, 0, 7, 5, 6, 3], co: [2, 0, 0, 1, 1, 0, 0, 2], ep: [8, 1, 2, 3, 11, 5, 6, 7, 4, 9, 10, 0], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] },
  { cp: [1, 5, 2, 3, 0, 4, 6, 7], co: [1, 2, 0, 0, 2, 1, 0, 0], ep: [0, 9, 2, 3, 4, 8, 6, 7, 1, 5, 10, 11], eo: [0, 1, 0, 0, 0, 1, 0, 0, 1, 1, 0, 0] },
  { cp: [0, 1, 2, 3, 5, 6, 7, 4], co: [0, 0, 0, 0, 0, 0, 0, 0], ep: [0, 1, 2, 3, 5, 6, 7, 4, 8, 9, 10, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] },
  { cp: [0, 2, 6, 3, 4, 1, 5, 7], co: [0, 1, 2, 0, 0, 2, 1, 0], ep: [0, 1, 10, 3, 4, 5, 9, 7, 8, 2, 6, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] },
  { cp: [0, 1, 3, 7, 4, 5, 2, 6], co: [0, 0, 1, 2, 0, 0, 2, 1], ep: [0, 1, 2, 11, 4, 5, 6, 10, 8, 9, 3, 7], eo: [0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 1, 1] },
];

// A cube in cubie form.
function solvedCubie() {
  return { cp: [0, 1, 2, 3, 4, 5, 6, 7], co: [0, 0, 0, 0, 0, 0, 0, 0], ep: [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] };
}
// Apply one basic quarter turn of `face` (0..5) to cubie c, in place.
function turnFace(c, face) {
  const m = BASIC[face];
  const ncp = new Array(8); const nco = new Array(8);
  const nep = new Array(12); const neo = new Array(12);
  for (let i = 0; i < 8; i++) { ncp[i] = c.cp[m.cp[i]]; nco[i] = (c.co[m.cp[i]] + m.co[i]) % 3; }
  for (let i = 0; i < 12; i++) { nep[i] = c.ep[m.ep[i]]; neo[i] = (c.eo[m.ep[i]] + m.eo[i]) % 2; }
  c.cp = ncp; c.co = nco; c.ep = nep; c.eo = neo;
}
// Apply move m (0..17: face * 3 + power, power 0 quarter, 1 half, 2 counter).
function applyMove(c, m) {
  const face = (m / 3) | 0;
  const times = (m % 3) + 1;
  for (let t = 0; t < times; t++) turnFace(c, face);
}
function isSolvedCubie(c) {
  for (let i = 0; i < 8; i++) if (c.cp[i] !== i || c.co[i] !== 0) return false;
  for (let i = 0; i < 12; i++) if (c.ep[i] !== i || c.eo[i] !== 0) return false;
  return true;
}
// Facelet string -> cubie. A corner's U/D colour is CORNER_COLOR[k][0]; the
// U/D facelet of position i is CORNER_FACELET[i][0], so the twist is where
// that colour sits among the cubie's three colours, counted backwards.
function fromFacelets(s) {
  const c = solvedCubie();
  for (let i = 0; i < 8; i++) {
    const a = s[CORNER_FACELET[i][0]], b = s[CORNER_FACELET[i][1]], d = s[CORNER_FACELET[i][2]];
    let cubie = -1;
    for (let k = 0; k < 8; k++) {
      const col = CORNER_COLOR[k];
      if ((col[0] === a || col[1] === a || col[2] === a) && (col[0] === b || col[1] === b || col[2] === b) && (col[0] === d || col[1] === d || col[2] === d)) { cubie = k; break; }
    }
    if (cubie < 0) throw new Error('bad corner facelets');
    c.cp[i] = cubie;
    c.co[i] = (3 - CORNER_COLOR[cubie].indexOf(a)) % 3;
  }
  for (let i = 0; i < 12; i++) {
    const a = s[EDGE_FACELET[i][0]], b = s[EDGE_FACELET[i][1]];
    let edge = -1;
    for (let k = 0; k < 12; k++) {
      const col = EDGE_COLOR[k];
      if ((col[0] === a || col[1] === a) && (col[0] === b || col[1] === b)) { edge = k; break; }
    }
    if (edge < 0) throw new Error('bad edge facelets');
    c.ep[i] = edge;
    c.eo[i] = (2 - EDGE_COLOR[edge].indexOf(a)) % 2;
  }
  return c;
}

// ---------------------------------------------------------------- coordinates
const FACT = [1, 1, 2, 6, 24, 120, 720, 5040, 40320];
const C12 = []; // binomial coefficients C(n, k) for n <= 12
for (let n = 0; n <= 12; n++) {
  C12[n] = [];
  for (let k = 0; k <= 12; k++) C12[n][k] = (k === 0 || k === n) ? 1 : (k < 0 || k > n) ? 0 : C12[n - 1][k - 1] + C12[n - 1][k];
}
const choose = (n, k) => (n < 0 || k < 0 || k > n) ? 0 : C12[n][k];

// Corner orientation: base-3 over the first 7 corners (co[0] least significant).
function twistOf(co) { let v = 0; for (let i = 6; i >= 0; i--) v = v * 3 + co[i]; return v; }
function twistToCo(v) {
  const co = new Array(8); let s = 0;
  for (let i = 0; i < 7; i++) { co[i] = v % 3; s += co[i]; v = (v / 3) | 0; }
  co[7] = (3 - (s % 3)) % 3;
  return co;
}
// Edge orientation: base-2 over the first 11 edges (eo[0] least significant).
function flipOf(eo) { let v = 0; for (let i = 10; i >= 0; i--) v = (v << 1) | eo[i]; return v; }
function flipToEo(v) {
  const eo = new Array(12); let s = 0;
  for (let i = 0; i < 11; i++) { eo[i] = v & 1; s += eo[i]; v >>= 1; }
  eo[11] = s % 2;
  return eo;
}
// Middle-slice coordinate: the four middle edges (8..11) live at four of the
// twelve positions; slice ranks their position set (0 when solved), and the
// low part of the combined coordinate is their order there.
function sliceRankOf(ep) {
  let r = 0; let j = 0;
  for (let i = 0; i < 12; i++) if (ep[i] >= 8) { r += choose(i, j + 1); j++; }
  return 494 - r;
}
function slicePositions(rank) {
  // Invert sliceRankOf: positions p0 < p1 < p2 < p3 with sum C(p_j, j+1) = 494 - rank.
  let r = 494 - rank;
  const pos = new Array(4);
  for (let j = 3; j >= 0; j--) {
    let p = j;
    while (choose(p + 1, j + 1) <= r) p++;
    pos[j] = p;
    r -= choose(p, j + 1);
  }
  return pos;
}
// Combined slice coordinate: slice * 24 + (order of the middle edges).
function frToBrOf(ep) {
  const pos = [];
  for (let i = 0; i < 12; i++) if (ep[i] >= 8) pos.push(i);
  let r = 0;
  for (let j = 0; j < 4; j++) r += choose(pos[j], j + 1);
  const order = pos.map((p) => ep[p] - 8);
  return (494 - r) * 24 + permIndex(order);
}
function frToBrToEp(v) {
  const slice = (v / 24) | 0;
  const order = permFromIndex(v % 24, 4);
  const pos = slicePositions(slice);
  const ep = new Array(12); let ud = 0;
  for (let i = 0; i < 12; i++) {
    const k = pos.indexOf(i);
    ep[i] = k >= 0 ? order[k] + 8 : ud++;
  }
  return ep;
}
// Factorial number system for permutations.
function permIndex(p) {
  let idx = 0;
  const n = p.length;
  for (let i = 0; i < n; i++) {
    let c = 0;
    for (let j = i + 1; j < n; j++) if (p[j] < p[i]) c++;
    idx += c * FACT[n - 1 - i];
  }
  return idx;
}
function permFromIndex(idx, n) {
  const avail = [];
  for (let i = 0; i < n; i++) avail.push(i);
  const p = new Array(n);
  for (let i = 0; i < n; i++) {
    const f = FACT[n - 1 - i];
    const q = (idx / f) | 0;
    idx -= q * f;
    p[i] = avail[q];
    avail.splice(q, 1);
  }
  return p;
}
const cpOf = (cp) => permIndex(cp);
// A 3-edge arrangement: which three positions hold edges {lo, lo+1, lo+2} and
// in what order. Index = combination rank * 6 + permutation rank (0..1319).
function edge3Of(ep, lo) {
  const pos = [];
  for (let i = 0; i < 12; i++) if (ep[i] >= lo && ep[i] < lo + 3) pos.push(i);
  let r = 0;
  for (let j = 0; j < 3; j++) r += choose(pos[j], j + 1);
  const order = pos.map((p) => ep[p] - lo);
  return r * 6 + permIndex(order);
}
function edge3ToEp(v, lo) {
  const comb = (v / 6) | 0;
  const order = permFromIndex(v % 6, 3);
  const pos = new Array(3);
  let r = comb;
  for (let j = 2; j >= 0; j--) {
    let p = j;
    while (choose(p + 1, j + 1) <= r) p++;
    pos[j] = p;
    r -= choose(p, j + 1);
  }
  const ep = new Array(12).fill(-1);
  for (let j = 0; j < 3; j++) ep[pos[j]] = order[j] + lo;
  return ep;
}
// Parity (inversion count mod 2) of a permutation index, for the parity trick
// that rebuilds the U/D-edge permutation at a phase-1 landing (see solveCube).
function permParityOfIndex(idx, n) {
  const p = permFromIndex(idx, n);
  let s = 0;
  for (let i = 0; i < n; i++) for (let j = i + 1; j < n; j++) if (p[i] > p[j]) s++;
  return s % 2;
}
const PARITY_CP = new Uint8Array(40320);
for (let v = 0; v < 40320; v++) PARITY_CP[v] = permParityOfIndex(v, 8);
const PARITY_MP = new Uint8Array(24);
for (let v = 0; v < 24; v++) PARITY_MP[v] = permParityOfIndex(v, 4);

// ---------------------------------------------------------------- move tables
// Move numbers: face * 3 + power. Phase-2 moves keep G1: U, U2, U', D, D2, D',
// R2, L2, F2, B2.
const PHASE2 = [0, 1, 2, 9, 10, 11, 4, 13, 7, 16];
const MOVE_FACE = []; const MOVE_NAME = [];
for (let m = 0; m < 18; m++) {
  MOVE_FACE[m] = (m / 3) | 0;
  MOVE_NAME[m] = FACES[MOVE_FACE[m]] + ['', '2', "'"][m % 3];
}
// Apply one basic turn to orientation-only arrays (used to build tables).
function turnCo(co, face) {
  const m = BASIC[face]; const out = new Array(8);
  for (let i = 0; i < 8; i++) out[i] = (co[m.cp[i]] + m.co[i]) % 3;
  return out;
}
function turnEo(eo, face) {
  const m = BASIC[face]; const out = new Array(12);
  for (let i = 0; i < 12; i++) out[i] = (eo[m.ep[i]] + m.eo[i]) % 2;
  return out;
}
function turnEp(ep, face) {
  const m = BASIC[face]; const out = new Array(12);
  for (let i = 0; i < 12; i++) out[i] = ep[m.ep[i]];
  return out;
}
function turnCp(cp, face) {
  const m = BASIC[face]; const out = new Array(8);
  for (let i = 0; i < 8; i++) out[i] = cp[m.cp[i]];
  return out;
}
function applyTurnsToArray(a, face, times, turn) {
  let v = a;
  for (let t = 0; t < times; t++) v = turn(v, face);
  return v;
}

let twistMove, flipMove, fbMove, sliceOnlyMove, cpMove, epMove2, mpMove2, cpMove2;
function buildMoveTables() {
  twistMove = new Uint16Array(2187 * 18);
  flipMove = new Uint16Array(2048 * 18);
  fbMove = new Uint16Array(11880 * 18);
  sliceOnlyMove = new Uint16Array(495 * 18);
  cpMove = new Uint16Array(40320 * 18);
  const e3aMove = new Uint16Array(1320 * 18);
  const e3bMove = new Uint16Array(1320 * 18);
  for (let m = 0; m < 18; m++) {
    const face = MOVE_FACE[m]; const times = (m % 3) + 1;
    for (let v = 0; v < 2187; v++) twistMove[v * 18 + m] = twistOf(applyTurnsToArray(twistToCo(v), face, times, turnCo));
    for (let v = 0; v < 2048; v++) flipMove[v * 18 + m] = flipOf(applyTurnsToArray(flipToEo(v), face, times, turnEo));
    for (let v = 0; v < 11880; v++) fbMove[v * 18 + m] = frToBrOf(applyTurnsToArray(frToBrToEp(v), face, times, turnEp));
    for (let v = 0; v < 495; v++) {
      const ep = frToBrToEp(v * 24);
      sliceOnlyMove[v * 18 + m] = sliceRankOf(applyTurnsToArray(ep, face, times, turnEp));
    }
    for (let v = 0; v < 40320; v++) cpMove[v * 18 + m] = permIndex(applyTurnsToArray(permFromIndex(v, 8), face, times, turnCp));
    for (let v = 0; v < 1320; v++) {
      e3aMove[v * 18 + m] = edge3Of(applyTurnsToArray(edge3ToEp(v, 0), face, times, turnEp), 0);
      e3bMove[v * 18 + m] = edge3Of(applyTurnsToArray(edge3ToEp(v, 3), face, times, turnEp), 3);
    }
  }
  // Phase-2 move tables, indexed by phase-2 slot (0..9).
  cpMove2 = new Uint16Array(40320 * 10);
  epMove2 = new Uint16Array(40320 * 10);
  mpMove2 = new Uint16Array(24 * 10);
  for (let s = 0; s < 10; s++) {
    const m = PHASE2[s]; const face = MOVE_FACE[m]; const times = (m % 3) + 1;
    for (let v = 0; v < 40320; v++) {
      cpMove2[v * 10 + s] = cpMove[v * 18 + m];
      const ep = permFromIndex(v, 8).concat([8, 9, 10, 11]);
      epMove2[v * 10 + s] = permIndex(applyTurnsToArray(ep, face, times, turnEp).slice(0, 8));
    }
    for (let v = 0; v < 24; v++) {
      const ep = [0, 1, 2, 3, 4, 5, 6, 7].concat(permFromIndex(v, 4).map((e) => e + 8));
      mpMove2[v * 10 + s] = permIndex(applyTurnsToArray(ep, face, times, turnEp).slice(8, 12).map((e) => e - 8));
    }
  }
  return { e3aMove, e3bMove };
}

// ---------------------------------------------------------------- pruning tables
// Queue BFS over a coordinate pair; returns depths (255 = unseen). Each state
// expands once, unlike a level scan over the whole table per depth.
function bfsPair(sizeA, sizeB, moveA, moveB, moves, strideA, strideB) {
  const table = new Uint8Array(sizeA * sizeB).fill(255);
  const queue = new Int32Array(sizeA * sizeB);
  let head = 0, tail = 0;
  table[0] = 0;
  queue[tail++] = 0;
  while (head < tail) {
    const idx = queue[head++];
    const d = table[idx];
    const a = (idx / sizeB) | 0;
    const b = idx - a * sizeB;
    for (let k = 0; k < moves.length; k++) {
      const mv = moves[k];
      const nidx = moveA[a * strideA + mv] * sizeB + moveB[b * strideB + mv];
      if (table[nidx] === 255) {
        table[nidx] = d + 1;
        queue[tail++] = nidx;
      }
    }
  }
  return table;
}

let twistFlip, twistSlice, flipSlice, cpMp, epMp;
function buildPruningTables(e3) {
  const all18 = []; for (let m = 0; m < 18; m++) all18.push(m);
  const p2slots = []; for (let s = 0; s < 10; s++) p2slots.push(s);
  twistFlip = bfsPair(2187, 2048, twistMove, flipMove, all18, 18, 18);
  twistSlice = bfsPair(2187, 495, twistMove, sliceOnlyMove, all18, 18, 18);
  flipSlice = bfsPair(2048, 495, flipMove, sliceOnlyMove, all18, 18, 18);
  cpMp = bfsPair(40320, 24, cpMove2, mpMove2, p2slots, 10, 10);
  epMp = bfsPair(40320, 24, epMove2, mpMove2, p2slots, 10, 10);
  void e3;
}

// ---------------------------------------------------------------- rotations
// A facelet's 3D position: x right (R), y up (U), z out (F). Faces, seen from
// outside with U up (F at the bottom of U's picture, F at the top of D's):
//   U: rows z -1..1, cols x -1..1, y = 1      D: rows z 1..-1, cols x -1..1, y = -1
//   F: rows y 1..-1, cols x -1..1, z = 1      B: rows y 1..-1, cols x 1..-1, z = -1
//   R: rows y 1..-1, cols z 1..-1, x = 1      L: rows y 1..-1, cols z -1..1, x = -1
const POS = (() => {
  // Full 3D position of facelet (face, row r, col c): the cubie's centre plus
  // half the face's outward normal, so the three facelets of one cubie are
  // three distinct points. Faces U R F D L B.
  const at = [
    (r, c) => [c - 1, 1, r - 1], // U
    (r, c) => [1, 1 - r, 1 - c], // R
    (r, c) => [c - 1, 1 - r, 1], // F
    (r, c) => [c - 1, -1, 1 - r], // D
    (r, c) => [-1, 1 - r, c - 1], // L
    (r, c) => [1 - c, 1 - r, -1], // B
  ];
  const normal = [[0, 1, 0], [1, 0, 0], [0, 0, 1], [0, -1, 0], [-1, 0, 0], [0, 0, -1]];
  const pos = new Array(54);
  for (let face = 0; face < 6; face++) {
    for (let r = 0; r < 3; r++) for (let c = 0; c < 3; c++) {
      const p = at[face](r, c);
      const n = normal[face];
      pos[face * 9 + r * 3 + c] = [p[0] + n[0] / 2, p[1] + n[1] / 2, p[2] + n[2] / 2];
    }
  }
  return pos;
})();
const POS_INDEX = new Map();
for (let i = 0; i < 54; i++) POS_INDEX.set(POS[i].join(','), i);
// Two whole-cube rotations that change the orientation axis, as coordinate maps
// plus the face-letter relabelling they induce (a sticker's letter names the
// face its centre moved to, so the centres land back on their own faces).
const ROTATIONS = [
  null, // identity: the U/D axis
  { map: ([x, y, z]) => [-y, x, z], face: { U: 'L', R: 'U', F: 'F', D: 'R', L: 'D', B: 'B' } }, // R/L axis
  { map: ([x, y, z]) => [x, -z, y], face: { U: 'F', F: 'D', D: 'B', B: 'U', R: 'R', L: 'L' } }, // F/B axis
];
// Rotate a facelet string into another axis's frame.
function rotateFacelets(s, rot) {
  const out = new Array(54);
  for (let i = 0; i < 54; i++) {
    const q = rot.map(POS[i]);
    out[POS_INDEX.get(q.join(','))] = rot.face[s[i]];
  }
  return out.join('');
}
// Map a solution's moves from a rotated frame back to the original cube.
function unrotateMoves(moves, rot) {
  const inv = {};
  for (const k of Object.keys(rot.face)) inv[rot.face[k]] = k;
  return moves.map((m) => {
    const face = inv[FACES[MOVE_FACE[m]]];
    return FACES.indexOf(face) * 3 + (m % 3);
  });
}

// ---------------------------------------------------------------- search
const OPP = [3, 4, 5, 0, 1, 2]; // opposite face of U R F D L B
// Skip a move that repeats the previous face, or that plays an opposite face
// in non-canonical order (U/D, R/L, F/B commute, so only one order is kept).
function skipMove(m, prevFace) {
  if (prevFace < 0) return false;
  const face = MOVE_FACE[m];
  if (face === prevFace) return true;
  if (OPP[face] === prevFace && face < prevFace) return true;
  return false;
}

let nodes = 0;
let nodeLimit = 0;
let aborted = false;
let bestMoves = null;
let bestLen = 99;
let startCube = null;
let initCoords = null;
const path1 = [];
const path2 = [];

function h1(tw, fl, sl) {
  const a = twistFlip[tw * 2048 + fl];
  const b = twistSlice[tw * 495 + sl];
  const c = flipSlice[fl * 495 + sl];
  return a > b ? (a > c ? a : c) : (b > c ? b : c);
}
function h2(cp, ep, mp) {
  const a = cpMp[cp * 24 + mp];
  const b = epMp[ep * 24 + mp];
  return a > b ? a : b;
}

function dfs2(depth, maxDepth, cp, ep, mp, prevFace) {
  if (aborted) return;
  if (cp === 0 && ep === 0 && mp === 0) {
    const total = path1.length + path2.length;
    if (total < bestLen) {
      bestLen = total;
      bestMoves = path1.concat(path2);
    }
    return;
  }
  if (depth === maxDepth) return;
  // Deepest phase-2 depth that can still beat the best solution found so far:
  // a longer phase 2 only ties or loses, however the heuristic looks.
  const cap = Math.min(maxDepth, bestLen - 1 - path1.length);
  if (depth >= cap) return;
  if (depth + h2(cp, ep, mp) > cap) return;
  if (++nodes > nodeLimit) { aborted = true; return; }
  for (let s = 0; s < 10; s++) {
    const m = PHASE2[s];
    if (skipMove(m, prevFace)) continue;
    path2.push(m);
    dfs2(depth + 1, maxDepth, cpMove2[cp * 10 + s], epMove2[ep * 10 + s], mpMove2[mp * 10 + s], MOVE_FACE[m]);
    path2.pop();
    if (aborted) return;
  }
}

// Rebuild the phase-2 coordinates at a phase-1 landing by replaying the path
// through the move tables. The U/D-edge permutation is not tracked directly:
// its first six edges come from the two 3-edge coordinates, and the last two
// (DL, DB) follow from parity — a real cube's corner parity equals its edge
// parity, and the middle-edge order is the low part of the slice coordinate.
function landingCoords(path) {
  let tw = initCoords.tw; let fl = initCoords.fl; let fb = initCoords.fb;
  let cp = initCoords.cp; let e3a = initCoords.e3a; let e3b = initCoords.e3b;
  for (const m of path) {
    tw = twistMove[tw * 18 + m];
    fl = flipMove[fl * 18 + m];
    fb = fbMove[fb * 18 + m];
    cp = cpMove[cp * 18 + m];
    e3a = landingCoords.e3aMove[e3a * 18 + m];
    e3b = landingCoords.e3bMove[e3b * 18 + m];
  }
  void tw; void fl;
  const mp = fb % 24;
  const ep = new Array(8).fill(-1);
  for (const [coord, lo] of [[e3a, 0], [e3b, 3]]) {
    const order = permFromIndex(coord % 6, 3);
    const comb = (coord / 6) | 0;
    const pos = new Array(3);
    let r = comb;
    for (let j = 2; j >= 0; j--) {
      let p = j;
      while (choose(p + 1, j + 1) <= r) p++;
      pos[j] = p;
      r -= choose(p, j + 1);
    }
    for (let j = 0; j < 3; j++) ep[pos[j]] = order[j] + lo;
  }
  const rest = [];
  for (let i = 0; i < 8; i++) if (ep[i] < 0) rest.push(i);
  ep[rest[0]] = 6; ep[rest[1]] = 7;
  let parity = 0;
  for (let i = 0; i < 8; i++) for (let j = i + 1; j < 8; j++) if (ep[i] > ep[j]) parity++;
  if ((parity % 2) !== (PARITY_CP[cp] ^ PARITY_MP[mp])) {
    ep[rest[0]] = 7; ep[rest[1]] = 6;
  }
  return { cp, ep: permIndex(ep), mp };
}

function dfs1(depth, maxDepth, tw, fl, fb, prevFace) {
  if (aborted) return;
  if (depth === maxDepth) {
    const sl = (fb / 24) | 0;
    if (tw === 0 && fl === 0 && sl === 0) {
      // In G1. Skip when the last phase-1 move is itself a phase-2 move: the
      // state before it was already in G1, so the shorter prefix covers it.
      if (depth > 0 && PHASE2.includes(path1[depth - 1])) return;
      const { cp, ep, mp } = landingCoords(path1);
      const maxD2 = bestLen - 1 - depth;
      if (maxD2 >= 0 && h2(cp, ep, mp) <= maxD2) {
        path2.length = 0;
        dfs2(0, Math.min(18, maxD2), cp, ep, mp, depth === 0 ? -1 : MOVE_FACE[path1[depth - 1]]);
      }
    }
    return;
  }
  if (depth + h1(tw, fl, (fb / 24) | 0) > maxDepth) return;
  if (++nodes > nodeLimit) { aborted = true; return; }
  for (let m = 0; m < 18; m++) {
    if (skipMove(m, prevFace)) continue;
    path1.push(m);
    dfs1(depth + 1, maxDepth, twistMove[tw * 18 + m], flipMove[fl * 18 + m], fbMove[fb * 18 + m], MOVE_FACE[m]);
    path1.pop();
    if (aborted) return;
  }
}

// Solve one cube (facelet string) in one axis. Returns the move list, or null
// when the node budget ran out before any solution was found.
function solveAxis(cube, budget, maxLen) {
  startCube = cube;
  nodes = 0;
  nodeLimit = budget;
  aborted = false;
  bestMoves = null;
  bestLen = maxLen + 1;
  const tw = twistOf(cube.co);
  const fl = flipOf(cube.eo);
  const fb = frToBrOf(cube.ep);
  initCoords = { tw, fl, fb, cp: cpOf(cube.cp), e3a: edge3Of(cube.ep, 0), e3b: edge3Of(cube.ep, 3) };
  if (tw === 0 && fl === 0 && fb === 0 && initCoords.cp === 0) {
    const ep = permIndex(cube.ep.slice(0, 8));
    const mp = permIndex(cube.ep.slice(8, 12).map((e) => e - 8));
    if (ep === 0 && mp === 0) return [];
  }
  const lb1 = h1(tw, fl, (fb / 24) | 0);
  for (let d1 = lb1; d1 <= 12 && !aborted; d1++) {
    if (d1 >= bestLen) break;
    path1.length = 0;
    dfs1(0, d1, tw, fl, fb, -1);
  }
  return bestMoves;
}

// Solve one cube across all three axes. `budget` is the cube's whole node
// budget; the first axis may use all of it, later axes share what is left
// and only run while they can still beat the best length so far.
function solveCube(facelets, budget, startNodes) {
  const cube = fromFacelets(facelets);
  let best = null;
  let bestLength = 99;
  let spent = 0;
  // Axis 0 (U/D) with the full budget.
  let moves = solveAxis(cube, budget, 22);
  spent += nodes;
  if (moves !== null && verifyOn(cube, moves)) {
    best = moves;
    bestLength = moves.length;
  }
  // Axes 1 and 2 (R/L, F/B) with the remaining budget, only for a shorter win.
  // A cube already at 17 moves is close enough to par (14-16) that another
  // axis is unlikely to pay for its search; spend the nodes where they help.
  for (let a = 1; a <= 2 && bestLength > 17; a++) {
    const left = budget - spent;
    if (left < 200000) break;
    const rot = ROTATIONS[a];
    const rcube = fromFacelets(rotateFacelets(facelets, rot));
    const axisBudget = Math.min(left, 700000);
    moves = solveAxis(rcube, axisBudget, bestLength - 1);
    spent += nodes;
    if (moves === null) continue;
    const mapped = unrotateMoves(moves, rot);
    if (mapped.length < bestLength && verifyOn(cube, mapped)) {
      best = mapped;
      bestLength = mapped.length;
    }
  }
  void startNodes;
  return { moves: best, nodes: spent };
}

// Replay moves on a cube; true when they solve it.
function verifyOn(cube, moves) {
  const c = { cp: cube.cp.slice(), co: cube.co.slice(), ep: cube.ep.slice(), eo: cube.eo.slice() };
  for (const m of moves) applyMove(c, m);
  return isSolvedCubie(c);
}

// ---------------------------------------------------------------- main
// Work budget: node counts, never the wall clock, so two runs agree exactly.
// The whole set shares one global node budget, with a per-cube cap and a
// per-cube floor: no single cube can eat the run, and every cube is
// guaranteed enough nodes to find its first solution.
const GLOBAL_NODE_BUDGET = 18000000;
const PER_CUBE_CAP = 3000000;
const PER_CUBE_FLOOR = 500000;

const I = process.env.MAKEFUN_INPUT_DIR ?? '/input';
const O = process.env.MAKEFUN_OUTPUT_DIR ?? '/output';

const e3 = buildMoveTables();
landingCoords.e3aMove = e3.e3aMove;
landingCoords.e3bMove = e3.e3bMove;
buildPruningTables(e3);

const ids = readdirSync(I).sort();
let totalNodesUsed = 0;
for (let i = 0; i < ids.length; i++) {
  const id = ids[i];
  const facelets = readFileSync(join(I, id, 'cube.txt'), 'utf8').trim();
  const remaining = ids.length - i - 1;
  let budget = Math.min(PER_CUBE_CAP, GLOBAL_NODE_BUDGET - totalNodesUsed - PER_CUBE_FLOOR * remaining);
  if (budget < PER_CUBE_FLOOR) budget = PER_CUBE_FLOOR;
  const { moves, nodes: spent } = solveCube(facelets, budget, totalNodesUsed);
  totalNodesUsed += spent;
  if (moves === null) {
    // Safety net, should never trigger: two-phase always finds a solution
    // of at most 22 moves, and the first one comes fast. Retry longer.
    const retry = solveCube(facelets, PER_CUBE_FLOOR * 2, totalNodesUsed);
    totalNodesUsed += retry.nodes;
    mkdirSync(join(O, id), { recursive: true });
    writeFileSync(join(O, id, 'solution.txt'), retry.moves === null ? '\n' : retry.moves.map((m) => MOVE_NAME[m]).join(' ') + '\n');
  } else {
    mkdirSync(join(O, id), { recursive: true });
    writeFileSync(join(O, id, 'solution.txt'), moves.map((m) => MOVE_NAME[m]).join(' ') + '\n');
  }
}

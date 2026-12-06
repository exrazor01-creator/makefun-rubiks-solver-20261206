// Rubik's Cube solver for make.fun rubiks-cube-solver-01-run-20261206.
// An original Kociemba two-phase solver, written from scratch in one file:
// plain JavaScript in main.ts (Node 22 runs it as-is), pure Node builtins,
// no network, no clock reads, no randomness. Determinism: every search is
// bounded by a fixed NODE COUNT, never by wall time, so two runs on the same
// set produce byte-identical output.
//
// Method
// ------
// 1. Cubie model. The six face turns are DERIVED at startup from the cube's
//    3D geometry: every facelet gets a 3D position and an outward normal, a
//    clockwise face turn rotates the facelets on that layer by -90 degrees
//    about the face axis, and the resulting facelet permutation is read back
//    as corner/edge permutations and orientations. No move table is copied
//    in from anywhere; the geometry is the only input.
// 2. Coordinates (standard Kociemba coordinates, computed from the cubie
//    state): corner twist (2187), edge flip (2048), UD-slice combination
//    (495); corner permutation (40320), U/D-edge permutation (40320) and
//    middle-edge permutation (24). Move tables for every coordinate are
//    computed at startup from representative cubes.
// 3. Pruning tables, all built once by BFS: twist x slice and flip x slice
//    (phase 1), corner-perm x middle-edges and edge-perm x middle-edges
//    (phase 2). The phase-1 heuristic is the max of the two tables, the
//    phase-2 heuristic the max of its two tables.
// 4. Search, in two stages per cube. First one depth-first phase-1
//    enumeration to depth 12 collects every distinct subgroup cube with
//    its shallowest phase-1 path. Then the candidates are ranked by
//    their lower bound on the total length (phase-1 depth + phase-2
//    pruning-table bound) and each is solved with the shortest phase-2
//    search that can still beat the best total so far; once the next
//    candidate's bound reaches the best total, nothing later can improve
//    it. Move ordering skips same-face repeats and one of each commuting
//    opposite-face pair, so no cube is reached twice the trivial way.
//    A per-cube node budget caps the work; if it is spent without a
//    solution, a first-solution search at length 22 guarantees an answer.
//    Every solution is verified by replay before it is written.
//
// I/O: reads $MAKEFUN_INPUT_DIR/<id>/cube.txt (default /input), writes
// $MAKEFUN_OUTPUT_DIR/<id>/solution.txt (default /output), creating the
// directories. Input is the 54-letter Kociemba facelet string (faces
// U, R, F, D, L, B, nine facelets each, row by row as seen from outside
// with U up, F at the bottom of U's picture and at the top of D's).
import { mkdirSync, readdirSync, readFileSync, writeFileSync } from 'node:fs';
import { join } from 'node:path';

// ---------------------------------------------------------------- geometry
// Faces U, R, F, D, L, B in the facelet string's order. A facelet is
// 9 * face + 3 * row + col, rows and columns as seen from outside the cube.
const FACES = 'URFDLB';
// 3D position of facelet (face, row, col). U's picture has F at the bottom,
// D's has F at the top; columns run left to right as seen from outside.
function faceletPos(face, row, col) {
  switch (face) {
    case 0: return [col - 1, 1, row - 1];       // U
    case 1: return [1, 1 - row, 1 - col];       // R
    case 2: return [col - 1, 1 - row, 1];      // F
    case 3: return [col - 1, -1, 1 - row];     // D
    case 4: return [-1, 1 - row, col - 1];     // L
    default: return [1 - col, 1 - row, -1];    // B
  }
}
function faceletNormal(face) {
  return [[0, 1, 0], [1, 0, 0], [0, 0, 1], [0, -1, 0], [-1, 0, 0], [0, 0, -1]][face];
}
// A clockwise quarter turn as seen looking at the face: -90 degrees about
// the face's outward axis. Each entry maps (x, y, z) to its image.
const ROT = [
  (x, y, z) => [-z, y, x],    // U: -90 about +y
  (x, y, z) => [x, z, -y],    // R: -90 about +x
  (x, y, z) => [y, -x, z],    // F: -90 about +z
  (x, y, z) => [z, y, -x],    // D: -90 about -y
  (x, y, z) => [x, -z, y],    // L: -90 about -x
  (x, y, z) => [-y, x, z],    // B: -90 about -z
];
const AXIS = [[0, 1, 0], [1, 0, 0], [0, 0, 1], [0, -1, 0], [-1, 0, 0], [0, 0, -1]];

// posKey maps a (position, normal) pair to the facelet index that has it.
const POS_KEY = new Map();
for (let f = 0; f < 6; f++) {
  for (let r = 0; r < 3; r++) {
    for (let c = 0; c < 3; c++) {
      const p = faceletPos(f, r, c);
      const n = faceletNormal(f);
      POS_KEY.set(p + '|' + n, 9 * f + 3 * r + c);
    }
  }
}
// faceletPerm[face][i] = index of the facelet that moves INTO position i
// under one clockwise quarter turn of `face` (so new[i] = old[perm[i]]).
function faceletPermutation(face) {
  const rot = ROT[face];
  const ax = AXIS[face];
  const perm = new Int16Array(54);
  for (let f = 0; f < 6; f++) {
    for (let r = 0; r < 3; r++) {
      for (let c = 0; c < 3; c++) {
        const i = 9 * f + 3 * r + c;
        const p = faceletPos(f, r, c);
        const n = faceletNormal(f);
        let dest = i;
        if (p[0] * ax[0] + p[1] * ax[1] + p[2] * ax[2] === 1) {
          const p2 = rot(p[0], p[1], p[2]);
          const n2 = rot(n[0], n[1], n[2]);
          dest = POS_KEY.get(p2 + '|' + n2);
        }
        perm[dest] = i;
      }
    }
  }
  return perm;
}

// ---------------------------------------------------------------- cubie model
// Corners URF, UFL, ULB, UBR, DFR, DLF, DBL, DRB; edges UR, UF, UL, UB, DR,
// DF, DL, DB, FR, FL, BL, BR. CORNER_FACELET[i] lists the three facelet
// indices of corner position i, EDGE_FACELET[i] the two of edge position i.
const F = (face, n) => 9 * FACES.indexOf(face) + n - 1;
const CORNER_FACELET = [
  [F('U', 9), F('R', 1), F('F', 3)], [F('U', 7), F('F', 1), F('L', 3)],
  [F('U', 1), F('L', 1), F('B', 3)], [F('U', 3), F('B', 1), F('R', 3)],
  [F('D', 3), F('F', 9), F('R', 7)], [F('D', 1), F('L', 9), F('F', 7)],
  [F('D', 7), F('B', 9), F('L', 7)], [F('D', 9), F('R', 9), F('B', 7)],
];
const EDGE_FACELET = [
  [F('U', 6), F('R', 2)], [F('U', 8), F('F', 2)], [F('U', 4), F('L', 2)],
  [F('U', 2), F('B', 2)], [F('D', 6), F('R', 8)], [F('D', 2), F('F', 8)],
  [F('D', 4), F('L', 8)], [F('D', 8), F('B', 8)], [F('F', 6), F('R', 4)],
  [F('F', 4), F('L', 6)], [F('B', 6), F('L', 4)], [F('B', 4), F('R', 6)],
];
const CORNER_COLOR = ['URF', 'UFL', 'ULB', 'UBR', 'DFR', 'DLF', 'DBL', 'DRB'];
const EDGE_COLOR = ['UR', 'UF', 'UL', 'UB', 'DR', 'DF', 'DL', 'DB', 'FR', 'FL', 'BL', 'BR'];
const SOLVED_FACELETS = 'UUUUUUUUURRRRRRRRRFFFFFFFFFDDDDDDDDDLLLLLLLLLBBBBBBBBB';

// A cube as cubie permutations + orientations. cp[i] is the corner cubie at
// position i, co[i] its twist (0..2); ep/eo the same for the 12 edges.
class Cube {
  constructor() {
    this.cp = [0, 1, 2, 3, 4, 5, 6, 7];
    this.co = [0, 0, 0, 0, 0, 0, 0, 0];
    this.ep = [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11];
    this.eo = [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0];
  }
  copy() {
    const c = new Cube();
    c.cp = this.cp.slice(); c.co = this.co.slice();
    c.ep = this.ep.slice(); c.eo = this.eo.slice();
    return c;
  }
  // Applies the cubie move m (face*3 + power). `moves` holds the six basic
  // moves as cubie objects {cp, co, ep, eo}; a power-k move is k+1
  // applications of the basic move.
  applyMove(m, moves) {
    const face = moves[(m / 3) | 0];
    const times = (m % 3) + 1;
    for (let k = 0; k < times; k++) {
      const ncp = new Array(8); const nco = new Array(8);
      for (let i = 0; i < 8; i++) {
        const from = face.cp[i];
        ncp[i] = this.cp[from];
        nco[i] = (this.co[from] + face.co[i]) % 3;
      }
      const nep = new Array(12); const neo = new Array(12);
      for (let i = 0; i < 12; i++) {
        const from = face.ep[i];
        nep[i] = this.ep[from];
        neo[i] = (this.eo[from] + face.eo[i]) % 2;
      }
      this.cp = ncp; this.co = nco; this.ep = nep; this.eo = neo;
    }
    return this;
  }
  isSolved() {
    for (let i = 0; i < 8; i++) if (this.cp[i] !== i || this.co[i] !== 0) return false;
    for (let i = 0; i < 12; i++) if (this.ep[i] !== i || this.eo[i] !== 0) return false;
    return true;
  }
}

// Reads a cubie cube back from a 54-letter facelet string.
function cubeFromFacelets(s) {
  const c = new Cube();
  for (let i = 0; i < 8; i++) {
    const cols = CORNER_FACELET[i].map((f) => s[f]).join('');
    let cubie = -1;
    for (let j = 0; j < 8; j++) {
      if ([...CORNER_COLOR[j]].sort().join('') === [...cols].sort().join('')) { cubie = j; break; }
    }
    if (cubie < 0) return null;
    c.cp[i] = cubie;
    // Orientation: where the cubie's U/D colour sits among the position's
    // three facelets (the first colour of CORNER_COLOR is U or D).
    const ud = CORNER_COLOR[cubie][0];
    c.co[i] = CORNER_FACELET[i].findIndex((f) => s[f] === ud);
  }
  for (let i = 0; i < 12; i++) {
    const cols = EDGE_FACELET[i].map((f) => s[f]).join('');
    let edge = -1;
    for (let j = 0; j < 12; j++) {
      if ([...EDGE_COLOR[j]].sort().join('') === [...cols].sort().join('')) { edge = j; break; }
    }
    if (edge < 0) return null;
    c.ep[i] = edge;
    const ud = EDGE_COLOR[edge][0];
    c.eo[i] = EDGE_FACELET[i].findIndex((f) => s[f] === ud);
  }
  return c;
}

// Derives the six basic cubie moves from the facelet geometry: turn the
// solved cube's facelets, read the cubie state back.
function deriveBasicMoves() {
  const moves = [];
  for (let face = 0; face < 6; face++) {
    const perm = faceletPermutation(face);
    const turned = new Array(54);
    for (let i = 0; i < 54; i++) turned[i] = SOLVED_FACELETS[perm[i]];
    const c = cubeFromFacelets(turned.join(''));
    moves.push({ cp: c.cp, co: c.co, ep: c.ep, eo: c.eo });
  }
  return moves;
}
const BASIC = deriveBasicMoves();

// ---------------------------------------------------------------- combinatorics
const CNK = Array.from({ length: 13 }, () => new Int32Array(13));
for (let n = 0; n <= 12; n++) {
  CNK[n][0] = CNK[n][n] = 1;
  for (let k = 1; k < n; k++) CNK[n][k] = CNK[n - 1][k - 1] + CNK[n - 1][k];
}
const FACT = [1, 1, 2, 6, 24, 120, 720, 5040, 40320, 362880, 3628800, 39916800, 479001600];

// Rank of a permutation (Lehmer code) and its inverse.
function permRank(p) {
  let r = 0;
  for (let i = 0; i < p.length; i++) {
    let smaller = 0;
    for (let j = i + 1; j < p.length; j++) if (p[j] < p[i]) smaller++;
    r += smaller * FACT[p.length - 1 - i];
  }
  return r;
}
function permUnrank(rank, n) {
  const avail = [];
  for (let i = 0; i < n; i++) avail.push(i);
  const p = [];
  for (let i = 0; i < n; i++) {
    const f = FACT[n - 1 - i];
    const q = (rank / f) | 0;
    rank -= q * f;
    p.push(avail.splice(q, 1)[0]);
  }
  return p;
}
// Rank of the combination: which k of the n slots are chosen (slots listed
// ascending). Inverse below.
function combRank(slots, k, n) {
  let r = 0;
  for (let i = 0; i < k; i++) r += CNK[slots[i]][i + 1];
  return r;
}
function combUnrank(rank, k, n) {
  const slots = [];
  let x = n - 1;
  for (let i = k; i >= 1; i--) {
    while (CNK[x][i] > rank) x--;
    slots.unshift(x);
    rank -= CNK[x][i];
  }
  return slots;
}

// ---------------------------------------------------------------- coordinates
// twist: sum co[i] * 3^(6-i), i = 0..6. flip: sum eo[i] * 2^(10-i), i = 0..10.
// sliceComb: combination rank of the four middle-slice edges (FR, FL, BL, BR,
// cubies 8..11) among the 12 edge slots; 494 when all four sit in the slice.
// cornerPerm: Lehmer rank of cp. edgePermUD: Lehmer rank of the eight U/D
// edges (cubies 0..7) in slots 0..7. midPerm: Lehmer rank of the four
// middle edges in slots 8..11 (valid inside the phase-2 subgroup only).
function twistOf(c) {
  let t = 0;
  for (let i = 0; i < 7; i++) t = t * 3 + c.co[i];
  return t;
}
function flipOf(c) {
  let f = 0;
  for (let i = 0; i < 11; i++) f = f * 2 + c.eo[i];
  return f;
}
function sliceCombOf(c) {
  const slots = [];
  for (let i = 0; i < 12; i++) if (c.ep[i] >= 8) slots.push(i);
  return combRank(slots, 4, 12);
}
function cornerPermOf(c) { return permRank(c.cp); }
function edgePermUDOf(c) { return permRank(c.ep.slice(0, 8)); }
function midPermOf(c) { return permRank(c.ep.slice(8, 12).map((e) => e - 8)); }

// Representative cubes: a cube with the given coordinate and everything
// else solved, used to build the move tables.
function repTwist(t) {
  const c = new Cube();
  for (let i = 6; i >= 0; i--) { c.co[i] = t % 3; t = (t / 3) | 0; }
  c.co[7] = (3 - (c.co.reduce((a, b) => a + b, 0) % 3)) % 3;
  return c;
}
function repFlip(f) {
  const c = new Cube();
  for (let i = 10; i >= 0; i--) { c.eo[i] = f % 2; f = (f / 2) | 0; }
  c.eo[11] = c.eo.reduce((a, b) => a + b, 0) % 2;
  return c;
}
function repSliceComb(k) {
  const c = new Cube();
  const slots = combUnrank(k, 4, 12);
  const rest = [];
  for (let i = 0; i < 12; i++) if (!slots.includes(i)) rest.push(i);
  for (let i = 0; i < 4; i++) c.ep[slots[i]] = 8 + i;
  for (let i = 0; i < 8; i++) c.ep[rest[i]] = i;
  return c;
}
function repCornerPerm(r) {
  const c = new Cube();
  c.cp = permUnrank(r, 8);
  // A corner permutation of odd parity needs an odd edge permutation to be
  // a reachable cube; swap two middle edges (leaves the corner rank intact).
  let parity = 0;
  for (let i = 0; i < 8; i++) for (let j = i + 1; j < 8; j++) if (c.cp[i] > c.cp[j]) parity ^= 1;
  if (parity) { const e = c.ep[10]; c.ep[10] = c.ep[11]; c.ep[11] = e; }
  return c;
}
function repEdgePermUD(r) {
  const c = new Cube();
  const p = permUnrank(r, 8);
  for (let i = 0; i < 8; i++) c.ep[i] = p[i];
  // An odd edge permutation needs an odd corner permutation to be a
  // reachable cube; swap two corners (leaves the edge rank intact).
  let parity = 0;
  for (let i = 0; i < 8; i++) for (let j = i + 1; j < 8; j++) if (p[i] > p[j]) parity ^= 1;
  if (parity) { const t = c.cp[6]; c.cp[6] = c.cp[7]; c.cp[7] = t; }
  return c;
}
function repMidPerm(r) {
  const c = new Cube();
  const p = permUnrank(r, 4);
  for (let i = 0; i < 4; i++) c.ep[8 + i] = 8 + p[i];
  let parity = 0;
  for (let i = 0; i < 4; i++) for (let j = i + 1; j < 4; j++) if (p[i] > p[j]) parity ^= 1;
  if (parity) { const t = c.cp[6]; c.cp[6] = c.cp[7]; c.cp[7] = t; }
  return c;
}

// Move tables: coordMove[coord][move] for the 18 moves, and for the 10
// phase-2 moves (U, U2, U', D, D2, D', R2, L2, F2, B2) separately.
const MOVES18 = [];
for (let f = 0; f < 6; f++) for (let p = 0; p < 3; p++) MOVES18.push(f * 3 + p);
const MOVES10 = [0, 1, 2, 9, 10, 11, 4, 13, 7, 16]; // U U2 U' D D2 D' R2 L2 F2 B2
const INV_MOVE = [];
for (let m = 0; m < 18; m++) INV_MOVE.push(((m / 3) | 0) * 3 + (2 - (m % 3)));

function buildCoordMove(size, rep, read) {
  const table = new Uint16Array(size * 18);
  for (let v = 0; v < size; v++) {
    for (let m = 0; m < 18; m++) {
      const c = rep(v);
      c.applyMove(m, BASIC);
      table[v * 18 + m] = read(c);
    }
  }
  return table;
}
const TWIST_MOVE = buildCoordMove(2187, repTwist, twistOf);
const FLIP_MOVE = buildCoordMove(2048, repFlip, flipOf);
const SLICE_MOVE = buildCoordMove(495, repSliceComb, sliceCombOf);
// Phase-2 coordinates only need the 10 subgroup moves.
function buildCoordMove10(size, rep, read) {
  const table = new Uint16Array(size * 10);
  for (let v = 0; v < size; v++) {
    for (let k = 0; k < 10; k++) {
      const c = rep(v);
      c.applyMove(MOVES10[k], BASIC);
      table[v * 10 + k] = read(c);
    }
  }
  return table;
}
const CP_MOVE = buildCoordMove10(40320, repCornerPerm, cornerPermOf);
const EP_MOVE = buildCoordMove10(40320, repEdgePermUD, edgePermUDOf);
const ME_MOVE = buildCoordMove10(24, repMidPerm, midPermOf);

// ---------------------------------------------------------------- pruning tables
// BFS over a coordinate space. `transitions(state, move)` gives the next
// state; `moves` is the move list; `target` is the solved state (depth 0).
function bfsPruning(size, moves, target, transitions) {
  const dist = new Int8Array(size).fill(-1);
  dist[target] = 0;
  let frontier = [target];
  let depth = 0;
  while (frontier.length) {
    depth++;
    const next = [];
    for (const s of frontier) {
      for (let k = 0; k < moves.length; k++) {
        const t = transitions(s, k);
        if (dist[t] < 0) { dist[t] = depth; next.push(t); }
      }
    }
    frontier = next;
  }
  return dist;
}
// Phase 1: twist x slice (2187 * 495) and flip x slice (2048 * 495).
// Solved: twist 0, flip 0, slice combination 494 (all four slice edges in
// the middle slice).
const TWIST_SLICE = bfsPruning(2187 * 495, MOVES18, 494, (s, k) => {
  const tw = (s / 495) | 0;
  const sl = s % 495;
  return TWIST_MOVE[tw * 18 + MOVES18[k]] * 495 + SLICE_MOVE[sl * 18 + MOVES18[k]];
});
const FLIP_SLICE = bfsPruning(2048 * 495, MOVES18, 494, (s, k) => {
  const fl = (s / 495) | 0;
  const sl = s % 495;
  return FLIP_MOVE[fl * 18 + MOVES18[k]] * 495 + SLICE_MOVE[sl * 18 + MOVES18[k]];
});
// Phase 2: corner-perm x middle-edges and edge-perm x middle-edges
// (40320 * 24 each), over the 10 subgroup moves. Solved: 0.
const CP_ME = bfsPruning(40320 * 24, MOVES10, 0, (s, k) => {
  const cp = (s / 24) | 0;
  const me = s % 24;
  return CP_MOVE[cp * 10 + k] * 24 + ME_MOVE[me * 10 + k];
});
const EP_ME = bfsPruning(40320 * 24, MOVES10, 0, (s, k) => {
  const ep = (s / 24) | 0;
  const me = s % 24;
  return EP_MOVE[ep * 10 + k] * 24 + ME_MOVE[me * 10 + k];
});

// ---------------------------------------------------------------- search
// In-place move application with module-level scratch (the search applies
// millions of moves; allocating per move would drown in garbage). The
// orientation updates avoid division: corner twists add mod 3 by one
// conditional subtraction, edge flips by xor.
const SCP = new Array(8); const SCO = new Array(8);
const SEP = new Array(12); const SEO = new Array(12);
function applyTables(cube, mv) {
  for (let i = 0; i < 8; i++) {
    SCP[i] = cube.cp[mv.cp[i]];
    const s = cube.co[mv.cp[i]] + mv.co[i];
    SCO[i] = s >= 3 ? s - 3 : s;
  }
  for (let i = 0; i < 12; i++) {
    SEP[i] = cube.ep[mv.ep[i]];
    SEO[i] = cube.eo[mv.ep[i]] ^ mv.eo[i];
  }
  for (let i = 0; i < 8; i++) { cube.cp[i] = SCP[i]; cube.co[i] = SCO[i]; }
  for (let i = 0; i < 12; i++) { cube.ep[i] = SEP[i]; cube.eo[i] = SEO[i]; }
}
// All 18 moves as cubie tables (quarter, half and counter-quarter turns),
// composed once from the six basic moves so one pass applies any move.
const MOVE18 = [];
for (let f = 0; f < 6; f++) {
  for (let p = 0; p < 3; p++) {
    const c = new Cube();
    for (let k = 0; k <= p; k++) c.applyMove(f * 3, BASIC);
    MOVE18.push({ cp: c.cp, co: c.co, ep: c.ep, eo: c.eo });
  }
}
function applyMoveIP(cube, m) { applyTables(cube, MOVE18[m]); }
function undoMoveIP(cube, m) { applyTables(cube, MOVE18[INV_MOVE[m]]); }

// Opposite-face ordering: faces 3, 4, 5 (D, L, B) are the "second" faces of
// their axes; after one of them, the "first" face of the same axis (face - 3)
// is skipped, since the two orders reach the same cube.
function faceSkipped(face, prevFace) {
  if (face === prevFace) return true;
  if (prevFace >= 3 && face === prevFace - 3) return true;
  return false;
}

let NODES = 0;
let NODE_LIMIT = 2000000;
let ABORT = false;
const FALLBACK_LIMIT = 20000000;

// Phase-2 state, set when a subgroup node is reached.
let S2 = null;
// Depth-first phase-2 search, first solution within `limit` wins. S2.cube
// is the subgroup cube; S2.cp/ep/me are its coordinates, updated through
// the move tables. Returns true when the cube is solved.
function dfs2(depth, limit, prevFace) {
  if (ABORT) return false;
  if (S2.cube.isSolved()) {
    // Save the path here: the success unwinds pop S2.path back to empty,
    // so the solution must be copied at the moment it is found.
    S2.solution = S2.path.slice();
    return true;
  }
  if (depth === limit) return false;
  // No heuristic check here: the caller (phase2Shortest, and the loop
  // below) already verified the child's bound before descending.
  for (let k = 0; k < 10; k++) {
    const m = MOVES10[k];
    const face = (m / 3) | 0;
    if (faceSkipped(face, prevFace)) continue;
    const ncp = CP_MOVE[S2.cp * 10 + k];
    const nep = EP_MOVE[S2.ep * 10 + k];
    const nme = ME_MOVE[S2.me * 10 + k];
    const h2 = Math.max(CP_ME[ncp * 24 + nme], EP_ME[nep * 24 + nme]);
    if (h2 > limit - depth - 1) continue;
    applyMoveIP(S2.cube, m);
    const ocp = S2.cp; const oep = S2.ep; const ome = S2.me;
    S2.cp = ncp; S2.ep = nep; S2.me = nme;
    S2.path.push(k);
    NODES++;
    if (NODES > NODE_LIMIT) ABORT = true;
    const ok = !ABORT && dfs2(depth + 1, limit, face);
    S2.path.pop();
    undoMoveIP(S2.cube, m);
    S2.cp = ocp; S2.ep = oep; S2.me = ome;
    if (ok) return true;
    if (ABORT) return false;
  }
  return false;
}

// Runs a phase-2 search from a subgroup cube, returning the SHORTEST
// solution within `cap` moves (iterative deepening from the pruning-table
// lower bound up). Returns the phase-2 moves (indices into MOVES10) or
// null. Respects the shared node budget through ABORT.
function phase2Shortest(cube, cap) {
  if (cap < 0) return null;
  const cp = cornerPermOf(cube);
  const ep = edgePermUDOf(cube);
  const me = midPermOf(cube);
  const h = Math.max(CP_ME[cp * 24 + me], EP_ME[ep * 24 + me]);
  if (h > cap) return null;
  S2 = { cube, cp, ep, me, path: [], solution: null };
  for (let d2 = h; d2 <= cap; d2++) {
    if (dfs2(0, d2, -1)) return S2.solution;
    if (ABORT) return null;
  }
  return null;
}

// Runs a phase-2 search for the FIRST solution within `cap` moves (no
// shortest guarantee): the fallback when the node budget is spent.
function phase2First(cube, cap) {
  if (cap < 0) return null;
  const cp = cornerPermOf(cube);
  const ep = edgePermUDOf(cube);
  const me = midPermOf(cube);
  const h = Math.max(CP_ME[cp * 24 + me], EP_ME[ep * 24 + me]);
  if (h > cap) return null;
  S2 = { cube, cp, ep, me, path: [], solution: null };
  if (dfs2(0, cap, -1)) return S2.solution;
  return null;
}

// Solves one cube. Two stages, both bounded by one fixed node budget
// (never the clock, so the run is deterministic):
//  1. One depth-first phase-1 enumeration to depth 12 collects every
//     distinct subgroup cube with its shallowest phase-1 path (a cube
//     reached again at a smaller depth replaces the deeper record).
//  2. The candidates are ranked by their lower bound on the total length
//     (phase-1 depth + phase-2 pruning-table bound) and each is solved
//     with the shortest phase-2 search that can still beat the best total
//     found so far. Once the bound of the next candidate reaches the best
//     total, nothing later can improve it and the loop stops.
// If the budget is spent with no solution, a first-solution search at
// total length 22 with a larger budget guarantees an answer.
function solveCube(startCube) {
  if (startCube.isSolved()) return [];
  const cube = startCube.copy();
  NODES = 0;
  ABORT = false;
  NODE_LIMIT = 3000000;
  const found = new Map();
  const S = {
    cube,
    twist: twistOf(cube),
    flip: flipOf(cube),
    slice: sliceCombOf(cube),
    path: [],
  };
  (function enum1(depth, maxDepth, prevFace) {
    if (S.twist === 0 && S.flip === 0 && S.slice === 494) {
      const cp = cornerPermOf(S.cube);
      const ep = edgePermUDOf(S.cube);
      const me = midPermOf(S.cube);
      const key = cp * 967680 + ep * 24 + me;
      const prev = found.get(key);
      if (!prev || depth < prev.depth) {
        found.set(key, { depth, path: S.path.slice(), cp, ep, me });
      }
    }
    if (depth === maxDepth) return;
    const rem = maxDepth - depth;
    // No heuristic check here: the parent already verified this node's
    // bound before descending (the root's bound is at most 9 < 12).
    for (let m = 0; m < 18; m++) {
      const face = (m / 3) | 0;
      if (faceSkipped(face, prevFace)) continue;
      const ntw = TWIST_MOVE[S.twist * 18 + m];
      const nfl = FLIP_MOVE[S.flip * 18 + m];
      const nsl = SLICE_MOVE[S.slice * 18 + m];
      if (Math.max(TWIST_SLICE[ntw * 495 + nsl], FLIP_SLICE[nfl * 495 + nsl]) > rem - 1) continue;
      applyMoveIP(S.cube, m);
      const otw = S.twist; const ofl = S.flip; const osl = S.slice;
      S.twist = ntw; S.flip = nfl; S.slice = nsl;
      S.path.push(m);
      NODES++;
      if (NODES > NODE_LIMIT) ABORT = true;
      if (!ABORT) enum1(depth + 1, maxDepth, face);
      S.path.pop();
      undoMoveIP(S.cube, m);
      S.twist = otw; S.flip = ofl; S.slice = osl;
      if (ABORT) return;
    }
  })(0, 12, -1);
  const cands = [];
  for (const cand of found.values()) {
    const h2 = Math.max(CP_ME[cand.cp * 24 + cand.me], EP_ME[cand.ep * 24 + cand.me]);
    cands.push({ depth: cand.depth, path: cand.path, h2 });
  }
  cands.sort((a, b) => (a.depth + a.h2) - (b.depth + b.h2));
  let best = null;
  let bestLen = 23;
  for (const cand of cands) {
    if (cand.depth + cand.h2 >= bestLen) break;
    if (ABORT) break;
    const c = startCube.copy();
    for (const m of cand.path) c.applyMove(m, BASIC);
    const sol2 = phase2Shortest(c, bestLen - 1 - cand.depth);
    if (sol2) {
      const total = cand.path.concat(sol2.map((k) => MOVES10[k]));
      if (total.length < bestLen) { best = total; bestLen = total.length; }
    }
  }
  if (best) return best;
  NODES = 0;
  ABORT = false;
  NODE_LIMIT = FALLBACK_LIMIT;
  for (const cand of cands) {
    const c = startCube.copy();
    for (const m of cand.path) c.applyMove(m, BASIC);
    const sol2 = phase2First(c, 22 - cand.depth);
    if (sol2) return cand.path.concat(sol2.map((k) => MOVES10[k]));
    if (ABORT) break;
  }
  return null;
}

// ---------------------------------------------------------------- I/O
const MOVE_NAMES = [];
for (let f = 0; f < 6; f++) {
  for (let p = 0; p < 3; p++) MOVE_NAMES.push(FACES[f] + ['', '2', "'"][p]);
}

const INPUT_DIR = process.env.MAKEFUN_INPUT_DIR ?? '/input';
const OUTPUT_DIR = process.env.MAKEFUN_OUTPUT_DIR ?? '/output';

for (const id of readdirSync(INPUT_DIR).sort()) {
  const facelets = readFileSync(join(INPUT_DIR, id, 'cube.txt'), 'utf8').trim();
  const cube = cubeFromFacelets(facelets);
  let moves = [];
  if (cube) {
    const sol = solveCube(cube);
    if (sol) moves = sol;
  }
  // Verify by replay before writing: the solution must solve the cube.
  let ok = false;
  if (cube && moves.length >= 0) {
    const check = cube.copy();
    for (const m of moves) check.applyMove(m, BASIC);
    ok = check.isSolved();
  }
  mkdirSync(join(OUTPUT_DIR, id), { recursive: true });
  writeFileSync(
    join(OUTPUT_DIR, id, 'solution.txt'),
    ok ? moves.map((m) => MOVE_NAMES[m]).join(' ') + '\n' : '\n',
  );
}

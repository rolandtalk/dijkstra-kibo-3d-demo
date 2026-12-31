// Real 3D Voxel-Grid Dijkstra Shortest-Path Solver for Kibo-RPC SafeArea (KIZ)
// with Keep-Out-Zone (KOZ) obstacle avoidance.
// Inspired by https://github.com/hamidurrk/Kibo-RPC-Python

export const KOZ_OBSTACLES = [
  {
    id: 'KOZ-1',
    label: 'KOZ-1 (Rack Float)',
    min: [2.15, -0.42, 0.25],
    max: [2.75,  0.35, 1.32],
  },
  {
    id: 'KOZ-2',
    label: 'KOZ-2 (Airlock Gear)',
    min: [4.55, -0.58, 0.35],
    max: [5.20,  0.22, 1.38],
  },
  {
    id: 'KOZ-3',
    label: 'KOZ-3 (Cargo Bag)',
    min: [3.35,  0.05, 0.05],
    max: [3.95,  0.72, 0.88],
  },
];

// 26-connected 3D neighbor offsets
const NEIGHBORS = [];
for (let dx = -1; dx <= 1; dx++) {
  for (let dy = -1; dy <= 1; dy++) {
    for (let dz = -1; dz <= 1; dz++) {
      if (dx === 0 && dy === 0 && dz === 0) continue;
      NEIGHBORS.push([dx, dy, dz, Math.hypot(dx, dy, dz)]);
    }
  }
}

class MinHeap {
  constructor() { this.a = []; }
  push(node) {
    const a = this.a;
    a.push(node);
    let i = a.length - 1;
    while (i > 0) {
      const p = (i - 1) >> 1;
      if (a[p].d <= a[i].d) break;
      [a[p], a[i]] = [a[i], a[p]];
      i = p;
    }
  }
  pop() {
    const a = this.a;
    if (a.length === 0) return null;
    const top = a[0];
    const last = a.pop();
    if (a.length > 0) {
      a[0] = last;
      let i = 0;
      const n = a.length;
      while (true) {
        let l = (i << 1) + 1;
        let r = l + 1;
        let m = i;
        if (l < n && a[l].d < a[m].d) m = l;
        if (r < n && a[r].d < a[m].d) m = r;
        if (m === i) break;
        [a[m], a[i]] = [a[i], a[m]];
        i = m;
      }
    }
    return top;
  }
  get size() { return this.a.length; }
}

function insideBox(x, y, z, b, pad = 0) {
  return (
    x >= b.min[0] - pad && x <= b.max[0] + pad &&
    y >= b.min[1] - pad && y <= b.max[1] + pad &&
    z >= b.min[2] - pad && z <= b.max[2] + pad
  );
}

/**
 * Compute shortest path between start [x,y,z] and goal [x,y,z] using 3D Dijkstra.
 * Returns { points: number[][], distance: number, explored: number }
 */
export function runDijkstra3D(start, goal, kiz, obstacles = [], step = 0.25, pad = 0.08) {
  const minX = kiz.min[0];
  const minY = kiz.min[1];
  const minZ = kiz.min[2];
  const nx = Math.max(2, Math.floor((kiz.max[0] - minX) / step) + 1);
  const ny = Math.max(2, Math.floor((kiz.max[1] - minY) / step) + 1);
  const nz = Math.max(2, Math.floor((kiz.max[2] - minZ) / step) + 1);
  const total = nx * ny * nz;

  const idx = (ix, iy, iz) => ix + nx * (iy + ny * iz);
  const toWorld = (ix, iy, iz) => [
    minX + ix * step,
    minY + iy * step,
    minZ + iz * step,
  ];
  const toGrid = (p) => [
    Math.max(0, Math.min(nx - 1, Math.round((p[0] - minX) / step))),
    Math.max(0, Math.min(ny - 1, Math.round((p[1] - minY) / step))),
    Math.max(0, Math.min(nz - 1, Math.round((p[2] - minZ) / step))),
  ];

  // Mark blocked voxels inside Keep-Out-Zones (KOZ)
  const blocked = new Uint8Array(total);
  if (obstacles.length > 0) {
    for (let iz = 0; iz < nz; iz++) {
      for (let iy = 0; iy < ny; iy++) {
        for (let ix = 0; ix < nx; ix++) {
          const [wx, wy, wz] = toWorld(ix, iy, iz);
          for (const b of obstacles) {
            if (insideBox(wx, wy, wz, b, pad)) {
              blocked[idx(ix, iy, iz)] = 1;
              break;
            }
          }
        }
      }
    }
  }

  const s = toGrid(start);
  const g = toGrid(goal);
  const sIdx = idx(s[0], s[1], s[2]);
  const gIdx = idx(g[0], g[1], g[2]);
  blocked[sIdx] = 0;
  blocked[gIdx] = 0;

  const dist = new Float32Array(total);
  dist.fill(Infinity);
  const prev = new Int32Array(total);
  prev.fill(-1);
  const visited = new Uint8Array(total);

  const heap = new MinHeap();
  dist[sIdx] = 0;
  heap.push({ i: sIdx, x: s[0], y: s[1], z: s[2], d: 0 });

  let explored = 0;
  let found = false;

  while (heap.size > 0) {
    const cur = heap.pop();
    if (visited[cur.i]) continue;
    visited[cur.i] = 1;
    explored++;
    if (cur.i === gIdx) {
      found = true;
      break;
    }

    for (let k = 0; k < NEIGHBORS.length; k++) {
      const [dx, dy, dz, w] = NEIGHBORS[k];
      const vx = cur.x + dx;
      const vy = cur.y + dy;
      const vz = cur.z + dz;
      if (vx < 0 || vy < 0 || vz < 0 || vx >= nx || vy >= ny || vz >= nz) continue;
      const vi = idx(vx, vy, vz);
      if (visited[vi] || blocked[vi]) continue;
      const nd = cur.d + w * step;
      if (nd < dist[vi]) {
        dist[vi] = nd;
        prev[vi] = cur.i;
        heap.push({ i: vi, x: vx, y: vy, z: vz, d: nd });
      }
    }
  }

  if (!found) {
    // Fallback direct line if enclosed
    const d = Math.hypot(goal[0] - start[0], goal[1] - start[1], goal[2] - start[2]);
    return { points: [start, goal], distance: d, explored };
  }

  // Reconstruct path
  const raw = [];
  let ci = gIdx;
  while (ci !== -1) {
    const iz = Math.floor(ci / (nx * ny));
    const rem = ci % (nx * ny);
    const iy = Math.floor(rem / nx);
    const ix = rem % nx;
    raw.push(toWorld(ix, iy, iz));
    ci = prev[ci];
  }
  raw.reverse();
  raw[0] = start.slice();
  raw[raw.length - 1] = goal.slice();

  // Compute exact Euclidean polyline distance
  let distance = 0;
  for (let i = 1; i < raw.length; i++) {
    distance += Math.hypot(
      raw[i][0] - raw[i - 1][0],
      raw[i][1] - raw[i - 1][1],
      raw[i][2] - raw[i - 1][2]
    );
  }

  return { points: raw, distance, explored };
}

/**
 * Chain multi-checkpoint Dijkstra across an ordered list of waypoints.
 */
export function buildMultiStopDijkstra(waypoints, kiz, obstacles = [], step = 0.25) {
  const allPts = [];
  let totalDist = 0;
  let totalExplored = 0;
  const stopPointIndices = [];

  for (let i = 0; i < waypoints.length - 1; i++) {
    const seg = runDijkstra3D(waypoints[i], waypoints[i + 1], kiz, obstacles, step);
    if (i === 0) {
      allPts.push(...seg.points);
    } else {
      allPts.push(...seg.points.slice(1));
    }
    totalDist += seg.distance;
    totalExplored += seg.explored;
    stopPointIndices.push(allPts.length - 1);
  }

  return {
    points: allPts,
    distance: totalDist,
    explored: totalExplored,
    stopPointIndices,
  };
}

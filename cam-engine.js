// cam-engine.js — Core CAM algorithms
// 3-axis toolpath generation with proper ballnose & flat endmill support

const EMPTY_CELL = -1e10;

// ---- Geometry helpers ----

export function computeBounds(triangles) {
  let minX = Infinity, minY = Infinity, minZ = Infinity;
  let maxX = -Infinity, maxY = -Infinity, maxZ = -Infinity;
  for (let i = 0; i < triangles.length; i += 3) {
    const x = triangles[i], y = triangles[i + 1], z = triangles[i + 2];
    if (x < minX) minX = x; if (x > maxX) maxX = x;
    if (y < minY) minY = y; if (y > maxY) maxY = y;
    if (z < minZ) minZ = z; if (z > maxZ) maxZ = z;
  }
  return { minX, minY, minZ, maxX, maxY, maxZ };
}

export function parseSTL(buffer) {
  const view = new DataView(buffer);
  const header = new TextDecoder().decode(buffer.slice(0, 80));
  if (header.trim().toLowerCase().startsWith('solid')) {
    return parseASCIISTL(buffer);
  }
  const numTriangles = view.getUint32(80, true);
  const tris = new Float32Array(numTriangles * 9);
  let off = 84, fi = 0;
  for (let i = 0; i < numTriangles; i++) {
    off += 12; // skip normal
    for (let j = 0; j < 9; j++) tris[fi++] = view.getFloat32(off, true), off += 4;
    off += 2; // skip attribute
  }
  return tris;
}

function parseASCIISTL(buffer) {
  const text = new TextDecoder().decode(buffer);
  const tris = [];
  const lines = text.split('\n');
  let verts = [], vc = 0;
  for (const line of lines) {
    const t = line.trim();
    if (t.startsWith('vertex')) {
      const p = t.split(/\s+/);
      verts.push(parseFloat(p[1]), parseFloat(p[2]), parseFloat(p[3]));
      if (++vc === 3) { tris.push(...verts); verts = []; vc = 0; }
    }
  }
  return new Float32Array(tris);
}

// ---- Terrain rasterization (heightmap) ----
// Cast ray upward from grid point, find max Z intersection

function rayTriangleZ(px, py, v0, v1, v2) {
  const v0x = v0[0], v0y = v0[1], v0z = v0[2];
  const v1x = v1[0], v1y = v1[1], v1z = v1[2];
  const v2x = v2[0], v2y = v2[1], v2z = v2[2];
  const e1x = v1x - v0x, e1y = v1y - v0y;
  const e2x = v2x - v0x, e2y = v2y - v0y;
  const denom = e1x * e2y - e2x * e1y;
  if (Math.abs(denom) < 1e-12) return -Infinity;
  const sx = px - v0x, sy = py - v0y;
  const beta = (sx * e2y - sy * e2x) / denom;
  if (beta < 0 || beta > 1) return -Infinity;
  const gamma = (sy * e1x - sx * e1y) / denom;
  if (gamma < 0 || beta + gamma > 1) return -Infinity;
  const alpha = 1 - beta - gamma;
  return alpha * v0z + beta * v1z + gamma * v2z;
}

export function rasterizeTerrain(triangles, triCount, step, bounds) {
  const gw = Math.max(1, Math.ceil((bounds.maxX - bounds.minX) / step) + 1);
  const gh = Math.max(1, Math.ceil((bounds.maxY - bounds.minY) / step) + 1);
  const hmap = new Float32Array(gw * gh);
  hmap.fill(EMPTY_CELL);

  // Spatial grid for acceleration
  const cellSize = Math.max(step * 5, 1);
  const sgw = Math.max(1, Math.ceil((bounds.maxX - bounds.minX) / cellSize));
  const sgh = Math.max(1, Math.ceil((bounds.maxY - bounds.minY) / cellSize));
  const cells = new Array(sgw * sgh);
  for (let i = 0; i < cells.length; i++) cells[i] = [];

  for (let ti = 0; ti < triCount; ti++) {
    const b = ti * 9;
    const minTx = Math.min(triangles[b], triangles[b + 3], triangles[b + 6]);
    const maxTx = Math.max(triangles[b], triangles[b + 3], triangles[b + 6]);
    const minTy = Math.min(triangles[b + 1], triangles[b + 4], triangles[b + 7]);
    const maxTy = Math.max(triangles[b + 1], triangles[b + 4], triangles[b + 7]);
    const cminx = Math.max(0, Math.floor((minTx - bounds.minX) / cellSize));
    const cmaxx = Math.min(sgw - 1, Math.floor((maxTx - bounds.minX) / cellSize));
    const cminy = Math.max(0, Math.floor((minTy - bounds.minY) / cellSize));
    const cmaxy = Math.min(sgh - 1, Math.floor((maxTy - bounds.minY) / cellSize));
    for (let cy = cminy; cy <= cmaxy; cy++) {
      for (let cx = cminx; cx <= cmaxx; cx++) {
        cells[cy * sgw + cx].push(ti);
      }
    }
  }

  for (let gy = 0; gy < gh; gy++) {
    for (let gx = 0; gx < gw; gx++) {
      const px = bounds.minX + gx * step;
      const py = bounds.minY + gy * step;
      const cx = Math.min(sgw - 1, Math.floor((px - bounds.minX) / cellSize));
      const cy = Math.min(sgh - 1, Math.floor((py - bounds.minY) / cellSize));

      let bestZ = EMPTY_CELL;
      for (const ti of cells[cy * sgw + cx]) {
        const b = ti * 9;
        const z = rayTriangleZ(px, py,
          [triangles[b], triangles[b + 1], triangles[b + 2]],
          [triangles[b + 3], triangles[b + 4], triangles[b + 5]],
          [triangles[b + 6], triangles[b + 7], triangles[b + 8]]);
        if (z > bestZ) bestZ = z;
      }
      hmap[gy * gw + gx] = bestZ;
    }
  }
  return { data: hmap, width: gw, height: gh, step, bounds };
}

// ---- Tool rasterization ----

export function rasterizeBallnose(radius, step) {
  const rCells = Math.ceil(radius / step);
  const tw = 2 * rCells + 1;
  const toolZ = new Float32Array(tw * tw);
  const R2 = radius * radius;
  for (let dy = -rCells; dy <= rCells; dy++) {
    for (let dx = -rCells; dx <= rCells; dx++) {
      const r2 = (dx * step) * (dx * step) + (dy * step) * (dy * step);
      if (r2 <= R2) {
        toolZ[(dy + rCells) * tw + (dx + rCells)] = radius - Math.sqrt(R2 - r2);
      } else {
        toolZ[(dy + rCells) * tw + (dx + rCells)] = EMPTY_CELL;
      }
    }
  }
  return { data: toolZ, width: tw, height: tw, radiusCells: rCells, step };
}

// ---- 3D convolution toolpath ----
// Slide tool heightmap over terrain heightmap, compute required Z tip

export function generateRasterToolpath(terrain, tool, _stepover, direction) {
  const out = [];
  const r = tool.radiusCells;
  const tw = tool.width, th = tool.height;
  const gw = terrain.width, gh = terrain.height;

  // Shaft ring check
  const shaftRing = [];
  const R = tool.step * r;
  const R2 = R * R;
  const R_tol = R + tool.step * 0.5;
  for (let dy = -r; dy <= r; dy++) {
    for (let dx = -r; dx <= r; dx++) {
      const r2 = (dx * tool.step) * (dx * tool.step) + (dy * tool.step) * (dy * tool.step);
      if (r2 >= R2 && r2 <= R_tol * R_tol) {
        shaftRing.push({ dx, dy });
      }
    }
  }

  function computeZ(ox, oy) {
    let maxZ = -Infinity;
    for (let ty = 0; ty < th; ty++) {
      for (let tx = 0; tx < tw; tx++) {
        const tz = tool.data[ty * tw + tx];
        if (tz <= EMPTY_CELL) continue;
        const gx = ox + (tx - r);
        const gy = oy + (ty - r);
        if (gx < 0 || gx >= gw || gy < 0 || gy >= gh) continue;
        const terrainZ = terrain.data[gy * gw + gx];
        if (terrainZ <= EMPTY_CELL) continue;
        const zTip = terrainZ - tz;
        if (zTip > maxZ) maxZ = zTip;
      }
    }
    // Shaft gouge
    const cz = maxZ;
    for (const { dx, dy } of shaftRing) {
      const gx = ox + dx;
      const gy = oy + dy;
      if (gx < 0 || gx >= gw || gy < 0 || gy >= gh) continue;
      const tz = terrain.data[gy * gw + gx];
      if (tz <= EMPTY_CELL) continue;
      if (tz > cz + R) {
        maxZ = Math.max(maxZ, tz - R);
      }
    }
    return maxZ;
  }

  if (direction === 'x') {
    for (let oy = r; oy < gh - r; oy += 1) {
      const seg = [];
      const worldY = terrain.bounds.minY + oy * terrain.step;
      for (let ox = r; ox < gw - r; ox += 1) {
        const worldX = terrain.bounds.minX + ox * terrain.step;
        const zTip = computeZ(ox, oy);
        if (zTip > -Infinity) seg.push([worldX, worldY, zTip]);
      }
      if (seg.length) out.push(seg);
    }
  } else {
    for (let ox = r; ox < gw - r; ox += 1) {
      const seg = [];
      const worldX = terrain.bounds.minX + ox * terrain.step;
      for (let oy = r; oy < gh - r; oy += 1) {
        const worldY = terrain.bounds.minY + oy * terrain.step;
        const zTip = computeZ(ox, oy);
        if (zTip > -Infinity) seg.push([worldX, worldY, zTip]);
      }
      if (seg.length) out.push(seg);
    }
  }
  return out;
}

// ---- Finishing: 3D ballnose raster ----

export function generateFinishingPaths(triangles, triCount, bounds, ballDia, stepover, direction, stockAllow) {
  const radius = ballDia * 0.5 - stockAllow; // Effective radius with stock
  const step = stepover;

  // Rasterize terrain at stepover resolution
  const terrain = rasterizeTerrain(triangles, triCount, step, bounds);

  // Rasterize ballnose tool
  const tool = rasterizeBallnose(radius, step);

  // Generate 3D raster toolpath
  const rasterPaths = generateRasterToolpath(terrain, tool, 1, direction);

  return rasterPaths;
}

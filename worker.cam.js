// worker.cam.js — Web Worker for CAM computation

self.onmessage = function(e) {
  const msg = e.data;

  try {
    if (msg.bbox) {
      const dx = msg.bbox.maxX - msg.bbox.minX;
      const dy = msg.bbox.maxY - msg.bbox.minY;
      if (dx < 0.001 || dy < 0.001) {
        self.postMessage({ cmd: 'error', message: `Model too thin: ${dx.toFixed(3)}x${dy.toFixed(3)}mm in XY. CAM needs a 3D mesh with XY area (not a vertical wall).` });
        return;
      }
    }

    if (msg.cmd === 'finishing') {
      handleFinishing(msg);
    } else {
      self.postMessage({ cmd: 'error', message: 'Unknown command: ' + msg.cmd });
    }
  } catch (err) {
    self.postMessage({ cmd: 'error', message: err.message + (err.stack ? '\n' + err.stack : '') });
  }
};

// ---- Heightmap convolution ----

function rasterizeTerrain(triangles, triCount, step, bounds) {
  const gw = Math.max(1, Math.ceil((bounds.maxX - bounds.minX) / step) + 1);
  const gh = Math.max(1, Math.ceil((bounds.maxY - bounds.minY) / step) + 1);
  const hmap = new Float32Array(gw * gh);
  const EMPTY_CELL = -1e10;
  hmap.fill(EMPTY_CELL);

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

function rasterizeBallnose(radius, step) {
  const rCells = Math.ceil(radius / step);
  const tw = 2 * rCells + 1;
  const toolZ = new Float32Array(tw * tw);
  const EMPTY_CELL = -1e10;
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

function generateRasterToolpath(terrain, tool, direction, _stepover) {
  const out = [];
  const r = tool.radiusCells;
  const tw = tool.width, th = tool.height;
  const gw = terrain.width, gh = terrain.height;
  const EMPTY_CELL = -1e10;

  // Shaft ring check: at tool radius, terrain must not be above ball equator (cz + R)
  // Build index list of cells at exact radius boundary for shaft gouge check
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
    // Ball surface contact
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
    // Shaft gouge check: at radius R, terrain must not be above ball equator
    const cz = maxZ;
    for (const { dx, dy } of shaftRing) {
      const gx = ox + dx;
      const gy = oy + dy;
      if (gx < 0 || gx >= gw || gy < 0 || gy >= gh) continue;
      const tz = terrain.data[gy * gw + gx];
      if (tz <= EMPTY_CELL) continue;
      // Ball equator is at cz + R; if terrain > equator, shaft gouges → raise tool
      if (tz > cz + R) {
        maxZ = Math.max(maxZ, tz - R);
      }
    }
    // Drape to floor: if tool has zero overlap with the model, drop to bed level
    if (maxZ === -Infinity) return 0;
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
      if (seg.length) out.push({ points: seg.flat(), count: seg.length });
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
      if (seg.length) out.push({ points: seg.flat(), count: seg.length });
    }
  }
  return out;
}

// ---- Finishing handler ----

function handleFinishing(msg) {
  const { triangles, triCount, bbox, dia, stepover, direction, margin } = msg;
  const radius = dia * 0.5;
  const step = stepover;

  postProgress('Rasterizing terrain', 0);
  const marginVal = margin || 0;
  // Extend grid by margin + tool radius so the tool center can actually
  // reach margin mm beyond the model (the loop excludes one tool radius
  // from each grid edge)
  const ext = marginVal + radius;
  const terrain = rasterizeTerrain(triangles, triCount, step, {
    minX: bbox.minX - ext, maxX: bbox.maxX + ext,
    minY: bbox.minY - ext, maxY: bbox.maxY + ext,
    minZ: bbox.minZ, maxZ: bbox.maxZ
  });

  // Count valid terrain cells
  let validCells = 0;
  for (let i = 0; i < terrain.data.length; i++) {
    if (terrain.data[i] > -1e9) validCells++;
  }
  if (validCells === 0) {
    self.postMessage({ cmd: 'error', message: `Terrain rasterization found 0 cells with geometry. The model may have no XY-projected area (e.g., vertical walls only) or triangles may be degenerate. Bounds: ${bbox.minX.toFixed(1)}-${bbox.maxX.toFixed(1)} x ${bbox.minY.toFixed(1)}-${bbox.maxY.toFixed(1)}. Grid: ${terrain.width}x${terrain.height}. Step: ${step}mm.` });
    return;
  }

  postProgress(`Rasterizing ballnose (${validCells} terrain cells)`, 25);
  const tool = rasterizeBallnose(radius, step);

  const tooSmallMsg = checkToolVsModel(terrain, tool, bbox);
  if (tooSmallMsg) {
    self.postMessage({ cmd: 'error', message: tooSmallMsg });
    return;
  }

  postProgress('Generating 3D raster toolpath', 50);
  const rasterPaths = generateRasterToolpath(terrain, tool, direction);

  if (!rasterPaths.length) {
    self.postMessage({ cmd: 'error', message: `Toolpath generation produced 0 paths. Tool (${dia}mm) may be larger than the model's machinable area (grid ${terrain.width}x${terrain.height} cells, tool spans ${tool.width}x${tool.height} cells). Try a smaller tool or coarser stepover.` });
    return;
  }

  const flatPaths = rasterPaths.map(seg => seg.points);
  postProgress('Done', 100);
  self.postMessage({ cmd: 'rasterResult', paths: flatPaths });
}

function checkToolVsModel(terrain, tool, bbox) {
  const r = tool.radiusCells;
  if (terrain.width <= r * 2 || terrain.height <= r * 2) {
    return `Tool diameter (${(tool.step * r * 2).toFixed(1)}mm span) is too large for model (${(bbox.maxX-bbox.minX).toFixed(1)}x${(bbox.maxY-bbox.minY).toFixed(1)}mm). No room for tool to fit within model bounds.`;
  }
  return null;
}

function postProgress(phase, percent) {
  self.postMessage({ cmd: 'progress', phase, percent });
}

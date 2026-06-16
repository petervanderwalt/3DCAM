# 3DCAM — 3-Axis CNC Toolpath Engine

Browser-based CAM system for generating 3-axis CNC toolpaths from STL meshes. Implements **3D raster finishing** (ballnose) and **Z-level roughing** (flat endmill) with proper collision detection.

## Algorithm Overview

### 1. Terrain Rasterization (Heightmap)

Converts the triangle mesh into a Z-height grid using 2D barycentric point-in-triangle queries:

1. Build a uniform XY grid at `stepover` resolution covering the mesh bounding box.
2. For each grid point `(px, py)`, find the maximum Z across all triangles whose XY projection contains it:
   - **Barycentric test**: `beta = (sx·e2y − sy·e2x) / denom`, `gamma = (sy·e1x − sx·e1y) / denom`. If `beta ≥ 0`, `gamma ≥ 0`, and `beta + gamma ≤ 1`, the point is inside the triangle. Z is interpolated as `alpha·v0z + beta·v1z + gamma·v2z`.
3. **Spatial grid acceleration**: Triangles are binned into coarse cells (`cellSize = step × 5`) so each grid point only checks triangles in its cell — avoids O(n·m) brute force.

### 2. Finishing — 3D Raster (Ballnose)

Generates parallel‑plane toolpaths (X or Y direction) with proper 3D ballnose compensation:

1. **Rasterize ballnose tool**: For each cell `(dx, dy)` within tool radius `R`, store `z = R − √(R² − (dx² + dy²))`. Cells outside radius are marked empty.
2. **Heightmap convolution**: For each tool center `(ox, oy)`, compute:
   ```
   zTip = max(terrain[gy, gx] − tool[ty, tx])   over all tool cells (tx, ty)
   ```
   This finds the highest required Z to avoid gouging the terrain.
3. **Shaft gouge protection**: Check the ball‑equator ring (cells at radius `R`). If any terrain cell `tz > cz + R`, the shaft would gouge; raise tool to `max(zTip, tz − R)`.
4. Output is a dense set of parallel‑scan lines at stepover spacing.

### 3. Roughing — Z-Level Pocket (Flat Endmill)

Clears bulk material in horizontal layers using 2D polygon offsetting:

1. **Slice the mesh** at each Z level (`stepdown` spacing). For each triangle, if two vertices are on opposite sides of the plane, interpolate the intersection points.
2. **Link segments into closed contours** by matching endpoints (within epsilon).
3. **Union all contours** via Clipper.js (`ctUnion`) to merge outer boundaries and subtract holes.
4. **Inset by tool radius** (`ClipperOffset`, negative offset) to find the area the tool can reach.
5. **Generate concentric pocket rings** by repeatedly offsetting inward by `stepover` until no area remains.
6. Stock allowance is added to the initial offset distance.

### 4. Waterline Finishing (Contour-Follow)

Contour‑following finish pass that traces constant‑Z contours of the mesh:

1. **Pre-slice all Z layers** from `zMin` to `zMax`.
2. **Build shadow masks** — cumulative union of all layers below the current one. This prevents the tool from plunging into already‑machined regions.
3. **Merge current layer + shadow** via Clipper union.
4. **Offset inward by tool radius** — single contour per Z level (unlike roughing which generates multiple concentric rings).

### 5. Ballnose Shaft Gouge Detection

The shaft above the ball end must not contact steep walls:

- At every tool center position, iterate through cells at the tool‑radius equator (where `r² ≈ R²`).
- If terrain Z at any such cell exceeds `centerZ + R`, the shaft would collide. Raise `centerZ` so `centerZ + R ≥ terrainZ`.
- This ensures the cylindrical shaft clears all geometry.

## Usage

1. Open `index.html` in a browser.
2. **Load STL** — models are auto-centered in XY with Z-min at bed level (Z=0).
3. **Select mode**:
   - *3D Raster Finish (Ballnose)* — dense scan of the surface topology.
   - *Rough Pocket (Flat Endmill)* — bulk material removal.
   - *Waterline Finish (Ballnose)* — contour‑following finish.
4. **Set tool parameters** — diameter, stepover, stepdown, direction.
5. **Resize** — opens a modal with W/L/H inputs and a "Link Dimensions" checkbox. When linked, changing one dimension auto-scales the others proportionally; unlinked allows independent per-axis scaling. Chips and bounding box update automatically.
6. **Rotate** — opens a modal with X, Y, Z rotation inputs and -45°/+45° quick buttons. Preview updates live as values change. Rotation is applied around the model's center.
7. Click **Generate Toolpaths**.
8. **Export G‑code** or inspect the preview before downloading.

## Files

| File | Purpose |
|------|---------|
| `index.html` | Three.js viewer + Bootstrap UI — all rendering in main thread |
| `worker.cam.js` | Web Worker — terrain rasterization, convolution, mesh slicing, Clipper pocketing |
| `clipper.js` | ClipperLib for 2D polygon offsetting (used by roughing & waterline) |
| `cam-engine.js` | Standalone ES module mirror of worker logic (reference, not imported) |

## Dependencies

- [Three.js](https://threejs.org) — STL loader + 3D viewer
- [Clipper.js](https://github.com/junmer/clipper-js) — polygon offsetting (ported from Angus Johnson's Clipper)
- [Bootstrap 5](https://getbootstrap.com) — UI framework

## Algorithm References

- Heightmap convolution for ballnose finishing is adapted from the GPU approach in [GridSpace/raster-path](https://github.com/GridSpace/raster-path), ported to CPU in a Web Worker.
- Geometric offsetting follows the pattern in [tbfleming/OffsetMesh](https://github.com/tbfleming/OffsetMesh), using Clipper.js for 2D operations.

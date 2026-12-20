// Occupancy grid rendering and world <-> canvas view maths (#54).

// nav_msgs/OccupancyGrid -> RGBA pixels (row 0 = lowest y, flipped when drawn)
export function gridToRgba(grid) {
  const { width, height } = grid.info;
  const out = new Uint8ClampedArray(width * height * 4);
  const data = grid.data;
  for (let row = 0; row < height; row += 1) {
    const dst = (height - 1 - row) * width; // flip so +y is up
    for (let col = 0; col < width; col += 1) {
      const v = data[row * width + col];
      const shade = v < 0 ? 205 : v >= 65 ? 40 : 255 - Math.round(v * 1.5);
      const i = (dst + col) * 4;
      out[i] = shade;
      out[i + 1] = shade;
      out[i + 2] = v < 0 ? 210 : shade;
      out[i + 3] = 255;
    }
  }
  return out;
}

export function gridBounds(grid) {
  const { width, height, resolution, origin } = grid.info;
  const x0 = origin.position.x;
  const y0 = origin.position.y;
  return { minX: x0, minY: y0, maxX: x0 + width * resolution, maxY: y0 + height * resolution };
}

export function pointsBounds(points, pad = 2) {
  let minX = Infinity;
  let minY = Infinity;
  let maxX = -Infinity;
  let maxY = -Infinity;
  for (const p of points) {
    if (p == null || !Number.isFinite(p.x) || !Number.isFinite(p.y)) continue;
    minX = Math.min(minX, p.x);
    minY = Math.min(minY, p.y);
    maxX = Math.max(maxX, p.x);
    maxY = Math.max(maxY, p.y);
  }
  if (!Number.isFinite(minX)) return { minX: -5, minY: -5, maxX: 5, maxY: 5 };
  return { minX: minX - pad, minY: minY - pad, maxX: maxX + pad, maxY: maxY + pad };
}

// Fit world bounds into a w x h canvas keeping aspect ratio; returns transforms.
export function fitView(bounds, w, h, margin = 10) {
  const bw = Math.max(bounds.maxX - bounds.minX, 1e-6);
  const bh = Math.max(bounds.maxY - bounds.minY, 1e-6);
  const scale = Math.min((w - 2 * margin) / bw, (h - 2 * margin) / bh);
  const ox = (w - bw * scale) / 2 - bounds.minX * scale;
  const oy = (h + bh * scale) / 2 + bounds.minY * scale;
  return {
    scale,
    toCanvas: (x, y) => ({ x: ox + x * scale, y: oy - y * scale }),
    toWorld: (cx, cy) => ({ x: (cx - ox) / scale, y: (oy - cy) / scale }),
  };
}

import { useEffect, useMemo, useRef, useState } from 'react';

import { fitView, gridBounds, gridToRgba, pointsBounds } from '../lib/map.js';
import { role } from '../lib/labels.js';

// Canvas view of the map, robot, people, predictions and plan/trail (#54).
export default function MapView({ grid, scene, extraBounds = [], label }) {
  const canvasRef = useRef(null);
  const wrapRef = useRef(null);
  const [size, setSize] = useState({ w: 640, h: 480 });

  // grid image is rebuilt only when the map message changes
  const gridImage = useMemo(() => {
    if (!grid?.info?.width || typeof document === 'undefined') return null;
    const c = document.createElement('canvas');
    c.width = grid.info.width;
    c.height = grid.info.height;
    const ctx = c.getContext && c.getContext('2d');
    if (!ctx) return null;
    ctx.putImageData(new ImageData(gridToRgba(grid), grid.info.width, grid.info.height), 0, 0);
    return c;
  }, [grid]);

  useEffect(() => {
    const el = wrapRef.current;
    if (!el || typeof ResizeObserver === 'undefined') return undefined;
    const ro = new ResizeObserver(([e]) => {
      const w = Math.max(200, Math.floor(e.contentRect.width));
      setSize({ w, h: Math.max(240, Math.floor(w * 0.62)) });
    });
    ro.observe(el);
    return () => ro.disconnect();
  }, []);

  const bounds = useMemo(() => {
    if (grid?.info?.width) return gridBounds(grid);
    const pts = [...extraBounds, ...(scene?.plan || []), ...(scene?.people || [])];
    if (scene?.robot) pts.push(scene.robot);
    return pointsBounds(pts);
  }, [grid, extraBounds, scene]);

  useEffect(() => {
    const canvas = canvasRef.current;
    const ctx = canvas?.getContext && canvas.getContext('2d');
    if (!ctx) return;
    const dpr = window.devicePixelRatio || 1;
    canvas.width = size.w * dpr;
    canvas.height = size.h * dpr;
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    ctx.fillStyle = '#eef1f4';
    ctx.fillRect(0, 0, size.w, size.h);
    const v = fitView(bounds, size.w, size.h);

    if (gridImage) {
      const tl = v.toCanvas(bounds.minX, bounds.maxY);
      ctx.imageSmoothingEnabled = false;
      ctx.drawImage(gridImage, tl.x, tl.y, (bounds.maxX - bounds.minX) * v.scale,
        (bounds.maxY - bounds.minY) * v.scale);
    } else {
      drawGrid(ctx, v, bounds);
    }

    const s = scene || {};
    // plan (live) or travelled trail (replay)
    if (s.plan?.length > 1) {
      ctx.strokeStyle = '#2d9cdb';
      ctx.lineWidth = 2;
      ctx.setLineDash([6, 4]);
      ctx.beginPath();
      s.plan.forEach((p, i) => {
        const c = v.toCanvas(p.x, p.y);
        if (i === 0) ctx.moveTo(c.x, c.y); else ctx.lineTo(c.x, c.y);
      });
      ctx.stroke();
      ctx.setLineDash([]);
    }

    for (const tr of s.predictions || []) {
      ctx.strokeStyle = role(tr.role).color;
      ctx.globalAlpha = 0.25 + 0.6 * Math.min(1, tr.p ?? 1);
      ctx.lineWidth = 1.5;
      ctx.beginPath();
      tr.points.forEach((p, i) => {
        const c = v.toCanvas(p.x, p.y);
        if (i === 0) ctx.moveTo(c.x, c.y); else ctx.lineTo(c.x, c.y);
      });
      ctx.stroke();
      ctx.globalAlpha = 1;
    }

    for (const p of s.people || []) {
      const c = v.toCanvas(p.x, p.y);
      const r = Math.min(12, Math.max(4, 0.25 * v.scale));
      ctx.fillStyle = role(p.role).color;
      ctx.beginPath();
      ctx.arc(c.x, c.y, r, 0, 2 * Math.PI);
      ctx.fill();
      if (s.highlight?.has(p.id)) {
        ctx.strokeStyle = '#111';
        ctx.lineWidth = 2;
        ctx.beginPath();
        ctx.arc(c.x, c.y, r + 4, 0, 2 * Math.PI);
        ctx.stroke();
      }
      if (Math.hypot(p.vx, p.vy) > 0.05) {
        const e = v.toCanvas(p.x + p.vx, p.y + p.vy);
        ctx.strokeStyle = role(p.role).color;
        ctx.lineWidth = 2;
        ctx.beginPath();
        ctx.moveTo(c.x, c.y);
        ctx.lineTo(e.x, e.y);
        ctx.stroke();
      }
      ctx.fillStyle = '#222';
      ctx.font = '11px system-ui, sans-serif';
      ctx.fillText(`#${p.id}`, c.x + r + 2, c.y - r);
    }

    if (s.robot) {
      const c = v.toCanvas(s.robot.x, s.robot.y);
      const r = Math.min(16, Math.max(6, 0.3 * v.scale));
      ctx.save();
      ctx.translate(c.x, c.y);
      ctx.rotate(-s.robot.yaw);
      ctx.fillStyle = '#27ae60';
      ctx.strokeStyle = '#145a32';
      ctx.lineWidth = 2;
      ctx.beginPath();
      ctx.moveTo(r * 1.4, 0);
      ctx.lineTo(-r, r);
      ctx.lineTo(-r * 0.5, 0);
      ctx.lineTo(-r, -r);
      ctx.closePath();
      ctx.fill();
      ctx.stroke();
      ctx.restore();
    }

    // 1 m scale bar
    ctx.fillStyle = '#333';
    ctx.fillRect(12, size.h - 14, v.scale, 3);
    ctx.font = '11px system-ui, sans-serif';
    ctx.fillText('1 m', 12, size.h - 18);
  }, [scene, gridImage, bounds, size]);

  return (
    <div className="map-wrap" ref={wrapRef}>
      <canvas ref={canvasRef} style={{ width: size.w, height: size.h }}
        role="img" aria-label={label || 'Robot map'} />
    </div>
  );
}

function drawGrid(ctx, v, b) {
  ctx.strokeStyle = '#d5dbe1';
  ctx.lineWidth = 1;
  for (let x = Math.ceil(b.minX); x <= b.maxX; x += 1) {
    const a = v.toCanvas(x, b.minY);
    const c = v.toCanvas(x, b.maxY);
    ctx.beginPath(); ctx.moveTo(a.x, a.y); ctx.lineTo(c.x, c.y); ctx.stroke();
  }
  for (let y = Math.ceil(b.minY); y <= b.maxY; y += 1) {
    const a = v.toCanvas(b.minX, y);
    const c = v.toCanvas(b.maxX, y);
    ctx.beginPath(); ctx.moveTo(a.x, a.y); ctx.lineTo(c.x, c.y); ctx.stroke();
  }
}

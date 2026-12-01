/* A VisibleSim-like view of one plan, with the rule evidence for the current move.
 *
 * Two things matter here and nothing else does. The geometry has to be the lattice's own --
 * FCC layers sit sqrt(2)/2 apart in z and shift by half a cell on odd layers, the same skew the
 * planning code applies -- because drawing it any other way makes a correct plan look wrong.
 * And a move has to be inspectable: the catom that is moving, the pivot it turns around, and
 * the cells that rotation needs empty, so that "this obeys canMoveTo" is something you can see
 * rather than something you are told.
 *
 * No libraries. The page has to work with the network off.
 */
const Scene = (() => {
  const V = {yaw: -0.62, pitch: 0.46, zoom: 1, drag: null};
  const css = n => getComputedStyle(document.documentElement).getPropertyValue(n).trim();

  function fit(cv){
    const r = cv.getBoundingClientRect();
    cv.width = r.width * devicePixelRatio;
    cv.height = r.height * devicePixelRatio;
    const g = cv.getContext('2d');
    g.setTransform(devicePixelRatio, 0, 0, devicePixelRatio, 0, 0);
    return [g, r.width, r.height];
  }

  // lattice cell -> screen, with the FCC parity shift and layer spacing
  function project(c, mid, s, W, H){
    const off = (((c[2] % 2) + 2) % 2) ? 1.0 : 0.5;
    let x = c[0] + off - mid[0], y = c[1] + off - mid[1];
    const z = (c[2] + 0.5 - mid[2]) * Math.SQRT1_2;
    const cy = Math.cos(V.yaw), sy = Math.sin(V.yaw);
    [x, y] = [x * cy - y * sy, x * sy + y * cy];
    const cp = Math.cos(V.pitch), sp = Math.sin(V.pitch);
    return [W / 2 + x * s * V.zoom, H / 2 - (y * sp + z * cp) * s * V.zoom, y * cp - z * sp];
  }

  /* VisibleSim draws a Catoms3D module as a sphere with a dimpled surface -- the connector
   * faces read as a pattern of darker patches. Approximating that, rather than drawing a plain
   * ball, is what makes the view recognisable as the same robot. */
  function catom(g, px, py, r, fill, opts = {}){
    const grad = g.createRadialGradient(px - r * .38, py - r * .42, r * .08, px, py, r);
    grad.addColorStop(0, 'rgba(255,255,255,.9)');
    grad.addColorStop(.36, fill);
    grad.addColorStop(1, 'rgba(0,0,0,.5)');
    g.fillStyle = grad;
    g.beginPath(); g.arc(px, py, r, 0, 7); g.fill();
    if (r > 5){                                   // the dimples, once there is room for them
      g.fillStyle = 'rgba(0,0,0,.16)';
      for (let i = 0; i < 6; i++){
        const a = i * Math.PI / 3 + .4, rr = r * .52;
        g.beginPath();
        g.arc(px + Math.cos(a) * rr, py + Math.sin(a) * rr * .7, r * .17, 0, 7);
        g.fill();
      }
    }
    if (opts.ring){
      g.strokeStyle = opts.ring; g.lineWidth = Math.max(1.5, r * .16);
      g.beginPath(); g.arc(px, py, r * 1.22, 0, 7); g.stroke();
    }
  }

  // an empty cell that a rotation requires to stay empty
  function ghost(g, px, py, r, stroke){
    g.strokeStyle = stroke; g.lineWidth = 1.3;
    g.setLineDash([3, 3]);
    g.beginPath(); g.arc(px, py, r * .72, 0, 7); g.stroke();
    g.setLineDash([]);
  }

  function floor(g, mid, s, W, H, cells){
    if (!cells.length) return;
    const zmin = Math.min(...cells.map(c => c[2])) - 1;
    const xs = cells.map(c => c[0]), ys = cells.map(c => c[1]);
    const x0 = Math.min(...xs) - 2, x1 = Math.max(...xs) + 2;
    const y0 = Math.min(...ys) - 2, y1 = Math.max(...ys) + 2;
    g.strokeStyle = css('--line'); g.globalAlpha = .5; g.lineWidth = 1;
    for (let x = x0; x <= x1; x++){
      const a = project([x, y0, zmin], mid, s, W, H), b = project([x, y1, zmin], mid, s, W, H);
      g.beginPath(); g.moveTo(a[0], a[1]); g.lineTo(b[0], b[1]); g.stroke();
    }
    for (let y = y0; y <= y1; y++){
      const a = project([x0, y, zmin], mid, s, W, H), b = project([x1, y, zmin], mid, s, W, H);
      g.beginPath(); g.moveTo(a[0], a[1]); g.lineTo(b[0], b[1]); g.stroke();
    }
    g.globalAlpha = 1;
  }

  /* groups: {cells, colour, alpha, small, ring, ghost} drawn far-to-near */
  function render(cv, groups, opts = {}){
    const [g, W, H] = fit(cv);
    g.clearRect(0, 0, W, H);
    const all = groups.flatMap(gr => gr.cells);
    if (!all.length) return;
    const mid = [0, 1, 2].map(i =>
      (Math.min(...all.map(c => c[i])) + Math.max(...all.map(c => c[i]))) / 2);
    const span = Math.max(...[0, 1, 2].map(i =>
      Math.max(...all.map(c => c[i])) - Math.min(...all.map(c => c[i])))) || 1;
    const s = Math.min(W, H) / (span + 3.5);
    if (opts.floor !== false) floor(g, mid, s, W, H, all);

    const items = [];
    groups.forEach(gr => gr.cells.forEach(c => {
      const [px, py, d] = project(c, mid, s, W, H);
      items.push({px, py, d, r: s * .44 * (gr.small ? .55 : 1),
                  fill: gr.colour, alpha: gr.alpha ?? 1, ring: gr.ring, ghost: gr.ghost});
    }));
    items.sort((a, b) => a.d - b.d);
    items.forEach(it => {
      g.globalAlpha = it.alpha;
      if (it.ghost) ghost(g, it.px, it.py, it.r, it.fill);
      else catom(g, it.px, it.py, it.r, it.fill, {ring: it.ring});
    });
    g.globalAlpha = 1;
  }

  function controls(cv, redraw){
    cv.addEventListener('pointerdown', e => {
      V.drag = [e.clientX, e.clientY]; cv.style.cursor = 'grabbing';
      cv.setPointerCapture(e.pointerId);
    });
    cv.addEventListener('pointerup', () => { V.drag = null; cv.style.cursor = 'grab'; });
    cv.addEventListener('pointermove', e => {
      if (!V.drag) return;
      V.yaw += (e.clientX - V.drag[0]) * .01;
      V.pitch = Math.max(-1.4, Math.min(1.4, V.pitch + (e.clientY - V.drag[1]) * .01));
      V.drag = [e.clientX, e.clientY]; redraw();
    });
    cv.addEventListener('wheel', e => {
      e.preventDefault();
      V.zoom = Math.max(.35, Math.min(3, V.zoom * (e.deltaY < 0 ? 1.12 : .89)));
      redraw();
    }, {passive: false});
  }

  const reset = () => { V.yaw = -0.62; V.pitch = 0.46; V.zoom = 1; };
  return {render, controls, reset, css};
})();

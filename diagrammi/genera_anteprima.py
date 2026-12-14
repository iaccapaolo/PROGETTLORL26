#!/usr/bin/env python3
"""Rigenera anteprima.html dai file .mmd di questa cartella: python3 genera_anteprima.py"""
import html, json, pathlib, sys
d = pathlib.Path(sys.argv[1] if len(sys.argv) > 1 else pathlib.Path(__file__).parent)
titles = {'1_architettura': 'Architettura: nodi, topic e action', '2_missione': 'Ciclo della missione (mission_coordinator.py)', '3_rimozione': 'Rimozione di un muro (clear_passage)', '4_presa': 'Allineamento e presa: messaggi tra i nodi', '5_navigazione': 'Le due modalità di navigazione', '6_grafo_ros': 'Grafo reale dei nodi (ros2_graph, missione con SLAM e profondità)', '7_grafo_nodi': 'Grafo reale: solo i nodi (i topic diventano frecce)'}
# Legende piccole, disegnate in un angolo libero dopo il rendering.
# Voci: box = [riempimento, bordo, forma rect | round | hex | diamond],
# line = 'thin' | 'thick' | 'dotted' | 'dashed' | 'client' | 'server'.
legends = {
    '1_architettura': [
        {'box': ['#dbeafe', '#1d4ed8', 'rect'], 'label': 'nodo del progetto'},
        {'box': ['#f1f5f9', '#64748b', 'rect'], 'label': 'pacchetto esterno'},
        {'box': ['#fef3c7', '#b45309', 'rect'], 'label': 'simulazione'},
        {'line': 'thick', 'label': 'action (client → server)'},
        {'line': 'thin', 'label': 'topic'},
        {'line': 'dotted', 'label': 'segnale di passaggio bloccato'}],
    '2_missione': [
        {'box': ['#ede9fe', '#7c3aed', 'round'], 'label': 'inizio'},
        {'box': ['#ede9fe', '#7c3aed', 'rect'], 'label': 'fase'},
        {'box': ['#ede9fe', '#7c3aed', 'diamond'], 'label': 'decisione'},
        {'box': ['#dbeafe', '#1d4ed8', 'rect'], 'label': 'fase del diagramma 3'},
        {'box': ['#dcfce7', '#15803d', 'round'], 'label': 'missione completata'},
        {'box': ['#fee2e2', '#b91c1c', 'round'], 'label': 'missione fallita'}],
    '3_rimozione': [
        {'box': ['#ede9fe', '#7c3aed', 'rect'], 'label': 'fase'},
        {'box': ['#ede9fe', '#7c3aed', 'diamond'], 'label': 'decisione'},
        {'box': ['#dcfce7', '#15803d', 'round'], 'label': 'muro rimosso'},
        {'box': ['#fee2e2', '#b91c1c', 'round'], 'label': 'missione fallita'},
        {'line': 'thick', 'label': 'passaggio alla presa'}],
    '4_presa': [
        {'line': 'thin', 'label': "richiesta (goal di un'action, comando)"},
        {'line': 'dashed', 'label': 'risposta o stato'},
        {'box': ['#fff5ad', '#e4db95', 'rect'], 'label': 'controllo dentro il nodo'}],
    '5_navigazione': [
        {'box': ['#ede9fe', '#7c3aed', 'rect'], 'label': 'in comune'},
        {'box': ['#fef3c7', '#b45309', 'rect'], 'label': 'solo con la mappa salvata'},
        {'box': ['#dbeafe', '#1d4ed8', 'rect'], 'label': 'solo con lo SLAM'}],
    '6_grafo_ros': [
        {'box': ['#dbeafe', '#1d4ed8', 'rect'], 'label': 'nodo del progetto'},
        {'box': ['#dcfce7', '#15803d', 'rect'], 'label': 'nodo esterno'},
        {'box': ['#fef3c7', '#b45309', 'round'], 'label': 'topic'},
        {'box': ['#fee2e2', '#b91c1c', 'round'], 'label': 'topic con un solo lato'},
        {'box': ['#ede9fe', '#7c3aed', 'hex'], 'label': 'action'},
        {'line': 'thin', 'label': 'pubblica / letto da'},
        {'line': 'client', 'label': "client dell'action"},
        {'line': 'server', 'label': "server dell'action"}],
    '7_grafo_nodi': [
        {'box': ['#dbeafe', '#1d4ed8', 'rect'], 'label': 'nodo del progetto'},
        {'box': ['#dcfce7', '#15803d', 'rect'], 'label': 'nodo esterno'},
        {'line': 'thick', 'label': 'action (client → server)'},
        {'line': 'thin', 'label': 'topic (chi pubblica → chi legge)'}],
}
parts = []
for f in sorted(d.glob('*.mmd')):
    parts.append(f'''<section>
  <header><h2>{html.escape(titles.get(f.stem, f.stem))}</h2>
  <button data-name="{f.stem}">Scarica SVG</button><button data-name="{f.stem}" data-png>Scarica PNG 4:3</button></header>
  <pre class="mermaid" id="{f.stem}">{html.escape(f.read_text())}</pre>
</section>''')
page = f'''<!DOCTYPE html>
<html lang="it"><head><meta charset="utf-8"><title>Diagrammi del progetto</title>
<style>
  body {{ font-family: system-ui, sans-serif; margin: 2rem; background: #f8fafc; color: #0f172a; }}
  section {{ background: white; border: 1px solid #e2e8f0; border-radius: 8px; padding: 1rem 1.5rem; margin-bottom: 2rem; }}
  header {{ display: flex; align-items: center; gap: .75rem; }}
  h2 {{ font-size: 1.1rem; margin: 0; flex: 1; }}
  button {{ font: inherit; padding: .3rem .8rem; border: 1px solid #94a3b8; border-radius: 6px; background: #f1f5f9; cursor: pointer; }}
  pre.mermaid {{ background: white; text-align: center; }}
  pre.mermaid .edgeLabel rect, pre.mermaid .labelBkg {{ fill: #ffffff !important; opacity: 1 !important; background: #ffffff !important; }}
</style></head>
<body>
<h1>Diagrammi del progetto</h1>
<p>Generati dai file <code>.mmd</code> di questa cartella. Ogni diagramma è impaginato in 4:3. Per PowerPoint usa SVG (si ingrandisce senza perdere qualità) o PNG (2400 × 1800).</p>
{chr(10).join(parts)}
<script type="module">
  import mermaid from 'https://cdn.jsdelivr.net/npm/mermaid@11/dist/mermaid.esm.min.mjs';
  import elkLayouts from 'https://cdn.jsdelivr.net/npm/@mermaid-js/layout-elk@0/dist/mermaid-layout-elk.esm.min.mjs';
  mermaid.registerLayoutLoaders(elkLayouts);
  mermaid.initialize({{ startOnLoad: false, theme: 'base', themeVariables: {{ edgeLabelBackground: '#ffffff', primaryColor: '#ede9fe', primaryBorderColor: '#7c3aed', lineColor: '#475569', fontSize: '15px' }}, htmlLabels: false, flowchart: {{ htmlLabels: false }}, securityLevel: 'loose' }});
  await mermaid.run({{ querySelector: 'pre.mermaid' }});
  const LEGENDS = {json.dumps(legends, ensure_ascii=False)};
  const NS = 'http://www.w3.org/2000/svg', RATIO = 4 / 3;
  const mk = (tag, attrs, parent) => {{ const e = document.createElementNS(NS, tag); for (const k in attrs) e.setAttribute(k, attrs[k]); if (parent) parent.appendChild(e); return e; }};
  // riquadro di un elemento nelle coordinate del viewBox dell'svg
  const boxOf = (svg, el) => {{
    const b = el.getBBox(), m = svg.getScreenCTM().inverse().multiply(el.getScreenCTM());
    const pts = [[b.x, b.y], [b.x + b.width, b.y], [b.x, b.y + b.height], [b.x + b.width, b.y + b.height]].map(([x, y]) => new DOMPoint(x, y).matrixTransform(m));
    const xs = pts.map(p => p.x), ys = pts.map(p => p.y);
    return {{ x: Math.min(...xs), y: Math.min(...ys), w: Math.max(...xs) - Math.min(...xs), h: Math.max(...ys) - Math.min(...ys) }};
  }};
  const overlap = (a, b) => Math.max(0, Math.min(a.x + a.w, b.x + b.w) - Math.max(a.x, b.x)) * Math.max(0, Math.min(a.y + a.h, b.y + b.h) - Math.max(a.y, b.y));
  // allarga il viewBox al rapporto 4:3, centrando il disegno
  const fit43 = v => {{
    const pad = Math.max(v.w, v.h) * 0.02; let x = v.x - pad, y = v.y - pad, w = v.w + 2 * pad, h = v.h + 2 * pad;
    if (w / h > RATIO) {{ const nh = w / RATIO; y -= (nh - h) / 2; h = nh; }} else {{ const nw = h * RATIO; x -= (nw - w) / 2; w = nw; }}
    return {{ x, y, w, h }};
  }};
  const drawLegend = (svg, items, fs) => {{
    const g = mk('g', {{ class: 'legenda', 'font-family': 'Arial, sans-serif', 'font-size': fs }}, svg);
    const frame = mk('rect', {{ fill: '#ffffff', stroke: '#64748b', 'stroke-width': fs * 0.07 }}, g);
    const row = fs * 1.45, sw = fs * 2.2, sh = fs * 0.9, pad = fs * 0.5;
    mk('marker', {{ id: 'leg-arrow', viewBox: '0 0 10 10', refX: 9, refY: 5, markerWidth: 5, markerHeight: 5, orient: 'auto-start-reverse' }}, mk('defs', {{}}, g)).appendChild(mk('path', {{ d: 'M0,0 L10,5 L0,10 z', fill: '#334155' }}));
    let w = 0;
    items.forEach((it, i) => {{
      const cy = pad + row * i + row / 2, x0 = pad;
      if (it.box) {{
        const [fill, stroke, shape] = it.box, y = cy - sh / 2;
        if (shape === 'diamond') mk('polygon', {{ points: [[x0 + sw / 2, y - fs * 0.15], [x0 + sw / 2 + sh * 0.8, cy], [x0 + sw / 2, y + sh + fs * 0.15], [x0 + sw / 2 - sh * 0.8, cy]].map(p => p.join(',')).join(' '), fill, stroke, 'stroke-width': fs * 0.08 }}, g);
        else if (shape === 'hex') mk('polygon', {{ points: [[x0 + sh / 2, cy], [x0 + sh, y], [x0 + sw - sh, y], [x0 + sw - sh / 2, cy], [x0 + sw - sh, y + sh], [x0 + sh, y + sh]].map(p => p.join(',')).join(' '), fill, stroke, 'stroke-width': fs * 0.08 }}, g);
        else mk('rect', {{ x: x0, y, width: sw, height: sh, rx: shape === 'round' ? sh / 2 : fs * 0.1, fill, stroke, 'stroke-width': fs * 0.08 }}, g);
      }} else {{
        const a = {{ x1: x0, x2: x0 + sw, y1: cy, y2: cy, stroke: '#334155', 'stroke-width': ['thin', 'dotted', 'dashed'].includes(it.line) ? fs * 0.08 : fs * 0.2 }};
        if (it.line === 'dotted') a['stroke-dasharray'] = fs * 0.15 + ' ' + fs * 0.15;
        if (it.line === 'dashed') a['stroke-dasharray'] = fs * 0.4 + ' ' + fs * 0.25;
        if (it.line !== 'server') a['marker-end'] = 'url(#leg-arrow)';
        if (it.line === 'client') a['marker-start'] = 'url(#leg-arrow)';
        mk('line', a, g);
        if (it.line === 'server') mk('circle', {{ cx: x0 + sw, cy, r: fs * 0.22, fill: '#334155' }}, g);
      }}
      const t = mk('text', {{ x: x0 + sw + fs * 0.5, y: cy, 'dominant-baseline': 'central', fill: '#0f172a' }}, g);
      t.textContent = it.label; w = Math.max(w, t.getBBox().width);
    }});
    const W = pad * 2 + sw + fs * 0.5 + w, H = pad * 2 + row * items.length;
    frame.setAttribute('width', W); frame.setAttribute('height', H);
    return {{ g, W, H }};
  }};
  for (const pre of document.querySelectorAll('pre.mermaid')) {{
    const svg = pre.querySelector('svg'); if (!svg) continue;
    const vb0 = svg.getBBox(), cur = {{ x: vb0.x, y: vb0.y, w: vb0.width, h: vb0.height }};
    let vb = fit43(cur);
    const items = LEGENDS[pre.id];
    if (items) {{
      const obstacles = [...svg.querySelectorAll('g.node, g.edgeLabel, g.cluster-label, rect.actor, rect.note, text.messageText, text.noteText, text.actor')].map(e => boxOf(svg, e));
      const pts = [];
      svg.querySelectorAll('path.flowchart-link, .edgePaths path, line.messageLine0, line.messageLine1, line.actor-line, path.messageLine0, path.messageLine1').forEach(p => {{
        const m = svg.getScreenCTM().inverse().multiply(p.getScreenCTM()), L = p.getTotalLength();
        for (let s = 0; s <= L; s += 8) pts.push(p.getPointAtLength(s).matrixTransform(m));
      }});
      const leg = drawLegend(svg, items, 11.5);
      const m = Math.min(vb.w, vb.h) * 0.015;
      const score = r => obstacles.reduce((a, o) => a + overlap(r, o), 0) + pts.filter(q => q.x > r.x && q.x < r.x + r.w && q.y > r.y && q.y < r.y + r.h).length * 50;
      const corners = v => [[v.x + v.w - leg.W - m, v.y + m], [v.x + m, v.y + m], [v.x + v.w - leg.W - m, v.y + v.h - leg.H - m], [v.x + m, v.y + v.h - leg.H - m]];
      let best = null;
      for (const [x, y] of corners(vb)) {{ const r = {{ x, y, w: leg.W, h: leg.H }}, sc = score(r); if (!best || sc < best.sc) best = {{ x, y, sc }}; }}
      if (best.sc > 0) {{  // nessun angolo libero: legenda sotto il disegno, a destra, e di nuovo 4:3
        best = {{ x: cur.x + cur.w - leg.W, y: cur.y + cur.h + m * 2 }};
        vb = fit43({{ x: cur.x, y: cur.y, w: cur.w, h: cur.h + m * 2 + leg.H }});
      }}
      leg.g.setAttribute('transform', `translate(${{best.x}},${{best.y}})`);
    }}
    svg.setAttribute('viewBox', `${{vb.x}} ${{vb.y}} ${{vb.w}} ${{vb.h}}`);
    svg.style.maxWidth = Math.max(vb.w, 900) + 'px';
    svg.dataset.w = vb.w; svg.dataset.h = vb.h;
  }}
  document.body.dataset.rendered = 'yes';
  const save = (blob, name) => {{ const a = document.createElement('a'); a.href = URL.createObjectURL(blob); a.download = name; a.click(); }};
  document.querySelectorAll('button').forEach(b => b.addEventListener('click', () => {{
    const svg = document.getElementById(b.dataset.name).querySelector('svg').cloneNode(true);
    svg.setAttribute('width', svg.dataset.w); svg.setAttribute('height', svg.dataset.h); svg.removeAttribute('style');
    const text = new XMLSerializer().serializeToString(svg);
    if (!('png' in b.dataset)) return save(new Blob([text], {{ type: 'image/svg+xml' }}), b.dataset.name + '.svg');
    const img = new Image();
    img.onload = () => {{
      const c = document.createElement('canvas'); c.width = 2400; c.height = 1800;
      const g = c.getContext('2d'); g.fillStyle = 'white'; g.fillRect(0, 0, c.width, c.height);
      g.drawImage(img, 0, 0, c.width, c.height); c.toBlob(p => save(p, b.dataset.name + '.png'));
    }};
    img.src = 'data:image/svg+xml;charset=utf-8,' + encodeURIComponent(text);
  }}));
</script>
</body></html>'''
(d / 'anteprima.html').write_text(page)
print('ok')

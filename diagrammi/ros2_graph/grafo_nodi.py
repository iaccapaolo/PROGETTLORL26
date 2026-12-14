#!/usr/bin/env python3
"""Da ../6_grafo_ros.mmd a ../7_grafo_nodi.mmd: solo i nodi. Ogni topic diventa una freccia sottile da chi lo pubblica
a chi lo legge (i topic tra la stessa coppia di nodi stanno su una sola freccia), ogni action una freccia spessa dal
client al server. I topic con un solo lato spariscono, perché non collegano due nodi.
Uso: python3 grafo_nodi.py (dopo pulisci_grafo.py)"""
import collections, pathlib, re
d = pathlib.Path(__file__).parent
src = (d.parent / '6_grafo_ros.mmd').read_text().splitlines()

nodes, kinds = {}, {}                       # nome -> classe (main/node), nome -> topic/action
pubs, subs = collections.defaultdict(list), collections.defaultdict(list)
servers, clients = {}, collections.defaultdict(list)
for line in src:
    m = re.match(r'(/\S+?)(\[|\(\[|\{\{)\s.*:::(\w+)$', line)
    if m:
        name, cls = m.group(1), m.group(3)
        if m.group(2) == '[':
            nodes[name] = cls
        else:
            kinds[name] = 'action' if cls == 'action' else 'topic'
        continue
    m = re.match(r'(/\S+) (-->|o==o|<==>) (/\S+)$', line)
    if not m:
        continue
    a, arrow, b = m.groups()
    if arrow == '-->':
        (pubs[b].append(a) if a in nodes else subs[a].append(b))
    elif arrow == 'o==o':
        servers[a] = b
    else:
        clients[b].append(a)

ident = lambda n: 'n' + re.sub(r'\W', '_', n)
short = lambda t: t.lstrip('/')
topic_edges = collections.defaultdict(list)          # (da, a) -> topic
for t, ps in pubs.items():
    for p in ps:
        for s in subs.get(t, []):
            if p != s:
                topic_edges[(p, s)].append(short(t))
action_edges = collections.defaultdict(list)
for a, srv in servers.items():
    for c in clients.get(a, []):
        action_edges[(c, srv)].append(short(a))

used = {n for e in list(topic_edges) + list(action_edges) for n in e}
out = ['---', 'config:', '  layout: elk', '  elk:', '    nodePlacementStrategy: NETWORK_SIMPLEX', '---',
       '%% Grafo reale dei soli nodi, ricavato da 6_grafo_ros.mmd con ros2_graph/grafo_nodi.py. Freccia sottile: topic',
       '%% (da chi pubblica a chi legge, con i nomi dei topic); freccia spessa: action (dal client al server).',
       'flowchart TB']
for n, cls in nodes.items():
    if n in used:
        out.append(f'  {ident(n)}["{short(n)}"]:::{cls}')
for (a, b), ts in action_edges.items():
    out.append(f'  {ident(a)} == "{"<br/>".join(sorted(ts))}" ==> {ident(b)}')
for (a, b), ts in topic_edges.items():
    out.append(f'  {ident(a)} -- "{"<br/>".join(sorted(ts))}" --> {ident(b)}')
out += ['  classDef main fill:#dbeafe,stroke:#1d4ed8,stroke-width:2px,color:#0f172a',
        '  classDef node fill:#dcfce7,stroke:#15803d,stroke-width:1px,color:#0f172a']
(d.parent / '7_grafo_nodi.mmd').write_text('\n'.join(out) + '\n')
print('ok', len(used), 'nodi,', len(topic_edges), 'frecce di topic,', len(action_edges), 'di action')

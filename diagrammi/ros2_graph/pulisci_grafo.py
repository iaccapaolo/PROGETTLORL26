#!/usr/bin/env python3
"""Da grafo.md (uscita di ros2_graph) a ../6_grafo_ros.mmd: senza recinto markdown, senza righe ripetute (ros2_graph
scrive due volte nodi e collegamenti visti da entrambi i lati), senza i tipi dei messaggi, nodi principali in blu.
Uso: python3 pulisci_grafo.py [grafo.md]"""
import pathlib, re, sys
d = pathlib.Path(__file__).parent
src = pathlib.Path(sys.argv[1]) if len(sys.argv) > 1 else d / 'grafo.md'
# Topic da togliere anche se toccano un nodo principale (ros2_graph filtra solo quelli dei nodi collegati): la
# posa di AMCL che BasicNavigator ascolta sempre, l'ingresso set_pose dell'EKF, la TF del marker
EXCLUDE = {'/amcl_pose', '/set_pose', '/aruco_single/transform'}
lines, seen, declared = [], set(), set()
for line in src.read_text().splitlines():
    if line.startswith('```') or line.startswith(('linkStyle', 'classDef')) or not line.strip():
        continue
    if set(re.findall(r'/[\w/]+', line.split('([')[0] if '([' in line else line)) & EXCLUDE:
        continue
    if line.strip() == 'flowchart LR':                     # dall'alto in basso: quasi 4:3, adatto alle slide
        line = 'flowchart TB'
    line = re.sub(r'<br>[\w/]+', ' ', line)                  # tipo del messaggio o dell'action
    m = re.match(r'(\S+?)[\[\(\{]', line)
    if m and ':::' in line:                                 # dichiarazione di un nodo: tieni la prima (main)
        if m.group(1) in declared:
            continue
        declared.add(m.group(1))
    if line in seen:
        continue
    seen.add(line)
    lines.append(line)
# Colori chiari, coerenti con gli altri diagrammi (la legenda la aggiunge genera_anteprima.py)
STYLE = '''classDef main fill:#dbeafe,stroke:#1d4ed8,stroke-width:2px,color:#0f172a
classDef node fill:#dcfce7,stroke:#15803d,stroke-width:1px,color:#0f172a
classDef topic fill:#fef3c7,stroke:#b45309,stroke-width:1px,color:#0f172a
classDef action fill:#ede9fe,stroke:#7c3aed,stroke-width:1px,color:#0f172a
classDef bugged fill:#fee2e2,stroke:#b91c1c,stroke-width:1px,color:#0f172a
'''.splitlines()
head = ['---', 'config:', '  layout: elk', '  elk:', '    nodePlacementStrategy: NETWORK_SIMPLEX', '---',
        '%% Grafo reale dei nodi durante una missione (SLAM, profondità), generato con ros2_graph:',
        '%% ros2_graph/genera_grafo.sh nel container, poi ros2_graph/pulisci_grafo.py. Rosso: topic con un solo lato',
        '%% (nessuno lo pubblica o nessuno lo legge in questa configurazione). Servizi, TF e nodi interni di Nav2 esclusi.']
(d.parent / '6_grafo_ros.mmd').write_text('\n'.join(head + lines + STYLE) + '\n')
print('ok', len(lines))

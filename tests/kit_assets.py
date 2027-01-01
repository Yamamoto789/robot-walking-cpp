"""Check the actual Pages assets, including their driver/animation contracts."""
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from model07 import read

docs = Path(__file__).resolve().parents[1] / 'docs'
for film in (False, True):
    doc, _ = read(docs / ('Model-07-Last-Stand.glb' if film else 'Model-07.glb'))
    nodes = doc['nodes']
    groups = {}
    driver = {i: n['name'] for n in nodes for i in n.get('children', [])}
    for i, n in enumerate(nodes):
        if 'driver' not in n.get('extras', {}):
            continue
        if driver[i] != n['extras']['driver']:
            raise ValueError('Driver mismatch for '+n['name'])
        groups.setdefault(driver[i], []).append(n['name'])
    for joint, label in [('Head','Kit Head /'), ('Left Knee linkage','Kit Left Knee Armor'),
                         ('Left Skirt Hinge','Kit Waist L /'), ('Left Pauldron pivot','Kit Transfers L /'),
                         ('Right Toe axis','Kit Right Sole'), ('Right Wrist Joint','Kit Finger R')]:
        if not any(s.startswith(label) for s in groups[joint]):
            raise ValueError('Missing '+label+' on '+joint)
    for joint,label in [('Left Elbow Joint','Kit Shield /'), ('Right Wrist Joint','Kit Rifle /')]:
        if any(s.startswith(label) for s in groups[joint]) == film:
            raise ValueError('Unexpected loadout for '+label)
    for mesh in doc['meshes']:
        for p in mesh['primitives']:
            mat = doc['materials'][p['material']]
            if 'baseColorTexture' in mat['pbrMetallicRoughness']:
                if 'TANGENT' not in p['attributes'] or 'normalTexture' not in mat:
                    raise ValueError('Missing paint basis')
    clips = {c['name']: c for c in doc['animations']}
    if len(clips) != (1 if film else 8):
        raise ValueError('Clip count')
    clip = clips['LastStand' if film else 'SectionLoss']
    tracks = {(nodes[c['target']['node']]['name'], c['target']['path']) for c in clip['channels']}
    required = {('Head','translation'), ('Muzzle','scale')} if film else {('Left Knee linkage','translation')}
    if not required <= tracks:
        raise ValueError('Missing separation or discharge track')

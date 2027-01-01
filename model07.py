"""Bind the RaySensor display kit to the Walking rig. Python 3.9+, stdlib only.

The source GLB stores vertices in absolute display space. Invert the display
pose once here, leaving the controller and all of its motion samples intact.
This is a packer for our two exporters, not a general-purpose glTF reader.
"""
import json
import math
import struct
import sys
import zlib
from pathlib import Path


def read(path):
    with open(path, 'rb') as f:
        magic, version, size, length, tag = struct.unpack('<4sIII4s', f.read(20))
        if (magic, version, tag) != (b'glTF', 2, b'JSON'):
            raise ValueError(path)
        doc = json.loads(f.read(length))
        n, tag = struct.unpack('<I4s', f.read(8))
        data = bytearray(f.read(n))
        if tag != b'BIN\0' or f.tell() != size or n != len(data):
            raise ValueError(path)
        return doc, data


def write(path, doc, data):
    doc['buffers'][0]['byteLength'] = len(data)
    header = json.dumps(doc, separators=(',', ':')).encode()
    header += b' ' * (-len(header) % 4)
    data.extend(bytes(-len(data) % 4))
    with open(path, 'wb') as f:
        f.write(struct.pack('<4sIII4s', b'glTF', 2, 28+len(header)+len(data), len(header), b'JSON'))
        f.write(header)
        f.write(struct.pack('<I4s', len(data), b'BIN\0'))
        f.write(data)


def array(doc, data, index):
    a = doc['accessors'][index]
    v = doc['bufferViews'][a['bufferView']]
    offset = v.get('byteOffset', 0) + a.get('byteOffset', 0)
    fmt = {5126:'f', 5125:'I', 5123:'H'}[a['componentType']]
    count = a['count'] * {'SCALAR':1, 'VEC2':2, 'VEC3':3, 'VEC4':4}[a['type']]
    if 'byteStride' in v or sys.byteorder != 'little':
        raise ValueError('Expected tightly packed little-endian data')
    return memoryview(data)[offset:offset + count*struct.calcsize(fmt)].cast(fmt)


def sub(a, b):
    return tuple(x-y for x, y in zip(a, b))


def cross(a, b):
    x,y,z = a
    i,j,k = b
    return y*k-z*j, z*i-x*k, x*j-y*i


def unit(a):
    length = math.hypot(*a)
    return tuple(x/length for x in a)


def basis(up=(0,1,0), yaw=0):
    y = unit(up)
    x = unit(cross(y, (math.sin(yaw), 0, math.cos(yaw))))
    return x, y, cross(x, y)


def frame(parent, name, pivots):
    """Return driver, source pivot, inverse orientation, scale and local inset."""
    zero = (0,0,0)
    s = .38
    paint = (s,s,s)
    if parent == 'Neck swivel':
        return 'Head', (0,17.0,.19), basis(), paint, zero
    if parent == 'Pelvis':
        if (name.startswith('Waist ') and '/' in name) or any(t in name for t in ('Front Skirt','Upper skirt','Skirt ','Vent divider')):
            sign = -1 if name.startswith(('Right','Waist R')) else 1
            # The skirt plate is already pitched forward in the inspection pose.
            return ('Right' if sign<0 else 'Left')+' Skirt Hinge', (1.17*sign,12.1,1.34), basis((0,1,-.28)), paint, zero
        return 'Pelvis', (0,11.29,.12), basis(), paint, zero
    if parent == 'Waist swivel':
        origin = (0,14.55,.12)
        if any(t in name for t in ('Shoulder','Grille','Transfers')):
            side = 'Right' if name.startswith(('Right','Transfers R')) else 'Left'
            return side+' Pauldron pivot', ((-1 if side=='Right' else 1)*1.12/s,15.366,.12), basis(), paint, zero
        if any(t in name for t in ('Pack','Pylon','Exhaust')):
            return 'Pack mount', origin, basis(), paint, zero
        return 'Upper Torso', origin, basis(), paint, zero
    side, segment = parent.split()
    k = -1 if side == 'Right' else 1
    def joint(key):
        return pivots[side+' '+key]
    def limb(a, b, span, yaw=0):
        up = sub(joint(a), joint(b))
        return basis(up, yaw), (s, span/math.hypot(*up), s)
    if segment == 'ankle':
        # Neutralise display toe-out. Only Toe axis should turn the planted sole.
        origin = (joint('ankle')[0], 0, joint('ankle')[2])
        return side+' Toe axis', origin, basis(yaw=k*.49), (.36,.422,.36), (0,-.74,0)
    if segment == 'hip':
        axes, scale = limb('hip','knee',1.362,k*.125)
    elif segment == 'knee':
        axes, scale = limb('knee','ankle',2.29,k*.125)
        if name.startswith('Knee ') or any(t in name for t in ('Knee Armor','Knee inset','Knee latch',' tine')):
            return side+' Knee linkage', joint('knee'), axes, scale, zero
    elif segment == 'shoulder':
        axes, scale = limb('shoulder','elbow',.743)
    else:
        axes, scale = limb('elbow','wrist',.957)
    return side+' '+segment.title()+' Joint', joint(segment), axes, scale, zero


def transform(doc, data, primitive, mapping):
    _, pivot, axes, scales, inset = mapping
    for key in ('POSITION','NORMAL'):
        idx = primitive['attributes'][key]
        values = array(doc, data, idx)
        is_point = key == 'POSITION'
        for j in range(0, len(values), 3):
            x,y,z = sub(values[j:j+3],pivot) if is_point else values[j:j+3]
            local = [a*x+b*y+c*z for a,b,c in axes]
            if is_point:
                result = [local[i]*scales[i]+inset[i] for i in range(3)]
            else:
                result = unit([local[i]/scales[i] for i in range(3)])
            values[j],values[j+1],values[j+2] = result
        if is_point:
            for key, fun in [('min',min), ('max',max)]:
                doc['accessors'][idx][key] = [fun(values[k::3]) for k in range(3)]

    # Tangents transform as vectors. Normals above use inverse-transpose.
    if 'TANGENT' in primitive['attributes']:
        values = array(doc, data, primitive['attributes']['TANGENT'])
        for j in range(0, len(values), 4):
            x,y,z = values[j:j+3]
            result = unit([(a*x+b*y+c*z)*s for (a,b,c),s in zip(axes,scales)])
            values[j],values[j+1],values[j+2] = result


def shoulder_groups(doc, data, nodes, parents):
    """Separate the two swept shells from the exporter's shared thorax batches.

    Each outer plate begins at |x|=2.14. The vent, fins and chest fasteners
    remain inboard. Split whole triangles, keeping UVs, materials and normals.
    """
    for i,node in enumerate(nodes[:]):
        if not node['name'].startswith('Torso /'):
            continue
        mesh = doc['meshes'][node['mesh']]
        prim, = mesh['primitives']
        indices = list(array(doc,data,prim['indices']))
        vertices = list(array(doc,data,prim['attributes']['POSITION']))
        batches = {}
        for j in range(0,len(indices),3):
            tri = indices[j:j+3]
            x = [vertices[k*3] for k in tri]
            y = [vertices[k*3+1] for k in tri]
            side = ('Right' if max(x)<-2.1 else 'Left' if min(x)>2.1 else '') if min(y)>14.5 else ''
            batches.setdefault(side,[]).extend(tri)
        if list(batches) == ['']:
            continue
        def add(payload, original, count):
            acc = dict(doc['accessors'][original])
            view = dict(doc['bufferViews'][acc['bufferView']])
            data.extend(bytes(-len(data)%4))
            view.update(byteOffset=len(data),byteLength=len(payload))
            data.extend(payload)
            acc.update(bufferView=len(doc['bufferViews']),count=count)
            doc['bufferViews'].append(view)
            doc['accessors'].append(acc)
            return len(doc['accessors'])-1
        for k,(side,group) in enumerate(batches.items()):
            remap = dict.fromkeys(group)
            indices = {v:j for j,v in enumerate(remap)}
            attrs = {}
            for key,idx in prim['attributes'].items():
                src = array(doc,data,idx)
                dim = {'TEXCOORD_0':2, 'TANGENT':4}.get(key,3)
                buf = b''.join(src[v*dim:v*dim+dim].tobytes() for v in remap)
                del src
                attrs[key] = add(buf,idx,len(remap))
            ix = add(struct.pack('<%dI'%len(group),*(indices[v] for v in group)),prim['indices'],len(group))
            name = (side+' Shoulder overlay' if side else 'Torso')+' / '+mesh['name'].split(' / ')[-1]
            part = dict(name=name,primitives=[dict(prim,indices=ix,attributes=attrs)])
            if k:
                parents[len(nodes)] = parents[i]
                nodes.append(dict(node,name=name,mesh=len(doc['meshes'])))
                doc['meshes'].append(part)
            else:
                node['name'] = name
                doc['meshes'][node['mesh']] = part


def bind(source, controller, target):
    doc, data = read(source)
    old, binary = read(controller)
    rig = old['nodes']
    bones = {n['name']:i for i,n in enumerate(rig)}
    # Preserve channel indices and the cinematic props. Import only referenced
    # buffers, not the old shell, and share repeated animation time tracks.
    imported = {}
    def copy(index):
        if index not in imported:
            acc = dict(old['accessors'][index])
            view = dict(old['bufferViews'][acc['bufferView']])
            offset = view.get('byteOffset',0)
            data.extend(bytes(-len(data)%4))
            view['byteOffset'] = len(data)
            data.extend(binary[offset:offset+view['byteLength']])
            acc['bufferView'] = len(doc['bufferViews'])
            doc['bufferViews'].append(view)
            imported[index] = len(doc['accessors'])
            doc['accessors'].append(acc)
        return imported[index]
    cinematic = 'Projector' in bones
    for node in rig:
        mesh = node.pop('mesh', None)
        if mesh is None or not (node['name'].startswith(('Contact ','Cooling rib ')) or
                node['name'] in ('Coupler','Grip','Breech','Receiver','Barrel','Muzzle band',
                                 'Emitter','Muzzle','Sight','Rangefinder','Sight bracket')):
            continue
        part = old['meshes'][mesh]
        for p in part['primitives']:
            p['indices'] = copy(p['indices'])
            p['attributes'] = {k:copy(v) for k,v in p['attributes'].items()}
            doc['materials'].append(old['materials'][p['material']])
            p['material'] = len(doc['materials'])-1
        node['mesh'] = len(doc['meshes'])
        doc['meshes'].append(part)
    for clip in old['animations']:
        for sampler in clip['samplers']:
            for key in ('input','output'):
                sampler[key] = copy(sampler[key])
    doc['animations'] = old['animations']
    doc['scenes'] = old['scenes']
    nodes = doc['nodes']
    parents = {i:n['name'] for n in nodes for i in n.get('children',[])}
    shoulder_groups(doc,data,nodes,parents)
    pivots = {parents[i]:tuple(-v for v in n['translation']) for i,n in enumerate(nodes) if 'mesh' in n}
    for i,n in enumerate(nodes):
        name = n['name']
        if 'mesh' not in n or cinematic and name.startswith(('Shield /','Rifle /')):
            continue
        mapping = frame(parents[i],name,pivots)
        for p in doc['meshes'][n['mesh']]['primitives']:
            transform(doc, data, p, mapping)
        rig[bones[mapping[0]]].setdefault('children',[]).append(len(rig))
        rig.append(dict(name='Kit '+name, mesh=n['mesh'], extras={'driver':mapping[0]}))
    doc['nodes'] = rig
    doc['asset']['generator'] += ' + Walking rigid bind'
    write(target, doc, compact(doc,data))


def compact(doc, data):
    """Discard superseded controller leaves, UV batches and inspection tracks."""
    def keep(key, used):
        ids = sorted(set(used))
        doc[key] = [doc[key][i] for i in ids]
        return {old:new for new,old in enumerate(ids)}

    channels = [c['target'] for clip in doc['animations'] for c in clip['channels']]
    # Parents precede their children in the controller stream.
    used = {c['node'] for c in channels}
    for i in reversed(range(len(doc['nodes']))):
        node = doc['nodes'][i]
        children = [c for c in node.pop('children',[]) if c in used]
        if children:
            node['children'] = children
        if children or 'mesh' in node:
            used.add(i)
    remap = keep('nodes',used)
    for scene in doc['scenes']:
        scene['nodes'] = [remap[i] for i in scene['nodes']]
    for target in channels:
        target['node'] = remap[target['node']]
    for n in doc['nodes']:
        if 'children' in n:
            n['children'] = [remap[i] for i in n['children']]
    leaves = [n for n in doc['nodes'] if 'mesh' in n]
    meshes = keep('meshes',[n['mesh'] for n in leaves])
    for node in leaves:
        node['mesh'] = meshes[node['mesh']]
    parts = [p for m in doc['meshes'] for p in m['primitives']]
    material = keep('materials',[p['material'] for p in parts])
    refs = []
    for p in parts:
        p['material'] = material[p['material']]
        refs.append((p,'indices'))
        refs.extend((p['attributes'],k) for k in p['attributes'])
    for clip in doc['animations']:
        refs.extend((s,k) for s in clip['samplers'] for k in ('input','output'))
    accessors = keep('accessors',[obj[k] for obj,k in refs])
    for obj,k in refs:
        obj[k] = accessors[obj[k]]
    arrays = doc['accessors']+doc['images']
    views = keep('bufferViews',[a['bufferView'] for a in arrays])
    for a in arrays:
        a['bufferView'] = views[a['bufferView']]
    output = bytearray()
    for view in doc['bufferViews']:
        start = view.get('byteOffset',0)
        output.extend(bytes(-len(output)%4))
        view['byteOffset'] = len(output)
        output.extend(data[start:start+view['byteLength']])
    return output


def atlas(doc,data,index):
    """The RaySensor writer emits RGB8 rows with filter 0."""
    view = doc['bufferViews'][doc['images'][index]['bufferView']]
    start = view['byteOffset']
    width, height = struct.unpack_from('>II',data,start+16)
    chunks = bytearray()
    pos = start+8
    while pos < start+view['byteLength']:
        size, tag = struct.unpack_from('>I4s',data,pos)
        if tag == b'IDAT':
            chunks.extend(data[pos+8:pos+8+size])
        pos += 12+size
    rgb = zlib.decompress(chunks)
    stride = 3*width+1
    if len(rgb) != stride*height or any(rgb[::stride]):
        raise ValueError('Unexpected atlas format')
    return width,height,b''.join(rgb[j+1:j+stride] for j in range(0,len(rgb),stride))


def cache(source,target):
    """Linearise indexed triangles and unpack the three maps for the CPU shader."""
    doc,data = read(source)
    records = [n for n in doc['nodes'] if 'driver' in n.get('extras',{})]
    with open(target,'wb') as out:
        out.write(struct.pack('<4sI',b'M07B',len(records)))
        for node in records:
            driver = node['extras']['driver'].encode()
            p, = doc['meshes'][node['mesh']]['primitives']
            mat = doc['materials'][p['material']]
            pbr = mat['pbrMetallicRoughness']
            pos, normal = [array(doc,data,p['attributes'][k]) for k in ('POSITION','NORMAL')]
            ix = array(doc,data,p['indices'])
            uv = array(doc,data,p['attributes']['TEXCOORD_0']) if 'baseColorTexture' in pbr else None
            solid = bytes(round(255*(1.055*x**(1/2.4)-.055 if x>.0031308 else 12.92*x))
                          for x in pbr.get('baseColorFactor',[1,1,1])[:3])
            finish = {'metal':1,'frame':2,'rubber':4}.get(mat['name'],0)
            if any(mat.get('emissiveFactor',[])):
                finish = 3
            weapon = node['name'].startswith(('Kit Rifle /','Kit Shield /'))
            out.write(struct.pack('<64sBBBI',driver,finish,weapon,uv is not None,len(ix)//3))
            for i in ix:
                st = uv[2*i:2*i+2] if uv is not None else (0.,0.)
                out.write(struct.pack('<8f3s',*pos[3*i:3*i+3],*normal[3*i:3*i+3],*st,solid))
        # Append the three unfiltered maps once. No image codec in the native viewer.
        for index in range(3):
            w,h,rgb = atlas(doc,data,index)
            out.write(struct.pack('<II',w,h))
            out.write(rgb)


if __name__ == '__main__':
    if len(sys.argv)==4 and sys.argv[1]=='--cache':
        cache(*sys.argv[2:])
    elif len(sys.argv)==5 and sys.argv[1]=='--bind':
        bind(*sys.argv[2:])
    else:
        sys.exit('model07.py --bind display.glb controller.glb target.glb | --cache target.glb kit.bin')

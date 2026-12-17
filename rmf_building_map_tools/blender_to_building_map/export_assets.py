"""Export selected Blender scene collections to local Gazebo models and RMF YAML.
Run inside Blender: blender -b scene.blend --python-exit-code 1 --python
export_assets.py -- output_directory scale
"""
import argparse
from collections import defaultdict
import json
import hashlib
import os
import tempfile
import math
from pathlib import Path
import re
import sys
import xml.etree.ElementTree as ET

import bpy
from mathutils import Matrix

# Quantize only the comparison, not the exported geometry. This suppresses
# small floating-point differences caused by Blender world transforms.
GEOMETRY_GRID = 1e-5  # meters
COLOR_GRID = 1e-6
SIGNATURE_VERSION = 'rmf-blender-obj-mtl-v1'

COLLECTIONS = {
    '01 Architecture | observed',
    '02 Architecture | inferred extents',
    '03 Workstations and storage',
    '04 Ceiling panels and daylight',
}


def add(parent, tag, value=None, **attributes):
    element = ET.SubElement(parent, tag, attributes)
    if value is not None:
        element.text = str(value)
    return element


def save_xml(root, path):
    ET.indent(root, space='  ')
    ET.ElementTree(root).write(path, encoding='utf-8', xml_declaration=True)


def asset_root(obj, allowed):
    # The closest allowed EMPTY ancestor defines an assembly. Unparented
    # geometry becomes its own asset; no geometry is exported twice.
    parent = obj.parent
    while parent is not None and parent in allowed:
        if parent.type == 'EMPTY':
            return parent
        parent = parent.parent
    return obj


def material_rgba(material, color_source="shader"):
    if material is None:
        return (0.7, 0.7, 0.7, 1.0)
    rgba = tuple(material.diffuse_color)
    if color_source == "shader" and material.use_nodes and material.node_tree:
        nodes = material.node_tree.nodes
        shader = next((n for n in nodes if n.type == 'BSDF_PRINCIPLED'), None)
        if shader is not None:
            base = shader.inputs.get('Base Color')
            alpha = shader.inputs.get('Alpha')
            if base is not None and not base.is_linked:
                rgba = tuple(base.default_value)
            if alpha is not None and not alpha.is_linked:
                rgba = (*rgba[:3], float(alpha.default_value))
    return tuple(max(0.0, min(1.0, float(c))) for c in rgba)


def write_obj(path, vertices, faces, rgba=None):
    # Compact indices: each material mesh contains only its used vertices.
    used = sorted({i for face in faces for i in face})
    remap = {i: k + 1 for k, i in enumerate(used)}
    if rgba is not None:
        rgb = ' '.join(f'{c:.8g}' for c in rgba[:3])
        path.with_suffix('.mtl').write_text(
            f'newmtl surface\nKa {rgb}\nKd {rgb}\n'
            'Ks 0.04 0.04 0.04\nKe 0 0 0\nNs 16\n'
            f'd {rgba[3]:.8g}\nillum 2\nPr 0.8\nPm 0\n',
            encoding='utf-8')
    with path.open('w', encoding='utf-8') as f:
        if rgba is not None:
            f.write(f'mtllib {path.with_suffix(".mtl").name}\n')
        f.write('o mesh\n')
        for i in used:
            v = vertices[i]
            f.write(f'v {v[0]:.10g} {v[1]:.10g} {v[2]:.10g}\n')
        # RMF collision normals
        # Explicit flat normals for consistent lighting in Gazebo.
        for i, j, k in faces:
            a, b, c = vertices[i], vertices[j], vertices[k]
            u = tuple(b[n] - a[n] for n in range(3))
            v = tuple(c[n] - a[n] for n in range(3))
            normal = (u[1]*v[2]-u[2]*v[1],
                      u[2]*v[0]-u[0]*v[2],
                      u[0]*v[1]-u[1]*v[0])
            length = math.sqrt(sum(x*x for x in normal))
            normal = tuple(x/length for x in normal) if length else (0, 0, 1)
            f.write('vn ' + ' '.join(f'{x:.10g}' for x in normal) + '\n')
        if rgba is not None:
            f.write('usemtl surface\ns off\n')
        for n, face in enumerate(faces, 1):
            indices = (f'{remap[i]}//{n}'
                       for i in face)
            f.write('f ' + ' '.join(indices) + '\n')


def mesh_geometry(parent, uri):
    add(add(add(parent, 'geometry'), 'mesh'), 'uri', uri)


def extract_group(root, objects, scale, depsgraph, color_source, report):
    root_matrix = root.evaluated_get(depsgraph).matrix_world.copy()
    origin = root_matrix.translation.copy()
    yaw = root_matrix.to_euler().z
    inverse_yaw = Matrix.Rotation(-yaw, 3, 'Z')
    vertices = []
    faces_by_material = defaultdict(list)
    for obj in sorted(objects, key=lambda o: o.name):
        evaluated = obj.evaluated_get(depsgraph)
        mesh = evaluated.to_mesh()
        if mesh is None:
            continue
        try:
            mesh.calc_loop_triangles()
            if not mesh.loop_triangles:
                continue
            transform = evaluated.matrix_world.copy()
            offset = len(vertices)
            vertices.extend(tuple((inverse_yaw @ (transform @ v.co - origin)) * scale)
                            for v in mesh.vertices)
            reflected = transform.to_3x3().determinant() < 0
            for tri in mesh.loop_triangles:
                indices = tuple(offset + i for i in tri.vertices)
                if reflected:
                    indices = indices[::-1]
                material = (mesh.materials[tri.material_index]
                            if tri.material_index < len(mesh.materials) else None)
                faces_by_material[material].append(indices)
        finally:
            evaluated.to_mesh_clear()
    if not faces_by_material:
        return None

    parts = []
    for material, faces in faces_by_material.items():
        rgba = material_rgba(material, color_source)
        material_name = material.name if material is not None else '<no material>'
        report[material_name] = list(rgba)
        parts.append((rgba, faces))
    x, y, z = (float(v * scale) for v in origin)
    return vertices, parts, (x, y, z, float(yaw))


def write_model(name, model_dir, vertices, parts):
    meshes = model_dir / 'meshes'
    meshes.mkdir(parents=True, exist_ok=True)
    config = ET.Element('model')
    add(config, 'name', name)
    add(config, 'version', '1.0')
    add(config, 'sdf', 'model.sdf', version='1.7')
    save_xml(config, model_dir / 'model.config')

    sdf = ET.Element('sdf', version='1.7')
    model = add(sdf, 'model', name=name)
    add(model, 'static', 'true')
    link = add(model, 'link', name='body')
    for i, (rgba, faces) in enumerate(parts):
        filename = f'visual_{i:03d}.obj'
        write_obj(meshes / filename, vertices, faces, rgba)
        visual = add(link, 'visual', name=f'visual_{i:03d}')
        mesh_geometry(visual, f'model://{name}/meshes/{filename}')
        # Do not set an SDF material or transparency override: retain the
        # mesh's MTL colors and opacity in Gazebo.

    all_faces = [face for _, faces in parts for face in faces]
    write_obj(meshes / 'collision.obj', vertices, all_faces)
    collision = add(link, 'collision', name='collision')
    mesh_geometry(collision, f'model://{name}/meshes/collision.obj')
    save_xml(sdf, model_dir / 'model.sdf')

def quantized_vertices(vertices):
    # Match the precision actually written by write_obj.
    return [tuple(round(float(f'{v:.10g}') / GEOMETRY_GRID) for v in point)
            for point in vertices]


def canonical_triangles(vertices, faces):
    # Ignore vertex numbering, triangle order and cyclic winding shifts.
    # Reversed winding is intentionally considered different.
    result = []
    for i, j, k in faces:
        a, b, c = vertices[i], vertices[j], vertices[k]
        result.append(min((a, b, c), (b, c, a), (c, a, b)))
    return result


def color_key(rgba):
    return tuple(round(float(f'{v:.8g}') / COLOR_GRID) for v in rgba)


def signature_from_parts(parts):
    grouped = defaultdict(list)
    for rgba, triangles in parts:
        grouped[color_key(rgba)].extend(triangles)
    canonical = [(color, sorted(triangles))
                 for color, triangles in sorted(grouped.items())]
    payload = json.dumps([SIGNATURE_VERSION, canonical], separators=(',', ':'))
    return hashlib.sha256(payload.encode('utf-8')).hexdigest()


def asset_signature(vertices, parts):
    quantized = quantized_vertices(vertices)
    return signature_from_parts((rgba, canonical_triangles(quantized, faces))
                                for rgba, faces in parts)


def read_obj(path):
    # Read the triangulated OBJ subset produced by our exporter.
    vertices, faces = [], []
    for line in path.read_text(encoding='utf-8').splitlines():
        tokens = line.split()
        if not tokens:
            continue
        if tokens[0] == 'v':
            if len(tokens) != 4:
                raise ValueError('Unexpected vertex')
            vertices.append(tuple(map(float, tokens[1:])))
        elif tokens[0] == 'f':
            if len(tokens) != 4:
                raise ValueError('Not a triangular mesh')
            face = tuple(int(t.split('/')[0]) - 1 for t in tokens[1:])
            if min(face) < 0 or max(face) >= len(vertices):
                raise ValueError('Invalid face index')
            faces.append(face)
    if not faces:
        raise ValueError('Empty mesh')
    return canonical_triangles(quantized_vertices(vertices), faces)


def read_mtl(path):
    # Only reuse simple single-material OBJ/MTL assets generated by us.
    entries = {}
    for line in path.read_text(encoding='utf-8').splitlines():
        tokens = line.split()
        if tokens and not tokens[0].startswith('#'):
            if tokens[0] in entries:
                raise ValueError('Multiple materials or duplicate MTL property')
            entries[tokens[0]] = tokens[1:]
    expected = {'newmtl': ['surface'], 'Ks': ['0.04', '0.04', '0.04'],
                'Ke': ['0', '0', '0'], 'Ns': ['16'], 'illum': ['2'],
                'Pr': ['0.8'], 'Pm': ['0']}
    if any(entries.get(k) != v for k, v in expected.items()):
        raise ValueError('Unsupported MTL material')
    if set(entries) != set(expected) | {'Ka', 'Kd', 'd'}:
        raise ValueError('Unexpected MTL properties')
    rgb = tuple(map(float, entries['Kd']))
    if len(rgb) != 3 or tuple(map(float, entries['Ka'])) != rgb:
        raise ValueError('Unexpected ambient or diffuse color')
    rgba = (*rgb, float(entries['d'][0]))
    if not all(math.isfinite(c) and 0 <= c <= 1 for c in rgba):
        raise ValueError('Invalid color')
    return rgba


def existing_signature(model_dir):
    # Inspect the actual files instead of trusting an old index or filename.
    # This also recognizes compatible assets from the previous exporter.
    name = model_dir.name
    config = ET.parse(model_dir / 'model.config').getroot()
    if config.findtext('name') != name or config.findtext('sdf') != 'model.sdf':
        raise ValueError('Unexpected model configuration')
    sdf = ET.parse(model_dir / 'model.sdf').getroot()
    model = sdf.find('model')
    if (model is None or model.get('name') != name or
            model.findtext('static') != 'true' or
            len(model.findall('link')) != 1 or
            {e.tag for e in model} != {'static', 'link'}):
        raise ValueError('Unsupported model structure')
    link = model.find('link')
    if (link.get('name') != 'body' or
            any(e.tag not in {'visual', 'collision'} for e in link)):
        raise ValueError('Unsupported link structure')
    visuals = link.findall('visual')
    collisions = link.findall('collision')
    if not visuals or len(collisions) != 1:
        raise ValueError('Unexpected visual or collision count')
    parts, all_triangles = [], []
    for visual in visuals:
        if [e.tag for e in visual] != ['geometry']:
            raise ValueError('Unexpected visual override')
        uri = visual.findtext('geometry/mesh/uri', '')
        prefix = f'model://{name}/meshes/'
        if not uri.startswith(prefix):
            raise ValueError('Unexpected mesh URI')
        filename = uri[len(prefix):]
        if not re.fullmatch(r'visual_\d+\.obj', filename):
            raise ValueError('Unexpected visual mesh name')
        obj_path = model_dir / 'meshes' / filename
        obj_text = obj_path.read_text(encoding='utf-8').splitlines()
        if (f'mtllib {obj_path.with_suffix(".mtl").name}' not in obj_text or
                'usemtl surface' not in obj_text):
            raise ValueError('Missing mesh material')
        triangles = read_obj(obj_path)
        parts.append((read_mtl(obj_path.with_suffix('.mtl')), triangles))
        all_triangles.extend(triangles)
    collision = collisions[0]
    if ([e.tag for e in collision] != ['geometry'] or
            collision.findtext('geometry/mesh/uri') !=
            f'model://{name}/meshes/collision.obj'):
        raise ValueError('Unexpected collision configuration')
    if sorted(read_obj(model_dir / 'meshes' / 'collision.obj')) != sorted(all_triangles):
        raise ValueError('Collision geometry differs from visual geometry')
    return signature_from_parts(parts)


def index_existing_models(models_dir):
    index = {}
    # Prefer the new content-addressed name when both versions already exist.
    dirs = sorted(models_dir.iterdir(), key=lambda p: (
        not bool(re.fullmatch(r'asset_[0-9a-f]{64}', p.name)), p.name))
    for path in dirs:
        if (path.is_symlink() or not path.is_dir() or not
                re.fullmatch(r'asset_(?:[0-9a-f]{64}|\d+_[a-z0-9_]+)', path.name)):
            continue
        try:
            digest = existing_signature(path)
            if re.fullmatch(r'asset_[0-9a-f]{64}', path.name) and path.name != f'asset_{digest}':
                raise ValueError('Content hash differs from asset name')
            index.setdefault(digest, path.name)
        except (OSError, ValueError, OverflowError, ET.ParseError, KeyError) as exc:
            print(f'Not reusing {path.name}: {exc}', file=sys.stderr)
    return index


def atomic_write(path, text):
    # Never leave a partially written YAML or report at its final filename.
    with tempfile.NamedTemporaryFile(mode='w', encoding='utf-8',
                                     dir=path.parent, delete=False) as f:
        temp = Path(f.name)
        try:
            f.write(text)
            f.flush()
            os.fsync(f.fileno())
        except BaseException:
            temp.unlink(missing_ok=True)
            raise
    try:
        os.replace(temp, path)
    finally:
        temp.unlink(missing_ok=True)



# Traffic Editor 1.9.2 uses a common metric resolution, and centers each PNG
# on the model origin (not its bounding box). Use even dimensions for that.
THUMBNAIL_MPP = 0.004
THUMBNAIL_VERSION = 'rmf-cartesian-local-v1'


def hide_thumbnail(root, objects):
    # These are map-specific presentation rules, not Gazebo geometry filters.
    name = root.name.lower()
    return ('ceiling' in name or name == 'continuous blue lab floor' or
            all(any(c.name == '04 Ceiling panels and daylight'
                    for c in obj.users_collection) for obj in objects))


def png_bytes(image):
    import struct
    import zlib
    def chunk(tag, data):
        return (struct.pack('!I', len(data)) + tag + data +
                struct.pack('!I', zlib.crc32(tag + data) & 0xffffffff))
    height, width = image.shape[:2]
    raw = b''.join(b'\x00' + row.tobytes() for row in image)
    return (b'\x89PNG\r\n\x1a\n' +
            chunk(b'IHDR', struct.pack('!2I5B', width, height, 8, 6, 0, 0, 0)) +
            chunk(b'IDAT', zlib.compress(raw, 6)) + chunk(b'IEND', b''))


def render_thumbnail(vertices, parts, hidden=False):
    # Blender includes NumPy; no additional Blender package or GPU renderer.
    import numpy as np
    if hidden:
        return png_bytes(np.zeros((2, 2, 4), dtype=np.uint8))
    vertices = np.asarray(vertices, dtype=np.float64)
    used = sorted({i for _, faces in parts for face in faces for i in face})
    # Image axes: u = +local Y, v = -local X. The accompanying editor fix
    # rotates this by +90 degrees + world yaw in its Cartesian scene.
    uv = vertices[:, [1, 0]].copy() / THUMBNAIL_MPP
    uv[:, 1] *= -1
    half_w, half_h = (np.ceil(np.max(np.abs(uv[used]), axis=0)).astype(int) + 2)
    w, h = 2 * int(half_w), 2 * int(half_h)
    if w * h > 32_000_000:
        raise ValueError(f'Thumbnail too large at {THUMBNAIL_MPP} m/pixel: {w}x{h}')
    uv += (half_w, half_h)
    image = np.zeros((h, w, 4), dtype=np.uint8)
    depth = np.full((h, w), -np.inf, dtype=np.float32)
    for rgba, faces in parts:
        rgb = np.asarray(rgba[:3], dtype=np.float64)
        # Blender shader base colors are linear; convert to display sRGB.
        rgb = np.where(rgb <= 0.0031308, 12.92 * rgb,
                       1.055 * rgb ** (1 / 2.4) - 0.055)
        # Glass should remain visible as an obstacle in a routing editor.
        alpha = max(0.65, rgba[3])
        color = np.rint(np.clip([*rgb, alpha], 0, 1) * 255).astype(np.uint8)
        for face in faces:
            a, b, c = uv[list(face)]
            ab, ac = b - a, c - a
            denom = ab[0] * ac[1] - ab[1] * ac[0]
            if abs(denom) < 1e-10:
                continue
            x0, y0 = np.maximum(0, np.floor(np.minimum(np.minimum(a, b), c)).astype(int))
            x1, y1 = np.minimum([w, h], np.ceil(np.maximum(np.maximum(a, b), c)).astype(int))
            if x1 <= x0 or y1 <= y0:
                continue
            yy, xx = np.ogrid[y0:y1, x0:x1]
            dx, dy = xx + 0.5 - a[0], yy + 0.5 - a[1]
            s = (dx * ac[1] - dy * ac[0]) / denom
            t = (ab[0] * dy - ab[1] * dx) / denom
            mask = (s >= -1e-8) & (t >= -1e-8) & (s + t <= 1 + 1e-8)
            za, zb, zc = vertices[list(face), 2]
            z = za + s * (zb - za) + t * (zc - za)
            patch = depth[y0:y1, x0:x1]
            mask &= z > patch
            patch[mask] = z[mask]
            image[y0:y1, x0:x1][mask] = color
    return png_bytes(image)


def atomic_write_bytes(path, data):
    with tempfile.NamedTemporaryFile(dir=path.parent, delete=False) as f:
        temp = Path(f.name)
        try:
            f.write(data)
        except BaseException:
            temp.unlink(missing_ok=True)
            raise
    try:
        os.replace(temp, path)
    finally:
        temp.unlink(missing_ok=True)


def write_thumbnails(output, jobs):
    folder = output / 'thumbnails'
    images = folder / 'images' / 'cropped'
    images.mkdir(parents=True, exist_ok=True)
    meta_path = folder / 'thumbnail_cache.json'
    try:
        meta = json.loads(meta_path.read_text())
        if not isinstance(meta, dict):
            meta = {}
    except (OSError, ValueError):
        meta = {}
    created = reused = 0
    for name, (digest, vertices, parts, hidden) in sorted(jobs.items()):
        path = images / f'{name}.png'
        key = [THUMBNAIL_VERSION, THUMBNAIL_MPP, digest, hidden]
        if (meta.get(name) == key and path.is_file() and
                path.read_bytes().startswith(b'\x89PNG\r\n\x1a\n')):
            reused += 1
            continue
        atomic_write_bytes(path, render_thumbnail(vertices, parts, hidden))
        meta[name] = key
        created += 1
    # Retain previously exported PNGs, but list only assets with compatible
    # projection and resolution, and only if their model still exists.
    names = sorted(name for name, key in meta.items()
                   if isinstance(key, list) and key[:2] == [THUMBNAIL_VERSION, THUMBNAIL_MPP]
                   and re.fullmatch(r'asset_(?:[0-9a-f]{64}|\d+_[a-z0-9_]+)', name)
                   and (images / f'{name}.png').is_file()
                   and (output / 'models' / name / 'model.sdf').is_file())
    atomic_write(meta_path, json.dumps(meta, indent=2, sort_keys=True) + '\n')
    atomic_write(folder / 'model_list.yaml',
                 f'meters_per_pixel: {THUMBNAIL_MPP}\nmodels:\n' +
                 ''.join('  - ' + json.dumps(name) + '\n' for name in names))
    print(f'Thumbnails: created/updated {created}; reused {reused}; listed {len(names)}.')
    print(f'Traffic Editor thumbnail path: {folder}')


# Navigation drawing settings (independent of Gazebo geometry and thumbnails).
FLOORPLAN_MPP = 0.02
FLOORPLAN_PADDING = 0.5  # meters
FLOORPLAN_MAX_HEIGHT = 1.8  # metres above the floor; omit wholly overhead objects
FLOORPLAN_COLORS = {'outside': 235, 'floor': 255, 'furniture': 180,
                    'fixed': 110, 'structure': 30}


def floorplan_class(obj, root):
    """Presentation heuristic only; no effect on simulation collision geometry."""
    name = obj.name.lower()
    root_name = root.name.lower()
    collections = {c.name for c in obj.users_collection}
    if ('04 Ceiling panels and daylight' in collections or
            'ceiling' in name or 'ceiling' in root_name):
        return None
    if ('floor' in name and not any(word in name for word in
            ('seam', 'cover', 'threshold', 'baseboard', 'skirting', 'standing'))):
        return 'floor'
    if any(word in name for word in ('floor join seam', 'floor service cover')):
        return None
    if any(c.startswith(('01 Architecture', '02 Architecture')) for c in collections):
        return 'structure'
    # Prefer the assembly's semantic role over a component name (e.g. desk leg).
    if any(word in root_name for word in ('chair', 'stool', 'desk', 'table')):
        return 'furniture'
    if any(word in root_name for word in ('island', 'cabinet', 'storage', 'shelf',
                                          'bench', 'rack', 'workstation')):
        return 'fixed'
    return 'furniture' if any(word in name for word in ('chair', 'stool', 'desk', 'table')) else 'fixed'


def collect_floorplan_geometry(groups, scale, depsgraph):
    import numpy as np
    geometry = []
    for root, objects in sorted(groups.items(), key=lambda p: p[0].name):
        for obj in sorted(objects, key=lambda o: o.name):
            category = floorplan_class(obj, root)
            if category is None:
                continue
            evaluated = obj.evaluated_get(depsgraph)
            mesh = evaluated.to_mesh()
            if mesh is None:
                continue
            try:
                mesh.calc_loop_triangles()
                if not mesh.loop_triangles:
                    continue
                matrix = evaluated.matrix_world
                vertices = np.asarray([tuple((matrix @ v.co) * scale)
                                       for v in mesh.vertices], dtype=np.float64)
                faces = np.asarray([tuple(t.vertices) for t in mesh.loop_triangles],
                                   dtype=np.int64)
                if not np.isfinite(vertices).all():
                    raise ValueError(f'Non-finite floorplan geometry: {obj.name}')
                geometry.append((category, vertices, faces))
            finally:
                evaluated.to_mesh_clear()
    return geometry


def raster_triangle(mask, triangle):
    """Fill projected triangle plus its edges, keeping sub-pixel walls visible."""
    import numpy as np
    height, width = mask.shape
    a, b, c = triangle
    # Edge coverage for thin partitions and degenerate vertical surfaces.
    for p, q in ((a, b), (b, c), (c, a)):
        n = max(1, int(math.ceil(float(np.max(np.abs(q - p))) * 2)))
        points = np.floor(p + np.linspace(0, 1, n + 1)[:, None] * (q - p)).astype(int)
        xx, yy = points[:, 0], points[:, 1]
        valid = (xx >= 0) & (xx < width) & (yy >= 0) & (yy < height)
        mask[yy[valid], xx[valid]] = True
    ab, ac = b - a, c - a
    denom = ab[0] * ac[1] - ab[1] * ac[0]
    if abs(denom) < 1e-10:
        return
    x0, y0 = np.maximum(0, np.floor(triangle.min(axis=0)).astype(int))
    x1, y1 = np.minimum([width, height], np.ceil(triangle.max(axis=0)).astype(int))
    if x1 <= x0 or y1 <= y0:
        return
    yy, xx = np.ogrid[y0:y1, x0:x1]
    dx, dy = xx + 0.5 - a[0], yy + 0.5 - a[1]
    s = (dx * ac[1] - dy * ac[0]) / denom
    t = (ab[0] * dy - ab[1] * dx) / denom
    mask[y0:y1, x0:x1] |= (s >= -1e-8) & (t >= -1e-8) & (s + t <= 1 + 1e-8)


def mask_outline(mask):
    import numpy as np
    padded = np.pad(mask, 1, constant_values=False)
    interior = (mask & padded[:-2, 1:-1] & padded[2:, 1:-1] &
                padded[1:-1, :-2] & padded[1:-1, 2:])
    return mask & ~interior


def render_floorplan(geometry, mpp=FLOORPLAN_MPP, padding=FLOORPLAN_PADDING):
    import numpy as np
    if not geometry or not math.isfinite(mpp) or mpp <= 0 or padding < 0:
        raise ValueError('Invalid floorplan geometry or resolution')
    floors = [v for category, v, _ in geometry if category == 'floor']
    # Use the top of the main floor slab as the height datum. For other scenes
    # without a named floor, assume the Blender world Z=0 convention.
    floor_z = float(min(v[:, 2].max() for v in floors)) if floors else 0.0
    kept = [(category, v, f) for category, v, f in geometry
            if category == 'floor' or
            (v[:, 2].min() <= floor_z + FLOORPLAN_MAX_HEIGHT and
             v[:, 2].max() >= floor_z - 0.02)]
    if not kept:
        raise ValueError('No floorplan geometry within the selected height range')
    lo = np.min([v[:, :2].min(axis=0) for _, v, _ in kept], axis=0)
    hi = np.max([v[:, :2].max(axis=0) for _, v, _ in kept], axis=0)
    # Snap the image bounds to the metric pixel grid; retain the world origin.
    lower = np.floor((lo - padding) / mpp).astype(int)
    upper = np.ceil((hi + padding) / mpp).astype(int)
    w, h = map(int, upper - lower)
    if w <= 0 or h <= 0 or w * h > 32_000_000:
        raise ValueError(f'Invalid floorplan size: {w}x{h}')
    min_x, min_y = (float(x * mpp) for x in lower)
    max_x, max_y = (float(x * mpp) for x in upper)
    masks = {k: np.zeros((h, w), dtype=bool) for k in ('floor', 'furniture', 'fixed', 'structure')}
    for category, vertices, faces in kept:
        uv = np.column_stack(((vertices[:, 0] - min_x) / mpp,
                              (max_y - vertices[:, 1]) / mpp))
        for face in faces:
            raster_triangle(masks[category], uv[face])
    # White free-looking floor; pale outside is NOT certified free space.
    gray = np.full((h, w), FLOORPLAN_COLORS['outside'] if floors else 255, dtype=np.uint8)
    gray[masks['floor']] = FLOORPLAN_COLORS['floor']
    for category in ('furniture', 'fixed', 'structure'):
        mask = masks[category]
        color = FLOORPLAN_COLORS[category]
        gray[mask] = color
        if category != 'structure':
            gray[mask_outline(mask)] = max(0, color - 45)
    image = np.empty((h, w, 4), dtype=np.uint8)
    image[:, :, :3] = gray[:, :, None]
    image[:, :, 3] = 255
    metadata = dict(meters_per_pixel=mpp, min_x=min_x, min_y=min_y,
                    max_x=max_x, max_y=max_y, width=w, height=h,
                    floor_z=floor_z, max_height_above_floor=FLOORPLAN_MAX_HEIGHT,
                    image_origin_world=[min_x, max_y],
                    pixel_axes=['+world_x', '-world_y'],
                    colors=FLOORPLAN_COLORS,
                    geometry_count=len(kept),
                    note='Visual projection only; not a certified occupancy or traversability grid.')
    return image, metadata


def write_floorplan(output, groups, scale, depsgraph):
    folder = output / 'drawings'
    folder.mkdir(exist_ok=True)
    image, meta = render_floorplan(collect_floorplan_geometry(groups, scale, depsgraph))
    atomic_write_bytes(folder / 'floorplan_hybrid.png', png_bytes(image))
    # JSON is a valid YAML 1.2 document and avoids an extra Blender dependency.
    atomic_write(folder / 'floorplan_metadata.yaml', json.dumps(meta, indent=2) + '\n')
    print(f"Hybrid floorplan: {meta['width']}x{meta['height']} at {meta['meters_per_pixel']} m/pixel")
    # Traffic Editor 1.9.2 flips layer images vertically in Cartesian maps.
    # The upper-left pixel therefore corresponds to (min_x, max_y), yaw=0.
    return dict(filename='drawings/floorplan_hybrid.png', visible=True,
                color=[0.0, 0.0, 0.0, 1.0],
                transform=dict(scale=meta['meters_per_pixel'], yaw=0.0,
                               translation_x=meta['min_x'], translation_y=meta['max_y']))


def guard_existing_map(output):
    """Don't overwrite an editor-annotated map in this initial implementation."""
    path = output / 'reconstruction.building.yaml'
    if not path.exists():
        return
    old = path.read_text(encoding='utf-8')
    if not all(re.search(r'^    ' + field + r':\s*\[\s*\]\s*$', old, re.M)
               for field in ('vertices', 'lanes', 'walls', 'floors')):
        raise RuntimeError('Existing building map may contain annotations. '
                           'Use a fresh output directory to avoid losing edits.')
    # Preserve the old YAML once per distinct content; do not touch assets.
    digest = hashlib.sha256(old.encode('utf-8')).hexdigest()[:16]
    backup = output / f'reconstruction.{digest}.building.yaml.bak'
    if not backup.exists():
        atomic_write(backup, old)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output_dir', type=Path)
    parser.add_argument('scale', type=float, help='Meters per Blender unit')
    parser.add_argument('--color-source', choices=['shader', 'viewport'],
                        default='shader', help='Blender material color source')
    args = parser.parse_args(sys.argv[sys.argv.index('--') + 1:])
    if not math.isfinite(args.scale) or args.scale <= 0:
        parser.error('scale must be finite and positive')
    output = args.output_dir.resolve()
    if output.exists() and not output.is_dir():
        parser.error(f'output is not a directory: {output}')
    guard_existing_map(output)
    scene = bpy.context.scene
    allowed = {obj for obj in scene.objects
               if any(c.name in COLLECTIONS for c in obj.users_collection)}
    selected = [obj for obj in allowed if obj.type == 'MESH']
    if not selected:
        raise RuntimeError('No meshes in the selected collections')
    groups = defaultdict(list)
    for obj in selected:
        groups[asset_root(obj, allowed)].append(obj)
    output.mkdir(parents=True, exist_ok=True)
    models_dir = output / 'models'
    if models_dir.is_symlink():
        raise RuntimeError(f'Refusing to use a symlinked models directory: {models_dir}')
    models_dir.mkdir(exist_ok=True)
    cache = index_existing_models(models_dir)
    print(f'Found {len(cache)} unique reusable assets on disk.')
    depsgraph = bpy.context.evaluated_depsgraph_get()
    models = []
    thumbnail_jobs = {}
    report = {}
    stats = {'created': 0, 'reused': 0}
    for root, objects in sorted(groups.items(), key=lambda p: p[0].name):
        extracted = extract_group(root, objects, args.scale, depsgraph,
                                  args.color_source, report)
        if extracted is None:
            continue
        vertices, parts, pose = extracted
        digest = asset_signature(vertices, parts)
        name = cache.get(digest)
        if name is None:
            name = f'asset_{digest}'
            final_dir = models_dir / name
            if final_dir.exists() or final_dir.is_symlink():
                raise RuntimeError(f'Asset path already exists but failed validation: {final_dir}')
            # Build complete new assets in a temporary directory, then rename.
            # Existing assets are never deleted or rewritten.
            with tempfile.TemporaryDirectory(prefix='.rmf-export-', dir=models_dir) as tmp:
                staged = Path(tmp) / name
                write_model(name, staged, vertices, parts)
                if existing_signature(staged) != digest:
                    raise RuntimeError(f'Asset signature verification failed: {name}')
                staged.rename(final_dir)
            cache[digest] = name
            stats['created'] += 1
        else:
            stats['reused'] += 1
        hidden = hide_thumbnail(root, objects)
        # If identical geometry appears in both roles, prefer a visible PNG.
        if name not in thumbnail_jobs or (thumbnail_jobs[name][3] and not hidden):
            thumbnail_jobs[name] = (digest, vertices, parts, hidden)
        slug = re.sub(r'[^a-z0-9_]+', '_', root.name.lower()).strip('_') or 'asset'
        # Instance names are separate from the shared model names.
        instance_hash = hashlib.sha256(root.name.encode('utf-8')).hexdigest()[:16]
        instance = f'instance_{slug[:60]}_{instance_hash}'
        x, y, z, yaw = pose
        models.append(dict(model_name=name, name=instance, static=True,
                           dispensable=False, x=x, y=y, z=z, yaw=yaw))
    if not models:
        raise RuntimeError('No models exported')
    write_thumbnails(output, thumbnail_jobs)
    floorplan_layer = write_floorplan(output, groups, args.scale, depsgraph)
    # JSON flow mappings are valid YAML; no PyYAML dependency inside Blender.
    lines = ['coordinate_system: cartesian_meters', 'name: reconstructed_lab',
             'levels:', '  L1:', '    elevation: 0.0', '    vertices: []',
             '    walls: []', '    floors: []', '    lanes: []',
             '    layers:', '      hybrid_floorplan: ' + json.dumps(floorplan_layer, allow_nan=False),
             '    models:']
    lines.extend('      - ' + json.dumps(model, allow_nan=False) for model in models)
    lines.append('lifts: {}')
    atomic_write(output / 'material_colors.json',
                 json.dumps(report, indent=2, sort_keys=True) + '\n')
    atomic_write(output / 'reconstruction.building.yaml', '\n'.join(lines) + '\n')
    print(f'Exported {len(report)} named materials, '
          f'{len({tuple(c) for c in report.values()})} distinct RGBA values.')
    print(f'Selected {len(selected)} meshes; generated {len(models)} instances.')
    print(f"Created {stats['created']} assets; reused {stats['reused']} instances.")
    print(f"Referenced {len({m['model_name'] for m in models})} unique assets.")
    print('Existing unreferenced assets were retained. Regenerate the .world before launching Gazebo.')
    print(f'Output: {output}')


if __name__ == '__main__':
    main()

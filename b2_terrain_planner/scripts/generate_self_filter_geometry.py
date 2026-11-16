#!/usr/bin/env python3
"""B2 visual OBJ/STL을 링크 좌표 경계로 추출한다. 런타임은 메시를 요구하지 않는다."""

import argparse
import hashlib
import json
from pathlib import Path
import struct
import xml.etree.ElementTree as ET

import numpy as np

from elevation_self_filter import origin_transform


def mesh_vertices(path):
    """OBJ와 binary/ASCII STL의 실제 꼭짓점을 읽는다."""
    data = path.read_bytes()
    vertices = []
    if path.suffix.lower() == '.obj':
        for line in data.decode('utf-8').splitlines():
            fields = line.split()
            if fields and fields[0] == 'v':
                vertices.append([float(value) for value in fields[1:4]])
    elif path.suffix.lower() == '.stl':
        count = 0
        if len(data) >= 84:
            count = struct.unpack_from('<I', data, 80)[0]
        if len(data) == 84 + count * 50:
            for index in range(count):
                triangle = struct.unpack_from('<9f', data, 84 + index * 50 + 12)
                vertices.extend([triangle[:3], triangle[3:6], triangle[6:9]])
        else:
            for line in data.decode('utf-8').splitlines():
                fields = line.split()
                if fields and fields[0] == 'vertex':
                    vertices.append([float(value) for value in fields[1:4]])
    else:
        raise ValueError('unsupported visual mesh: ' + str(path))
    vertices = np.asarray(vertices, dtype=float)
    if (vertices.ndim != 2 or vertices.shape[1] != 3 or not len(vertices)
            or not np.isfinite(vertices).all()):
        raise ValueError('invalid/empty visual mesh: ' + str(path))
    return vertices


def generate_geometry(urdf, mesh_dir, source_revision):
    """visual origin/scale를 반영하고 원본 해시를 함께 기록한다."""
    links = {}
    meshes = {}
    for link in ET.parse(urdf).getroot().findall('link'):
        vertices = []
        sources = []
        for visual in link.findall('visual'):
            mesh = visual.find('geometry/mesh')
            if mesh is None:
                raise ValueError('B2 visual must be a mesh: ' + link.get('name'))
            filename = Path(mesh.get('filename')).name
            path = mesh_dir / filename
            scale = np.fromstring(mesh.get('scale', '1 1 1'), sep=' ')
            if scale.shape != (3,) or not np.isfinite(scale).all() or np.any(scale == 0):
                raise ValueError('invalid mesh scale: ' + filename)
            transform = origin_transform(visual.find('origin'))
            points = mesh_vertices(path) * scale
            vertices.append(points @ transform[:3, :3].T + transform[:3, 3])
            sources.append(filename)
            meshes[filename] = hashlib.sha256(path.read_bytes()).hexdigest()
        if vertices:
            points = np.concatenate(vertices)
            links[link.get('name')] = {
                'lower': points.min(axis=0).tolist(),
                'upper': points.max(axis=0).tolist(),
                'meshes': sources,
            }
    return {
        'schema_version': 1,
        'description': 'URDF visual origin/scale를 적용한 링크 좌표 AABB; 런타임에서 링크와 함께 회전',
        'source': 'b2_deploy_ws/model/assets',
        'source_revision': source_revision,
        'urdf_sha256': hashlib.sha256(urdf.read_bytes()).hexdigest(),
        'mesh_sha256': meshes,
        'links': links,
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--urdf', required=True, type=Path)
    parser.add_argument('--mesh-dir', required=True, type=Path)
    parser.add_argument('--source-revision', required=True)
    parser.add_argument('--output', required=True, type=Path)
    args = parser.parse_args()
    document = generate_geometry(args.urdf, args.mesh_dir, args.source_revision)
    args.output.write_text(json.dumps(document, ensure_ascii=False, indent=2) + '\n',
                           encoding='utf-8')


if __name__ == '__main__':
    main()

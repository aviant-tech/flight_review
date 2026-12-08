"""Flatten the visuals of a Gazebo SDF model into one glTF binary for Cesium.

usage: sdf2glb.py <model.sdf> <mesh dir> <out.glb> [link to skip ...]
"""
import sys, os
import xml.etree.ElementTree as ET
import numpy as np
import trimesh
from trimesh.transformations import euler_matrix, translation_matrix

sdf_path, mesh_dir, out_path = sys.argv[1:4]
skip_links = set(sys.argv[4:])
root = ET.parse(sdf_path).getroot().find('model')

def pose(el):
    p = el.find('pose')
    if p is None:
        return np.eye(4)
    x, y, z, r, pi, ya = map(float, p.text.split())
    return translation_matrix([x, y, z]) @ euler_matrix(r, pi, ya, 'sxyz')

def material(vis):
    mat = vis.find('material')
    rgba = [0.5, 0.5, 0.5, 1.0]
    rough, metal = 0.7, 0.0
    if mat is not None:
        if mat.find('diffuse') is not None:
            rgba = list(map(float, mat.find('diffuse').text.split()))
        if mat.find('pbr/metal/roughness') is not None:
            rough = float(mat.find('pbr/metal/roughness').text)
        if mat.find('pbr/metal/metalness') is not None:
            metal = float(mat.find('pbr/metal/metalness').text)
    return trimesh.visual.material.PBRMaterial(
        name=vis.get('name'), baseColorFactor=rgba, metallicFactor=metal,
        roughnessFactor=rough, doubleSided=True)

scene_meshes = []
for link in root.findall('link'):
    if link.get('name') in skip_links:
        continue
    T_link = pose(link)
    for vis in link.findall('visual'):
        T = T_link @ pose(vis)
        if T[2, 3] < -1000:  # parked out of sight by a plugin (e.g. the winch line)
            continue
        geo = vis.find('geometry')
        if geo.find('mesh') is not None:
            m = geo.find('mesh')
            fname = os.path.join(mesh_dir, os.path.basename(m.find('uri').text))
            mesh = trimesh.load(fname, force='mesh')
            s = m.find('scale')
            if s is not None:
                mesh.apply_transform(np.diag(list(map(float, s.text.split())) + [1]))
        elif geo.find('box') is not None:
            mesh = trimesh.creation.box(extents=list(map(float, geo.find('box/size').text.split())))
        elif geo.find('cylinder') is not None:
            c = geo.find('cylinder')
            mesh = trimesh.creation.cylinder(radius=float(c.find('radius').text),
                                             height=float(c.find('length').text), sections=24)
        else:
            continue
        mesh.apply_transform(T)
        mesh.visual = trimesh.visual.TextureVisuals(material=material(vis))
        print(link.get('name'), vis.get('name'), mesh.bounds.round(3).tolist())
        scene_meshes.append((vis.get('name'), mesh))

# Gazebo is FLU (x fwd, y left, z up). Cesium treats a glTF 2.0 model's +Z as
# forward and +Y as up (Y_UP_TO_Z_UP after Z_UP_TO_X_UP), mapping
# (x, y, z)_gltf -> (z, x, y), so FLU in Cesium means glTF (x, y, z) = (left, up, fwd).
to_gltf = np.array([[0, 1, 0, 0], [0, 0, 1, 0], [1, 0, 0, 0], [0, 0, 0, 1]], dtype=float)
scene = trimesh.Scene()
for name, mesh in scene_meshes:
    mesh.apply_transform(to_gltf)  # origin stays at base_link, the PX4 body origin
    scene.add_geometry(mesh, node_name=name, geom_name=name)
print('bounds (gltf)', scene.bounds.round(3).tolist())
scene.export(out_path, include_normals=True)
print('wrote', out_path, os.path.getsize(out_path))

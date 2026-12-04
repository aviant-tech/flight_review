"""Flatten the visuals of a Gazebo-classic SDF model into one glTF binary for Cesium."""
import sys, os, re
import xml.etree.ElementTree as ET
import numpy as np
import trimesh
from trimesh.transformations import euler_matrix, translation_matrix, scale_matrix

sdf_path, mesh_dir, out_path = sys.argv[1:4]
COLORS = {'Gazebo/DarkGrey': [45, 45, 45, 255], 'Gazebo/Blue': [0, 0, 204, 255]}

text = open(sdf_path).read()
text = re.sub(r'\{%.*?%\}|\{\{.*?\}\}', '', text, flags=re.S)
root = ET.fromstring(text).find('model')

def pose(el):
    p = el.find('pose') if el is not None else None
    if p is None:
        return np.eye(4)
    x, y, z, r, pi, ya = map(float, p.text.split())
    return translation_matrix([x, y, z]) @ euler_matrix(r, pi, ya, 'sxyz')

scene_meshes = []
for link in root.findall('link'):
    T_link = pose(link)
    for vis in link.findall('visual'):
        T = T_link @ pose(vis)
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
        mat = vis.find('material/script/name')
        rgba = COLORS.get(mat.text if mat is not None else '', [128, 128, 128, 255])
        mesh.visual = trimesh.visual.TextureVisuals(material=trimesh.visual.material.PBRMaterial(
            name=mat.text if mat is not None else 'default',
            baseColorFactor=rgba, metallicFactor=0.1, roughnessFactor=0.7, doubleSided=True))
        print(link.get('name'), vis.get('name'), mesh.bounds.round(3).tolist())
        scene_meshes.append((vis.get('name'), mesh))

# Gazebo is FLU (x fwd, y left, z up). Cesium rotates glTF Y-up into Z-up as
# (x, y, z)_gltf -> (x, -z, y), so FLU in Cesium means glTF (x, y, z) = (fwd, up, right).
to_gltf = np.array([[1, 0, 0, 0], [0, 0, 1, 0], [0, -1, 0, 0], [0, 0, 0, 1]], dtype=float)
scene = trimesh.Scene()
for name, mesh in scene_meshes:
    mesh.apply_transform(to_gltf)
    # Center at the model origin used by PX4 (base_link), no recentring needed.
    scene.add_geometry(mesh, node_name=name, geom_name=name)
print('bounds (gltf)', scene.bounds.round(3).tolist())
scene.export(out_path, include_normals=True)
print('wrote', out_path, os.path.getsize(out_path))

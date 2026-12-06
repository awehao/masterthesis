#!/usr/bin/env python3
"""Render the robot's URDF meshes with the simulation's chassis sensors."""
from pathlib import Path
import copy
import sys
import tempfile
import xml.etree.ElementTree as ET
import numpy as np
import vtk
import yaml
from vtk.util.numpy_support import numpy_to_vtk, numpy_to_vtkIdTypeArray

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'tools'))
import render_urdf_diagram_asset as renderer


def convert_dae_to_stl(source, destination):
    ns = {'c': 'http://www.collada.org/2005/11/COLLADASchema'}
    root = ET.parse(source).getroot()
    all_vertices, all_faces = [], []
    offset = 0
    for geometry in root.findall('.//c:library_geometries/c:geometry', ns):
        mesh = geometry.find('c:mesh', ns)
        vertices = mesh.find('c:vertices', ns)
        src_id = vertices.find("c:input[@semantic='POSITION']", ns).get('source')[1:]
        src = mesh.find(f"c:source[@id='{src_id}']/c:float_array", ns)
        points = np.fromstring(src.text, sep=' ').reshape(-1, 3)
        all_vertices.append(points)
        for group in mesh.findall('c:triangles', ns):
            inputs = group.findall('c:input', ns)
            stride = max(int(i.get('offset', '0')) for i in inputs) + 1
            vertex_offset = int(next(i for i in inputs if i.get('semantic') == 'VERTEX').get('offset', '0'))
            indices = np.fromstring(group.find('c:p', ns).text, dtype=np.int64, sep=' ')
            faces = indices.reshape(-1, stride)[:, vertex_offset].reshape(-1, 3) + offset
            all_faces.append(faces)
        offset += len(points)
    points = np.concatenate(all_vertices)
    faces = np.concatenate(all_faces)
    cells = np.column_stack([np.full(len(faces), 3), faces]).astype(np.int64).ravel()
    poly = vtk.vtkPolyData()
    vtk_points = vtk.vtkPoints()
    vtk_points.SetData(numpy_to_vtk(points, deep=True))
    poly.SetPoints(vtk_points)
    vtk_cells = vtk.vtkCellArray()
    vtk_cells.SetCells(len(faces), numpy_to_vtkIdTypeArray(cells, deep=True))
    poly.SetPolys(vtk_cells)
    writer = vtk.vtkSTLWriter()
    writer.SetFileName(str(destination))
    writer.SetFileTypeToBinary()
    writer.SetInputData(poly)
    if writer.Write() != 1:
        raise RuntimeError('Unable to export camera mesh')


def main():
    sim_file, out_file = map(Path, sys.argv[1:3])
    model = ET.parse(ROOT / '第五次進度報告素材/專業示意圖/assets/wholebody_expanded.urdf')
    root = model.getroot()
    sim = ET.parse(sim_file).getroot()
    with tempfile.TemporaryDirectory() as temp:
        temp = Path(temp)
        camera_stl = temp / 'd435.stl'
        convert_dae_to_stl('/opt/ros/jazzy/share/realsense2_description/meshes/d435.dae', camera_stl)
        for link in sim.findall('link'):
            name = link.get('name')
            if name == 'lidar_link' or name.startswith('base_camera_'):
                link = copy.deepcopy(link)
                for mesh in link.findall('.//mesh'):
                    mesh.set('filename', 'file://' + str(camera_stl))
                root.append(link)
        for joint in sim.findall('joint'):
            child = joint.find('child').get('link')
            if child == 'lidar_link' or child.startswith('base_camera_'):
                root.append(copy.deepcopy(joint))
        if '--rear-bin' in sys.argv[3:]:
            spec = yaml.safe_load((ROOT / 'src/my_omnibot_description/config/rear_bin_v1.yaml').read_text())
            x, y, z = spec['outer']['center']
            hx, hy, hz = spec['outer']['half']
            wall, bottom = spec['wall'], spec['bottom']
            link = ET.SubElement(root, 'link', name='presentation_rear_bin')
            for position, size in [
                ((0, 0, -hz + bottom / 2), (2*hx, 2*hy, bottom)),
                ((-hx + wall/2, 0, 0), (wall, 2*hy, 2*hz)),
                ((hx - wall/2, 0, 0), (wall, 2*hy, 2*hz)),
                ((0, -hy + wall/2, 0), (2*hx-2*wall, wall, 2*hz)),
                ((0, hy - wall/2, 0), (2*hx-2*wall, wall, 2*hz)),
            ]:
                visual = ET.SubElement(link, 'visual')
                ET.SubElement(visual, 'origin', xyz=' '.join(map(str, position)), rpy='0 0 0')
                geom = ET.SubElement(visual, 'geometry')
                ET.SubElement(geom, 'box', size=' '.join(map(str, size)))
            joint = ET.SubElement(root, 'joint', name='presentation_rear_bin_joint', type='fixed')
            ET.SubElement(joint, 'parent', link='base_theta_link')
            ET.SubElement(joint, 'child', link='presentation_rear_bin')
            ET.SubElement(joint, 'origin', xyz=f'{x} {y} {z}', rpy='0 0 0')
        combined = temp / 'combined.urdf'
        model.write(combined, encoding='utf-8', xml_declaration=True)
        renderer.render(combined, out_file, base_color=[.38, .23, .39])


if __name__ == '__main__':
    main()

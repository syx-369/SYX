#!/usr/bin/python3
"""Adapt upstream Lite3 mesh URIs for RViz without modifying vendor files."""
import sys
import xml.etree.ElementTree as ET
from pathlib import Path


def source_urdf():
    return Path(__file__).resolve().parents[3] / 'third_party/deep_robotics_model/Lite3/urdf/Lite3.urdf'


def description():
    source = source_urdf()
    root = ET.parse(source).getroot()
    for mesh in root.iter('mesh'):
        path = (source.parent / mesh.get('filename')).resolve()
        if not path.is_file():
            raise FileNotFoundError(path)
        mesh.set('filename', path.as_uri())
    # The STL files have no embedded colors. Set display materials only.
    for link in root.findall('link'):
        name = link.get('name')
        color = '0.82 0.85 0.88 1' if name == 'TORSO' else '0.27 0.30 0.34 1'
        if name.endswith('_THIGH'):
            color = '0.65 0.69 0.73 1'
        for visual in link.findall('visual'):
            old = visual.find('material')
            if old is not None:
                visual.remove(old)
            material = ET.SubElement(visual, 'material', name='display_'+name)
            ET.SubElement(material, 'color', rgba=color)
        # Foot links in the upstream URDF have collision spheres but no visual.
        if name.endswith('_FOOT') and link.find('visual') is None:
            sphere = link.find('collision/geometry/sphere')
            if sphere is not None:
                visual = ET.SubElement(link, 'visual')
                geometry = ET.SubElement(visual, 'geometry')
                ET.SubElement(geometry, 'sphere', radius=sphere.get('radius'))
                material = ET.SubElement(visual, 'material', name='display_'+name)
                ET.SubElement(material, 'color', rgba='0.08 0.08 0.08 1')
    return ET.tostring(root, encoding='unicode')


if __name__ == '__main__':
    sys.stdout.write(description())

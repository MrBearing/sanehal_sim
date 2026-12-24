"""Place one inclined box on the first leg of the standard course."""
import math
from pathlib import Path
import sys
import xml.etree.ElementTree as ET


def make_world(source, destination, ramp):
    tree = ET.parse(source)
    if ramp:
        length, thickness, pitch = 1.15, 0.08, 0.06
        # The lower edge of the sloping top face meets the floor at x=0.20 m.
        x = 0.2 + length / 2 * math.cos(pitch) + thickness / 2 * math.sin(pitch)
        z = length / 2 * math.sin(pitch) - thickness / 2 * math.cos(pitch)
        model = ET.SubElement(tree.find('world'), 'model', name='incline')
        ET.SubElement(model, 'static').text = 'true'
        ET.SubElement(model, 'pose').text = f'{x} 0.45 {z} 0 {-pitch} 0'
        link = ET.SubElement(model, 'link', name='ramp')
        for kind in ('collision', 'visual'):
            box = ET.SubElement(ET.SubElement(ET.SubElement(link, kind, name=kind),
                                              'geometry'), 'box')
            ET.SubElement(box, 'size').text = f'{length} 1.8 {thickness}'
    tree.write(destination, encoding='utf-8', xml_declaration=True)


if __name__ == '__main__':
    make_world(Path(sys.argv[1]), Path('/results/world.sdf'), sys.argv[2] == 'ramp')

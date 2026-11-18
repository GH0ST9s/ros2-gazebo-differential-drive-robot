
import xml.etree.ElementTree as ET
from copy import deepcopy

file_path = "robot.urdf"

tree = ET.parse(file_path)
root = tree.getroot()

for link in root.findall("link"):

    # Avoid adding duplicate collision elements.
    if link.findall("collision"):
        continue

    visuals = link.findall("visual")

    for visual in visuals:
        collision = ET.Element("collision")

        # Copy the visual origin and geometry.
        for tag in ("origin", "geometry"):
            element = visual.find(tag)

            if element is not None:
                collision.append(deepcopy(element))

        link.append(collision)

ET.indent(root, space="    ")
tree.write(file_path, encoding="utf-8", xml_declaration=True)

print("Collision geometry added successfully.")

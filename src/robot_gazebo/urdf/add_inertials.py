import re

file_path = "robot.urdf"

with open(file_path, "r") as file:
    urdf = file.read()

def add_inertial(match):
    link_name = match.group(1)
    opening_tag = match.group(0)

    # Temporary mass and inertia values.
    # These are placeholders for getting the model into Gazebo.
    if "wheel" in link_name:
        mass = 0.5
        inertia = 0.02
    elif link_name == "base_link":
        mass = 10.0
        inertia = 1.0
    else:
        mass = 0.3
        inertia = 0.01

    inertial = f"""
        <inertial>
            <mass value="{mass}"/>
            <inertia
                ixx="{inertia}" ixy="0" ixz="0"
                iyy="{inertia}" iyz="0"
                izz="{inertia}"/>
        </inertial>
"""

    return opening_tag + inertial

urdf = re.sub(
    r'<link name="([^"]+)">',
    add_inertial,
    urdf
)

with open(file_path, "w") as file:
    file.write(urdf)

print("Added inertial data to all links.")
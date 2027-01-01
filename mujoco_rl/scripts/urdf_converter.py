import re
from pathlib import Path
import mujoco, trimesh

repo = Path(__file__).resolve().parents[2]        # ROBOTIC_ARM_
base = repo / "src/bcr_arm_description"
out = repo / "mujoco_rl/models/robot.xml"

for f in (base / "meshes").glob("*.dae"):
    trimesh.load(f, force="mesh").export(f.with_suffix(".stl"))

urdf = (base / "urdf/robots/bcr_arm.urdf").read_text()
urdf = re.sub(r"package://bcr_arm_description/meshes/([^\"]+)\.dae", r"\1.stl", urdf)
options = f'<mujoco><compiler meshdir="{base}/meshes" discardvisual="false" balanceinertia="true"/></mujoco>'
urdf = re.sub(r"(<robot[^>]*>)", lambda m: m.group(1) + options, urdf, count=1)

model = mujoco.MjModel.from_xml_string(urdf)
mujoco.mj_saveLastXML(str(out), model)

# make the mesh path relative, so it works on any computer
out.write_text(out.read_text().replace(f"{base}/meshes", "../../src/bcr_arm_description/meshes"))
print("saved", out)
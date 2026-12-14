from pathlib import Path
import re
import shutil

root = Path('/mnt/f/ROS2/serving_robot_team/team_project')
path = root / 'ros_ws/src/cafe_autonomy/cafe_autonomy/map_odom_guard.py'
text = path.read_text()
text = text.replace('from rclpy.node import Node', 'from rclpy.node import Node\nfrom rclpy.duration import Duration')
text = text.replace('("known_radius_m", 0.75),', '("transform_tolerance_s", 0.3),\n            ("known_radius_m", 0.75),')
text = text.replace('self.radius = float(self.get_parameter("known_radius_m").value)',
                    'self.transform_tolerance = float(self.get_parameter("transform_tolerance_s").value)\n        if not math.isfinite(self.transform_tolerance) or not 0.0 < self.transform_tolerance <= 1.0:\n            raise ValueError("TF validity tolerance must be in (0, 1] seconds")\n        self.radius = float(self.get_parameter("known_radius_m").value)')
text = text.replace('t.header.stamp = self.get_clock().now().to_msg()',
    '# Match AMCL-style transform validity across the 10 Hz publish interval.\n'
    '        # A pose stamped between broadcasts must not fail future extrapolation.\n'
    '        t.header.stamp = (self.get_clock().now() + Duration(seconds=self.transform_tolerance)).to_msg()')
path.write_text(text)
launch = root / 'ros_ws/src/cafe_autonomy/launch/team.launch.py'
text = launch.read_text().replace("'known_radius_m':guard['known_radius_m'],",
    "'transform_tolerance_s':guard.get('transform_tolerance_s',0.3),\n                'known_radius_m':guard['known_radius_m'],")
launch.write_text(text)
config = root / 'config/integration/system.yaml'
text = config.read_text().replace('localization_guard:\n  enabled: true\n',
                                 'localization_guard:\n  enabled: true\n  transform_tolerance_s: 0.3\n')
config.write_text(text)

package = root / 'ros_ws/src/serving_robot_person_simulator'
assets = package / 'serving_robot_person_simulator/assets'
mesh = assets / 'standing.dae'
text = mesh.read_text()
files = re.findall(r'<init_from>\.\./materials/textures/([^<]+)</init_from>', text)
assert len(files) == 9, files
textures = assets / 'textures'
textures.mkdir(exist_ok=True)
cache = Path.home() / '.gz/fuel/fuel.gazebosim.org/openrobotics/models/standing%20person/3/materials/textures'
for name in files:
    shutil.copy2(cache / name, textures / name)
text = re.sub(r'<init_from>\.\./materials/textures/([^<]+)</init_from>', r'<init_from>textures/\1</init_from>', text)
mesh.write_text(text)
setup = package / 'setup.py'
setup.write_text(setup.read_text().replace("['assets/standing.dae']", "['assets/standing.dae', 'assets/textures/*.png', 'assets/SOURCE.md']"))
source = assets / 'SOURCE.md'
source.write_text(source.read_text() + '\nThe nine referenced PNG textures are included from the same Fuel model version 3. '
                  'Only COLLADA image paths are changed to package-relative `textures/`; mesh geometry and collision dimensions are unchanged.\n')
test = root / 'tests/integration/test_map_odom_guard.py'
test.write_text(test.read_text() + '''

def test_tf_covers_requests_between_publish_intervals():
    from types import SimpleNamespace
    from rclpy.time import Time
    rclpy.init()
    node = MapOdomGuard()
    sent = []
    try:
        node.broadcaster = SimpleNamespace(sendTransform=sent.append)
        before = node.get_clock().now().nanoseconds
        node.publish()
        after = node.get_clock().now().nanoseconds
        stamp = Time.from_msg(sent[0].header.stamp).nanoseconds
        assert before + 300_000_000 <= stamp <= after + 300_000_000
        node.pending_initial_pose = True
        node.publish()
        assert len(sent) == 1
    finally:
        node.destroy_node()
        rclpy.shutdown()
''')
(package / 'tests/test_asset_textures.py').write_text('''"""Every texture used by the bundled person visual must survive a fresh clone."""
from pathlib import Path
import xml.etree.ElementTree as ET


def test_person_visual_has_all_referenced_textures():
    mesh = Path(__file__).resolve().parents[1] / 'serving_robot_person_simulator/assets/standing.dae'
    ns = {'c': 'http://www.collada.org/2005/11/COLLADASchema'}
    images = ET.parse(mesh).findall('.//c:library_images/c:image/c:init_from', ns)
    assert len(images) == 9
    for image in images:
        texture = (mesh.parent / image.text).resolve()
        assert texture.is_relative_to(mesh.parent.resolve())
        assert texture.read_bytes().startswith(bytes.fromhex('89504e470d0a1a0a'))
''')
print('Fixed TF validity window and bundled all nine person textures.')

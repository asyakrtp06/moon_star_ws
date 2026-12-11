import math
from gazebo_msgs.srv import SpawnEntity

DOT_SDF = """<?xml version='1.0'?>
<sdf version='1.6'>
  <model name='{name}'>
    <static>true</static>
    <link name='l'>
      <visual name='v'>
        <geometry><sphere><radius>0.05</radius></sphere></geometry>
        <material><ambient>{color} 1</ambient><diffuse>{color} 1</diffuse></material>
      </visual>
    </link>
  </model>
</sdf>"""


class Trail:
    def __init__(self, node, prefix, spacing=0.12, z=1.03, color='1 0.9 0'):
        self.node = node
        self.prefix = prefix
        self.spacing = spacing
        self.z = z
        self.color = color
        self.count = 0
        self.last = None
        self.cli = node.create_client(SpawnEntity, '/spawn_entity')

    def update(self, x, y):
        if self.last is not None and \
                math.hypot(x - self.last[0], y - self.last[1]) < self.spacing:
            return
        if not self.cli.service_is_ready():
            return
        self.last = (x, y)
        req = SpawnEntity.Request()
        req.name = f'{self.prefix}_{self.count}'
        req.xml = DOT_SDF.format(name=req.name, color=self.color)
        req.initial_pose.position.x = float(x)
        req.initial_pose.position.y = float(y)
        req.initial_pose.position.z = float(self.z)
        self.cli.call_async(req)
        self.count += 1

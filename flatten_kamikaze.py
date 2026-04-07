import xml.etree.ElementTree as ET

# Load x500_base which has all the physical links (base_link, rotor_0, etc.)
base_tree = ET.parse('/home/pranjal/PX4-Autopilot/Tools/simulation/gz/models/x500_base/model.sdf')
base_model = base_tree.getroot().find('model')

# Change model name to x500_kamikaze
base_model.set('name', 'x500_kamikaze')

# Scale meshes 4.0 inside visual elements ONLY (to make it look massive but physics untouched)
scale_factor = 4.0
for visual in base_model.findall('.//visual'):
    for mesh in visual.findall('.//mesh'):
        scale = mesh.find('scale')
        if scale is not None and scale.text:
            parts = [float(x) * scale_factor for x in scale.text.split()]
            scale.text = ' '.join(map(str, parts))

# Get base_link so we can append our custom glow FX to it
base_link = base_model.find(".//link[@name='base_link']")

# Append custom kamikaze visual/particles directly to base_link
kamikaze_fx = ET.fromstring('''
<visual name="glow_aura">
  <pose>0 0 0.1 0 0 0</pose>
  <geometry><sphere><radius>1.8</radius></sphere></geometry>
  <material>
    <ambient>1.0 0.1 0.1 0.3</ambient>
    <diffuse>1.0 0.1 0.1 0.3</diffuse>
    <emissive>1.0 0.1 0.1 0.6</emissive>
  </material>
  <transparency>0.5</transparency>
</visual>
''')
base_link.append(kamikaze_fx)

thrust_trail = ET.fromstring('''
<particle_emitter name="thrust_trail" type="point">
  <pose>0 0 0.1 0 0 0</pose>
  <emitting>true</emitting>
  <size>1 1 1</size>
  <particle_size>0.4 0.4 0.4</particle_size>
  <lifetime>1.5</lifetime>
  <rate>60</rate>
  <min_velocity>0</min_velocity>
  <max_velocity>0</max_velocity>
  <color_start>1.0 0.5 0.0 0.8</color_start>
  <color_end>1.0 0.0 0.0 0.0</color_end>
  <scale_rate>0.7</scale_rate>
  <material>
    <diffuse>1.0 0.5 0.0 1.0</diffuse>
    <emissive>1.0 0.5 0.0 1.0</emissive>
  </material>
</particle_emitter>
''')
base_link.append(thrust_trail)

# Now grab all the motor plugins from the x500 level
x500_tree = ET.parse('/home/pranjal/PX4-Autopilot/Tools/simulation/gz/models/x500/model.sdf')
x500_model = x500_tree.getroot().find('model')
for plugin in x500_model.findall('plugin'):
    base_model.append(plugin)

# Save the flattened monolithic model
base_tree.write('/home/pranjal/drone_swarm_project/worlds/models/x500_kamikaze/model.sdf')

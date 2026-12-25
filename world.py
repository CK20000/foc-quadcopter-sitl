"""Generate the native SDF. All sizes are in metres and masses in kg."""
import argparse
from math import atan2, cos, hypot, pi, sin
from pathlib import Path
import xml.etree.ElementTree as ET

MASS = 0.650
J = 0.005
ARM = 0.115  # projected arm, not centre-to-hub distance
HUB = 0.025
HUB_J = (5e-6, 5e-6, 8e-6)
XY = [(-ARM, -ARM), (ARM, -ARM), (-ARM, ARM), (ARM, ARM)]
SPIN = [-1, 1, 1, -1]
RADIUS = 0.0635
CARBON = (0.042, 0.060, 0.092)
GRAPHITE = (0.115, 0.154, 0.205)
METAL = (0.48, 0.56, 0.65)
TEAL = (0.04, 0.79, 0.73)
GOLD = (1.0, 0.48, 0.052)
CORAL = (0.93, 0.14, 0.09)
WHITE = (0.91, 0.94, 0.98)


def tag(parent, kind, value=None, **attrs):
    el = ET.SubElement(parent, kind, **attrs)
    if value is not None:
        if isinstance(value, (list, tuple)):
            value = ' '.join(f'{v:.12g}' for v in value)
        el.text = str(value)
    return el


def solid(link, name, pose, size, color, shape='box', alpha=1.0, glow=False):
    visual = tag(link, 'visual', name=name)
    tag(visual, 'pose', pose if len(pose) == 6 else (*pose, 0, 0, 0))
    form = tag(tag(visual, 'geometry'), shape)
    if shape == 'box':
        tag(form, 'size', size)
    else:
        tag(form, 'radius', size[0])
        if shape == 'cylinder':
            tag(form, 'length', size[1])
    material = tag(visual, 'material')
    tag(material, 'diffuse', (*color, 1))
    tag(material, 'ambient', (*color, 1))
    tag(material, 'specular', (.19, .2, .24, 1))
    if glow:
        tag(material, 'emissive', (*color, 1))
    if alpha < 1:
        tag(visual, 'transparency', 1 - alpha)
        tag(visual, 'cast_shadows', 'false')
    return visual


def inertia(link, mass, diagonal):
    el = tag(link, 'inertial')
    tag(el, 'mass', mass)
    tensor = tag(el, 'inertia')
    for key, value in zip(('ixx', 'iyy', 'izz'), diagonal):
        tag(tensor, key, f'{value:.12g}')


def airframe(world, height):
    model = tag(world, 'model', name='quad', canonical_link='base_link')
    tag(model, 'pose', (0, 0, height, 0, 0, 0))
    base = tag(model, 'link', name='base_link')
    # Subtract four fixed hubs, including their parallel-axis terms.
    radial = HUB * ARM ** 2
    base_j = (J - 4 * (HUB_J[0] + radial), J - 4 * (HUB_J[1] + radial),
              J - 4 * (HUB_J[2] + 2 * radial))
    inertia(base, MASS - 4 * HUB, base_j)
    solid(base, 'belly', (0, 0, -.009), (.148, .061, .022), CARBON)
    for idx, z in enumerate((-.021, .009)):
        solid(base, f'plate_{idx}', (0, 0, z), (.166, .071, .004), GRAPHITE)
    solid(base, 'pack', (-.004, 0, .029), (.110, .045, .036), METAL)
    for idx, x in enumerate((-.034, .028)):
        solid(base, f'strap_{idx}', (x, 0, .030), (.014, .048, .039), CARBON)
        solid(base, f'buckle_{idx}', (x, 0, .051), (.015, .021, .003), TEAL)
    solid(base, 'nose', (.075, 0, .009), (.023, .047, .039), GOLD)
    solid(base, 'lens', (.090, 0, .012, 0, pi/2, 0), (.014, .014), GRAPHITE, 'cylinder')
    solid(base, 'glass', (.098, 0, .012, 0, pi/2, 0), (.010, .003), CARBON, 'cylinder')
    solid(base, 'tail_light', (-.085, 0, -.005), (.006, .054, .012), CORAL, glow=True)
    for m, (x, y) in enumerate(XY):
        paint = GOLD if x > 0 else TEAL
        angle = atan2(y, x)
        solid(base, f'arm_{m}', (x/2, y/2, -.013, 0, 0, angle),
              (hypot(x, y), .021, .012), GRAPHITE)
        solid(base, f'inlay_{m}', (x*.66, y*.66, -.006, 0, 0, angle),
              (.074, .006, .002), paint)
        solid(base, f'skid_{m}', (x*.77, y*.77, -.032), (.0095, .026), CARBON, 'cylinder')
        solid(base, f'shoe_{m}', (x*.77, y*.77, -.045), (.0105, .006), paint, 'cylinder')
        solid(base, f'stator_{m}', (x, y, -.003), (.017, .020), CARBON, 'cylinder')
        solid(base, f'winding_{m}', (x, y, .007), (.0165, .006), GOLD, 'cylinder')
        rotor = tag(model, 'link', name=f'rotor_{m}')
        tag(rotor, 'pose', (x, y, 0, 0, 0, 0))
        inertia(rotor, HUB, HUB_J)
        solid(rotor, 'bell', (0, 0, .012), (.017, .009), GRAPHITE, 'cylinder')
        solid(rotor, 'nut', (0, 0, .025), (.0055, .010), METAL, 'cylinder')
        solid(rotor, 'swept_area', (0, 0, .021), (RADIUS, .0008), paint, 'cylinder', .115)
        for i in range(3):
            a = i * 2 * pi / 3 + .61 * m
            def blade_pose(r):
                return (r * cos(a), r * sin(a), .022, SPIN[m] * .2, 0, a)
            solid(rotor, f'blade_{i}', blade_pose(.030), (.058, .012, .002), CARBON)
            solid(rotor, f'tip_{i}', blade_pose(.059), (.008, .012, .002), paint)
        joint = tag(model, 'joint', name=f'mount_{m}', type='fixed')
        tag(joint, 'parent', 'base_link')
        tag(joint, 'child', f'rotor_{m}')
    return model


def collision(parent, name, pose, size, cylinder=False):
    body = tag(parent, 'collision', name='hit_' + name)
    tag(body, 'pose', pose if len(pose) == 6 else (*pose, 0, 0, 0))
    geometry = tag(body, 'geometry')
    if cylinder:
        shape = tag(geometry, 'cylinder')
        tag(shape, 'radius', size[0])
        tag(shape, 'length', size[1])
    else:
        tag(tag(geometry, 'box'), 'size', size)
    return body


def colliders(model):
    base = model.find("link[@name='base_link']")
    collision(base, 'stack', (0, 0, -.006), (.17, .071, .034))
    collision(base, 'battery', (-.004, 0, .030), (.11, .048, .041))
    collision(base, 'camera', (.081, 0, .010), (.034, .047, .040))
    for m, (x, y) in enumerate(XY):
        collision(base, f'beam_{m}', (x/2, y/2, -.013, 0, 0, atan2(y, x)),
                  (hypot(x, y), .021, .012))
        collision(base, f'can_{m}', (x, y, .002), (.017, .029), True)
        # Spherical shoes avoid an overconstrained four-flat-foot contact patch.
        shoe = tag(base, 'collision', name=f'foot_{m}')
        tag(shoe, 'pose', (x*.77, y*.77, -.038, 0, 0, 0))
        tag(tag(tag(shoe, 'geometry'), 'sphere'), 'radius', .010)
        link = model.find(f"link[@name='rotor_{m}']")
        collision(link, f'prop_{m}', (0, 0, .022), (RADIUS, .005), True)


def fixed(world, name, point=(0, 0, 0)):
    model = tag(world, 'model', name=name)
    tag(model, 'static', 'true')
    tag(model, 'pose', (*point, 0, 0, 0))
    return tag(model, 'link', name='structure')


def block(link, name, pose, size, color):
    solid(link, name, pose, size, color)
    collision(link, name, pose, size)


def course(world):
    scene = tag(world, 'scene')
    tag(scene, 'ambient', (.54, .58, .64, 1))
    tag(scene, 'background', (.63, .78, .88, 1))
    tag(scene, 'shadows', 'false')
    tag(scene, 'grid', 'false')
    sun = tag(world, 'light', type='directional', name='sun')
    tag(sun, 'cast_shadows', 'false')
    tag(sun, 'direction', (.42, .5, -1))
    tag(sun, 'diffuse', (.99, .97, .9, 1))
    tag(sun, 'specular', (.3, .3, .31, 1))
    floor = fixed(world, 'apron')
    block(floor, 'concrete', (0, 0, -.10), (500, 500, .20), (.26, .32, .36))
    # Paint only: no collision seams at the markings.
    for i in range(-8, 9):
        solid(floor, f'east_{i}', (0, 2*i, .0001), (32, .016, .0002), METAL)
        solid(floor, f'north_{i}', (2*i, 0, .0001), (.016, 32, .0002), METAL)
    solid(floor, 'pad', (0, 0, .0004), (.74, .00035), CARBON, 'cylinder')
    solid(floor, 'pad_rim', (0, 0, .0007), (.67, .00035), TEAL, 'cylinder')
    solid(floor, 'pad_centre', (0, 0, .001), (.632, .00035), GRAPHITE, 'cylinder')
    for side in (-1, 1):
        solid(floor, f'leg_{side}', (0, .168*side, .0013), (.440, .045, .0003), WHITE)
        solid(floor, f'pointer_{side}', (.47, side*.052, .0013, 0, 0, -side*pi/4),
              (.170, .042, .0003), GOLD)
    solid(floor, 'bar', (0, 0, .0014), (.046, .3, .0003), WHITE)
    for n, (x, y, gap, height) in enumerate([(3, 0, 1.65, 2.1), (7, 1, 1.45, 1.8),
                                            (11, -1, 1.2, 1.6), (-5, 0, 2.2, 2.4)]):
        gate = fixed(world, f'hoop_{n}', (x, y, 0))
        edge = gap/2 + .055
        for side in (-1, 1):
            col = TEAL if side == 1 else GOLD
            block(gate, f'upright_{side}', (0, side*edge, height/2), (.13, .11, height), col)
            block(gate, f'base_{side}', (0, side*edge, .06), (.48, .26, .12), CARBON)
            for k in range(3):
                solid(gate, f'tick_{side}_{k}', (0, side*edge, .45+.5*k), (.132, .112, .065), WHITE)
        block(gate, 'arch', (0, 0, height+.065), (.13, gap+.22, .13), CARBON)
        for j in range(n+1):
            solid(gate, f'index_{j}', (0, (j-n/2)*.11, height+.065), (.132, .065, .12), WHITE)
    mast = fixed(world, 'windsock_mast', (3, 1.47, 0))
    solid(mast, 'pole', (0, 0, 1.23), (.024, 2.46), METAL, 'cylinder')
    collision(mast, 'pole', (0, 0, 1.23), (.024, 2.46), True)
    for n, (x, y) in enumerate([(-2, 3), (0, 4), (2, 3), (4, 4), (6, 3), (8, 4)]):
        pylon = fixed(world, f'slalom_{n}', (x, y, 0))
        solid(pylon, 'post', (0, 0, 1.35), (.11, 2.7), GOLD, 'cylinder')
        collision(pylon, 'post', (0, 0, 1.35), (.11, 2.7), True)
        for j in range(4):
            solid(pylon, f'band_{j}', (0, 0, .6*j+.45), (.111, .18), CARBON, 'cylinder')
    for n, (x, y, h) in enumerate([(-2, -3, .9), (-.8, -3, 1.55), (2.2, -3.7, .75),
                                   (6.5, -4, 1.85), (10, 3, 1.25)]):
        crate = fixed(world, f'crate_{n}', (x, y, 0))
        block(crate, 'body', (0, 0, h/2), (1.1, 1.1, h), GRAPHITE)
        for s in (-1, 1):
            solid(crate, f'tape_{s}', (s*.4, 0, h/2), (.08, 1.106, h+.004), GOLD)
        solid(crate, 'top_edge', (0, 0, h-.04), (1.105, 1.105, .06), TEAL)
    wall = fixed(world, 'backstop', (14, 0, 0))
    block(wall, 'wall', (0, 0, 1.7), (.2, 13, 3.4), GRAPHITE)
    for i in range(1, 7):
        solid(wall, f'height_{i}', (-.101, 0, i*.5), (.006, 12, .022), METAL)
    for j in range(-5, 6):
        solid(wall, f'stripe_{j}', (-.106, j, 3.16, -.53, 0, 0), (.012, .24, .45), CORAL)


def visual_world(scene):
    """Use the exact same scene in an independent, render-only Gazebo server."""
    world = scene.find('world')
    world.set('name', 'cockpit')
    physics = world.find('physics')
    physics.find('max_step_size').text = '0.016666667'
    physics.find('real_time_factor').text = '1.0'
    for plugin in world.findall('plugin'):
        world.remove(plugin)
    tag(world, 'plugin', filename='libfoc_view.so', name='quad::Viewer')
    tag(world, 'plugin', filename='gz-sim-scene-broadcaster-system',
        name='gz::sim::systems::SceneBroadcaster')
    # This flag is a display of wind direction, not an additional rigid body.
    flag = tag(world, 'model', name='windsock')
    tag(flag, 'pose', (3, 1.47, 2.46, 0, pi/2, 0))
    sock = tag(flag, 'link', name='streamer')
    for i in range(5):
        solid(sock, f'section_{i}', (.05+i*.09, 0, 0, 0, pi/2, 0),
              (.074-i*.010, .091), WHITE if i % 2 else CORAL, 'cylinder')
    gui = tag(world, 'gui', fullscreen='0')
    view = tag(gui, 'plugin', filename='MinimalScene', name='Flight Lab')
    props = tag(view, 'gz-gui')
    tag(props, 'property', 'false', type='bool', key='showTitleBar')
    tag(props, 'property', 'docked', type='string', key='state')
    tag(view, 'engine', 'ogre2')
    tag(view, 'scene', 'scene')
    tag(view, 'camera_pose', (-.56, -.34, .39, 0, .482, .546))
    clip = tag(view, 'camera_clip')
    tag(clip, 'near', .015)
    tag(clip, 'far', 520)
    for plugin in ('GzSceneManager', 'InteractiveViewControl', 'CameraTracking',
                   'SelectEntities', 'EntityContextMenuPlugin', 'Screenshot'):
        item = tag(gui, 'plugin', filename=plugin, name=plugin)
        properties = tag(item, 'gz-gui')
        tag(properties, 'property', 'floating', type='string', key='state')
        for key in ('height', 'width'):
            tag(properties, 'property', '5', type='double', key=key)
        for key in ('resizable', 'showTitleBar'):
            tag(properties, 'property', 'false', type='bool', key=key)
        if plugin == 'CameraTracking':
            tag(item, 'follow_target', 'quad')
            tag(item, 'follow_offset', (-.56, -.34, .34))
            tag(item, 'follow_pgain', 0.12)
    ET.indent(scene, space='  ')
    return scene


def make_world(scenario, target=0, wind=False):
    sdf = ET.Element('sdf', version='1.10')
    world = tag(sdf, 'world', name='flight_lab')
    tag(world, 'gravity', (0, 0, -9.80665))
    physics = tag(world, 'physics', name='fixed_step', type='ignored')
    # The Gazebo host can dispatch a small batch of native DART steps. Body,
    # plants, contact feedback, RC and FDM still advance on each 125 us step.
    tag(physics, 'max_step_size', '0.001' if scenario == 'field' else '0.000125')
    tag(physics, 'real_time_factor', '0')
    if wind:
        tag(tag(world, 'wind'), 'linear_velocity', (1.0, 2.0, 0.0))
    height = {'field': .0482, 'air': 200., 'impact': 3.0, 'stand': 3.0}[scenario]
    model = airframe(world, height)
    if scenario == 'field':
        colliders(model)
        course(world)
    elif scenario == 'impact':
        colliders(model)
        if target >= 0:
            x, y = XY[target]
            x += (.050 if x > 0 else -.050)
            pin = fixed(world, 'strike_pin', (x, y, 0))
            block(pin, 'peg', (0, 0, 1.5), (.011, .011, 3.), GOLD)
    system = tag(world, 'plugin', filename='libfoc_quad.so', name='quad::System')
    if wind:
        tag(system, 'gust', (-2.0, 4.0, 1.2))
    ET.indent(sdf, space='  ')
    return ET.ElementTree(sdf)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output', type=Path)
    parser.add_argument('--scenario', choices=('stand', 'field', 'air', 'impact'), default='stand')
    parser.add_argument('--target', type=int, default=0, choices=range(-1, 4))
    parser.add_argument('--wind', action='store_true')
    parser.add_argument('--viewer', action='store_true')
    options = parser.parse_args()
    options.output.parent.mkdir(parents=True, exist_ok=True)
    scene = make_world(options.scenario, options.target, options.wind)
    if options.viewer:
        visual_world(scene)
    scene.write(options.output, encoding='utf-8', xml_declaration=True)

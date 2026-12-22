#!/usr/bin/env python3
"""Generate the M1 Fortress worlds and their metric ground truth in world metres."""
import json
from pathlib import Path
from xml.etree import ElementTree as ET

WORLDS = Path(__file__).resolve().parents[1] / 'worlds'
TIERS = ('tier1_thin_legs', 'tier2_floor_clutter', 'tier3_dynamic_humans', 'tier4_extreme_lab')


def element(parent, tag, text=None, **attrs):
    node = ET.SubElement(parent, tag, attrs)
    if text is not None:
        node.text = str(text)
    return node


def plugin(parent, library, system):
    return element(parent, 'plugin', filename=f'ignition-gazebo-{library}-system',
                   name=f'ignition::gazebo::systems::{system}')


def solid(link, name, x, y, z, h, color, *, radius=None, sx=None, sy=None):
    for kind in ('collision', 'visual'):
        part = element(link, kind, name=f'{name}_{kind}')
        element(part, 'pose', f'{x:g} {y:g} {z:g} 0 0 0')
        geom = element(part, 'geometry')
        if radius:
            cyl = element(geom, 'cylinder')
            element(cyl, 'radius', radius)
            element(cyl, 'length', h)
        else:
            element(element(geom, 'box'), 'size', f'{sx:g} {sy:g} {h:g}')
        if kind == 'visual':
            material = element(part, 'material')
            for field in ('ambient', 'diffuse'):
                element(material, field, color + ' 1')


def generate(tier):
    size = 8 if tier == 4 else 6
    half = size / 2
    meta = dict(size=size, spawn=[-2, 0, 0], walls=[], legs=[], clutter=[], actors=[])
    sdf = ET.Element('sdf', version='1.8')
    world = element(sdf, 'world', name='lab')
    for library, system in [('physics', 'Physics'), ('user-commands', 'UserCommands'),
                            ('scene-broadcaster', 'SceneBroadcaster'), ('sensors', 'Sensors'),
                            ('imu', 'Imu')]:
        p = plugin(world, library, system)
        if library == 'sensors':
            element(p, 'render_engine', 'ogre')
    physics = element(world, 'physics', name='lab_physics', type='ignored')
    element(physics, 'max_step_size', .002)
    element(physics, 'real_time_factor', 1)
    sun = element(world, 'light', name='sun', type='directional')
    element(sun, 'cast_shadows', 'false')
    element(sun, 'direction', '-0.4 0.2 -1')
    element(sun, 'diffuse', '.8 .8 .8 1')
    lab = element(world, 'model', name='lab_fixtures')
    element(lab, 'static', 'true')
    link = element(lab, 'link', name='fixtures')
    solid(link, 'floor', 0, 0, -.05, .1, '.47 .51 .53', sx=size, sy=size)

    def wall(x, y, sx, sy):
        box = dict(name=f'wall_{len(meta["walls"])}', x=x, y=y, sx=sx, sy=sy)
        meta['walls'].append(box)
        solid(link, **box, z=1.25, h=2.5, color='.78 .81 .82')

    def furniture(name, x, y, h, radius, offsets, top=None):
        for i, (dx, dy) in enumerate(offsets):
            leg = dict(name=f'{name}_leg_{i}', x=round(x+dx, 4), y=round(y+dy, 4), radius=radius, h=h)
            meta['legs'].append(leg)
            solid(link, **leg, z=h/2, color='.15 .19 .24')
        if top:
            color = '.12 .4 .49' if name.startswith('chair') else '.72 .48 .26'
            solid(link, name, x, y, h, .04, color, sx=top[0], sy=top[1])
        else:
            solid(link, name, x, y, h, .08, '.24 .27 .32', radius=.19)

    for sign in (-1, 1):
        wall(sign*(half+.05), 0, .1, size)
        wall(0, sign*(half+.05), size, .1)
    if tier == 4:
        wall(-3.12, 2.26, 1.76, .10)
        wall(2.78, -.56, .10, 2.2)
        wall(3.39, 1.28, 1.22, .10)

    # Nearest bench and chair legs leave 0.52 m clear (0.49 m in tier 4).
    corners = [(i, j) for i in (-1, 1) for j in (-1, 1)]
    for i, sign in enumerate((-1, 1)):
        for j, x in enumerate((-.2, -1.26, -2.32)):
            furniture(f'chair_{3*i+j}', x, sign*2.53, .45, .015,
                      [(a*.19, b*.19) for a, b in corners], (.42, .42))
        furniture(f'table_{i}', 1.095 if tier == 4 else 1.125, sign*2.53, .72, .02,
                  [(a*.58, b*.32) for a, b in corners], (1.22, .70))
    tripods = [(2.5, -1.97), (2.48, 1.86)]
    if tier == 4:
        for i, y in enumerate((-2.55, 2.95), 6):
            furniture(f'chair_{i}', 3.32, y, .45, .015,
                      [(a*.19, b*.19) for a, b in corners], (.42, .42))
        tripods.append((-3.36, -1.55))
    for i, (x, y) in enumerate(tripods):
        furniture(f'tripod_{i}', x, y, 1.1, .012, [(0, .17), (-.15, -.085), (.15, -.085)])

    items = [(-.22, 0, .30, .34, .13), (.35, -.78, .28, .20, .09), (.56, .48, .32, .19, .11),
             (-1.52, .12, .16, .12, .08), (-2.5, -.68, .29, .18, .12), (-1.73, -1.53, .32, .22, .06),
             (.45, -1.74, .41, .22, .1), (2.39, -.89, .21, .25, .08), (2.41, .58, .22, .3, .12),
             (-2.4, 1.73, .29, .25, .09), (-1.34, 1.77, .22, .17, .07), (.24, 1.71, .34, .26, .11),
             (3.42, -.85, .36, .29, .09), (-3.45, 1.35, .25, .28, .1), (1.13, 3.55, .42, .25, .13)]
    if tier >= 2:
        for i, (x, y, sx, sy, h) in enumerate(items[:15 if tier == 4 else 12]):
            item = dict(name=f'case_{i}', x=x, y=y, sx=sx, sy=sy, h=h)
            meta['clutter'].append(item)
            solid(link, **item, z=h/2, color=('.88 .42 .08', '.35 .26 .47', '.21 .45 .32')[i % 3])

    if tier >= 3:
        paths = [([-.83, -1.45], [-.83, .48], 7), ([-2.55, 1.06], [.91, 1.06], 10),
                 ([1.6, 1.6], [1.6, -1.62], 9)]
        for i, (start, end, period) in enumerate(paths, 1):
            name = f'human_actor_{i}'
            meta['actors'].append(dict(name=name, start=start, end=end, period=period, radius=.24, h=1.70))
            actor = element(world, 'model', name=name)
            element(actor, 'pose', f'{start[0]} {start[1]} 0 0 0 0')
            body = element(actor, 'link', name=f'walker_{i}')
            element(body, 'gravity', 'false')
            element(element(body, 'inertial'), 'mass', 70)
            solid(body, 'legs', 0, 0, .36, .70, '.14 .19 .26', radius=.20)
            solid(body, 'torso', 0, 0, 1.09, .76, '.72 .23 .18', radius=.24)
            solid(body, 'head', 0, 0, 1.585, .23, '.77 .53 .37', radius=.115)
            element(plugin(actor, 'velocity-control', 'VelocityControl'), 'topic', f'/sim/{name}/velocity')
    robot = element(world, 'include')
    element(robot, 'uri', 'model://mini_4wd_sim')
    element(robot, 'pose', ' '.join(map(str, meta['spawn'])) + ' 0 0 0')
    ET.indent(sdf, space='  ')
    return ET.tostring(sdf, encoding='unicode') + '\n', json.dumps(meta, indent=2) + '\n'


if __name__ == '__main__':
    WORLDS.mkdir(exist_ok=True)
    for index, tier in enumerate(TIERS, 1):
        sdf, truth = generate(index)
        (WORLDS / f'{tier}.sdf').write_text(sdf)
        (WORLDS / f'{tier}.meta.json').write_text(truth)

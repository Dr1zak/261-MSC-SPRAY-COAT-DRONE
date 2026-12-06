"""Procedural construction bodies for Isaac and the operator preview."""
import math
import re

CONCRETE = (.56, .58, .59)
STEEL = (.25, .32, .34)
RUST = (.61, .32, .18)
BLUE = (.23, .44, .57)
TIMBER = (.47, .32, .18)
YELLOW = (.88, .59, .12)


def concrete_frame(box, cylinder, height):
    slab = height * .08
    box('Roof', 0, 0, height-slab, .96, .96, slab, CONCRETE)
    for ix, x in enumerate((-.4, 0, .4)):
        for iy, y in enumerate((-.4, .4)):
            box(f'Column_{ix}_{iy}', x, y, (height-slab)/2, .09, .12, height-slab, CONCRETE)
    box('RearWall', 0, .39, height*.275, .86, .09, height*.55, CONCRETE)
    box('RoofVent', .18, .2, height-slab/2, .21, .26, slab, STEEL)


def office(box, cylinder, height):
    box('Cabin', 0, 0, height*.45, .86, .72, height*.90, BLUE)
    box('Roof', 0, 0, height*.93, .94, .81, height*.10, STEEL)
    box('Glazing', -.17, -.376, height*.58, .28, .039, height*.21, (.14,.24,.30), False)
    box('Door', .25, -.376, height*.39, .19, .039, height*.62, CONCRETE, False)
    box('DoorStep', .25, -.434, height*.06, .21, .10, height*.12, STEEL)


def container_row(box, cylinder, height):
    for index, x in enumerate((-.32, 0, .32)):
        label = f'Module_{index}'
        top = height * (.88 if index == 1 else 1)
        box(f'{label}/Shell', x, 0, top*.465, .29, .75, top*.93,
            BLUE if index == 1 else RUST)
        box(f'{label}/Roof', x, 0, top*.95, .30, .81, top*.08, STEEL)
        for rib, fraction in enumerate((-.09, -.03, .03, .09)):
            box(f'{label}/Rib_{rib}', x+fraction, -.385, top*.49, .018,
                .027, top*.74, STEEL, False)


def pallet_stacks(box, cylinder, height):
    for ix, x in enumerate((-.29, .29)):
        for iy, y in enumerate((-.3, .3)):
            label = f'Stack_{ix}_{iy}'
            box(f'{label}/Skid', x, y, height*.14, .35, .31, height*.16, TIMBER)
            for index in range(3 if ix == iy else 2):
                box(f'{label}/Layer_{index}', x, y, height*(.32+index*.21),
                    .30-index*.018, .26, height*.21, CONCRETE if iy == 0 else TIMBER)


def equipment(box, cylinder, height):
    for index, x in enumerate((-.28, .28)):
        label = f'Pump_{index}'
        box(f'{label}/Skid', x, 0, height*.18, .32, .72, height*.22, STEEL)
        box(f'{label}/Housing', x, 0, height*.49, .25, .43, height*.40, BLUE)
        cylinder(f'{label}/Motor', x, .22, height*.54, .105, height*.48, STEEL)
        cylinder(f'{label}/Exhaust', x, -.13, height*.81, .042, height*.34, YELLOW)


def spools(box, cylinder, height):
    for ix, x in enumerate((-.24, .24)):
        for iy, y in enumerate((-.24, .24)):
            label = f'Spool_{ix}_{iy}'
            cylinder(f'{label}/BottomFlange', x, y, height*.10, .17, height*.20, TIMBER)
            cylinder(f'{label}/Cable', x, y, height*.48, .115, height*.58, STEEL)
            cylinder(f'{label}/TopFlange', x, y, height*.83, .17, height*.12, TIMBER)


BUILDERS = {
    'concrete': concrete_frame,
    'container': office,
    'containers': container_row,
    'pallets': pallet_stacks,
    'equipment': equipment,
    'spools': spools,
}


def site_objects(config):
    """Build themed bodies inside the planner's conservative exclusion zones."""
    objects = config.get('site_objects')
    if objects is None:
        return []
    obstacles = config.get('obstacles', [])
    if len(objects) != len(obstacles) or len({item['name'] for item in objects}) != len(objects):
        raise ValueError('each obstacle requires one uniquely named site object')

    instances = []
    for item, (xmin,xmax,ymin,ymax) in zip(objects, obstacles):
        name, style, height = item['name'], item['style'], float(item['height_m'])
        if not re.fullmatch(r'[A-Za-z_][A-Za-z0-9_]*', name) or style not in BUILDERS:
            raise ValueError(f'invalid site object name or style: {name}, {style}')
        if not math.isfinite(height) or height <= 0:
            raise ValueError(f'invalid height for {name}')
        x, y = (xmin+xmax)/2, (ymin+ymax)/2
        width, depth = xmax-xmin, ymax-ymin
        path = f'/World/Site/Obstacles/{name}'

        def add(name, shape, dx, dy, z, color, collision, **dimensions):
            instances.append({'name':name.rsplit('/',1)[-1], 'path':f'{path}/{name}',
                              'shape':shape, 'center':(x+dx*width,y+dy*depth,z),
                              'color':color, 'collision':collision, **dimensions})

        def box(name, dx, dy, z, sx, sy, sz, color, collision=True):
            add(name, 'box', dx, dy, z, color, collision, size=(sx*width,sy*depth,sz))

        def cylinder(name, dx, dy, z, radius, length, color):
            add(name, 'cylinder', dx, dy, z, color, True,
                radius=radius*min(width,depth), height=length)

        base = min(.13, height*.10)
        box('Base', 0, 0, base/2, 1, 1, base, CONCRETE)
        BUILDERS[style](box, cylinder, height)
    return instances

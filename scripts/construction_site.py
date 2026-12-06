"""Local, procedural 50 m construction site and conservative flight corridor."""
from __future__ import annotations

import math

# Footprints include overhanging crane parts. The route treats these as columns.
OBSTACLES = (
    (17.5, 30.5, 16.5, 30.5),  # unfinished building
    (31.5, 38.5, 30.5, 39.5),  # scaffold
    (6.5, 15.5, 30.5, 35.5),   # container
    (29.0, 43.0, 10.0, 15.0),  # crane and jib
    (7.5, 14.5, 16.5, 24.5),   # excavation
    (7.5, 14.5, 7.5, 11.5),    # pallet stack
)

# Eight marking waypoints in layout order, with takeoff and landing at home.
WAYPOINTS = (
    (2.0, 2.0, 0.8),
    (5.0, 5.0, 4.0),
    (16.5, 6.0, 4.0),
    (16.5, 14.0, 5.0),
    (16.5, 38.0, 5.0),
    (25.0, 43.0, 5.0),
    (43.0, 43.0, 5.0),
    (45.0, 28.0, 5.0),
    (45.0, 5.0, 5.0),
    (2.0, 2.0, 0.8),
)


def marking_tour(waypoints=WAYPOINTS, speed=5.0, vertical_speed=2.0,
                 mark_altitude=1.5, stabilization_s=1.5, spray_s=.35):
    """Time-indexed visual tour: cruise, descend, settle, spray, ascend."""
    if len(waypoints) < 3 or any(value <= 0 for value in
                                  (speed, vertical_speed, stabilization_s, spray_s)):
        raise ValueError('invalid marking tour parameters')
    segments = []
    now = 0.0
    position = tuple(waypoints[0])

    def phase(kind, destination, duration, target_index=None):
        nonlocal now, position
        destination = tuple(destination)
        segments.append({'kind':kind, 'start_s':now, 'end_s':now+duration,
                         'from':position, 'to':destination,
                         'target_index':target_index})
        now += duration
        position = destination

    for index, cruise in enumerate(waypoints[1:-1]):
        phase('travel', cruise, math.dist(position, cruise)/speed, index)
        low = (cruise[0], cruise[1], mark_altitude)
        phase('descend', low, abs(cruise[2]-mark_altitude)/vertical_speed, index)
        phase('stabilize', low, stabilization_s, index)
        phase('spray', low, spray_s, index)
        phase('ascend', cruise, abs(cruise[2]-mark_altitude)/vertical_speed, index)
    phase('return', waypoints[-1], math.dist(position, waypoints[-1])/speed)
    return segments


def sample_marking_tour(segments, time_s):
    """Interpolate translation; dwell phases remain fixed at marking altitude."""
    segment = next((part for part in segments if time_s <= part['end_s']), segments[-1])
    span = segment['end_s']-segment['start_s']
    fraction = max(0.0, min(1.0, (time_s-segment['start_s'])/span)) if span else 1.0
    return tuple(a+(b-a)*fraction for a,b in zip(segment['from'],segment['to']))

# Localized sand piles stay clear of the pad, ground targets, and flight tour.
# (name, center x/y, x/y radii, peak height, RGB color)
SAND_MOUNDS = (
    ('NorthwestDune', 5.2, 41.3, 3.4, 3.1, 1.15, (.43, .29, .15)),
    ('EasternSpoil', 37.5, 22.8, 3.2, 2.7, .90, (.40, .27, .14)),
    ('SouthStockpile', 23.5, 9.1, 2.9, 2.4, .72, (.47, .33, .18)),
    ('NorthRidge', 38.0, 47.0, 2.8, 1.8, .55, (.42, .30, .17)),
)


def sand_height(u, v, peak, phase):
    """A tapered dune with small deterministic ridges and a flat perimeter."""
    radius_squared = u*u + v*v
    if radius_squared >= 1:
        return 0.0
    envelope = (1-radius_squared)**2
    ridge = 1 + .12*math.sin(6*u + 3*v + phase)*math.cos(5*v - phase)
    return peak*envelope*ridge


def validate_sand_mounds(targets=(), clearance=0.85):
    """Keep raised terrain off every flight leg and ground marking point."""
    points = list(targets) + [WAYPOINTS[0][:2]]
    for start, end in zip(WAYPOINTS, WAYPOINTS[1:]):
        steps = max(1, math.ceil(math.dist(start[:2], end[:2])/.1))
        points.extend((start[0]+(end[0]-start[0])*i/steps,
                       start[1]+(end[1]-start[1])*i/steps)
                      for i in range(steps+1))
    for name, cx, cy, rx, ry, _peak, _color in SAND_MOUNDS:
        for x, y in points:
            distance = ((x-cx)/(rx+clearance))**2 + ((y-cy)/(ry+clearance))**2
            if distance < 1:
                raise ValueError(f'{name} intrudes into a flight or marking corridor')


def validate_flight_path(bounds=(0, 50, 0, 50), margin=0.85):
    """Check the swept XY route against bounds and every solid footprint."""
    for a, b in zip(WAYPOINTS, WAYPOINTS[1:]):
        steps = max(1, math.ceil(math.dist(a, b) / 0.1))
        for i in range(steps + 1):
            p = tuple(a[k] + (b[k] - a[k]) * i / steps for k in range(3))
            if not (bounds[0] + margin <= p[0] <= bounds[1] - margin and
                    bounds[2] + margin <= p[1] <= bounds[3] - margin and p[2] >= 0.8 - 1e-9):
                raise ValueError(f'flight path outside safe site volume: {p}')
            for xmin, xmax, ymin, ymax in OBSTACLES:
                if xmin - margin <= p[0] <= xmax + margin and ymin - margin <= p[1] <= ymax + margin:
                    raise ValueError(f'flight path enters a structure footprint: {p}')


def build(stage, box, record_cylinder=None, record_terrain=None):
    """Author visible, collidable construction structures on an Isaac USD stage."""
    from pxr import Gf, Sdf, UsdGeom, UsdPhysics, UsdShade

    sand = (.52, .42, .29)
    concrete = (.64, .66, .64)
    steel = (.23, .29, .34)
    orange = (.95, .38, .04)
    yellow = (.95, .72, .08)

    def cube(name, x, y, z, sx, sy, sz, color, solid=True):
        box('/World/Construction/' + name, x, y, z, sx, sy, sz, color, collision=solid)

    def cylinder(name, x, y, z, radius, height, color, solid=True):
        prim = UsdGeom.Cylinder.Define(stage, '/World/Construction/' + name)
        prim.CreateRadiusAttr(radius)
        prim.CreateHeightAttr(height)
        prim.CreateDisplayColorAttr([Gf.Vec3f(*color)])
        UsdGeom.XformCommonAPI(prim).SetTranslate((x, y, z))
        if solid:
            UsdPhysics.CollisionAPI.Apply(prim.GetPrim())
        if record_cylinder:
            record_cylinder('/World/Construction/' + name, x, y, z,
                            radius, height, color, solid)

    cube('Terrain/SandPad', 25, 25, 0, 50, 50, .2, sand)
    # Physical mesh patches rise from the sand pad. Their edges are flush with
    # the pad surface, so the landing pad and marking targets retain z=0.
    for index, (name, cx, cy, rx, ry, peak, color) in enumerate(SAND_MOUNDS):
        grid = 12
        vertices = []
        colors = []
        triangles = []
        for iy in range(grid+1):
            v = -1 + 2*iy/grid
            for ix in range(grid+1):
                u = -1 + 2*ix/grid
                height = sand_height(u, v, peak, index*.8)
                vertices.append((cx+rx*u, cy+ry*v, .101+height))
                shade = .83 + .17*(height/max(peak,.01))
                colors.append(tuple(min(1, channel*shade) for channel in color))
        for iy in range(grid):
            for ix in range(grid):
                a = iy*(grid+1)+ix
                triangles.extend(((a,a+1,a+grid+2),(a,a+grid+2,a+grid+1)))
        path = '/World/Construction/Terrain/' + name
        mesh = UsdGeom.Mesh.Define(stage, path)
        mesh.CreatePointsAttr([Gf.Vec3f(*point) for point in vertices])
        mesh.CreateFaceVertexCountsAttr([3]*len(triangles))
        mesh.CreateFaceVertexIndicesAttr([vertex for triangle in triangles for vertex in triangle])
        mesh.CreateSubdivisionSchemeAttr().Set(UsdGeom.Tokens.none)
        mesh.CreateDisplayColorPrimvar(UsdGeom.Tokens.vertex).Set(
            [Gf.Vec3f(*rgb) for rgb in colors])
        material = UsdShade.Material.Define(
            stage, f'/World/Construction/Materials/Sand_{index}')
        shader = UsdShade.Shader.Define(stage, f'{material.GetPath()}/Surface')
        shader.CreateIdAttr('UsdPreviewSurface')
        shader.CreateInput('diffuseColor', Sdf.ValueTypeNames.Color3f).Set(
            Gf.Vec3f(*color))
        shader.CreateInput('roughness', Sdf.ValueTypeNames.Float).Set(.98)
        shader.CreateInput('metallic', Sdf.ValueTypeNames.Float).Set(0.0)
        material.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(), 'surface')
        UsdShade.MaterialBindingAPI(mesh).Bind(material)
        UsdPhysics.CollisionAPI.Apply(mesh.GetPrim())
        if record_terrain:
            record_terrain(path, vertices, triangles, color)
    cube('Roads/South', 25, 5, .115, 45, 3.0, .03, (.29, .30, .29))
    cube('Roads/East', 45, 25, .12, 3.0, 40, .04, (.29, .30, .29))
    cube('Roads/North', 25, 43, .115, 40, 3.0, .03, (.29, .30, .29))
    cube('Landing/Pad', 2, 2, .125, 2.5, 2.5, .05, (.18, .32, .37))

    # Open concrete frame: slabs, columns, a half-height wall, and steel bars.
    for floor, z in enumerate((.2, 3.0, 5.7)):
        cube(f'Building/Slab_{floor}', 24, 23.5, z, 12, 13, .35, concrete)
    for ix, x in enumerate((18.5, 24.0, 29.5)):
        for iy, y in enumerate((17.5, 23.5, 29.5)):
            cube(f'Building/Column_{ix}_{iy}', x, y, 2.9, .42, .42, 5.8, concrete)
    cube('Building/PartialWall', 24, 29.4, 3.7, 8, .25, 1.1, concrete)
    for i, x in enumerate((20.0, 21.5, 23.0, 24.5)):
        cylinder(f'Building/Rebar_{i}', x, 18, 6.4, .045, 1.3, steel)

    # A scaffold frame next to the building.
    for ix, x in enumerate((32.5, 37.5)):
        for iy, y in enumerate((31.5, 38.5)):
            cylinder(f'Scaffold/Post_{ix}_{iy}', x, y, 2.4, .055, 4.8, steel)
    for level, z in enumerate((1.3, 2.6, 4.0)):
        for iy, y in enumerate((31.5, 38.5)):
            cube(f'Scaffold/RailX_{level}_{iy}', 35, y, z, 5.1, .09, .09, steel)
        for ix, x in enumerate((32.5, 37.5)):
            cube(f'Scaffold/RailY_{level}_{ix}', x, 35, z, .09, 7.1, .09, steel)
    cube('Scaffold/Deck', 35, 35, 2.6, 5.1, 7.1, .1, (.48, .37, .22))

    # Equipment and storage zones.
    cube('Storage/Container', 11, 33, 1.35, 8, 4, 2.7, (.16, .32, .49))
    for i in range(4):
        cube(f'Storage/ContainerRib_{i}', 7.8 + i * 1.9, 30.97, 1.35,
             .13, .08, 2.5, (.10, .22, .37), False)
    for i, x in enumerate((9.0, 11.0, 13.0)):
        cube(f'Materials/Pallet_{i}', x, 9.5, .1, 1.5, 1.8, .2, (.40, .24, .12))
        for j in range(3):
            cube(f'Materials/Block_{i}_{j}', x, 9.5, .32 + .28 * j,
                 1.3, 1.5, .26, concrete)
    cube('Excavation/Pit', 11, 20.5, .11, 6, 7, .02, (.21, .16, .12), False)
    for side, y in enumerate((16.6, 24.4)):
        cube(f'Excavation/Barrier_{side}', 11, y, .55, 7, .13, 1.1, orange)

    # Tower crane and a short jib, all collidable and kept out of the route.
    for i, z in enumerate((1.5, 4.5, 7.5)):
        cube(f'Crane/Mast_{i}', 40.5, 12.5, z, .7, .7, 3, yellow)
    cube('Crane/Jib', 36.0, 12.5, 9.1, 13, .42, .42, yellow)
    cube('Crane/Counterweight', 41.8, 12.5, 8.6, 1.4, 1.4, .9, steel)
    cylinder('Crane/HookCable', 32.0, 12.5, 7.7, .035, 2.4, steel, False)
    cube('Crane/Hook', 32, 12.5, 6.4, .45, .45, .25, orange)

    # Edge barriers read clearly from the air but leave the site open above.
    for side, y in enumerate((.35, 49.65)):
        for i in range(10):
            cube(f'Fence/Y{side}_{i}', 2.5 + i * 5, y, .55,
                 4.7, .13, 1.1, orange)
    for side, x in enumerate((.35, 49.65)):
        for i in range(10):
            cube(f'Fence/X{side}_{i}', x, 2.5 + i * 5, .55,
                 .13, 4.7, 1.1, orange)

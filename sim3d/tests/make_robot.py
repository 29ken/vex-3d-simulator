"""Makes a CAD file of a second robot, to test the recogniser and builder on something that isn't V4: a 4-motor drive on
3.25 in omni wheels (36T : 60T), a four-bar arm (84T : 12T, its upper bars and ends on screw joints) carrying a flex-wheel
intake that a 5.5 W motor turns through a chain (not drawn). Parts are plain shapes in the right places with VEX's names,
and the whole robot is laid out y-up, as Onshape and SolidWorks files often are.

  python make_robot.py OUT.glb"""
import sys

import numpy as np
import trimesh

INCH = 0.0254
Rx = lambda a: trimesh.transformations.rotation_matrix(np.radians(a), [1, 0, 0])
Ry = lambda a: trimesh.transformations.rotation_matrix(np.radians(a), [0, 1, 0])
Rz = lambda a: trimesh.transformations.rotation_matrix(np.radians(a), [0, 0, 1])
AXIS = {'x': Ry(90), 'y': Rx(-90), 'z': np.eye(4)}


class Cad:
    def __init__(self):
        self.scene = trimesh.Scene()
        self.shapes, self.count, self.groups = {}, {}, set()

    def add(self, group, name, shape, X):
        if name not in self.shapes:
            m = shape()
            m.apply_scale(INCH)
            m.visual = trimesh.visual.ColorVisuals(m)
            self.shapes[name] = m
        self.count[name] = self.count.get(name, 0) + 1
        parent = None
        for level in group.split('/'):
            node = level + ':1'
            if node not in self.groups:
                self.scene.graph.update(frame_to=node, frame_from=parent or 'world', matrix=np.eye(4))
                self.groups.add(node)
            parent = node
        X = np.array(X, float)
        X[:3, 3] *= INCH
        self.scene.add_geometry(self.shapes[name], node_name='%s:%d' % (name, self.count[name]), geom_name=name,
                                parent_node_name=parent, transform=X)


def at(p, R=np.eye(4)):
    X = np.array(R, float)
    X[:3, 3] = p
    return X


def disc(r, w, hole=0.0):
    if hole:
        return lambda: trimesh.creation.annulus(hole, r, w, sections=48)
    return lambda: trimesh.creation.cylinder(r, w, sections=24)


def box(x, y, z):
    return lambda: trimesh.creation.box((x, y, z))


def channel(length, width=1.0, flange=0.5, t=0.046):
    """Along z, its web in the plane x = 0 (flanges toward +x)"""
    def make():
        web = trimesh.creation.box((t, width, length), at((t / 2, 0, 0)))
        sides = [trimesh.creation.box((flange - t, t, length), at(((flange + t) / 2, d * (width - t) / 2, 0))) for d in (-1, 1)]
        return trimesh.util.concatenate([web] + sides)
    return make


def robot_b():
    c = Cad()
    X0 = np.eye(4)

    def bolt(group, p, axis, length, nut=True):
        """A screw centred on p along an axis, with its nut"""
        p = np.array(p, float)
        d = {'x': [1, 0, 0], 'y': [0, 1, 0], 'z': [0, 0, 1]}[axis]
        c.add(group, '%.3f Hex Screw (8-32, Steel)' % length, disc(0.08, length), at(p, AXIS[axis]))
        if nut:
            c.add(group, 'Thin Nylock Nut (8-32, Steel)', disc(0.17, 0.12, 0.085), at(p + np.array(d) * (length / 2 - 0.08), AXIS[axis]))

    def shaft(group, p, axis, length):
        c.add(group, 'HS Shaft %.2f' % length, box(0.25, 0.25, length), at(p, AXIS[axis]))

    def gear(group, teeth, p, w=0.5):
        c.add(group, '%dT High Strength Gear' % teeth, disc(teeth / 48 + 0.03, w, 0.14), at(p, AXIS['x']))

    def bearing(group, p, axis='x'):
        c.add(group, 'Bearing Flat', disc(0.45, 0.12, 0.14), at(p, AXIS[axis]))

    # Drive
    for s, side in ((-1, 'Left'), (1, 'Right')):
        g = 'Drive/' + side + ' side'
        for x in (4.4, 6.6):
            c.add(g, '1x2x1 C-Channel 28', channel(14, 1.0), at((s * x, 0, 1.625), AXIS['y'] @ Rz(0 if s > 0 else 180)))
        for y in (-5, 5):
            shaft(g, (s * 5.5, y, 1.625), 'x', 2.9)
            c.add(g, '3.25 Omni Wheel', disc(1.625, 1.0, 0.14), at((s * 6.0, y, 1.625), AXIS['x']))
            gear(g, 60, (s * 5.1, y, 1.625))
            for x in (4.42, 6.62):
                bearing(g, (s * x, y, 1.625))
            ym = y - np.sign(y) * 2.0                   # (36 + 60) / 48
            shaft(g, (s * 4.7, ym, 1.625), 'x', 2.0)
            gear(g, 36, (s * 5.1, ym, 1.625))
            bearing(g, (s * 4.42, ym, 1.625))
            c.add(g, 'V5 Smart Motor (11W)', box(1.3, 2.2, 2.5), at((s * 3.7, ym, 1.8)))
            for dy in (-0.5, 0.5):
                bolt(g, (s * 4.2, ym + dy, 1.625), 'x', 0.5, nut=False)
    for y in (-6.3, -4.0, 6.3):                         # across, on top of the rails (z = 2.125)
        c.add('Frame', '1x2x1 C-Channel 28', channel(14, 1.0), at((0, y, 2.15), AXIS['x'] @ Rz(180)))
        for x in (-6.8, -4.6, 4.6, 6.8):
            for d in (-0.2, 0.2):
                bolt('Frame', (x + d * 0.5, y + d, 2.1), 'z', 0.5)

    # The towers, and behind them the arm motors' posts
    for s in (-1, 1):
        c.add('Tower', '1x2x1 C-Channel 24', channel(12, 1.0), at((s * 3.5, -4.0, 8.2), Rz(0 if s < 0 else 180)))
        c.add('Tower', '1x2x1 C-Channel 24', channel(12, 1.0), at((s * 3.5, -6.0, 8.2), Rz(0 if s < 0 else 180)))
        for y in (-3.6, -4.4, -5.6, -6.4):
            c.add('Tower', '1x1x1 Angle Gusset', box(0.8, 0.5, 0.06), at((s * 3.6, y, 2.24)))
            bolt('Tower', (s * 3.6, y, 2.2), 'z', 0.4)
            bolt('Tower', (s * 3.75, y, 2.25), 'z', 0.4)
            c.add('Tower', '1x1x1 Angle Gusset side', box(0.06, 0.5, 0.8), at((s * 3.55, y, 2.6)))
            bolt('Tower', (s * 3.5, y, 2.5), 'x', 0.4)
            bolt('Tower', (s * 3.5, y, 2.8), 'x', 0.4)
            c.add('Tower', 'Corner weld plate', box(0.5, 0.5, 0.5), at((s * 3.75, y, 2.45)))
        for z in (6.0, 7.0):                            # across the posts, front to back
            c.add('Tower', '1x1 Flat Bar 6', box(0.06, 3.0, 0.5), at((s * 3.55, -5.0, z)))
            for y in (-4.0, -6.0):
                bolt('Tower', (s * 3.5, y, z), 'x', 0.4)
                bolt('Tower', (s * 3.5, y + 0.3, z), 'x', 0.4)
    c.add('Tower', '1x2x1 C-Channel 14', channel(7, 1.0), at((0, -4.6, 7.5), AXIS['x'] @ Rz(90)))
    for x in (-3.3, 3.3):
        for z in (7.3, 7.7):
            bolt('Tower', (x, -4.5, z), 'y', 0.5)

    # The four-bar: lower bars on a shaft (y -4, z 10) with an 84T each, upper bars on screws 3 in above
    shaft('Arm', (0, -4.0, 10.0), 'x', 10.4)
    for s, side in ((-1, 'left'), (1, 'right')):
        bearing('Tower', (s * 3.42, -4.0, 10.0))
        for z, name in ((10.0, 'lower'), (13.0, 'upper')):
            c.add('Arm', '1x2x1 C-Channel 25 %s bar' % name, channel(13, 1.0), at((s * 4.2, 2.0, z), AXIS['y'] @ Rz(0 if s < 0 else 180)))
        gear('Arm', 84, (s * 4.5, -4.0, 10.0))
        for d in (0.75, 1.25):
            bolt('Arm', (s * 4.4, -4.0 + d, 10.0), 'x', 1.0)
        shaft('Arm motors', (s * 4.0, -6.0, 10.0), 'x', 2.2)
        gear('Arm motors', 12, (s * 4.5, -6.0, 10.0))
        bearing('Tower', (s * 3.42, -6.0, 10.0))
        c.add('Arm motors', 'V5 Smart Motor (11W)', box(1.3, 2.2, 2.5), at((s * 2.8, -6.0, 10.2)))
        for d in (-0.4, 0.4):
            bolt('Arm motors', (s * 3.3, -6.0 + d, 10.0), 'x', 0.5, nut=False)
        bolt('Arm', (s * 3.85, -4.0, 13.0), 'x', 1.0)   # upper bar on the tower
        c.add('Arm end', '1x2x1 C-Channel 12', channel(6, 1.0), at((s * 3.5, 8.0, 11.5), Rz(0 if s < 0 else 180)))
        for z in (10.0, 13.0):
            bolt('Arm end', (s * 3.85, 8.0, z), 'x', 1.0)
        # The intake's side plates, on the arm's end
        c.add('Intake', 'Side plate (polycarbonate)', box(0.06, 3.5, 2.0), at((s * 3.44, 9.2, 9.4)))
        for dy, z in ((-0.1, 9.2), (0.2, 9.2), (0.0, 8.8)):
            bolt('Intake', (s * 3.45, 8.0 + dy, z), 'x', 0.4)
        bearing('Intake', (s * 3.35, 10.2, 9.0))
    c.add('Arm end', '1x2x1 C-Channel 14', channel(7, 1.0), at((0, 7.4, 14.0), AXIS['x'] @ Rz(90)))
    for x in (-3.3, 3.3):
        for z in (13.8, 14.2):
            bolt('Arm end', (x, 7.45, z), 'y', 0.5)
    shaft('Intake', (0, 10.2, 9.0), 'x', 7.4)
    for x in (-2, 0, 2):
        c.add('Intake', '2in Flex Wheel (30A)', disc(1.0, 0.5, 0.14), at((x, 10.2, 9.0), AXIS['x']))
    c.add('Intake', '12T HS Sprocket', disc(0.75, 0.25, 0.14), at((3.0, 10.2, 9.0), AXIS['x']))
    shaft('Intake', (2.5, 8.0, 11.5), 'x', 2.0)
    c.add('Intake', '24T HS Sprocket', disc(1.5, 0.25, 0.14), at((3.0, 8.0, 11.5), AXIS['x']))
    bearing('Intake', (3.42, 8.0, 11.5))
    c.add('Intake', 'V5 Smart Motor (5.5W)', box(1.3, 2.0, 2.2), at((1.6, 8.0, 11.6)))
    c.add('Intake', 'Motor plate', box(0.06, 1.6, 2.4), at((2.28, 8.0, 12.4)))
    for z in (12.2, 12.6):
        bolt('Intake', (2.2, 8.3, z), 'x', 0.5, nut=False)
        c.add('Intake', '1.000 Standoff (8-32, Aluminum)', disc(0.12, 1.1), at((2.88, 7.6, z + 0.5), AXIS['x']))
        bolt('Intake', (2.6, 7.6, z + 0.5), 'x', 0.8, nut=False)
        bolt('Intake', (3.3, 7.6, z + 0.5), 'x', 0.6, nut=False)
    c.add('Electronics', 'V5 Robot Brain', box(5.0, 1.0, 3.5), at((0, -5.2, 4.2)))
    c.add('Electronics', 'V5 Robot Battery', box(2.0, 6.0, 1.5), at((0, 1.0, 1.2)))
    c.add('Frame', 'Base plate (polycarbonate)', box(8.4, 13.0, 0.06), at((0, 0, 2.2)))
    for x in (-4, 4):
        for y in (-6.3, 6.3):
            bolt('Frame', (x, y, 2.2), 'z', 0.4)
    # y up, facing the file's +x: as another CAD program might have it
    turn = np.array([[0, 1, 0, 0.3], [0, 0, 1, 0.1], [1, 0, 0, -0.2], [0, 0, 0, 1.0]])
    c.scene.apply_transform(turn)
    return c.scene


if __name__ == '__main__':
    robot_b().export(sys.argv[1])

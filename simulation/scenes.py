"""Small tabletop scenes in base coordinates. All dimensions are SI."""
import random
from math import cos, pi, sin

RED, BLUE, YELLOW = "#ef4b37", "#247bdf", "#ffb52a"
SCENES = {
    "pick_place": ("Pick & place", "Place the red cube in the blue tray", ["cube", "tray"]),
    "kitchen": ("Kitchen", "Pick up the carrot and put it in the bowl", ["carrot", "bowl"]),
    "sorting": ("Sorting", "Sort both blocks into the matching trays", ["cube", "tray", "cube", "tray"]),
    "stacking": ("Stacking", "Stack the red cube on the blue cube", ["cube", "cube"]),
    "empty": ("Empty table", "Explore the workbench with the jog controls", []),
    "custom": ("Custom", "Explore the configured objects", []),
}
# Non-overlapping slots. The first is under the open fingertips in the reference pose.
SLOTS = [(.142, -.519), (.002, -.519), (-.184, -.519),
         (.166, -.322), (-.015, -.322), (-.204, -.322)]


def menu(options):
    return {k: row[0] for k, row in SCENES.items() if k != "custom" or options.scene == "custom"}


def shape(kind, size, color, pos=(0, 0, 0), angle=0):
    # MuJoCo half sizes, with local rotation about +Z.
    return dict(kind=kind, size=list(size), color=color, pos=list(pos), angle=angle)


def parts(kind, color):
    if kind == "cube":
        return [shape("box", [.018]*3, color)], .018
    if kind == "cylinder":
        return [shape("cylinder", [.017, .025], color)], .025
    if kind == "carrot":
        # Horizontal tapered root, modeled as overlapping convex segments.
        return [shape("ellipsoid", [.016, .038, .016], "#fb7c19", [0, .009, 0]),
                shape("ellipsoid", [.011, .034, .011], "#f87b16", [0, -.016, 0]),
                shape("ellipsoid", [.006, .024, .006], "#f27815", [0, -.038, 0]),
                *[shape("ellipsoid", [.005, .017, .004], "#439a55",
                        [i*.006, .052, .002], -i*.42) for i in (-1, 0, 1)]], .016
    if kind == "tray":
        shapes = [shape("box", [.059, .059, .002], "#e4f1f9", [0, 0, .002])]
        for sign in (1, -1):
            shapes.extend([shape("box", [.003, .062, .007], color, [.059*sign, 0, .007]),
                           shape("box", [.056, .003, .007], color, [0, .059*sign, .007])])
        return shapes, 0
    if kind == "bowl":
        # A real opening and floor. A single convex collision mesh would cap the mouth.
        shapes = [shape("cylinder", [.080, .003], "#e9f4fe", [0, 0, .003])]
        for n in range(24):
            a = n*pi/12
            shapes.append(shape("box", [.0035, .0108, .023], "#39a1bd",
                                [.080*cos(a), .080*sin(a), .023], a))
        return shapes, 0
    raise ValueError("Unsupported object")


def layout(options, name, seed, shuffle=False):
    if name not in menu(options):
        raise ValueError("Unknown simulation scene")
    label, instruction, kinds = SCENES[name]
    if name == options.scene and options.objects != "auto" and name != "empty":
        if kinds != options.objects:
            instruction = "Explore the configured objects"
            if options.objects == ["carrot", "bowl"]:
                instruction = SCENES["kitchen"][1]
        kinds = options.objects
    positions = SLOTS.copy()
    rng = random.Random(seed)
    varied = options.randomize or shuffle
    if varied or kinds.count("bowl") > 1 or kinds[:2] in (["bowl", "tray"], ["tray", "bowl"]):
        # Two adjacent bowls need at least 167 mm between their centers.
        positions = [(x,y) for y in (-.519,-.322) for x in (.192,0,-.192)]
    if varied:
        rng.shuffle(positions)
    objects, counts = [], {}
    for kind, (x,y) in zip(kinds, positions, strict=False):
        if varied:
            x += rng.uniform(-.01, .01)
            y += rng.uniform(-.01, .01)
        index = counts.get(kind, 0)
        counts[kind] = index + 1
        color = (RED, BLUE, YELLOW)[index % 3]
        if kind == "tray" and name != "sorting":
            color = BLUE
        shapes, z = parts(kind, color)
        objects.append(dict(name=f"{kind}_{index+1}", kind=kind, parts=shapes,
                            pos=[round(x, 6), round(y, 6), z + (.001 if kind != "tray" else 0)]))
    return dict(scene=name, title=label, instruction=instruction, seed=seed, shuffle=shuffle,
                objects=objects, table=options.table.size)

"""Simple pole clamp: one frame, two arms, a jaw and two washers. Same idea as make_pole_clamp.py, about half the plastic.

No lid (each arm turns on a printed post with a bolt down its middle), no pulleys (the cord turns through a rounded
hole), no knobs (wing nuts), no cleat or handle. Used the way it prints: flat plate at the bottom, cords hang down.

Run:    python make_simple.py   -> checks every clearance, then writes pole-clamp-simple.3mf
"""
from make_pole_clamp import *

POLES = (7, 13)
P = (105.0, -47.0)                      # right arm's pivot
PLATE = 10.0
ARM = dict(length=300.0, radius=205.0, t0=24.0, t1=13.0)
BH, HH = 16.0, 36.0                     # blade height; hub height (two blades and a 4 mm gap)
POST, HUB = 11.0, 20.5                   # radii
Z0 = PLATE + 0.5                        # underside of the arms
POST_TOP = Z0 + HH + 0.5                # the nut tightens on the post, so the arms stay free
TAIL_A, TAIL_L = 262, 70.0              # cord lever: its direction and length
LUG_R, LUG_A, SLOT_A, SLOT_Z = 34.0, 62, 160, 24.0   # bungee lug
GUIDE, GUIDE_TOP = (52.0, -66.0), 22.0  # where each cord turns down through the plate
VW, SPINE = 57.0, 48.0                  # V pad half width; height of the spine
TOP = 90.0                              # top of the part that holds the stick
J0, JH, JT = 53.0, 37.0, 16.0           # jaw: bottom, height, thickness
BOLT_Z = J0 + JH / 2
SWING = 20                              # degrees past straight: needed for the widest pole
CORD = 2.5


def lug_at(a=LUG_A):
    return LUG_R * math.cos(math.radians(a)), LUG_R * math.sin(math.radians(a))


def simple_arm():
    """Right arm, pivot at the origin, pointing at +y. The left arm is the same print turned over."""
    a = math.radians(TAIL_A)
    tip = (TAIL_L * math.cos(a), TAIL_L * math.sin(a))
    lug = CrossSection.batch_hull([disc(0, 0, 12), disc(*lug_at(), 11)])
    flat = blade(**ARM) + disc(0, 0, HUB) + CrossSection.batch_hull([disc(0, 0, 12), disc(*tip, 8)]) + lug
    m = eased(flat.offset(8, JoinType.Round).offset(-8, JoinType.Round), BH, e=0.6, top=2.0)
    m += (lug + disc(0, 0, HUB)).extrude(HH)
    m -= cyl(*tip, 3.4, -1, 50)
    x, y = lug_at()
    slot = poly([(-40, -3.8), (6, -3.8), (40, -24), (40, 24), (6, 3.8), (-40, 3.8)]) ^ disc(0, 0, 22)
    m -= slot.rotate(SLOT_A).translate((x, y)).extrude(HH).translate((0, 0, SLOT_Z)) - cyl(0, 0, HUB, 0, HH)
    cone = Manifold.cylinder(4.6, POST + 4.9, POST + 0.3, 96)          # clears the post's flared foot, at both ends since the left arm is turned over
    return m - cyl(0, 0, POST + 0.3, -1, 50) - cone - cone.mirror((0, 0, 1)).translate((0, 0, HH))


def simple_frame():
    half = CrossSection.batch_hull([disc(*P, 19), disc(46, 4, 10), disc(46, -46, 10)]) + CrossSection.batch_hull([disc(*GUIDE, 13), disc(44, -44, 10), disc(80, -50, 10)])
    k = VW / math.tan(VA)
    spine = poly([(-VW, k), (0, 0), (VW, k), (VW, k - 9), (42, -8), (42, WING), (-42, WING), (-42, -8), (-VW, k - 9)]) - v_front() - stick_notch()
    base = both(half) + poly([(-46, 0), (46, 0), (46, WING), (-46, WING)]) - v_front() - stick_notch()
    m = base.offset(-3, JoinType.Round).offset(3, JoinType.Round).extrude(PLATE) + spine.extrude(SPINE)
    pads = both(poly([(20, -36), (41, -36), (41, WING), (20, WING)])) - stick_notch()
    tail = tail_outline() ^ poly([(-41, 0), (41, 0), (41, WING), (-41, WING)])
    m += (tail + pads).extrude(TOP)
    y0, y1 = TUN
    roof = poly([(y0, 19), (y1, 19), (y1, 36), ((y0 + y1) / 2, 36 + (y1 - y0) / 2), (y0, 36)])
    m -= Manifold.extrude(roof, 400).transform([[0, 0, 1, -200], [1, 0, 0, 0], [0, 1, 0, 0]])
    t = np.linspace(0, math.pi / 2, 12)
    horn = [(0, -1), (4.5, -1), (4.5, GUIDE_TOP - 8)] + [(4.5 + 8 * (1 - math.cos(q)), GUIDE_TOP - 8 + 8 * math.sin(q)) for q in t] + [(12.5, 60), (0, 60)]
    for s in (-1, 1):
        m += cyl(s * P[0], P[1], POST, 0, POST_TOP) + Manifold.cylinder(4, POST + 4, POST, 96).translate((s * P[0], P[1], PLATE))
        m += cyl(s * GUIDE[0], GUIDE[1], 13, 0, GUIDE_TOP)
        m -= Manifold.revolve(poly(horn)).translate((s * GUIDE[0], GUIDE[1], 0))
        m -= cyl(s * P[0], P[1], BOLT / 2, -1, 200)
        m -= hexhole(s * JAW_X, BOLT_Z, JAW_FLOOR, 0, HEAD_AF) + yhole(s * JAW_X, BOLT_Z, -90, 0)
    return m - hexhole(0, BOLT_Z, PIN_FLOOR, 0, HEAD_AF) - yhole(0, BOLT_Z, -90, 0)        # the pin option


def simple_jaw():
    d = 7.0
    cs = poly([(-41, 0), (-15, 0), (0, -d), (15, 0), (41, 0), (41, -JT + 5), (36, -JT), (-36, -JT), (-41, -JT + 5)])
    return eased(cs, JH) - yhole(-JAW_X, JH / 2, -50, 10) - yhole(JAW_X, JH / 2, -50, 10)


def washer():
    return eased(disc(0, 0, 19), 4, e=0.6) - cyl(0, 0, BOLT / 2, -1, 9)


# --- placing parts ---
def arm_r(a, deg):
    return a.rotate((0, 0, deg)).translate((*P, Z0))


def arm_l(a, deg):
    return a.rotate((0, 180, 0)).translate((0, 0, HH)).rotate((0, 0, -deg)).translate((-P[0], P[1], Z0))


def spot(s, r, deg, z):
    return s * (P[0] + r * math.cos(math.radians(deg))), P[1] + r * math.sin(math.radians(deg)), z


def cord_path(s, rot):
    """Tail of the arm to the top of the guide."""
    z = Z0 + (BH + 3 if s > 0 else HH - BH - 3)            # the knot is on the outer face, so both cords leave between the two levels
    return spot(s, TAIL_L, TAIL_A + rot, z), (s * GUIDE[0], GUIDE[1], GUIDE_TOP)


def bungee_path(rot):
    z = SLOT_Z + 3.5
    return [spot(1, LUG_R, LUG_A + rot, Z0 + z), (42, -13.5, 31.5), (-42, -13.5, 26.5), spot(-1, LUG_R, LUG_A + rot, Z0 + HH - z)]


def lever(a, b, pivot=P):
    """Turning arm (mm) about the right pivot of a rope from a to b; + = closing."""
    a, b = np.array(a[:2]), np.array(b[:2])
    d, r = (b - a) / np.linalg.norm(b - a), a - np.array(pivot)
    return r[0] * d[1] - r[1] * d[0]


SLACK = 150.0                           # bungee between knots, mm (about 6 in)
SIMPLE_WALLS = 5


def check_simple(p):
    f, a = p["frame"], p["arm"]
    nuts = [cyl(s * P[0], P[1], 19, POST_TOP, POST_TOP + 14) + cyl(s * P[0], P[1], 8.6, -8, 0) for s in (-1, 1)]
    fold = next(d for d in range(30, 120) if (arm_r(a, d + 1) ^ f).volume() > 1 or (arm_l(a, d + 1) ^ f).volume() > 1)
    stick = cyl(0, APEX - IN * math.sqrt(2) - 0.05, IN, -50, 200)
    assert (stick ^ f).volume() < 1, "a 2 in stick does not fit"
    for d in range(-SWING, fold + 1):
        r, l = arm_r(a, d), arm_l(a, d)
        for q in (r, l):
            assert (q ^ f).volume() < 1 and (q ^ stick).volume() < 1 and all((q ^ n).volume() < 1 for n in nuts), f"arm hits something at {d}"
        path = bungee_path(d)
        ends = [(spot(1, LUG_R + 0, LUG_A + d, path[0][2]), path[1]), (spot(-1, LUG_R, LUG_A + d, path[3][2]), path[2])]
        for (u, v), arm_ in zip(ends, (r, l)):
            cut = np.array(u) + (np.array(v) - np.array(u)) * 0.28        # past the slot
            b = rod(tuple(cut), v, 6)
            assert (b ^ f).volume() < 60, f"bungee rubs the frame at {d} ({(b ^ f).volume():.0f} mm3)"
            assert (b ^ arm_).volume() < 25, f"bungee hits its own arm at {d} ({(b ^ arm_).volume():.0f} mm3)"
        for s, arm_ in ((1, r), (-1, l)):
            u, v = map(np.array, cord_path(s, d))
            c = rod(tuple(u + (v - u) * 0.2), tuple(u + (v - u) * 0.75), 5)
            assert (c ^ arm_).volume() < 2 and (c ^ f).volume() < 10, f"cord hits something at {d}"
        op = -lever(*cord_path(1, d))
        assert op > 15, f"cord has no leverage at {d} ({op:.0f} mm)"
        assert lever(path[0], path[1]) > 12, f"bungee has no leverage at {d} ({lever(path[0], path[1]):.0f} mm)"
    for d in range(-SWING, fold + 1, 4):
        for e in range(-SWING, fold + 1, 4):
            assert (arm_r(a, d) ^ arm_l(a, e)).volume() < 1, f"arms hit each other at {d}/{e}"
    for din in (1, 1.25, 1.5, 1.75, 2):
        r = din * IN / 2
        j = p["jaw"].translate((0, jaw_y(r), J0))
        st = cyl(0, APEX - r * math.sqrt(2), r, -50, 200)
        assert (j ^ f).volume() < 1 and (j ^ st).volume() < 1, f"jaw does not fit a {din} in stick"
        assert JAW_FLOOR - (jaw_y(r) - JT) + 14 < 3 * IN, "jaw bolt too short"
        assert all((j ^ arm_(a, d)).volume() < 1 for arm_ in (arm_r, arm_l) for d in (-SWING, 0, 40, fold)), "jaw hits an arm"
    wide = Manifold.cube((POLES[1] * IN + 8, 900, 60)).translate((-POLES[1] * IN / 2 - 4, POLES[1] * IN / 2, 0))
    assert (arm_r(a, -SWING) ^ wide).volume() < 1, "the widest pole does not fit between the open arms"

    length = lambda d: sum(math.dist(u, v) for u, v in zip(bungee_path(d), bungee_path(d)[1:]))
    print(f"folds to {fold} deg; bungee stretches {length(fold) / SLACK - 1:.0%} folded, {length(-SWING) / SLACK - 1:.0%} open")
    g10 = None
    for din in range(POLES[0], POLES[1] + 1):
        q = pole(din * IN)
        assert (q ^ f).volume() < 1, f"{din} in pole hits the frame"
        d = next(d for d in np.arange(-SWING, fold, 0.5) if (arm_r(a, d) ^ q).volume() > 1)
        b = (arm_r(a, d) ^ q).bounding_box()
        cy, rad = din * IN / 2 / math.sin(VA), din * IN / 2
        w = math.atan2((b[1] + b[4]) / 2 - cy, (b[0] + b[3]) / 2)
        lev = (P[0] * math.sin(w) + (cy - P[1]) * math.cos(w)) / 1000
        drag = ((rad * math.cos(w) - P[0]) * math.cos(w) + (cy + rad * math.sin(w) - P[1]) * math.sin(w)) / 1000
        tq = TORQUE * (length(d) - SLACK) / (length(13) - SLACK) * lever(*bungee_path(d)[:2]) / lever(*bungee_path(13)[:2])
        hold = [2 * tq / (lev - mu * drag) * (math.sin(w) + mu * math.cos(w)) / 4.448 for mu in (0, 0.3)]
        assert math.degrees(w) > 22 and lev / drag > 0.95, f"{din} in pole: poor grip ({math.degrees(w):.0f} deg, jams at {lev / drag:.2f})"
        g10 = d if din == 10 else g10
        print(f"  {din} in pole: arms at {d:.1f}, grip {math.degrees(w):.0f} deg past the widest point, pulls off at {hold[0]:.1f} to {hold[1]:.1f} lb, jams above friction {lev / drag:.1f}")
    tq = lambda d: TORQUE * (length(d) - SLACK) / (length(13) - SLACK) * lever(*bungee_path(d)[:2]) / lever(*bungee_path(13)[:2])
    pulls = [2 * tq(d) / (-lever(*cord_path(1, d)) / 1000) * math.exp(0.25 * math.pi / 2) / 4.448 for d in (fold, g10, -SWING)]
    print("bungee pull needed at 10 in: %.0f lb; cord pull: folded %.0f, gripping %.0f, open %.0f lb" % (TORQUE / (lever(*bungee_path(13)[:2]) / 1000) / 4.448, *pulls))
    worst = 0
    for y in np.linspace(0, ARM["length"] - 40, 30):
        t = ARM["t0"] + (ARM["t1"] - ARM["t0"]) * y / ARM["length"]
        w = SIMPLE_WALLS * 0.42
        worst = max(worst, (ARM["length"] - y) * t / 2 / ((BH * t ** 3 - (BH - 2 * w) * (t - 2 * w) ** 3) / 12))
    print(f"arm breaks at about {ASA_MPA / worst / 4.448:.0f} lb on the tip")
    b = np.array((f + arm_r(a, fold) + arm_l(a, fold)).bounding_box())
    print("folded %.1f x %.1f x %.1f in" % tuple((b[3:] - b[:3]) / IN))


def build_simple():
    return {n: m.simplify(0.01) for n, m in {"frame": simple_frame(), "arm": simple_arm(), "jaw": simple_jaw(), "washer": washer()}.items()}


FASTER = {"layer_height": "0.24", "wall_loops": str(SIMPLE_WALLS), "sparse_infill_density": "15%", "top_shell_layers": "4", "bottom_shell_layers": "4", "brim_width": "4"}


def simple_plates(p):
    def put(name, m, x, y):
        b = m.bounding_box()
        return name, {1: m.translate((x - (b[0] + b[3]) / 2, y - (b[1] + b[4]) / 2, -b[2]))}
    a, gap = p["arm"].rotate((0, 0, 51)), 36.4
    pl = {
        "1 frame, jaw, washers": [put("frame", p["frame"], 175, 200), put("jaw", p["jaw"], 175, 105)] + [put(f"washer {i + 1}", p["washer"], 80 + 190 * i, 105) for i in range(2)],
        "2 both arms": [put("arm A", a, 175, 160 + gap / 2), put("arm B", a.rotate((0, 0, 180)), 175, 160 - gap / 2)],
    }
    for n, stuff in pl.items():
        for i, (q, m) in enumerate(stuff):
            b = m[1].bounding_box()
            assert b[0] > 25 and b[3] < 325 and b[1] > 5 and b[4] < 315, f"{q} too close to the bed edge {b}"
            assert all(m[1].min_gap(o[1], 9) > 4 for _, o in stuff[i + 1:]), f"parts too close on {n}"
    return pl


if __name__ == "__main__":
    parts = build_simple()
    for n, m in parts.items():
        assert m.status().name == "NoError" and len(m.decompose()) == 1, f"bad mesh: {n}"
        print(n, "%.0f cm3" % (m.volume() / 1000), [round(v) for v in m.bounding_box()])
    check_simple(parts)
    write_project(simple_plates(parts), ROOT / "simple" / "pole-clamp-simple.3mf", FASTER)
    print("wrote pole-clamp-simple.3mf")

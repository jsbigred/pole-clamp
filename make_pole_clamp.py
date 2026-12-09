"""Self-closing utility-pole clamp for the top of a 15 ft measuring stick. Bungee shuts the arms, one cord opens them.

Needs:  python -m pip install manifold3d numpy
Run:    python make_pole_clamp.py   -> checks every clearance and the strength, then writes the 3MF files

Head frame (mm): x right, y toward the utility pole, z up AS PRINTED. In use the head is turned over, so +z points down
the stick: the tail and the cords hang down. The pole sits in the V pad whose corner is x = 0, y = 0.

NOT MEASURED (guesses): the user's stick (any shape 1 to 2.5 in wide should fit), pole widths, bungee pull.
"""
import math
from pathlib import Path

import numpy as np
from manifold3d import CrossSection, JoinType, Manifold, OpType, set_circular_segments

from bambu_3mf import write_project

HERE = Path(__file__).resolve().parent
set_circular_segments(96)
IN = 25.4

# --- sizes (mm) ---
POLE_MIN, POLE_MAX = 7 * IN, 14 * IN
PIV = (122.0, -47.0)                    # right arm's pivot; the left one is mirrored
BOLT = 10.2                             # hole for a 3/8 in nylon bolt
PL = 6.0                                # frame and lid plate thickness
HUB_H, GAP = 41.0, 42.0                 # arm hub height; space between the plates
BLADE_H = 18.0                          # each arm is this tall; the arms cross with 5 mm between them
ARM_L, ARM_R = 320.0, 215.0             # pivot to tip (straight line); radius of the curve
ARM_T0, ARM_T1 = 26.0, 14.0             # arm thickness at the hub and at the tip
HUB_R, BUN_R, BUN_Z = 38.0, 30.0, 29.0  # hub; bottom of the bungee groove; its height
SEC_R, CORD_R, CORD_Z = 54.0, 48.0, 20.5   # cord quadrant; bottom of its groove; height (mid-hub, so both arms match)
SEC_A, SEC_H = (185, 330), 31.0
KNOT_A = 298                            # where the cord goes into the quadrant
OPEN = 18                               # degrees each arm swings out before it hits its stop
VA = math.radians(70)                   # V pad half angle
VX = 62.0                               # V pad half width
APEX, GROOVE = -28.0, 34.0              # stick groove corner and half width
TAIL_Z = 126.0                          # total height of the part the stick straps to
TUN = (-20.5, -6.5)                     # bungee tunnel through the spine (y)
WING = -52.0                            # where the stick groove's wings end, below the lid and on the cleat
COL = (43.0, -33.0)                     # lid bolts
SHV_X, SHV_R, SHV_B, SHV_W = 53.0, 12.5, 7.5, 15.0   # sheave: centre, rim, groove bottom, width
SHV_Y = PIV[1] - CORD_R - 2.5
SHV_Z = PL + 0.5 + CORD_Z + SHV_B + 2.5


# --- helpers ---
def box(x0, x1, y0, y1, z0, z1):
    return Manifold.cube((x1 - x0, y1 - y0, z1 - z0)).translate((x0, y0, z0))


def cyl(x, y, r, z0, z1):
    return Manifold.cylinder(z1 - z0, r).translate((x, y, z0))


def union(ms):
    return Manifold.batch_boolean(list(ms), OpType.Add)


def disc(x, y, r):
    return CrossSection.circle(r).translate((x, y))


def poly(pts):
    cs = CrossSection([pts])
    return cs if cs.area() > 0 else CrossSection([pts[::-1]])


def flip_x(cs):
    return cs.mirror((1, 0))


def both(cs):
    return cs + flip_x(cs)


def vgroove(r, bottom, z, w=2.0):
    """Ring that cuts a flat-bottomed 45-degree groove (no support needed), 2w wide at radius `bottom`, in a disc of radius r."""
    d = r - bottom + 1
    return Manifold.revolve(poly([(bottom, z - w), (bottom + d, z - w - d), (bottom + d, z + w + d), (bottom, z + w)]))


def pie(r, a0, a1):
    return poly([(0, 0)] + [(r * math.cos(math.radians(a)), r * math.sin(math.radians(a))) for a in np.linspace(a0, a1, 64)])


def eased(cs, h, e=0.8, top=None):
    """Extrude with 45-degree chamfers (0.4 mm steps) on the bottom edge (e) and the top edge (top)."""
    top = e if top is None else top
    out = [cs.extrude(h - e - top).translate((0, 0, e))]
    for c, up in ((e, False), (top, True)):
        n = max(1, round(c / 0.4))
        for k in range(1, n + 1):
            d = c * k / n                                       # inset d, reaching d past the straight part
            out.append(cs.offset(-d, JoinType.Round).extrude(d + 1).translate((0, 0, h - top - 1 if up else e - d)))
    return union(out)


# --- parts ---
def blade():
    """Arm outline: an arc from the pivot (0, 0) to (0, ARM_L), bowed away from the pole, with a lip flared outward."""
    h, a0 = math.sqrt(ARM_R ** 2 - ARM_L ** 2 / 4), math.asin(ARM_L / 2 / ARM_R)
    out, inn = [], []
    for a in np.linspace(-a0, a0, 60):
        t = ARM_T0 + (ARM_T1 - ARM_T0) * (a + a0) / (2 * a0)
        u = np.array([math.cos(a), math.sin(a)])
        out.append(tuple(np.array([-h, ARM_L / 2]) + u * (ARM_R + t / 2)))
        inn.append(tuple(np.array([-h, ARM_L / 2]) + u * (ARM_R - t / 2)))
    lip = CrossSection.batch_hull([disc(0, ARM_L, ARM_T1 / 2), disc(14, ARM_L + 14, 5)])
    return poly(out + inn[::-1]) + disc(0, ARM_L, ARM_T1 / 2) + lip


def arm():
    """Right arm, pivot at the origin, pointing at +y. The left arm is the same print turned over."""
    flat = (blade() + disc(0, 0, HUB_R)).offset(10, JoinType.Round).offset(-10, JoinType.Round)      # rounds the inside corners
    m = eased(flat, BLADE_H, top=3.0) + cyl(0, 0, HUB_R, 0, HUB_H)
    m -= vgroove(HUB_R, BUN_R, BUN_Z, 2.5)
    sec = pie(SEC_R, *SEC_A).extrude(SEC_H) - vgroove(SEC_R, CORD_R, CORD_Z)
    m += sec
    # cord: in through the rim near the end of the quadrant, knot in a pocket
    a = math.radians(KNOT_A)
    c, s = math.cos(a), math.sin(a)
    m -= cyl(34 * c, 34 * s, 8, -1, HUB_H + 1)
    m -= (Manifold.cylinder(30, 3) + Manifold.cylinder(4, 3, 5).translate((0, 0, 15))).rotate((0, 90, 0)).translate((30, 0, 0)).rotate((0, 0, math.degrees(a))).translate((0, 0, CORD_Z))
    # bungee: knot drops into an oval pocket at 0 degrees, open at the top (the plate above keeps it in)
    m -= CrossSection.batch_hull([disc(17, y, 7.8) for y in (-4, 4)]).extrude(HUB_H).translate((0, 0, BUN_Z - 8))
    m -= poly([(17, -4), (27, -4), (40, -9), (40, 9), (27, 4), (17, 4)]).extrude(HUB_H).translate((0, 0, BUN_Z - 4))      # flared, so the bungee does not fray
    return m - cyl(0, 0, BOLT / 2, -1, HUB_H + 1)


def tail_outline():
    o = APEX + 14 * math.sqrt(2)
    return poly([(0, o), (48, o - 48), (48, -62), (GROOVE, APEX - GROOVE), (0, APEX), (-GROOVE, APEX - GROOVE), (-48, -62), (-48, o - 48)])


def plate():
    half = CrossSection.batch_hull([disc(*PIV, 20), disc(58, 8, 10), disc(44, -52, 10), disc(0, -4, 4), disc(70, -58, 8)])
    cs = both(half) + poly([(-60, 0), (60, 0), (54, -62), (-54, -62)])
    cs += poly([(-VX, VX / math.tan(VA)), (0, 0), (VX, VX / math.tan(VA)), (VX, -20), (-VX, -20)])
    return (cs - v_front() - stick_notch()).offset(-3, JoinType.Round).offset(3, JoinType.Round)


def strap_groove():
    """Takes 2.5 mm off the outside of the tail for a strap 20 mm wide; the stick's side is left alone."""
    solid = tail_outline() + (stick_notch() ^ poly([(-60, 0), (60, 0), (60, -62), (-60, -62)]))
    return (solid.offset(5, JoinType.Miter) - solid.offset(-2.5, JoinType.Miter) - stick_notch()).extrude(23)


def wing_trim():
    return box(-70, 70, -90, WING, -0.5, 200) + box(38, 70, -90, -30, -0.5, 200) + box(-70, -38, -90, -30, -0.5, 200)


def v_front():
    """Everything in front of the V pad."""
    k = 200 / math.tan(VA)
    return poly([(0, 0), (200, k), (200, 300), (-200, 300), (-200, k)])


def stick_notch():
    return poly([(0, APEX), (GROOVE, APEX - GROOVE), (GROOVE, -300), (-GROOVE, -300), (-GROOVE, APEX - GROOVE)])


def stop(side):
    """Post the cord quadrant hits at full open. Right: hangs from the lid. Left: stands on the frame."""
    a = math.radians(SEC_A[0] - OPEN)
    r = (HUB_R + SEC_R) / 2 + 1.5
    b = a - 8 / r                       # the post's side, not its centre, meets the quadrant's edge
    return disc(side * (PIV[0] + r * math.cos(b)), PIV[1] + r * math.sin(b), 7.5)


def frame():
    k = VX / math.tan(VA)
    m = plate().extrude(PL)
    m += (both(poly([(36, -50), (66, -50), (66, -118), (41, -118), (36, -112)]))).extrude(PL)        # under the sheaves
    spine = poly([(-VX, k), (0, 0), (VX, k), (VX, k - 10), (54, -6), (54, -62), (-54, -62), (-54, -6), (-VX, k - 10)]) - v_front() - stick_notch()
    m += spine.extrude(GAP).translate((0, 0, PL))
    m += tail_outline().extrude(TAIL_Z)
    # bungee tunnel, peaked roof so it prints without support
    y0, y1 = TUN
    roof = [(y0, PL + 10), (y1, PL + 10), (y1, PL + 29), ((y0 + y1) / 2, PL + 29 + (y1 - y0) / 2), (y0, PL + 29)]
    m -= Manifold.extrude(poly(roof), 400).transform([[0, 0, 1, -200], [1, 0, 0, 0], [0, 1, 0, 0]])
    # sheave cheeks
    for s in (-1, 1):
        for y in (SHV_Y + SHV_W / 2 + 0.4, SHV_Y - SHV_W / 2 - 8.4):
            m += box(s * SHV_X - 12, s * SHV_X + 12, y, y + 8, 0, SHV_Z + 10)
        m -= Manifold.cylinder(80, BOLT / 2).rotate((90, 0, 0)).translate((s * SHV_X, SHV_Y + 40, SHV_Z))      # runs into the spine: room for the bolt's end
        m -= cyl(s * PIV[0], PIV[1], BOLT / 2, -1, 200)
        m -= cyl(s * COL[0], COL[1], BOLT / 2, -1, 200)
        m += box(*sorted((s * 36, s * 66)), -82, -55, 0, 24) - Manifold.extrude(stick_notch(), 60)      # braces the pulley brackets: their weak spot
    m += stop(-1).extrude(PL + 22) + box(-72, -52, -33, -22, 0, PL + 22)
    m -= wing_trim().translate((0, 0, PL * 2 + GAP + 0.5))            # shorter wings, so straps reach thin sticks
    # strap grooves round the outside of the tail
    for z in (60, 94):
        m -= strap_groove().translate((0, 0, z))
    return m


def lid():
    """In place, above the frame. Prints turned over (post up)."""
    cs = plate() - tail_outline().offset(0.4, JoinType.Miter)
    for s in (-1, 1):
        cs -= disc(s * PIV[0], PIV[1], BOLT / 2) + disc(s * COL[0], COL[1], BOLT / 2)
    m = cs.extrude(PL).translate((0, 0, PL + GAP))
    web = box(54.6, 72, -33, -22, 0, 23)
    return m + (stop(1).extrude(23) + web).translate((0, 0, PL + GAP - 22))


def sheave():
    m = Manifold.cylinder(SHV_W, SHV_R) - vgroove(SHV_R, SHV_B, SHV_W / 2)
    return m - cyl(0, 0, BOLT / 2, -1, 50)


def cleat():
    """Straps to the stick at waist height; the pull handle parks under its fork to hold the arms open."""
    fork = poly([(-21, -30), (21, -30), (21, 22), (-21, 22)]) - stick_notch() - poly([(-5, -4), (5, -4), (5, 60), (-5, 60)])
    m = tail_outline().extrude(54) + eased(tail_outline() + fork, 24, e=0.6)
    return m - strap_groove().translate((0, 0, 27.5)) - wing_trim()


def handle():
    cs = CrossSection.batch_hull([disc(x, 0, 14) for x in (-48, 48)])
    m = eased(cs, 26, e=2.0)
    return m - cyl(0, 0, 3.5, -1, 60) - cyl(0, 0, 10, 14, 60)


# --- placing parts ---
def right_arm(a, deg):
    """deg > 0 = closing."""
    return a.rotate((0, 0, deg)).translate((*PIV, PL + 0.5))


def left_arm(a, deg):
    return a.rotate((0, 180, 0)).translate((0, 0, HUB_H)).rotate((0, 0, -deg)).translate((-PIV[0], PIV[1], PL + 0.5))


def pole(d):
    return cyl(0, d / 2 / math.sin(VA), d / 2, -40, 220)


def rod(a, b, d):
    """Round bar between two points."""
    return Manifold.batch_hull([Manifold.sphere(d / 2, 24).translate(tuple(p)) for p in (a, b)])


# --- checks ---
FOLD = 68                               # arms rest on the V pad about here
BUNGEE = 203                            # mm between the knots, slack (8 in)
TORQUE = 1.9                            # N·m the bungee puts on each arm with a 10 in pole (about 13 lb of bungee pull)
WALLS = 6                               # printed wall loops
ASA_MPA = 37.0                          # Bambu's published ASA tensile strength, along the layers


def hardware():
    """Bolt heads, nuts, sheaves and ropes as solids."""
    out = {}
    for s, side in ((1, "right"), (-1, "left")):
        for n, (x, y), z in (("pivot", PIV, 22), ("lid", COL, 14)):
            out[f"{side} {n} bolt"] = cyl(s * x, y, 8.6, -8, 0) + cyl(s * x, y, 8.6, 2 * PL + GAP, 2 * PL + GAP + z)
        ax = Manifold.cylinder(60, 4.8).rotate((90, 0, 0)).translate((s * SHV_X, SHV_Y + 33, SHV_Z))
        nut = Manifold.cylinder(9, 8.6).rotate((90, 0, 0)).translate((s * SHV_X, SHV_Y + SHV_W / 2 + 17.5, SHV_Z))
        head = Manifold.cylinder(8, 8.6).rotate((90, 0, 0)).translate((s * SHV_X, SHV_Y - SHV_W / 2 - 8.5, SHV_Z))
        out[f"{side} sheave bolt"] = ax + nut + head
        z = PL + 0.5 + CORD_Z
        c = [(s * PIV[0], SHV_Y, z), (s * SHV_X, SHV_Y, z), (s * (SHV_X - SHV_B - 2.5), SHV_Y, SHV_Z), (s * (SHV_X - SHV_B - 2.5), SHV_Y, 230)]
        out[f"{side} cord"] = rod(c[0], c[1], 5) + rod(c[2], c[3], 5)
    y, b = PIV[1] + BUN_R + 3.5, PL + 0.5
    zr, zl = b + BUN_Z, b + HUB_H - BUN_Z
    k = lambda x: (x, y, zl + (zr - zl) * (x + PIV[0]) / (2 * PIV[0]))
    out["bungee"] = rod(k(-84), k(84), 7)
    return out


def check(p):
    body, hw = p["frame"] + p["lid"], hardware()
    assert (p["frame"] ^ p["lid"]).volume() < 1, "lid and frame overlap"
    for n, m in hw.items():
        hit = (m ^ body).volume()
        assert hit < 1 or n.endswith("sheave bolt") and hit < 30, f"{n} hits the frame ({hit:.1f} mm3)"
    stick = cyl(0, APEX - 1.25 * IN * math.sqrt(2) - 0.1, 1.25 * IN, -50, 260)
    assert (stick ^ body).volume() < 1 and all((stick ^ m).volume() < 1 for m in hw.values()), "a 2.5 in stick does not fit"
    tight = 99.0
    for d in range(-OPEN, FOLD + 1):
        r, l = right_arm(p["arm"], d), left_arm(p["arm"], d)
        for a in (r, l):
            assert (a ^ body).volume() < 1 and (a ^ stick).volume() < 1, f"arm hits the frame or stick at {d}"
            for n, m in hw.items():
                assert (a ^ m).volume() < 1, f"arm hits {n} at {d} deg"
        tight = min(tight, r.min_gap(l, 20))
    for d in range(-OPEN, FOLD + 1, 4):                          # one arm can lag behind the other
        for e in range(-OPEN, FOLD + 1, 4):
            assert (right_arm(p["arm"], d) ^ left_arm(p["arm"], e)).volume() < 1, f"arms hit each other at {d}/{e}"
    assert (right_arm(p["arm"], -OPEN - 4) ^ body).volume() > 20 and (left_arm(p["arm"], -OPEN - 4) ^ body).volume() > 20, "no opening stop"
    print(f"arms swing {OPEN} deg out to {FOLD} deg folded without touching anything; they pass {tight:.1f} mm apart")

    wide = Manifold.cube((POLE_MAX + 10, 900, 80)).translate((-POLE_MAX / 2 - 5, POLE_MAX / 2, 0))
    assert (right_arm(p["arm"], -OPEN) ^ wide).volume() < 1, "a 14 in pole does not fit between the open arms"
    for din in np.arange(7, 14.1, 1):
        q = pole(din * IN)
        assert (q ^ body).volume() < 1 and all((q ^ m).volume() < 1 for m in hw.values()), f"{din} in pole hits the head"
        d = next(d for d in np.arange(-OPEN, FOLD, 0.5) if (right_arm(p["arm"], d) ^ q).volume() > 1)
        b = (right_arm(p["arm"], d) ^ q).bounding_box()
        cy = din * IN / 2 / math.sin(VA)
        w = math.atan2((b[1] + b[4]) / 2 - cy, (b[0] + b[3]) / 2)
        lever = (PIV[0] * math.sin(w) + (cy - PIV[1]) * math.cos(w)) / 1000
        # Friction adds grip, but with enough of it the arms would jam shut instead of letting go when yanked.
        kx, ky = din * IN / 2 * math.cos(w) - PIV[0], cy + din * IN / 2 * math.sin(w) - PIV[1]
        drag = (kx * math.cos(w) + ky * math.sin(w)) / 1000
        assert drag <= 0 or lever / drag > 0.9, f"{din} in pole: arms could jam on rough wood"
        hold = [2 * TORQUE / (lever - mu * drag) * (math.sin(w) + mu * math.cos(w)) / 4.448 for mu in (0, 0.3)]
        assert math.degrees(w) > 22, f"{din} in pole: arms do not reach far enough round"
        print(f"  {din:4.0f} in pole: arms at {d:5.1f} deg, grip {math.degrees(w):2.0f} deg past the widest point, starts to pull off at {hold[0]:.1f} lb (slick) or {hold[1]:.1f} lb (wood), jams only above friction {lever / drag:.1f}")

    worst = 0
    for y in np.linspace(0, ARM_L - 40, 30):                     # curved beam, load at the tip; walls only, no credit for infill
        t = ARM_T0 + (ARM_T1 - ARM_T0) * y / ARM_L
        w = WALLS * 0.42
        inertia = (BLADE_H * t ** 3 - (BLADE_H - 2 * w) * (t - 2 * w) ** 3) / 12
        worst = max(worst, (ARM_L - y) * t / 2 / inertia)
    print(f"arm breaks at about {ASA_MPA / worst / 4.448:.0f} lb on the tip (paper figure); normal grip there is about {TORQUE / 0.3 / 4.448:.1f} lb")
    # straight-line stretch; 10 in pole has the arms at 13.5 deg
    path = lambda d: 2 * PIV[0] + 2 * (BUN_R + 3.5) * math.radians(90 - d)
    pull = TORQUE * (path(-OPEN) - BUNGEE) / (path(13.5) - BUNGEE) / ((CORD_R + 2.5) / 1000) * 2 * 1.1 / 4.448
    print(f"bungee stretches {path(FOLD) / BUNGEE - 1:.0%} folded, {path(-OPEN) / BUNGEE - 1:.0%} open; cord pull about {pull:.0f} lb over {math.radians(OPEN + 13.5) * (CORD_R + 2.5) / IN:.1f} in (10 in pole)")
    r, l = right_arm(p["arm"], FOLD), left_arm(p["arm"], FOLD)
    b = np.array((body + r + l).bounding_box())
    o = np.array((body + right_arm(p["arm"], -OPEN) + left_arm(p["arm"], -OPEN)).bounding_box())
    print("folded %.1f x %.1f x %.1f in; open %.1f in wide" % (*((b[3:] - b[:3]) / IN), (o[3] - o[0]) / IN))


def build():
    return {n: m.simplify(0.01) for n, m in {"frame": frame(), "lid": lid(), "arm": arm(), "pulley": sheave(), "cleat": cleat(), "handle": handle()}.items()}


def plates(p):
    """{plate name: [(part, {filament: solid in bed coordinates})]}, everything inside x 25 to 325 (both nozzles reach)."""
    def put(name, m, x, y):
        b = m.bounding_box()
        return name, {1: m.translate((x - (b[0] + b[3]) / 2, y - (b[1] + b[4]) / 2, -b[2]))}
    a = p["arm"].rotate((0, 0, 47))
    return {
        "1 small parts (print first)": [put("pulley A", p["pulley"], 110, 110), put("pulley B", p["pulley"], 150, 110), put("handle", p["handle"], 175, 160), put("cleat", p["cleat"], 175, 225)],
        "2 arm A": [put("arm A", a, 175, 160)],
        "3 arm B": [put("arm B", a, 175, 160)],
        "4 frame and lid": [put("frame", p["frame"], 175, 220), put("lid", p["lid"].rotate((0, 180, 0)), 175, 80)],
    }


if __name__ == "__main__":
    parts = build()
    for n, m in parts.items():
        assert m.status().name == "NoError" and len(m.decompose()) == 1, f"bad mesh: {n}"
    check(parts)
    pl = plates(parts)
    for n, stuff in pl.items():
        for i, (a, q) in enumerate(stuff):
            bb = q[1].bounding_box()
            assert bb[0] > 25 and bb[3] < 325 and bb[1] > 5 and bb[4] < 315, f"{a} too close to the bed edge"
            assert all(q[1].min_gap(o[1], 9) > 8 for _, o in stuff[i + 1:]), f"parts too close on {n}"
    write_project(pl, HERE / "pole-clamp.3mf")
    print("wrote pole-clamp.3mf")

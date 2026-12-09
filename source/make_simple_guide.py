"""Draws the simple clamp's pictures (pictures/simple-*.png) and simple-how-it-works.gif.

Run:    python make_simple_guide.py [part of a picture's name]
"""
from make_guide import *                # first: it switches off the edge chamfers, which draw badly
from make_simple import *

B = build_simple()
FR, AR, JA, WA = B["frame"], B["arm"], B["jaw"], B["washer"]
FOLDED, WIDE, HOLD = 62, 20, 7
LOOP_Z, HAND = -230.0, -430.0


def wing():
    return cyl(0, 0, 8, 0, 9) + CrossSection.batch_hull([disc(-18, 0, 4), disc(18, 0, 4)]).extrude(9)


def shock(rot):
    q = bungee_path(rot)
    ends = []
    for s, (x, y, z) in ((1, q[0]), (-1, q[3])):
        a = math.radians(SLOT_A + 180 + rot)
        ends.append((x + s * 14 * math.cos(a), y + 14 * math.sin(a), z))
    return tube([ends[0], *q, ends[1]], 6.5) + knot(ends[0], 12) + knot(ends[1], 12)


def ropes(rot, hang):
    t = []
    for s in (1, -1):
        u, v = cord_path(s, rot)
        k = (u[0], u[1], Z0 - 5 if s > 0 else Z0 + HH + 5)
        t += [(tube([k, u, v, (GUIDE[0] * s, GUIDE[1], -20), hang(s)], 5), GREEN), (knot(k, 12), GREEN)]
    return t


def pivot_hardware(nuts=True):
    t = [(bolt(76).translate((s * P[0], P[1], 0)), BLACK) for s in (1, -1)]
    if nuts:
        t += [(m.translate((s * P[0], P[1], z)), c) for s in (1, -1) for m, c, z in ((WA, TEAL, POST_TOP), (nut(), BLACK, POST_TOP + 4))]
    return t


def jaw_hardware(out=0.0):
    y = jaw_y(19) - out
    t = [(JA.translate((0, y, J0)), TEAL)]
    for s in (1, -1):
        t += [(bolt(76).rotate((90, 0, 0)).translate((s * JAW_X, JAW_FLOOR, BOLT_Z)), BLACK), (wing().rotate((0, 0, 90)).rotate((90, 0, 0)).translate((s * JAW_X, y - JT - out / 2, BOLT_Z)), BLACK)]
    return t


def clamp(rot, nuts=True):
    return [(FR, GREY), (arm_r(AR, rot), ORANGE), (arm_l(AR, rot), PALE), (shock(rot), RED)] + pivot_hardware(nuts)


def simple_use(rot, whole=True):
    pulled = math.dist(*cord_path(1, rot)) - math.dist(*cord_path(1, -WIDE))
    z = LOOP_Z + pulled
    t = clamp(rot) + jaw_hardware() + ropes(rot, lambda s: (0, HAND_Y, z))
    t += [(stick(-640, 230) if whole else stick(-300, 230), YELLOW)]
    if whole:
        h = HAND + pulled
        ring = [(22 * math.sin(a), HAND_Y, h - 30 + 30 * math.cos(a)) for a in np.linspace(0, 2 * math.pi, 20)]
        t += [(knot((0, HAND_Y, z), 12), GREEN), (tube([(0, HAND_Y, z), (0, HAND_Y, h)], 5), GREEN), (knot((0, HAND_Y, h), 12), GREEN), (tube(ring, 5), GREEN)]
    return t


def parts_():
    cam = Cam(0, 48, (0, -70, 0), 960, (1500, 950))
    t = [(FR.translate((-200, 105, 0)), GREY), (AR.rotate((0, 0, 90)).translate((-85, -130, 0)), ORANGE), (AR.rotate((0, 0, 90)).translate((375, -130, 0)), ORANGE),
         (JA.translate((70, 110, 0)), TEAL), (WA.translate((180, 100, 0)), TEAL), (WA.translate((230, 100, 0)), TEAL)]
    t += [(bolt(76).rotate((0, 90, 0)).translate((-330 + 110 * (i % 2), -245 - 26 * (i // 2), 8)), BLACK) for i in range(4)]
    t += [(nut().translate((-70 + 32 * i, -255, 0)), BLACK) for i in range(2)] + [(wing().translate((50 + 55 * i, -255, 0)), BLACK) for i in range(2)]
    t += [(tube([(180 + 4 * i, -255 + 8 * math.sin(i * 0.9), 4) for i in range(22)], 6.5), RED), (tube([(300 + 4 * i, -255 + 8 * math.sin(i * 0.9), 4) for i in range(22)], 5), GREEN)]
    im = render(cam, t)
    title(im, "Everything in it")
    for q, p in (("Frame", (-200, -5, 0)), ("Jaw", (70, 45, 0)), ("Washer x2", (205, 45, 0)), ("Arm x2 (both the same part)", (10, -200, 0)), ("3 in bolt x4", (-240, -325, 0)), ("Nut x2", (-54, -325, 0)),
                 ("Wing nut x2", (77, -325, 0)), ("Bungee", (222, -325, 0)), ("Rope", (342, -325, 0))):
        say(im, q, tuple(cam.px(p)), size=28)
    return im


def one():
    cam = Cam(-25, 38, (0, 20, 45), 560, (1400, 1050))
    d, up = FOLDED, (0, 0, 75)
    im = render(cam, [(FR, GREY), *pivot_hardware(False), (arm_r(AR, d).translate(up), ORANGE), (arm_l(AR, d), PALE), (shock(d) ^ box(-400, 45, -200, 200, -50, 200), RED),
                      (tube([(44, -13.5, 31), (75, -30, 33), (100, -62, 20)], 6.5) + knot((100, -62, 20), 12), RED)])
    title(im, "Step 1: bolts, bungee, arms")
    arrow(im, cam, (P[0], P[1], 100), (P[0], P[1], 60))
    say(im, "Bolts come up\nfrom underneath", (1180, 850), cam, (P[0], P[1], 72))
    say(im, "Bungee goes through the\ntunnel, a knot on each end", (700, 940), cam, (75, -30, 33))
    say(im, "Arms drop on folded inward.\nOne of them is turned over.", (330, 930), cam, (-P[0] + 14, P[1] - 14, Z0 + 20))
    say(im, "Knot hooks in this slot", (1200, 250), cam, tuple(np.array(bungee_path(d)[0]) + (0, 0, 80)))
    return im


def two():
    cam = Cam(-25, 38, (0, 10, 45), 560, (1400, 1050))
    d = FOLDED
    body = [(FR, GREY), (arm_r(AR, d), ORANGE), (arm_l(AR, d), PALE), (shock(d), RED), *pivot_hardware(False)]
    for s, z in ((1, 40), (-1, 0)):
        body += [(WA.translate((s * P[0], P[1], POST_TOP + z)), TEAL), (nut().translate((s * P[0], P[1], POST_TOP + 4 + z * 1.4)), BLACK)]
    im = render(cam, body + ropes(d, lambda s: (s * GUIDE[0], GUIDE[1], -90)))
    title(im, "Step 2: nuts and rope")
    arrow(im, cam, (P[0] + 24, P[1], POST_TOP + 52), (P[0] + 24, P[1], POST_TOP + 10))
    say(im, "Washer, then nut. Tight:\nthe arm still swings freely", (1130, 270), cam, (P[0], P[1], POST_TOP + 64))
    say(im, "Knot UNDER this arm", (1180, 820), cam, (spot(1, TAIL_L, TAIL_A + d, Z0 - 4)))
    say(im, "Knot ON TOP of this arm", (220, 930), cam, (spot(-1, TAIL_L, TAIL_A + d, Z0 + HH + 5)))
    say(im, "Rope goes down through\nthe funnel on each side", (720, 960), cam, (GUIDE[0], GUIDE[1], GUIDE_TOP - 4))
    return im


def three():
    cam = Cam(-28, 22, (0, -20, 20), 560, (1400, 1050))
    im = render(cam, [x for x in simple_use(FOLDED, whole=False)])
    title(im, "Step 3: clamp it on the stick")
    say(im, "Stick can stand above the clamp", (330, 160), cam, (-12, STICK_C[1], 190))
    say(im, "Jaw goes behind the stick.\nTighten both wing nuts by hand", (1130, 250), cam, (JAW_X, jaw_y(19) - JT - 8, BOLT_Z))
    say(im, "Flat side DOWN,\nropes hang down", (1140, 800), cam, (GUIDE[0] + 12, GUIDE[1], 2))
    return im


def views_():
    t, size, out = simple_use(HOLD, whole=False), (640, 700), []
    cam = Cam(0, 0, (0, 0, 20), 480, size)
    im = render(cam, t + [a_pole()])
    title(im, "FRONT (your side)")
    say(im, "Jaw", (100, 200), cam, (-36, jaw_y(19) - JT, BOLT_Z + 8), 30)
    say(im, "Rope", (100, 560), cam, (-GUIDE[0], GUIDE[1], -30), 30)
    out.append(im)
    cam = Cam(90, 0, (0, 85, 20), 480, size)
    im = render(cam, t + [a_pole()])
    title(im, "SIDE")
    say(im, "Stick", (70, 150), cam, (0, STICK_C[1], 160), 30)
    say(im, "Pole", (520, 130), size=30)
    out.append(im)
    cam = Cam(0, 90, (0, 85, 0), 480, size)
    im = render(cam, t + [a_pole(z0=-60, z1=-58)])
    title(im, "TOP (looking down)")
    say(im, "Pole", tuple(cam.px((0, 130, 0))), size=30)
    say(im, "Arm", (80, 130), cam, (-155, 130, 30), 30)
    out.append(im)
    return stack(out)


if __name__ == "__main__":
    for n, f in {"simple-parts": parts_, "simple-step1": one, "simple-step2": two, "simple-step3": three, "simple-views": views_, "gif": None}.items():
        if len(sys.argv) < 2 or sys.argv[1] in n:
            if f:
                f().quantize(256, dither=Image.Dither.NONE).save(OUT / f"{n}.png", optimize=True)
            else:
                gif(simple_use, FOLDED, WIDE, HOLD, "simple-how-it-works")
            print(n)

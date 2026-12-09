"""Draws the guide's pictures (pictures/*.png) and how-it-works.gif from the real parts in make_pole_clamp.py.

Needs:  python -m pip install manifold3d numpy pillow
Run:    python make_guide.py           -> everything
        python make_guide.py step4     -> only the pictures whose name contains "step4"
"""
import sys

import manifold3d
import numpy as np
from PIL import Image, ImageDraw, ImageFilter, ImageFont

import make_pole_clamp
from make_pole_clamp import *

make_pole_clamp.eased = lambda cs, h, e=0, top=0: cs.extrude(h)      # plain edges: the tiny chamfer steps draw as black bands

OUT = HERE / "pictures"
OUT.mkdir(exist_ok=True)
ORANGE, PALE, GREY, LIGHT, BLUE = (242, 140, 40), (250, 190, 115), (165, 170, 176), (205, 209, 213), (70, 140, 215)
DARK, GREEN, RED, YELLOW, TAN, PURPLE, BLACK, TEAL = (95, 98, 104), (30, 150, 85), (205, 55, 45), (255, 225, 90), (205, 170, 120), (150, 115, 200), (60, 60, 64), (45, 170, 165)
manifold3d.set_circular_segments(40)
F, FP, L, A, PU, CL, HA, JW, KN = frame("jaw"), frame("pin"), lid(), arm().simplify(0.05), sheave(), cleat(), handle(), jaw(), knob()


# --- hardware ---
def hexbar(r, h):
    return Manifold.cylinder(h, r, r, 6)


def bolt(length):
    """Points up (+z), underside of the head at z = 0."""
    return hexbar(8.2, 7).translate((0, 0, -7)) + Manifold.cylinder(length, 4.7)


def nut():
    return hexbar(8.2, 8) - cyl(0, 0, 4.8, -1, 9)


def tube(pts, d):
    pts = [tuple(map(float, p)) for p in pts]
    return Manifold.compose([Manifold.batch_hull([Manifold.sphere(d / 2, 10).translate(p) for p in q]) for q in zip(pts, pts[1:])])


def knot(p, d=13):
    return Manifold.sphere(d / 2, 16).translate(tuple(p))


def polar(side, r, deg, z):
    a = math.radians(deg)
    return side * (PIV[0] + r * math.cos(a)), PIV[1] + r * math.sin(a), z


def cord(side, rot, z_end=190):
    z, r = PL + 0.5 + CORD_Z, CORD_R + 2.5
    pts = [polar(side, 34, KNOT_A + rot, z), polar(side, r, KNOT_A + rot, z)]
    pts += [polar(side, r, a, z) for a in np.arange(KNOT_A + rot, 270, -6)] + [polar(side, r, 270, z)]
    q = SHV_B + 2.5
    pts += [(side * (SHV_X - q * math.sin(t)), SHV_Y, SHV_Z - q * math.cos(t)) for t in np.linspace(0, math.pi / 2, 7)]
    pts += [(side * (SHV_X - q), SHV_Y, z_end)]
    return tube(pts, 5) + knot(pts[0])


def bungee(rot):
    def half(s):
        z = PL + 0.5 + (BUN_Z if s > 0 else HUB_H - BUN_Z)
        return [polar(s, 17, rot, z), polar(s, BUN_R + 3.5, rot, z)] + [polar(s, BUN_R + 3.5, a, z) for a in np.arange(rot, 90, 6)] + [polar(s, BUN_R + 3.5, 90, z)]
    r, l = half(1), half(-1)
    return tube(r + l[::-1], 7) + knot(r[0]) + knot(l[0])


def pulley_at(s, dy=0.0):
    return PU.translate((0, 0, -SHV_W / 2)).rotate((90, 0, 0)).translate((s * SHV_X, SHV_Y + dy, SHV_Z))


def axle(s, out=0.0):
    """(bolt, nuts) for a pulley, pulled `out` mm apart."""
    back = SHV_Y - SHV_W / 2 - 8.4
    b = bolt(50.8).rotate((-90, 0, 0)).translate((s * SHV_X, back - out, SHV_Z))
    n = nut().rotate((-90, 0, 0))
    front = SHV_Y + SHV_W / 2 + 8.4
    return b, n.translate((s * SHV_X, front, SHV_Z)) + n.translate((s * SHV_X, front + 9, SHV_Z))


def strap(z0, stick_r=19.0, w=20):
    """Strap round the tail (or cleat) and stick, as a band."""
    s = tail_outline() - CrossSection.square((200, 60)).translate((-100, -112)) - CrossSection.square((60, 60)).translate((38, -90)) - CrossSection.square((60, 60)).translate((-98, -90))
    h = CrossSection.batch_hull([s.offset(-1.5, JoinType.Miter), disc(0, APEX - stick_r * math.sqrt(2), stick_r)])
    return (h.offset(2.5, JoinType.Round) - h).extrude(w).translate((0, 0, z0)) + box(-11, 11, APEX - 2.45 * stick_r - 8, APEX - 2.4 * stick_r - 1, z0 - 1.5, z0 + w + 1.5)


STICK_C = (0, APEX - 19 * math.sqrt(2))


def stick(z0, z1):
    return cyl(*STICK_C, 19, z0, z1)


def flipped(m):
    """As printed -> as used (tail down)."""
    return m.rotate((0, 180, 0))


# --- renderer: straight-on (orthographic) z-buffer with ink outlines ---
class Cam:
    """az 0 = from the worker's side looking at the pole; + = walk round to the right. el 90 = from above."""
    def __init__(self, az, el, centre, span, size=(1400, 1000)):
        a, e = math.radians(az), math.radians(el)
        self.dir = np.array([math.sin(a) * math.cos(e), -math.cos(a) * math.cos(e), math.sin(e)])
        self.right = np.array([math.cos(a), math.sin(a), 0])
        self.up = np.array([-math.sin(a) * math.sin(e), math.cos(a) * math.sin(e), math.cos(e)])
        self.c, self.size, self.k = np.array(centre, float), size, size[0] / span

    def px(self, p, ss=1):
        d = np.asarray(p, float) - self.c
        return np.stack([(d @ self.right) * self.k * ss + self.size[0] * ss / 2, self.size[1] * ss / 2 - (d @ self.up) * self.k * ss], -1)


def render(cam, things, ss=2):
    W, H = cam.size[0] * ss, cam.size[1] * ss
    depth, ids, col, nrm = np.full((H, W), -1e9), np.zeros((H, W), int), np.full((H, W, 3), 255.0), np.zeros((H, W, 3))
    light = cam.dir * 0.75 + cam.up * 0.55 - cam.right * 0.35
    light /= np.linalg.norm(light)
    for i, (m, c) in enumerate(things, 1):
        q = m.to_mesh()
        v, t = np.asarray(q.vert_properties)[:, :3].astype(float), np.asarray(q.tri_verts)
        s, z = cam.px(v, ss), (v - cam.c) @ cam.dir
        n = np.cross(v[t[:, 1]] - v[t[:, 0]], v[t[:, 2]] - v[t[:, 0]])
        ln = np.linalg.norm(n, axis=1)
        n = n / np.maximum(ln, 1e-12)[:, None]
        for k in np.nonzero((n @ cam.dir > 1e-4) & (ln > 1e-9))[0]:
            P, Z = s[t[k]], z[t[k]]
            x0, x1 = max(int(P[:, 0].min()), 0), min(int(P[:, 0].max()) + 1, W - 1)
            y0, y1 = max(int(P[:, 1].min()), 0), min(int(P[:, 1].max()) + 1, H - 1)
            if x0 > x1 or y0 > y1:
                continue
            (ax, ay), (bx, by), (cx, cy) = P
            det = (by - cy) * (ax - cx) + (cx - bx) * (ay - cy)
            if abs(det) < 1e-9:
                continue
            X, Y = np.arange(x0, x1 + 1)[None, :] + 0.5, np.arange(y0, y1 + 1)[:, None] + 0.5
            a = ((by - cy) * (X - cx) + (cx - bx) * (Y - cy)) / det
            b = ((cy - ay) * (X - cx) + (ax - cx) * (Y - cy)) / det
            g = 1 - a - b
            zz = a * Z[0] + b * Z[1] + g * Z[2]
            sl = (slice(y0, y1 + 1), slice(x0, x1 + 1))
            ok = (a >= -1e-6) & (b >= -1e-6) & (g >= -1e-6) & (zz > depth[sl])
            if ok.any():
                depth[sl][ok], ids[sl][ok], nrm[sl][ok] = zz[ok], i, n[k]
                col[sl][ok] = np.array(c) * (0.58 + 0.46 * max(0, n[k] @ light))
    ink = np.zeros((H, W), bool)
    for dy, dx in ((0, 1), (1, 0)):
        a, b = (slice(0, H - dy), slice(0, W - dx)), (slice(dy, H), slice(dx, W))
        e = (ids[a] != ids[b]) | (((nrm[a] * nrm[b]).sum(-1) < 0.8) & (ids[a] > 0)) | ((abs(depth[a] - depth[b]) > 6) & (ids[a] > 0) & (ids[b] > 0))
        ink[a] |= e
    mask = Image.fromarray((ink * 255).astype("uint8")).filter(ImageFilter.MaxFilter(3))
    im = Image.fromarray(np.clip(col, 0, 255).astype("uint8"))
    im.paste((35, 35, 40), (0, 0), mask)
    return im.resize(cam.size, Image.LANCZOS)


def font(s, bold=False):
    return ImageFont.truetype("arialbd.ttf" if bold else "arial.ttf", s)


def say(im, text, at, cam=None, point=None, size=26, fill=(255, 255, 255)):
    """Text box centred at pixel `at`, with a line to a 3D point."""
    d = ImageDraw.Draw(im)
    f = font(size)
    b = d.multiline_textbbox(at, text, font=f, anchor="mm", align="center")
    if point is not None:
        p = tuple(cam.px(point))
        d.line([at, p], fill=(20, 20, 20), width=3)
        d.ellipse([p[0] - 6, p[1] - 6, p[0] + 6, p[1] + 6], fill=(20, 20, 20))
    d.rounded_rectangle([b[0] - 10, b[1] - 8, b[2] + 10, b[3] + 8], 8, fill=fill, outline=(20, 20, 20), width=2)
    d.multiline_text(at, text, font=f, anchor="mm", align="center", fill=(15, 15, 15))


def arrow(im, cam, a, b, colour=(200, 30, 30), width=7):
    """Arrow between two 3D points."""
    d = ImageDraw.Draw(im)
    p, q = cam.px(a), cam.px(b)
    u = (q - p) / np.linalg.norm(q - p)
    n = np.array([-u[1], u[0]])
    d.line([tuple(p), tuple(q - u * 14)], fill=colour, width=width)
    d.polygon([tuple(q), tuple(q - u * 24 + n * 13), tuple(q - u * 24 - n * 13)], fill=colour)


def title(im, text):
    ImageDraw.Draw(im).text((24, 18), text, font=font(38, True), fill=(15, 15, 15))


def across(m):
    """Cleat-frame solid -> turned to face the worker, on the far side of the stick from the head's V pad."""
    return m.translate((0, -STICK_C[1], 0)).rotate((0, 0, 180)).translate((0, STICK_C[1], 0))


HAND_Y, CLEAT_Z, Y_Z = 2 * STICK_C[1] - 8, -520.0, -300.0


def head(rot, lid_on=True, mount="jaw"):
    """The whole head as printed way up (no stick): [(solid, colour)]."""
    t = [(F if mount == "jaw" else FP, GREY), (right_arm(A, rot), ORANGE), (left_arm(A, rot), PALE), (bungee(rot), RED)]
    if lid_on:
        t.append((L, LIGHT))
    for s in (1, -1):
        b, n = axle(s)
        t += [(pulley_at(s), BLUE), (b, BLACK), (n, BLACK)]
        for (x, y), k in ((PIV, 2), (COL, 1)):
            t.append((bolt(76).translate((s * x, y, 0)), BLACK))
            t += [(nut().translate((s * x, y, 2 * PL + GAP + 9 * i)), BLACK) for i in range(k if lid_on else 0)]
    return t


def holder(mount):
    """Jaw or pin on a 1.5 in stick, as printed way up."""
    m = stick_hardware({"jaw": JW, "knob": KN}, mount, 19.0)
    c = [TEAL] + [BLACK, TEAL] * 2 if mount == "jaw" else [BLACK, TEAL]
    return list(zip(m, c))


def in_use(rot, whole=True, mount="jaw"):
    """Head on the stick, right way up for use, with its jaw or pin, cord, cleat and handle."""
    t = [(flipped(m), c) for m, c in head(rot, mount=mount)]
    t += [(flipped(cord(s, rot, 60)), GREEN) for s in (1, -1)]
    t += [(flipped(m), c) for m, c in holder(mount)]
    x = SHV_X - SHV_B - 2.5
    t += [(tube([(s * x, SHV_Y, -58), (s * x, SHV_Y - 3, -140), (0, HAND_Y, Y_Z)], 5), GREEN) for s in (1, -1)]
    lift = (CORD_R + 2.5) * math.radians(rot + OPEN)
    hand = HAND_Y - 48 * min(1, (rot + OPEN) / 5)      # unhooked from the cleat unless the arms are wide open
    if whole:
        t += [(stick(-640, 130), YELLOW), (tube([(0, HAND_Y, Y_Z), (0, hand, CLEAT_Z - 20 + lift)], 5), GREEN), (knot((0, HAND_Y, Y_Z), 12), GREEN),
              (across(CL).translate((0, 0, CLEAT_Z)), PURPLE), (across(strap(0)).translate((0, 0, CLEAT_Z + 29)), DARK),
              (HA.rotate((180, 0, 0)).translate((0, hand, CLEAT_Z + lift)), PURPLE)]
    else:
        t.append((stick(-260, 130), YELLOW))
    return t


# --- pictures ---
def parts():
    cam = Cam(0, 48, (0, -125, 0), 980, (1500, 1180))
    t = [(F.translate((-215, 130, 0)), GREY), (L.rotate((0, 180, 0)).translate((215, 110, 54)), LIGHT),
         (A.rotate((0, 0, 90)).translate((-90, -125, 0)), ORANGE), (A.rotate((0, 0, 90)).translate((385, -125, 0)), ORANGE),
         (PU.translate((-420, -270, 0)), BLUE), (PU.translate((-380, -270, 0)), BLUE), (CL.translate((180, -230, 0)), PURPLE), (HA.translate((350, -265, 0)), PURPLE),
         (JW.translate((-400, -400, 0)), TEAL), (KN.translate((-320, -410, 0)), TEAL), (KN.translate((-275, -410, 0)), TEAL), (KN.translate((130, -410, 0)), TEAL)]
    t += [(bolt(76).rotate((0, 90, 0)).translate((-310, -235 - 22 * i, 8)), BLACK) for i in range(4)]
    t += [(bolt(51).rotate((0, 90, 0)).translate((-185, -255 - 24 * i, 8)), BLACK) for i in range(2)]
    t += [(nut().translate((-85 + 24 * (i % 5), -255 - 26 * (i // 5), 0)), BLACK) for i in range(10)]
    t += [(bolt(76).rotate((0, 90, 0)).translate((-230, -395 - 24 * i, 8)), BLACK) for i in range(2)] + [(nut().translate((-120, -395 - 26 * i, 0)), BLACK) for i in range(2)]
    t += [(bolt(76).rotate((0, 90, 0)).translate((170, -408, 8)), BLACK), (nut().translate((280, -408, 0)), BLACK)]
    im = render(cam, t)
    title(im, "What you need")
    for q, p in (("Frame", (-215, 0, 0)), ("Lid", (215, 0, 0)), ("Arm x2 (both the same part)", (-15, -190, 0)), ("Pulley x2", (-400, -325, 0)), ("3 in bolt x4", (-270, -335, 0)), ("2 in bolt x2", (-160, -325, 0)),
                 ("Nut x10", (-38, -330, 0)), ("Cleat (optional)", (180, -335, 0)), ("Handle (optional)", (350, -335, 0)),
                 ("JAW version adds: jaw, 2 knobs, 2 more 3 in bolts, 2 nuts", (-250, -490, 0)), ("PIN version adds: 1 knob, 1 more 3 in bolt, 1 nut", (235, -490, 0))):
        say(im, q, tuple(cam.px(p)), size=24)
    return im


def step1():
    cam = Cam(-28, 34, (0, -62, 45), 400)
    t = [(F, GREY)]
    for s in (1, -1):
        b, n = axle(s, 75 if s > 0 else 0)
        t += [(pulley_at(s).translate((0, 0, 70 if s > 0 else 0)), BLUE), (b, BLACK), (n, BLACK)]
    im = render(cam, t)
    title(im, "Step 1: pulleys")
    arrow(im, cam, (SHV_X, SHV_Y, SHV_Z + 54), (SHV_X, SHV_Y, SHV_Z + 12))
    arrow(im, cam, (SHV_X, SHV_Y - 40, SHV_Z + 14), (SHV_X, SHV_Y - 20, SHV_Z + 14))
    say(im, "Pulley drops between\nthe two brackets", (1170, 250), cam, (SHV_X + 10, SHV_Y, SHV_Z + 72))
    say(im, "2 in bolt, from your side", (1060, 925), cam, (SHV_X, SHV_Y - 80, SHV_Z))
    say(im, "Two nuts, locked against\neach other. Pulley must spin.", (245, 330), cam, (-SHV_X, SHV_Y + 28, SHV_Z + 6))
    say(im, "Flat plate on the table,\ntall part up, notch toward you", (270, 930))
    return im


def step2():
    cam = Cam(20, 40, (25, -5, 25), 330)
    z = PL * 0 + CORD_Z
    a = math.radians(KNOT_A)
    u = np.array([math.cos(a), math.sin(a)])
    pts = [(*(u * 34), z), (*(u * 52), z), (*(u * 60 + np.array([-14, -6])), z), (*(u * 62 + np.array([-60, -22])), z - 6), (*(u * 62 + np.array([-110, -28])), z - 10)]
    c = tube(pts, 5) + knot(pts[0])
    bp = [(17, 0, BUN_Z), (34, 0, BUN_Z), (60, 4, BUN_Z), (110, 14, BUN_Z - 4), (150, 20, BUN_Z - 10)]
    im = render(cam, [(A, ORANGE), (c, GREEN), (tube(bp, 7) + knot(bp[0], 14), RED)])
    title(im, "Step 2: where the ropes go on each arm")
    say(im, "CORD: in through the hole\nin the outer rim, knot it\nin the round pocket", (215, 620), cam, (u[0] * 34, u[1] * 34 - 2, z + 12))
    say(im, "BUNGEE: knot drops into\nthe oval pocket\n(not yet: that's step 4)", (1150, 300), cam, (17, 0, BUN_Z + 6))
    return im


def step3():
    cam = Cam(-24, 34, (0, -20, 15), 470)
    z1, z0 = PL + 0.5 + BUN_Z, PL + 0.5 + HUB_H - BUN_Z
    y = PIV[1] + BUN_R + 3.5
    b = tube([(-101, y - 4, z0 - 6), (-70, y, z0 + 3), (70, y, z1 - 3), (101, y - 4, z1 - 6)], 7) + knot((-101, y - 4, z0 - 6), 14) + knot((101, y - 4, z1 - 6), 14)
    t = [(F, GREY), (b, RED)]
    for s in (1, -1):
        n = axle(s)
        t += [(pulley_at(s), BLUE), (n[0], BLACK), (n[1], BLACK)]
        t += [(bolt(76).translate((s * PIV[0], PIV[1], 0 if s < 0 else -75)), BLACK), (bolt(76).translate((s * COL[0], COL[1], 0)), BLACK)]
    im = render(cam, t)
    title(im, "Step 3: bolts and bungee")
    arrow(im, cam, (PIV[0] + 16, PIV[1], -70), (PIV[0] + 16, PIV[1], -22))
    say(im, "Four 3 in bolts, pushed\nup from underneath", (1200, 800), cam, (PIV[0], PIV[1], -60))
    say(im, "Bungee through the tunnel\nbehind the V pad. Knot both ends:\n8 in between knots, not stretched", (1120, 215), cam, (96, y - 3, z1 - 3))
    return im


def step4():
    cam = Cam(-18, 40, (0, 25, 55), 600)
    t = [(F, GREY), (right_arm(A, 60).translate((0, 0, 95)), ORANGE), (left_arm(A, 60), PALE)]
    for s in (1, -1):
        n = axle(s)
        t += [(pulley_at(s), BLUE), (n[0], BLACK), (n[1], BLACK)]
        t += [(bolt(76).translate((s * x, y, 0)), BLACK) for x, y in (PIV, COL)]
    y, zl, zr = PIV[1] + BUN_R + 3.5, PL + 0.5 + HUB_H - BUN_Z, PL + 0.5 + BUN_Z
    e = polar(1, 17, 60, zr + 95)
    t.append((tube([(-PIV[0], y, zl), (0, y, (zl + zr) / 2), (70, y + 2, zr + 10), polar(1, 38, 70, zr + 95), e], 7) + knot(e, 14), RED))
    im = render(cam, t)
    title(im, "Step 4: arms, folded inward")
    arrow(im, cam, (PIV[0] + 30, PIV[1], 95), (PIV[0] + 30, PIV[1], 40))
    say(im, "RIGHT arm: as printed\n(pockets face up)", (1225, 300), cam, polar(1, 40, 320, 140))
    say(im, "LEFT arm: same part,\nturned over", (165, 740), cam, polar(-1, 30, 300, 48))
    say(im, "Put a bungee knot in each oval pocket.\nStretch it to get the second arm on its bolt.", (1050, 915), cam, (64, y + 2, zr + 8))
    return im


def step5():
    cam = Cam(-25, 42, (0, -22, 45), 470)
    t = [x for x in head(FOLD, lid_on=False)] + [(cord(s, FOLD, 150), GREEN) for s in (1, -1)]
    im = render(cam, t)
    title(im, "Step 5: run the cords")
    x = SHV_X - SHV_B - 2.5
    say(im, "1. Around the OUTSIDE rim,\nin the groove", (215, 905), cam, polar(-1, 51, 290, PL + 21))
    say(im, "2. Under the pulley,\nbetween the brackets", (700, 925), cam, (-SHV_X + 8, SHV_Y, SHV_Z + 9))
    say(im, "3. Straight up", (1010, 130), cam, (x, SHV_Y, 135))
    say(im, "Bungee stays on the\nfar side of both bolts", (190, 250), cam, (-82, PIV[1] + BUN_R + 3.5, PL + 18))
    return im


def step6():
    cam = Cam(-22, 32, (0, 0, 75), 560)
    t = head(FOLD, lid_on=False) + [(cord(s, FOLD, 190), GREEN) for s in (1, -1)]
    t.append((L.translate((0, 0, 90)), LIGHT))
    for s in (1, -1):
        for (x, y), k in ((PIV, 2), (COL, 1)):
            t += [(nut().translate((s * x, y, 175 + 14 * i)), BLACK) for i in range(k)]
    im = render(cam, t)
    title(im, "Step 6: lid and nuts")
    for s in (1, -1):
        arrow(im, cam, (s * PIV[0], PIV[1], 172), (s * PIV[0], PIV[1], 150))
        arrow(im, cam, (s * 135, PIV[1], 135), (s * 135, PIV[1], 92))
    say(im, "ARM bolts: two nuts each,\nlocked together but LOOSE.\nArms must swing freely.", (190, 210), cam, (-PIV[0], PIV[1], 186))
    say(im, "MIDDLE bolts:\none nut each, snug", (820, 130), cam, (COL[0], COL[1], 181))
    say(im, "Lid: peg points DOWN", (1180, 330), cam, (110, -30, 144))
    return im


def step7_jaw():
    cam = Cam(-32, 14, (0, -10, -60), 590)
    t = in_use(FOLD, whole=False)
    im = render(cam, t)
    title(im, "Step 7 (jaw version): turn it over, clamp it to the stick")
    say(im, "Flat plate is now on TOP,\ncords hang DOWN", (200, 330), cam, (-100, -40, 0))
    z = -(JAW_Z0 + TAIL_Z) / 2
    say(im, "Jaw goes behind the stick", (250, 700), cam, (-39, jaw_y(19) - 10, z - 10))
    say(im, "Two hand knobs: tighten\nthem evenly, hand tight", (1080, 800), cam, (JAW_X, jaw_y(19) - JAW_T - 13, z))
    say(im, "Stick's top can stand\nabove the clamp", (330, 130), cam, (-8, STICK_C[1], 110))
    return im


def step7_pin():
    cam = Cam(-32, 14, (0, -10, -60), 590)
    im = render(cam, in_use(FOLD, whole=False, mount="pin"))
    title(im, "Step 7 (pin version): turn it over, pin it to the stick")
    say(im, "Flat plate is now on TOP,\ncords hang DOWN", (200, 330), cam, (-100, -40, 0))
    say(im, "Bolt goes in from the POLE side,\nthrough the frame and the stick", (270, 700), cam, (-20, -30, -PIN_Z))
    say(im, "One hand knob locks it", (1080, 800), cam, (0, STICK_C[1] - 19 - KNOB_H, -PIN_Z))
    say(im, "Hole in the stick: 3/8 in, front to back,\n4 in below the flat plate", (1090, 900))
    say(im, "Stick's top can stand\nabove the clamp", (330, 130), cam, (-8, STICK_C[1], 110))
    return im


def step8():
    cam = Cam(-32, 14, (0, -60, -270), 900, (1100, 1150))
    im = render(cam, in_use(-OPEN))
    title(im, "Step 8: pull cord")
    say(im, "Tie both cords to one long cord.\nSame length on both sides.", (810, 560), cam, (0, HAND_Y, Y_Z))
    say(im, "Really about 10 ft of cord here\n(drawn short to fit)", (830, 735), cam, (0, HAND_Y, -380))
    say(im, "Cleat (optional): strap at waist\nheight, fork toward you, at the bottom", (270, 830), cam, (-18, HAND_Y + 5, CLEAT_Z + 14))
    say(im, "Handle (optional): hook it under\nthe fork to hold the arms open", (800, 1070), cam, (40, HAND_Y, CLEAT_Z - 12))
    return im


def stack(ims, gap=10):
    w = sum(i.width for i in ims) + gap * (len(ims) - 1)
    out = Image.new("RGB", (w, max(i.height for i in ims)), (200, 200, 200))
    x = 0
    for i in ims:
        out.paste(i, (x, 0))
        x += i.width + gap
    return out


def a_pole(dy=0.0, z0=-900, z1=400):
    return cyl(0, 5 * IN / math.sin(VA) + dy, 5 * IN, z0, z1), TAN


GRIP = 13.5


def views():
    t = [*in_use(GRIP, whole=False)]
    size = (640, 700)
    out = []
    cam = Cam(0, 0, (0, 0, -50), 480, size)
    im = render(cam, t + [a_pole()])
    title(im, "FRONT (your side)")
    say(im, "Arm", (90, 250), cam, (-143, 60, -20), 30)
    say(im, "Pulley and cord", (520, 560), cam, (SHV_X - 9, SHV_Y, -62), 30)
    say(im, "Jaw", (110, 560), cam, (-38, jaw_y(19) - 15, -110), 30)
    say(im, "Pole", (560, 130), size=30)
    out.append(im)
    cam = Cam(90, 0, (0, 85, -50), 480, size)
    im = render(cam, t + [a_pole()])
    title(im, "SIDE")
    say(im, "Stick", (70, 160), cam, (0, STICK_C[1], 90), 30)
    say(im, "Frame on top", (190, 235), cam, (100, -40, -2), 30)
    say(im, "Jaw knobs", (290, 640), cam, (JAW_X, jaw_y(19) - JAW_T - 8, -103), 30)
    say(im, "Pole", (520, 130), size=30)
    out.append(im)
    cam = Cam(0, 90, (0, 85, 0), 480, size)
    im = render(cam, t + [a_pole(z0=-60, z1=-58)])
    title(im, "TOP (looking down)")
    say(im, "Pole", tuple(cam.px((0, 130, 0))), size=30)
    say(im, "Arm", (80, 130), cam, (-150, 130, -20), 30)
    say(im, "Frame", (540, 560), cam, (90, -35, 0), 30)
    say(im, "Stick", (320, 650), cam, (*STICK_C, 130), 30)
    out.append(im)
    return stack(out)


def gif(body_at=in_use, FOLD=FOLD, OPEN=OPEN, GRIP=GRIP, name="how-it-works"):
    size, frames, times = (440, 560), [], []
    cams = [("FRONT", Cam(0, 8, (0, 0, -215), 700, size)), ("SIDE", Cam(90, 8, (0, 120, -215), 700, size)), ("TOP", Cam(0, 90, (0, 130, 0), 620, size))]
    global A
    keep, A = A, arm().simplify(0.4)
    far = 330.0
    ease = lambda n: [(1 - math.cos(math.pi * (i + 1) / n)) / 2 for i in range(n)]
    shots = [("Folded for carrying", FOLD, far, 900)]
    shots += [("Pull the cord: arms open", FOLD + (-OPEN - FOLD) * e, far, 70) for e in ease(12)]
    shots += [("Stand it against the pole", -OPEN, far * (1 - e), 70) for e in ease(12)]
    shots[-1] = (*shots[-1][:3], 500)
    shots += [("Let go: the bungee closes the arms", -OPEN + (GRIP + OPEN) * e, 0.0, 70) for e in ease(9)]
    shots += [("Hands free: step back, take the picture", GRIP, 0.0, 2200)]
    shots += [("Pull the cord: arms open", GRIP - (GRIP + OPEN) * e, 0.0, 70) for e in ease(9)]
    shots += [("Move to the next pole", -OPEN, far * e, 70) for e in ease(12)]
    shots += [("Let go: it folds itself", -OPEN + (FOLD + OPEN) * e, far, 70) for e in ease(10)]
    for text, rot, dy, ms in shots:
        body = body_at(rot)
        ims = []
        for n, cam in cams:
            im = render(cam, body + [a_pole(dy) if n != "TOP" else a_pole(dy, -60, -58)], ss=2)
            ImageDraw.Draw(im).text((12, 10), n, font=font(22, True), fill=(15, 15, 15))
            ims.append(im)
        row = stack(ims, 6)
        page = Image.new("RGB", (row.width, row.height + 64), (25, 30, 40))
        page.paste(row, (0, 64))
        ImageDraw.Draw(page).text((page.width / 2, 32), text, font=font(34, True), fill=(255, 255, 255), anchor="mm")
        frames.append(page)
        times.append(ms)
    A = keep
    pick = [0, 13, 26, 34]                       # folded, going to the pole, closing, holding
    grid = Image.new("RGB", (frames[0].width * 2 + 12, frames[0].height * 2 + 12), (255, 255, 255))
    for k, f in enumerate(pick):
        grid.paste(frames[f], ((k % 2) * (frames[0].width + 12), (k // 2) * (frames[0].height + 12)))
    grid.save(OUT / f"{name}.png")
    pal = frames[26].quantize(160, method=Image.Quantize.MAXCOVERAGE)
    frames = [f.quantize(palette=pal, dither=Image.Dither.NONE) for f in frames]
    frames[0].save(OUT / f"{name}.gif", save_all=True, append_images=frames[1:], duration=times, loop=0, optimize=True)
    return frames[0]


PICS = {"parts": parts, "step1": step1, "step2": step2, "step3": step3, "step4": step4, "step5": step5, "step6": step6, "step7-jaw": step7_jaw, "step7-pin": step7_pin, "step8": step8, "views": views, "gif": gif}

if __name__ == "__main__":
    for n, f in PICS.items():
        if len(sys.argv) < 2 or sys.argv[1] in n:
            im = f()
            if n != "gif":
                im.quantize(256, dither=Image.Dither.NONE).save(OUT / f"{n}.png", optimize=True)
            print(n)

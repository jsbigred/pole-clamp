# Pole clamp: one-person 15 ft measuring stick

Clamp for the top of the stick. A bungee shuts the arms around the power pole; pulling a rope opens them. With no pole it folds itself to about 14 x 8 x 4 in.

**Status: not printed or field-tested yet.** Fits power poles 7 to 13 in wide (best at 12 in and under) and sticks 1 to 2 in wide. No hole in the stick needed.

There is also a [bigger, stronger pair of versions](JAW-AND-PIN.md) with more parts.

## Try the easy way first
The stick stands on the ground, so it may only need holding at **chest height**: wrap a long bungee or Velcro strap around the stick and the pole by hand, step back, take the photo. If the top stays within a couple of inches of the pole, you don't need this clamp.

## Safety
- This is not a rated hot stick. Have your safety person approve it before it goes near lines.
- Fiberglass stick only, clean and dry. Never aluminum. No metal bolts or buckles.
- **No carbon-fiber filament** (ASA-CF, PETG-CF, PA-CF): it conducts.
- Don't leave it standing in wind over about 15 mph until you have tested it. Keep people out from under it.
- Don't put rubber on the arms. They would grip so hard that a yank might not free them.

## Print
`pole-clamp-simple.3mf`: 2 plates on the H2D, **8.1 hours, 340 g**, no supports.

1. Frame, jaw and washers (4.7 h)
2. Both arms (3.3 h)

It is set up for ASA. **PETG is fine to start with** (switch the filament in Bambu Studio and re-slice; it comes out about 20% heavier). Use ASA for clamps that live in a hot truck or stay in the sun all year. Bright color, not black.

## Buy (per clamp)
| Qty | Item |
|---|---|
| 4 | 3/8-16 x 3 in nylon hex bolt |
| 2 | 3/8-16 nylon hex nut |
| 2 | 3/8-16 nylon wing nut (a plain nylon nut and pliers works too) |
| 2 ft | 1/4 in bungee (shock cord) |
| 25 ft | 3/16 in polypropylene rope |

## Put it together
![Everything in it](pictures/simple-parts.png)

![Step 1](pictures/simple-step1.png)
**1. Bolts, bungee, arms.** Push two bolts up through the posts. Feed the bungee through the tunnel and knot both ends: **6 in between knots, not stretched.** Drop both arms on, folded inward: the right one with its slot up, the left one turned over. Hook a knot in each slot.

![Step 2](pictures/simple-step2.png)
**2. Nuts and rope.** Washer, then nut, on each post. Tighten the nuts; the arms must still swing freely. Cut 6 ft of rope. Feed one end through the hole in each arm and knot it: **under** the right arm, **on top of** the left arm. Run both sides down through the funnels, so the rope hangs in a loop.

![Step 3](pictures/simple-step3.png)
**3. Onto the stick.** Flat side down. Push the other two bolts in from the pole side; their heads sit in the six-sided pockets. Stick in the notch, jaw behind it, wing nuts on, as tight as you can by hand. Tie the long rope to the middle of the hanging loop and put a hand loop at waist height.

### Finished: front, side and top
![Front, side and top](pictures/simple-views.png)

## Use it
![How it works](pictures/simple-how-it-works.gif)

1. Pull the rope: arms open. To free your hands, wrap it three times around the stick and hold the end against it.
2. Stand the stick against a clear side of the pole, away from ground wires, pipes and cables, with the foot slightly out so it leans in.
3. Let the rope up: arms close. Tug to check, then step back.
4. **Photo:** stand so the stick is at the left or right edge of the pole, not in front of it. The stick sits about 2 in off the pole, and from the front that makes it look slightly too big.
5. Pull the rope, lift away. If the rope ever fails, pull the stick straight back hard.

## Test before anyone uses it at 15 ft
1. Set it up at **chest height** on a pole. Open and close it 20 times, then pull the rope hard: the clamp must not slide down the stick.
2. Hook a luggage scale to the clamp and pull straight back. **Want 3 lb or more** before it lets go. Too weak: move the bungee knots a half inch closer, but not under 5.5 in.
3. Weigh the rope pull: expect about 25 lb. Over 35 lb, move the knots apart.
4. Let the rope hang loose, as if it broke, and make sure a hard yank still frees it.
5. Only then try 15 ft, on a calm day, on a pole with no wires if you can.

Each month, check the nuts, rope, bungee and arms. The bungee is the part that wears out.

## Change something
Numbers are at the top of `make_simple.py`; run it and it rechecks every clearance before writing the 3MF. `make_simple_guide.py` redraws the pictures, `make_pdf.py` rebuilds the PDFs.

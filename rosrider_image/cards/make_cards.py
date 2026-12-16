#!/usr/bin/env python3
"""
make_cards.py - print sheet of the duckiebot's AprilTag cards (tag36h11, 160 mm black square).

One card per A4 page: the command cards, the two follow cards and the ADMIN cards
(program change, calibration). The IDs and words must match card_commander.launch.py
(card_ids / card_commands) and follow.launch.py (follow_ids / approach_ids).
Card IDs are 500+ (tag36h11 has 0..586): 500-502 start/stop/estop, 503 reverse, 510-512 speed,
520+ ADMIN, 530-538 dock_0 .. dock_8, 550+ follow cards (550 turns only, 551 comes to the card; 560-565 are the faces of
the follow program's small cube, not printed here). Lower IDs are for the carpet and navigation.

524 REBOOT reboots the robot (it was CALIBRATE OPTICAL: the printed card does the same),
525 POWEROFF powers it off. REVERSE turns the robot round onto the other lane (while it drives).
585-586 are the top of the family: WING ATTACK PLAN R puts the robot in radio silence (Wi-Fi
off, the program runs on), its code OPA111 brings the radio back (program_switcher.py).
Every card works the moment it is seen (the ADMIN cards are kept in a folder): stop and estop
faster still, on a single frame (card_commander.launch.py).
Still to come in this deck (ADMIN, 526+): RESTART THE SERVICES.

    python3 make_cards.py [size_mm]       black square 160 (default) or 120 mm;
                                          writes cards_16cm.pdf / cards_12cm.pdf next to this script

The command cards work at any size. The robot takes every tag for 100 mm (param/apriltag.yaml):
follow corrects the follow cards' distance by their real size (follow.launch.py tag_size_ids /
tag_sizes), so a follow card printed at another size must be listed there.

Print at 100% / actual size. The 100 mm check line at the bottom of each page must
measure 100 mm.
"""
import os
import sys

import cv2
import numpy as np
import matplotlib
matplotlib.use('Agg')
matplotlib.rcParams['pdf.fonttype'] = 42             # TrueType fonts in the PDF: print shops take them
import matplotlib.pyplot as plt                      # noqa: E402
from matplotlib.backends.backend_pdf import PdfPages  # noqa: E402
from matplotlib.patches import Rectangle              # noqa: E402

PAGE_W, PAGE_H = 210.0, 297.0    # A4, mm
RED = '#d40000'                  # the ADMIN cards' warnings

# (id, title, subtitle, program it works in, admin)
CARDS = [
    (500, 'START',             'START THE PROGRAM',                 'ANY PROGRAM',      False),
    (501, 'STOP',              'SLOW DOWN AND STOP',                'ANY PROGRAM',      False),
    (502, 'ESTOP',             'EMERGENCY STOP, AT ONCE',           'ANY PROGRAM',      False),
    (503, 'REVERSE',           'TURN ROUND, DRIVE THE OTHER LANE',  'LOOP PROGRAM',     False),
    (510, 'SPEED SLOW',        'SLOW SPEED',                        'ANY PROGRAM',      False),
    (511, 'SPEED NORMAL',      'NORMAL SPEED',                      'ANY PROGRAM',      False),
    (512, 'SPEED FAST',        'FAST SPEED',                        'ANY PROGRAM',      False),
    *[(530 + n, f'DOCK {n}',   f'GO TO DOCK {n} AND PARK',          'LOOP PROGRAM',     False) for n in range(9)],
    (550, 'FOLLOW ANGLE',      'ROBOT TURNS TO FACE THIS CARD',     'FOLLOW PROGRAM',   False),
    (551, 'FOLLOW',            'ROBOT COMES TO THIS CARD',          'FOLLOW PROGRAM',   False),
    (520, 'PROGRAM FOLLOW',    'STOP LOOP, START FOLLOW',           'SWITCHES PROGRAM', True),
    (521, 'PROGRAM LOOP',      'STOP FOLLOW, START LOOP',           'SWITCHES PROGRAM', True),
    (522, 'CALIBRATE TRIM',    'STRAIGHT RUNS FROM THE DOCK',       'LOOP PROGRAM',     True),
    (523, 'CALIBRATE SPIN',    'FULL TURNS AT THE DOCK',            'LOOP PROGRAM',     True),
    (524, 'REBOOT',            'THE ROBOT STOPS, THEN REBOOTS',    'ANY PROGRAM',      True),
    (525, 'POWEROFF',          'THE ROBOT STOPS, THEN POWERS OFF', 'ANY PROGRAM',      True),
    (585, 'WING ATTACK PLAN R', 'RADIO SILENCE: PROGRAM RUNS ON',  'SPECIAL', True),
    (586, 'OPA111',            'RECALL CODE: RADIO BACK ON',        'SPECIAL', True),
]

_DICT = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)


def tag_bits(tag_id):
    """8x8 bits (True = white) incl. the black border, oriented like the AprilRobotics PNGs."""
    return np.rot90(cv2.aruco.drawMarker(_DICT, tag_id, 8) > 127, 2)


def page(pdf, black, tag_id, title, subtitle, program, admin):
    fig = plt.figure(figsize=(PAGE_W / 25.4, PAGE_H / 25.4))
    ax = fig.add_axes([0, 0, 1, 1])
    ax.set_xlim(0, PAGE_W)
    ax.set_ylim(0, PAGE_H)
    ax.set_aspect('equal')
    ax.axis('off')

    # tag: 8x8 modules with a 1-module white quiet zone
    q = black / 8
    big = black > 130.0                     # fills the page's width: tighter
    x0 = (PAGE_W - black) / 2
    y0 = PAGE_H - (46.0 if big else 45.0) - black
    bits = tag_bits(tag_id)
    for r in range(8):
        for c in range(8):
            if not bits[r, c]:
                ax.add_patch(Rectangle((x0 + c * q, y0 + (7 - r) * q), q, q,
                                       fc='black', ec='black', lw=0.05))

    if admin:
        # red outline above the tag, clear of its quiet zone: no fill, it saves ink
        bw, bh = black, 19.0
        bx, by = (PAGE_W - bw) / 2, y0 + black + q + 1.0
        ax.add_patch(Rectangle((bx, by), bw, bh, fill=False, ec=RED, lw=2.5))
        cap = 0.729 * 26 * 25.4 / 72            # height of the capitals, mm: centers them exactly
        ax.text(PAGE_W / 2, by + (bh - cap) / 2, 'A  D  M  I  N', ha='center', va='baseline',
                fontsize=26, fontweight='bold', color=RED)

    ty = y0 - q - (9.0 if big else 14.0)
    d1, d2, d3 = (10.0, 17.0, 24.0) if big else (12.0, 21.0, 30.0)
    ax.text(PAGE_W / 2, ty, ('COMMAND ' if 500 <= tag_id < 550 and not admin else '') + title,
            ha='center', va='center', fontsize=26, fontweight='bold')
    ax.text(PAGE_W / 2, ty - d1, subtitle, ha='center', va='center', fontsize=13)
    ax.text(PAGE_W / 2, ty - d2, f'TAG36H11  ID {tag_id}   |   {program}', ha='center', va='center',
            fontsize=10, color='0.25')
    if admin:
        ax.text(PAGE_W / 2, ty - d3, 'KEEP AWAY FROM THE MAT - FOR THE OPERATOR ONLY',
                ha='center', va='center', fontsize=10, fontweight='bold', color=RED)

    # 100 mm check line
    ly = 26.0
    lx0 = (PAGE_W - 100.0) / 2
    ax.plot([lx0, lx0 + 100.0], [ly, ly], color='black', lw=1.0)
    for x in (lx0, lx0 + 100.0):
        ax.plot([x, x], [ly - 2.5, ly + 2.5], color='black', lw=1.0)
    ax.text(PAGE_W / 2, ly - 7.0,
            f'THIS LINE MUST MEASURE 100 MM  |  BLACK SQUARE MUST MEASURE {black:.0f} MM',
            ha='center', va='center', fontsize=7.5)
    ax.text(PAGE_W / 2, ly - 12.0, 'PRINT AT 100% / ACTUAL SIZE - DO NOT FIT TO PAGE',
            ha='center', va='center', fontsize=7.5)
    pdf.savefig(fig)
    plt.close(fig)


def main():
    black = float(sys.argv[1]) if len(sys.argv) > 1 else 160.0
    if not 50.0 <= black <= 160.0:
        sys.exit('size_mm: 50 to 160 (what fits on A4 with its white border)')
    out = os.path.join(os.path.dirname(os.path.abspath(__file__)), f'cards_{black / 10:g}cm.pdf')
    with PdfPages(out) as pdf:
        for card in CARDS:
            page(pdf, black, *card)
    print(f'{out}: {len(CARDS)} pages')


if __name__ == '__main__':
    main()

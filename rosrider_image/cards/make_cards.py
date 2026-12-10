#!/usr/bin/env python3
"""
make_cards.py - print sheet of the duckiebot's AprilTag cards (tag36h11, 120 mm black square).

One card per A4 page: the follow target, the cube faces, the command cards and the
ADMIN program-change cards. The IDs and words must match card_commander.launch.py
(card_ids / card_commands) and follow.launch.py (follow_ids / approach_ids).
Card IDs are 500+ (tag36h11 has 0..586): 500-502 start/stop/estop, 510-512 speed,
520+ ADMIN, 550+ cube and follow cards (550 follow, 551-556 cube faces). Lower IDs are for the carpet and navigation.

    python3 make_cards.py [out.pdf]       (default: cards_12cm.pdf next to this script)

Print at 100% / actual size. The 100 mm check line at the bottom of each page must
measure 100 mm, and the black square 120 mm; otherwise the robot misjudges distance.
"""
import os
import sys

import cv2
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt                      # noqa: E402
from matplotlib.backends.backend_pdf import PdfPages  # noqa: E402
from matplotlib.patches import Rectangle              # noqa: E402

BLACK_MM = 120.0                 # black square edge: 8 modules
MODULE_MM = BLACK_MM / 8         # 15 mm
PAGE_W, PAGE_H = 210.0, 297.0    # A4, mm

# (id, title, subtitle, program it works in, admin)
CARDS = [
    (550, 'FOLLOW',            'ROBOT TURNS TO FACE THIS CARD',     'FOLLOW PROGRAM',   False),
    (551, 'CUBE FACE 1',       'ROBOT COMES TO THE CUBE',           'FOLLOW PROGRAM',   False),
    (552, 'CUBE FACE 2',       'ROBOT COMES TO THE CUBE',           'FOLLOW PROGRAM',   False),
    (553, 'CUBE FACE 3',       'ROBOT COMES TO THE CUBE',           'FOLLOW PROGRAM',   False),
    (554, 'CUBE FACE 4',       'ROBOT COMES TO THE CUBE',           'FOLLOW PROGRAM',   False),
    (555, 'CUBE FACE 5',       'ROBOT COMES TO THE CUBE',           'FOLLOW PROGRAM',   False),
    (556, 'CUBE FACE 6',       'ROBOT COMES TO THE CUBE',           'FOLLOW PROGRAM',   False),
    (500, 'START',             'START THE PROGRAM',                 'ANY PROGRAM',      False),
    (501, 'STOP',              'SLOW DOWN AND STOP',                'ANY PROGRAM',      False),
    (502, 'ESTOP',             'EMERGENCY STOP, AT ONCE',           'ANY PROGRAM',      False),
    (510, 'SPEED SLOW',        'SLOW SPEED',                        'ANY PROGRAM',      False),
    (511, 'SPEED NORMAL',      'NORMAL SPEED',                      'ANY PROGRAM',      False),
    (512, 'SPEED FAST',        'FAST SPEED',                        'ANY PROGRAM',      False),
    (520, 'PROGRAM FOLLOW',    'STOP LOOP, START FOLLOW',           'SWITCHES PROGRAM', True),
    (521, 'PROGRAM LOOP',      'STOP FOLLOW, START LOOP',           'SWITCHES PROGRAM', True),
]

_DICT = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)


def tag_bits(tag_id):
    """8x8 bits (True = white) incl. the black border, oriented like the AprilRobotics PNGs."""
    return np.rot90(cv2.aruco.drawMarker(_DICT, tag_id, 8) > 127, 2)


def page(pdf, tag_id, title, subtitle, program, admin):
    fig = plt.figure(figsize=(PAGE_W / 25.4, PAGE_H / 25.4))
    ax = fig.add_axes([0, 0, 1, 1])
    ax.set_xlim(0, PAGE_W)
    ax.set_ylim(0, PAGE_H)
    ax.set_aspect('equal')
    ax.axis('off')

    # tag: 8x8 modules, black square 120 mm, 1-module white quiet zone inside a thin cut line
    x0 = (PAGE_W - BLACK_MM) / 2
    y0 = PAGE_H - 45.0 - BLACK_MM
    q = MODULE_MM
    ax.add_patch(Rectangle((x0 - q, y0 - q), BLACK_MM + 2 * q, BLACK_MM + 2 * q,
                           fill=False, lw=0.4, ec='0.6'))
    bits = tag_bits(tag_id)
    for r in range(8):
        for c in range(8):
            if not bits[r, c]:
                ax.add_patch(Rectangle((x0 + c * q, y0 + (7 - r) * q), q, q,
                                       fc='black', ec='black', lw=0.05))

    if admin:
        # hatched band above the tag (outside its quiet zone) + ADMIN label: reads in black & white
        by = y0 + BLACK_MM + q + 4.0
        ax.add_patch(Rectangle((x0 - q, by), BLACK_MM + 2 * q, 18.0,
                               fc='white', ec='black', lw=1.2, hatch='////'))
        ax.add_patch(Rectangle((PAGE_W / 2 - 32, by + 3.0), 64, 12.0, fc='white', ec='black', lw=1.2))
        ax.text(PAGE_W / 2, by + 9.0, 'ADMIN', ha='center', va='center',
                fontsize=26, fontweight='bold', family='DejaVu Sans')

    ty = y0 - q - 14.0
    ax.text(PAGE_W / 2, ty, ('ADMIN: ' if admin else 'COMMAND ' if 500 <= tag_id < 550 else '') + title,
            ha='center', va='center', fontsize=24 if admin else 26, fontweight='bold')
    ax.text(PAGE_W / 2, ty - 12.0, subtitle, ha='center', va='center', fontsize=13)
    ax.text(PAGE_W / 2, ty - 21.0, f'TAG36H11  ID {tag_id}   |   {program}', ha='center', va='center',
            fontsize=10, color='0.25')
    if admin:
        ax.text(PAGE_W / 2, ty - 30.0, 'KEEP AWAY FROM THE MAT - FOR THE OPERATOR ONLY',
                ha='center', va='center', fontsize=10, fontweight='bold')

    # 100 mm check line
    ly = 26.0
    lx0 = (PAGE_W - 100.0) / 2
    ax.plot([lx0, lx0 + 100.0], [ly, ly], color='black', lw=1.0)
    for x in (lx0, lx0 + 100.0):
        ax.plot([x, x], [ly - 2.5, ly + 2.5], color='black', lw=1.0)
    ax.text(PAGE_W / 2, ly - 7.0, 'THIS LINE MUST MEASURE 100 MM  |  BLACK SQUARE MUST MEASURE 120 MM',
            ha='center', va='center', fontsize=7.5)
    ax.text(PAGE_W / 2, ly - 12.0, 'PRINT AT 100% / ACTUAL SIZE - DO NOT FIT TO PAGE',
            ha='center', va='center', fontsize=7.5)
    pdf.savefig(fig)
    plt.close(fig)


def main():
    out = sys.argv[1] if len(sys.argv) > 1 else os.path.join(os.path.dirname(os.path.abspath(__file__)),
                                                              'cards_12cm.pdf')
    with PdfPages(out) as pdf:
        for card in CARDS:
            page(pdf, *card)
    print(f'{out}: {len(CARDS)} pages')


if __name__ == '__main__':
    main()

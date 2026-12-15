#!/usr/bin/env python3
"""
make_floor.py - AprilTag floor for a two-lane loop road (tag36h11).

The floor is one global grid of NX x NY cells, PITCH apart (i along x, j along -y).
Every cell has an ID that encodes its position, so a detection alone tells where the
tag is:

    id = j * NX + i       x = i * PITCH,   y = -j * PITCH      (tag centre, metres)

This is the layout apriltag_localization.py already decodes with
grid_rows = NX, grid_cols = NY and grid_spacing_x = grid_spacing_y = PITCH
(row = id % grid_rows -> x, col = id // grid_rows -> -y). All tags face the same way.

Only the road cells get a tag. The road is ROAD cells wide around the edge of the
grid: 3 tag rows (edge, divider, edge) with a lane between each pair, so 2 lanes of
PITCH width. Each tag row is also a LINE_MM lane line, drawn as dashes in the gaps
between tags and as quarter circles round the corners, kept LINE_GAP_MM clear of
every tag's white quiet zone. The four outer corners of the loop get an L-shaped
bracket (BRACKET_MM wide, BRACKET_ARM_MM arms, BRACKET_GAP_MM out from the corner tag).
Grey arrows show the traffic flow (right-hand traffic). Beside the dock, the ROS logo
(west) and the Acada logo with a "robotik" sub-line (east), lying with their bottoms to
the outside (LOGOS, logo_lockup). Beside the spur, over the dock's
outer columns, three more tags a side (no lines) for precise positioning at the entrance.

Lines across a lane are coded by bar count, so a mono camera can read them (see BARS):
one solid bar = stop (red), three bars = speed trap (blue). The colours (BAR_RGB) are for
people and a future colour camera; in mono both read as dark grey. Nothing else on the
floor is dark across most of a lane's width. On the bottom road: one speed trap per lane
(per direction), in the middle of the straight.


Dock (default, --no-dock to leave it out): a junction on the top long road, a
two-lane spur into a dock with a row of parking spots (crosses), and stop lines
before the junction on each approach lane. See class Floor.

The other middle cells keep their IDs unprinted, ready for more road later
(--add i,j). With 21 x 11 the IDs are 0..230; floor IDs must stay below 500
(cards are 500+).

    python3 make_floor.py                       # floor_21x11.pdf next to this script
    python3 make_floor.py --nx 21 --ny 21       # other grid sizes
    python3 make_floor.py --png floor.png       # also a Gazebo texture (road white, middle grey)
    python3 make_floor.py --model DIR           # also a Gazebo model (model.sdf, model.config, texture)
    python3 make_floor.py --corner-fill         # add the 4 inner-corner cells (wider turns)
    python3 make_floor.py --no-dock             # loop only
    python3 make_floor.py --plan                # also floor_NXxNY_plan.pdf: the strip plan
                                                # (PRINT_MM wide pieces), as dashed outlines
    python3 make_floor.py --strips              # also floor_NXxNY_A.pdf .. _E.pdf: one PDF
                                                # per strip piece, to print (see strip_plan)
    python3 make_floor.py --track               # also floor_NXxNY_track.yaml: lanes, stop
                                                # lines, traps, zones in metres (see track())
    python3 make_floor.py --add 10,3 --add 10,4 # extra cells, e.g. a spur into the middle

The PDF is one page at 1:1 (5.25 x 2.75 m for 21 x 11). Print at 100 %: each black
square must measure TAG_MM and the tags PITCH_MM apart.
Note: 5.25 m is past the 200 inch page limit some PDF readers enforce.
"""
import argparse
import os
import re
import xml.etree.ElementTree as ET

import cv2
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt                      # noqa: E402
from matplotlib.backends.backend_pdf import PdfPages  # noqa: E402
from matplotlib.patches import Arc, PathPatch, Rectangle   # noqa: E402
from matplotlib.path import Path as MPath             # noqa: E402

NX = 21             # grid cells along x (i), default
NY = 11             # grid cells along -y (j), default: 5 cells inside the loop
ROAD = 3            # road width in cells: 3 tag rows -> 2 lanes
PITCH_MM = 250.0    # cell size = lane width
TAG_MM = 100.0      # black square edge: 8 modules
LINE_MM = 6.0       # lane line width
LINE_GAP_MM = 6.0   # clear space between a lane line and a tag's white quiet zone
STOP_MM = 6 * LINE_MM   # total width of a line across a lane (all bars and gaps)
STOP_END_MM = 20.0  # extra white between a stop line's end and the lane line (beyond LINE_GAP_MM)
BAR_MM = STOP_MM / 3     # bar and gap width of the multi-bar lines
# bars across a lane, by kind: (centre offset along the travel direction, width) in mm
BARS = {'stop': [(0.0, STOP_MM)],                                  # 1 bar, 36 mm
        'trap': [(-2 * BAR_MM, BAR_MM), (0.0, BAR_MM), (2 * BAR_MM, BAR_MM)]}  # 3 bars, 12 mm gaps
# bar colours: one RGB channel full, two at zero (two inks), so a mono camera still sees
# them dark: red ~30 % grey, blue ~15-20 % grey
BAR_RGB = {'stop': (1.0, 0.0, 0.0), 'trap': (0.0, 0.0, 1.0)}
PAPER_MM = 1000.0   # plotter roll width; the plotter leaves a margin each side, so
PRINT_MM = 970.0    # every strip piece is this wide: the printed width, centred on the roll
OVERLAP_MM = 50.0   # A and E reach this far under B and D at each end (A, E blank there)
STRIP_SLACK_MM = 10.0   # paper beyond the content on each side of a strip piece
ALIGN_MM = 12.0     # grey alignment marks: width; E's edge butts up to C's line, B's and
ALIGN_LEN_MM = 60.0     # D's inner edges up to A's and E's marks (this long)
TICK_MM = 8.0       # cut ticks: grey, TICK_W_MM wide, from each piece's edge inward, so the
TICK_W_MM = 1.0     # plotter's white margin can be cut off on the line through them
TICK_EVERY_MM = 500.0   # most this far apart along an edge
ALIGN_RGB = (0.5, 0.5, 0.5)
LABEL_PT = 240      # parking spot number size (points; ~60 mm tall digits)
ARROW_RGB = (0.75, 0.75, 0.75)   # traffic flow arrows and spot numbers (pale grey)
ARROW_SCALE = 0.8   # all arrow dimensions below are scaled by this
ARROW_LEN = 0.8 * ARROW_SCALE   # cells
ARROW_SHAFT_MM = 20.0 * ARROW_SCALE
ARROW_HEAD_W_MM = 70.0 * ARROW_SCALE
ARROW_HEAD_L_MM = 55.0 * ARROW_SCALE
BRACKET_MM = 10.0   # corner bracket line width
BRACKET_ARM_MM = 60.0   # corner bracket arm length (outer edge)
BRACKET_GAP_MM = 20.0   # from the black square to the bracket's inner edge
SPUR_ROWS = 1       # spur tag rows between the main road and the T
SPOT_X_MM = 75.0    # parking spot cross, edge length of the square it spans
DOCK_HALF = 4       # dock tag columns c-DOCK_HALF .. c+DOCK_HALF
MAX_FLOOR_ID = 499  # 500+ are cards
# logos in the free column each side of the dock (on strip piece C), read lying down,
# centred: (svg file next to this script, side, which way the logo's bottom faces,
# height of the svg logo itself in mm, sub-line: see logo_lockup)
LOGOS = [('logos/ros.svg', 'west', 'west', 112.0, None),
         ('logos/acada.svg', 'east', 'east', 126.0, 'robotik')]
LOGO_SUB_FONT = '/usr/share/fonts/truetype/noto/NotoSans-Regular.ttf'
LOGO_SUB_GAP = 0.35     # sub-line gap under the lettering's baseline, x-heights
LOGO_SUB_WIDTH = 0.68   # sub-line width, of the lettering's; right-aligned to it
LOGO_MARGIN_MM = 25.0   # from C's paper edges and from the dock tags' white masks

_DICT = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)


def tag_bits(tag_id):
    """8x8 bits (True = white) incl. the black border, oriented like the AprilRobotics PNGs."""
    return np.rot90(cv2.aruco.drawMarker(_DICT, tag_id, 8) > 127, 2)


class Floor:
    """Grid units throughout: tag centres at integer (i, j), j grows down the page (-y).

    Dock (dock=True): a two-lane spur leaves the top long road (j = 0..2) at column
    c = nx // 2, heading south, into a dock of three tag rows with no lane lines or
    arrows, tag columns c-DOCK_HALF .. c+DOCK_HALF. Every gap between the dock's second
    and third rows is a parking spot, marked with a cross and numbered 1.. west to east
    just south of it.

        j = 2        main road inner edge, open between the spur edges (c-1 .. c+1)
        j = 3 ..     spur (SPUR_ROWS): tag columns c-1, c, c+1 ->
                     entry lane (c-1..c), exit lane (c..c+1)
        j = jt       dock first tag row, where the spur comes in
        j = jt+1     dock second tag row
        j = jt+2     dock third tag row; the spots are at j = jt+1.5
        below        at least one free row above the bottom road

    Right-hand traffic: eastbound (+x) uses the inner lane of the top road, westbound the
    outer lane, southbound into the spur the west lane, northbound out the east lane.
    """

    def __init__(self, nx, ny, corner_fill=False, extra=(), dock=True):
        self.nx, self.ny = nx, ny
        self.dock = dock
        cells = {(i, j) for j in range(ny) for i in range(nx) if self.is_ring(i, j)}
        if corner_fill:
            i0, i1, j0, j1 = ROAD, nx - ROAD - 1, ROAD, ny - ROAD - 1
            cells |= {(i0, j0), (i1, j0), (i0, j1), (i1, j1)}
        if dock:
            c, jt = self.dock_c, self.dock_j
            w0, e1 = self.arm_ends
            if jt + 2 > ny - ROAD - 2:      # keep a free row above the bottom road
                raise SystemExit('no room for the dock: increase ny')
            if w0 < ROAD + 1 or e1 > nx - ROAD - 2:
                raise SystemExit('no room for the dock: increase nx or lower DOCK_HALF')
            cells |= {(i, j) for i in (c - 1, c, c + 1) for j in range(ROAD, jt)}          # spur
            cells |= {(c + s * k, j) for s in (-1, 1) for k in range(2, DOCK_HALF + 1)
                      for j in range(ROAD, jt)}          # beside the spur, over the dock's columns
            cells |= {(i, j) for i in range(w0, e1 + 1) for j in (jt, jt + 1, jt + 2)}  # dock
        cells |= set(extra)
        self.cells = sorted(cells, key=lambda c: self.tag_id(*c))

    @property
    def dock_c(self):
        return self.nx // 2

    @property
    def dock_j(self):
        """T road top tag row, right after the spur."""
        return ROAD + SPUR_ROWS

    @property
    def arm_ends(self):
        """First and last tag column of the dock."""
        return self.dock_c - DOCK_HALF, self.dock_c + DOCK_HALF

    @property
    def trap_x(self):
        """x (grid units) of the speed trap, between the middle tag columns of the bottom road."""
        return self.nx // 2 + 0.5

    def tag_id(self, i, j):
        return j * self.nx + i

    def is_ring(self, i, j):
        return i < ROAD or i >= self.nx - ROAD or j < ROAD or j >= self.ny - ROAD

    def lines(self):
        """Returns (segments, arcs, stops, labels):
          segments: ((i0, j0), (i1, j1))               black lane lines
          arcs:     ((ci, cj), radius, quadrant)        quadrant 'tl' 'tr' 'bl' 'br' = the
                                                        side of the centre the arc bulges to
          stops:    ((i0, j0), (i1, j1), kind)         lines across a lane, kind in BARS
          labels:   ((i, j), text)                      parking spot numbers
        Each of the ROAD tag rows (outer edge, divider, inner edge) is a closed line round
        the loop: straight along the rows, a quarter circle at each corner centred on the
        inner corner tag. Tags are masked out afterwards, which cuts the lines into dashes.
        """
        lo_i, hi_i = ROAD - 1, self.nx - ROAD
        lo_j, hi_j = ROAD - 1, self.ny - ROAD
        segments, arcs, stops, labels = [], [], [], []
        # stop / speed trap lines span a lane from lane line to lane line, trimmed so they don't touch
        trim = (LINE_MM / 2 + LINE_GAP_MM + STOP_END_MM) / PITCH_MM
        for k in range(ROAD):
            r = ROAD - 1 - k
            t, b, l, rt = k, self.ny - 1 - k, k, self.nx - 1 - k
            if self.dock and k == ROAD - 1:
                c = self.dock_c                     # junction: open the inner edge
                segments += [((lo_i, t), (c - 2, t)), ((c + 2, t), (hi_i, t))]
            else:
                segments.append(((lo_i, t), (hi_i, t)))
            segments += [((lo_i, b), (hi_i, b)), ((l, lo_j), (l, hi_j)), ((rt, lo_j), (rt, hi_j))]
            if r > 0:
                arcs += [((lo_i, lo_j), r, 'tl'), ((hi_i, lo_j), r, 'tr'),
                         ((lo_i, hi_j), r, 'bl'), ((hi_i, hi_j), r, 'br')]

        if self.dock:
            c, jt = self.dock_c, self.dock_j
            # junction corners: on each side two dashes at 90 deg, one along the main road's
            # inner edge, one down to the spur edge
            segments += [((c - 2, ROAD - 1), (c - 1, ROAD - 1)), ((c - 1, ROAD - 1), (c - 1, ROAD)),
                         ((c + 2, ROAD - 1), (c + 1, ROAD - 1)), ((c + 1, ROAD - 1), (c + 1, ROAD))]
            # spur: edges from the junction corners, divider from the main road, both down to
            # the last spur row only: the dock (and the A / C strip cut above it) gets no lines
            if jt - 1 > ROAD:
                segments += [((c - 1, ROAD), (c - 1, jt - 1)), ((c + 1, ROAD), (c + 1, jt - 1))]
            segments.append(((c, ROAD - 1), (c, jt - 1)))
            # dock: no lane lines, only a cross on each parking spot, in every gap between
            # the dock's second and third tag rows
            hx = SPOT_X_MM / 2 / PITCH_MM
            w0, e1 = self.arm_ends
            for n, i in enumerate(range(w0, e1), 1):
                x, y = i + 0.5, jt + 1.5
                segments += [((x - hx, y - hx), (x + hx, y + hx)), ((x - hx, y + hx), (x + hx, y - hx))]
                labels.append(((x, jt + 2.05), str(n)))   # number just south of the cross,
                                                          # between the third-row tags
            # stop lines a cell and a half before the junction mouth (it opens at c +- 1)
            stops += [((c - 2.5, 1 + trim), (c - 2.5, 2 - trim), 'stop'),            # eastbound, inner
                      ((c + 2.5, trim), (c + 2.5, 1 - trim), 'stop'),                # westbound, outer
                      ((c + trim, ROAD - 0.5), (c + 1 - trim, ROAD - 0.5), 'stop')]  # spur exit
        # speed trap: one per lane of the bottom road (one per direction), in the middle
        jb0, xs = self.ny - ROAD, self.trap_x
        stops += [((xs, jb0 + trim), (xs, jb0 + 1 - trim), 'trap'),
                  ((xs, jb0 + 1 + trim), (xs, jb0 + 2 - trim), 'trap')]
        return segments, arcs, stops, labels


    def arrows(self):
        """[((i0, j0), (i1, j1), both_ways)] traffic flow arrows at lane centres, tail -> head.
        Right-hand traffic: the inner lane runs clockwise on the page, the outer lane
        anticlockwise. Inside the dock there are no arrows, only in the spur."""
        L = ARROW_LEN / 2
        out = []

        def h(i, j, d, both=False):           # horizontal, d = +1 east / -1 west
            out.append(((i - d * L, j), (i + d * L, j), both))

        def v(i, j, d, both=False):           # vertical, d = +1 south (down the page) / -1 north
            out.append(((i, j - d * L), (i, j + d * L), both))

        nx, ny = self.nx, self.ny
        mid_i = [ROAD + 1.5, (nx - 1) / 2, nx - ROAD - 2.5]
        top_i = [mid_i[0], mid_i[2]] if self.dock else mid_i    # keep clear of the junction
        mid_j = (ny - 1) / 2
        for i in top_i:
            h(i, 1.5, +1)                     # top road, inner lane, eastbound
            h(i, 0.5, -1)                     # top road, outer lane, westbound
        for i in (mid_i[0], mid_i[2]):        # the speed trap is in the middle
            h(i, ny - 2.5, -1)                # bottom road, inner lane, westbound
            h(i, ny - 1.5, +1)                # bottom road, outer lane, eastbound
        v(1.5, mid_j, -1)                     # left road, inner lane, northbound
        v(0.5, mid_j, +1)                     # left road, outer lane, southbound
        v(nx - 2.5, mid_j, +1)                # right road, inner lane, southbound
        v(nx - 1.5, mid_j, -1)                # right road, outer lane, northbound
        if self.dock:
            c = self.dock_c
            br = TAG_MM / 2 + BRACKET_GAP_MM + BRACKET_MM + STRIP_SLACK_MM
            j_cut = (PRINT_MM - br) / PITCH_MM    # the A / C strip cut (strip_plan's cut1)
            y = j_cut + 15.0 / PITCH_MM + L       # all on C, 15 mm below the cut, between the
            v(c - 0.5, y, +1)                 # dock's first tags; spur entry lane, southbound
            v(c + 0.5, y, -1)                 # spur exit lane, northbound
        return out

    @staticmethod
    def arrow_poly(tail, head, both):
        """Arrow outline in grid units."""
        t, hd = np.array(tail, float), np.array(head, float)
        u = (hd - t) / np.linalg.norm(hd - t)
        n = np.array([-u[1], u[0]])
        sw, hw, hl = (ARROW_SHAFT_MM / 2 / PITCH_MM, ARROW_HEAD_W_MM / 2 / PITCH_MM,
                      ARROW_HEAD_L_MM / PITCH_MM)
        hb = hd - u * hl                                  # head base
        tb = t + u * hl if both else t                    # tail end of the shaft
        pts = [hd, hb + n * hw, hb + n * sw, tb + n * sw]
        if both:
            pts += [tb + n * hw, t, tb - n * hw]
        pts += [tb - n * sw, hb - n * sw, hb - n * hw]
        return np.array(pts)

    def brackets(self):
        """Four corner brackets (absolute grid units), one at each outer corner of the
        loop, round the outer corner of the corner tag."""
        out = []
        for i, sx in ((0, -1), (self.nx - 1, 1)):
            for j, sy in ((0, -1), (self.ny - 1, 1)):
                poly = bracket_polys()[(sx > 0) * 2 + (sy > 0)]
                out.append([(i + x, j + y) for x, y in poly])
        return out

    @property
    def width_mm(self):
        return self.nx * PITCH_MM

    @property
    def height_mm(self):
        return self.ny * PITCH_MM


def lane_chain(fl, d, cw):
    """One loop lane's centreline, d cells in from the outer edge, as segments in travel
    order (grid units): ('line', a, b) or ('arc', centre, a, b). It starts and ends on the
    bottom road at the speed trap (trap_x), clockwise on the page (north up) if cw."""
    lo_i, hi_i, lo_j, hi_j = ROAD - 1, fl.nx - ROAD, ROAD - 1, fl.ny - ROAD   # corner centres
    xs, jb, il, ir, jt = fl.trap_x, fl.ny - 1 - d, d, fl.nx - 1 - d, d
    segs = [('line', (xs, jb), (lo_i, jb)),
            ('arc', (lo_i, hi_j), (lo_i, jb), (il, hi_j)),
            ('line', (il, hi_j), (il, lo_j)),
            ('arc', (lo_i, lo_j), (il, lo_j), (lo_i, jt)),
            ('line', (lo_i, jt), (hi_i, jt)),
            ('arc', (hi_i, lo_j), (hi_i, jt), (ir, lo_j)),
            ('line', (ir, lo_j), (ir, hi_j)),
            ('arc', (hi_i, hi_j), (ir, hi_j), (hi_i, jb)),
            ('line', (hi_i, jb), (xs, jb))]
    if not cw:
        segs = [(k, *pts[:-2], pts[-1], pts[-2]) for k, *pts in reversed(segs)]
    return segs


def track(fl):
    """The road for programs (--track): carpet, lane centrelines and zones, in metres in
    the carpet frame (origin at the centre of tag 0, x along i, y = -j * pitch, z up),
    angles in degrees from +x, counter-clockwise positive. Lanes are lists of segments
    in travel order, each with s0, its start along the lane:
        {type: line, start: [x, y], end: [x, y], s0, length}
        {type: arc, centre: [x, y], radius, start_deg, sweep_deg (- = clockwise), s0, length}
    Lap lanes start (s = 0) on their speed trap. Lines across a lane (stop, trap) give
    the lane and their s on it."""
    P = PITCH_MM / 1000
    c, jt = fl.dock_c, fl.dock_j

    def m(i, j):
        return [round(float(i) * P, 4) + 0.0, round(-float(j) * P, 4) + 0.0]

    def lane(chain):
        out, s0 = [], 0.0
        for kind, *pts in chain:
            if kind == 'line':
                a, b = np.array(m(*pts[0])), np.array(m(*pts[1]))
                L = float(np.linalg.norm(b - a))
                out.append({'type': 'line', 'start': a.tolist(), 'end': b.tolist(),
                            's0': round(s0, 4), 'length': round(L, 4)})
            else:
                C, a, b = (np.array(m(*q)) for q in pts)
                r = float(np.linalg.norm(a - C))
                a0 = np.degrees(np.arctan2(*(a - C)[::-1]))
                sweep = (np.degrees(np.arctan2(*(b - C)[::-1])) - a0 + 180) % 360 - 180
                L = abs(np.radians(sweep)) * r
                out.append({'type': 'arc', 'centre': C.tolist(), 'radius': round(r, 4),
                            'start_deg': round(float(a0), 3), 'sweep_deg': round(float(sweep), 3),
                            's0': round(s0, 4), 'length': round(L, 4)})
            s0 += L
        return out, round(s0, 4)

    def s_on(segs, pt):
        """s of the point of a lane nearest pt (metres)."""
        best = (np.inf, 0.0)
        p = np.array(pt)
        for g in segs:
            if g['type'] == 'line':
                a, b = np.array(g['start']), np.array(g['end'])
                t = np.clip((p - a) @ (b - a) / g['length'] ** 2, 0, 1)
                q, s = a + t * (b - a), g['s0'] + t * g['length']
            else:
                C, r = np.array(g['centre']), g['radius']
                a0, sw = np.radians(g['start_deg']), np.radians(g['sweep_deg'])
                ang = np.arctan2(*(p - C)[::-1])
                t = np.clip(((ang - a0) * np.sign(sw)) % (2 * np.pi) / abs(sw), 0, 1)
                q = C + r * np.array([np.cos(a0 + t * sw), np.sin(a0 + t * sw)])
                s = g['s0'] + t * g['length']
            dist = np.linalg.norm(p - q)
            if dist < best[0]:
                best = (dist, s)
        if best[0] > 0.01:
            raise SystemExit(f'track: {pt} is {best[0]:.3f} m off the lane')
        return round(float(best[1]), 4)

    lanes = {}
    for name, d, cw in (('inner', ROAD - 1.5, True), ('outer', 0.5, False)):
        segs, length = lane(lane_chain(fl, d, cw))
        lanes[name] = {'direction': 'clockwise' if cw else 'counterclockwise',
                       'offset_cells': d, 'length': length, 'segments': segs}

    def across(a, b):                     # a line across a lane, its middle on the centreline
        return [m(*a), m(*b)], m((a[0] + b[0]) / 2, (a[1] + b[1]) / 2)

    lines = []
    _, _, stops, _ = fl.lines()
    for a, b, kind in stops:
        ends, mid = across(a, b)
        on = [n for n in lanes if _near(lanes[n]['segments'], mid)]
        entry = {'kind': kind, 'line': ends, 'centre': mid}
        if on:
            entry.update(lane=on[0], s=s_on(lanes[on[0]]['segments'], mid))
        else:
            entry['lane'] = 'spur_out' if mid[0] > c * P else 'spur_in'
        lines.append(entry)
    for e in lines:
        e['name'] = {('stop', 'inner'): 'stop_east', ('stop', 'outer'): 'stop_west',
                     ('stop', 'spur_out'): 'stop_spur', ('trap', 'inner'): 'trap_inner',
                     ('trap', 'outer'): 'trap_outer'}[(e['kind'], e['lane'])]

    def box(i0, j0, i1, j1):              # grid box -> [[xmin, ymin], [xmax, ymax]]
        (x0, y0), (x1, y1) = m(i0, j1), m(i1, j0)
        return [[x0, y0], [x1, y1]]

    zones = {
        # the main road between the two junction stop lines, edge to edge of the road
        'junction': box(c - 2.5, 0, c + 2.5, ROAD - 1),
        # where the lanes cross: between the spur's edge lines, over the main road
        'junction_core': box(c - 1, 0, c + 1, ROAD - 1),
        # the spur, from the main road's inner edge to the dock
        'spur': box(c - 1, ROAD - 1, c + 1, jt),
        'dock': box(fl.arm_ends[0], jt, fl.arm_ends[1], jt + 2),
    }
    spots = [{'n': n, 'centre': m(i + 0.5, jt + 1.5)}
             for n, i in enumerate(range(*fl.arm_ends), 1)]
    spur = {'spur_in': {'direction': 'south', 'line': [m(c - 0.5, ROAD - 1), m(c - 0.5, jt)]},
            'spur_out': {'direction': 'north', 'line': [m(c + 0.5, jt), m(c + 0.5, ROAD - 1)]}}
    return {
        'carpet': {'nx': fl.nx, 'ny': fl.ny, 'pitch': P, 'tag_size': TAG_MM / 1000,
                   'id': 'j * nx + i', 'tag_centre': '[i * pitch, -j * pitch]',
                   'frame': 'origin at the centre of tag 0, x along i, y against j, z up'},
        'lanes': lanes,
        'spur_lanes': spur,
        'lines': lines,
        'zones': zones,
        'parking_spots': spots,
        'rule': 'right-hand traffic: clockwise on the inner lane, counterclockwise on the outer',
    }


def _near(segs, pt, tol=0.01):
    p = np.array(pt)
    for g in segs:
        if g['type'] == 'line':
            a, b = np.array(g['start']), np.array(g['end'])
            t = np.clip((p - a) @ (b - a) / g['length'] ** 2, 0, 1)
            if np.linalg.norm(p - (a + t * (b - a))) < tol:
                return True
        elif abs(np.linalg.norm(p - np.array(g['centre'])) - g['radius']) < tol:
            ang = np.degrees(np.arctan2(*(p - np.array(g['centre']))[::-1]))
            if ((ang - g['start_deg']) * np.sign(g['sweep_deg'])) % 360 <= abs(g['sweep_deg']):
                return True
    return False


def _plain(v):
    """numpy scalars -> python, for yaml."""
    if isinstance(v, dict):
        return {k: _plain(x) for k, x in v.items()}
    if isinstance(v, (list, tuple)):
        return [_plain(x) for x in v]
    if isinstance(v, np.floating):
        return float(v)
    if isinstance(v, np.integer):
        return int(v)
    return v


def write_track(path, fl):
    import yaml
    with open(path, 'w') as f:
        f.write('# generated by make_floor.py --track: do not edit, regenerate\n')
        yaml.safe_dump(_plain(track(fl)), f, sort_keys=False, default_flow_style=None, width=100)


def bar_polys(a, b, kind):
    """Bars (grid-unit rectangles) of a line across a lane from a to b, per BARS."""
    a, b = np.asarray(a, float), np.asarray(b, float)
    u = (b - a) / np.linalg.norm(b - a)
    n = np.array([-u[1], u[0]])                     # along the travel direction
    out = []
    for off, w in BARS[kind]:
        o, h = n * off / PITCH_MM, n * w / 2 / PITCH_MM
        out.append([a + o - h, b + o - h, b + o + h, a + o + h])
    return out


def bracket_polys():
    """Four L-shaped corner brackets around a tag, in grid units relative to its centre,
    ordered (-x,-y), (-x,+y), (+x,-y), (+x,+y)."""
    g = (TAG_MM / 2 + BRACKET_GAP_MM) / PITCH_MM          # inner edge
    o = g + BRACKET_MM / PITCH_MM                         # outer edge
    e = o - BRACKET_ARM_MM / PITCH_MM                     # arm end
    out = []
    for sx in (-1, 1):
        for sy in (-1, 1):
            out.append([(sx * o, sy * o), (sx * e, sy * o), (sx * e, sy * g),
                        (sx * g, sy * g), (sx * g, sy * e), (sx * o, sy * e)])
    return out


def strip_plan(fl):
    """How to print the floor on a PAPER_MM roll: [(name, (x0, y0, x1, y1), (gi, gj))] pieces,
    the box in mm from the top left corner of the page, y down, and a free grid point
    inside it for the piece's letter. Every piece is exactly PRINT_MM wide (the plotter
    leaves the rest of the roll as margin), and every edge that shows runs between tag
    rows / columns, so no tag is ever cut:
      B, D   left and right road, full height: tag columns 0..ROAD and nx-1-ROAD..nx-1
             (the road plus one free column on the inside)
      A      top road between them, rows 0..ROAD (the spur's first row too), its top
             edge in line with B's and D's; each end OVERLAP_MM under B / D
      E      bottom road between them, rows ny-ROAD..ny-1, reaching up into the free row;
             each end OVERLAP_MM under B / D
      C      the middle: the dock's tag columns and a free column each side (logos); what
             the print width leaves over goes under A and under E equally (fl.plan_under).
    Where a piece lies under another it is printed blank (fl.plan_hidden). Grey ALIGN_MM
    marks (fl.plan_align) show where the top piece's edge goes: a line across C just
    outside E's edge, and on A and E a short mark inside the loop beside where B's and
    D's inner edges go. Lay B and D on with their lane dashes continuing A's and E's. Every piece has
    grey cut ticks on its edges (edge_ticks): cut the white margin off on their line."""
    P, qz = PITCH_MM, TAG_MM / 2 + TAG_MM / 8                    # quiet zone half size
    br = TAG_MM / 2 + BRACKET_GAP_MM + BRACKET_MM                 # corner bracket outer edge
    sl = STRIP_SLACK_MM
    below = br + sl                     # paper below a tag row

    def col(i):                                                   # page mm of tag centre i
        return P / 2 + i * P

    y0, y1 = col(0) - br - sl, col(fl.ny - 1) + below             # full height (B, D)
    xb = col(0) - br - sl + PRINT_MM                              # B's inner edge (over A, E)
    xd = col(fl.nx - 1) + br + sl - PRINT_MM                      # D's inner edge
    xa, xe = xb - OVERLAP_MM, xd + OVERLAP_MM                     # A's and E's ends (under B, D)
    if not (col(ROAD) + qz < xb < col(ROAD + 1) - qz - LINE_GAP_MM):
        raise SystemExit('B / D: an inner edge would cut a tag')
    cut1 = y0 + PRINT_MM                                          # A / C, A's top = B's top
    if not (col(ROAD) + qz < cut1 < col(ROAD + 1) - qz):
        raise SystemExit('A / C: the cut would go through a tag')
    e_bot = y1
    e_top = e_bot - PRINT_MM
    mid = [j for i, j in fl.cells if not fl.is_ring(i, j) and j > ROAD]
    if mid and col(max(mid)) + below > e_top:
        raise SystemExit('C: the middle tags do not fit above E')
    spare = PRINT_MM - (e_top - cut1)                             # C beyond what shows
    if spare < 2 * ALIGN_MM:
        raise SystemExit('C does not reach under A and E')
    c_top, c_bot = cut1 - spare / 2, e_top + spare / 2
    if any(col(j) - qz < c_bot and col(j) + below > e_top for i, j in fl.cells
           if ROAD < i < fl.nx - 1 - ROAD):
        raise SystemExit('the part of E over C is not blank')
    fl.plan_under = (spare / 2, spare / 2)                        # under A, under E
    inner = [i for i, j in fl.cells if not fl.is_ring(i, j) and j > ROAD]
    # the dock's tag columns and one free column each side (for the logos)
    cx0, cx1 = (col(min(inner) - 1) - qz - sl, col(max(inner) + 1) + qz + sl) if inner else (xb, xd)
    ca = ((min(inner) + max(inner)) / 2 + 0.5 if inner else fl.nx // 2 + 0.5, ROAD + 1.5)
    pieces = [('A top', (xa, y0, xe, cut1), (fl.nx // 2, 1.5)),
              ('B left', (col(0) - br - sl, y0, xb, y1), (0.5, ROAD + 1.5)),
              ('C middle', (cx0, c_top, cx1, c_bot), ca),
              ('D right', (xd, y0, col(fl.nx - 1) + br + sl, y1), (fl.nx - 1.5, ROAD + 1.5)),
              ('E bottom', (xa, e_top, xe, e_bot), (ROAD + 1.5, fl.ny - ROAD - 0.5))]
    for name, (a, b, c, d), _ in pieces:
        if abs(min(c - a, d - b) - PRINT_MM) > 0.01:
            raise SystemExit(f'strip piece {name} is not {PRINT_MM:.0f} mm wide')
    if e_top - cut1 < 2 * ALIGN_LEN_MM:
        raise SystemExit('B / D: no room for the alignment marks between A and E')
    L = ALIGN_LEN_MM
    fl.plan_hidden = {'C': [(cx0, c_top, cx1, cut1), (cx0, e_top, cx1, c_bot)],   # under A, E
                      'A': [(xa, y0, xb, cut1), (xd, y0, xe, cut1)],              # under B, D
                      'E': [(xa, e_top, xb, y1), (xd, e_top, xe, y1)]}
    fl.plan_align = {'C': [(cx0, e_top - ALIGN_MM, cx1, e_top)],                  # visible
                     'A': [(xb, cut1 - L, xb + ALIGN_MM, cut1), (xd - ALIGN_MM, cut1 - L, xd, cut1)],
                     'E': [(xb, e_top, xb + ALIGN_MM, e_top + L), (xd - ALIGN_MM, e_top, xd, e_top + L)]}
    if mid and col(max(mid)) + qz > e_top - ALIGN_MM:
        raise SystemExit('C: no room for the alignment line above E')
    return pieces


def svg_shapes(path):
    """[(rgb, MPath)] filled shapes of a simple SVG (paths and circles, matrix transforms,
    fill from attributes or style, inherited from groups), in SVG units, y down."""
    ns = '{http://www.w3.org/2000/svg}'

    def fill_of(el, inherited):
        fill = el.attrib.get('fill', inherited)
        for kv in el.attrib.get('style', '').split(';'):
            k, _, v = kv.partition(':')
            if k.strip() == 'fill':
                fill = v.strip()
        return fill

    def matrix_of(el):
        t = el.attrib.get('transform', '').strip()
        if not t:
            return np.eye(3)
        m = re.fullmatch(r'matrix\(([^)]*)\)', t)
        if not m:
            raise SystemExit(f'{path}: unsupported transform {t}')
        a, b, c, d, e, f = (float(v) for v in re.split(r'[\s,]+', m.group(1).strip()))
        return np.array([[a, c, e], [b, d, f], [0, 0, 1]])

    out = []

    def walk(el, mat, fill):
        mat = mat @ matrix_of(el)
        fill = fill_of(el, fill)
        tag = el.tag.replace(ns, '')
        shape = None
        if tag == 'path' and el.attrib.get('d'):
            shape = parse_svg_path(el.attrib['d'])
        elif tag == 'circle':
            shape = MPath.circle((float(el.attrib['cx']), float(el.attrib['cy'])), float(el.attrib['r']))
        if shape is not None and fill not in (None, 'none'):
            v = np.c_[shape.vertices, np.ones(len(shape.vertices))] @ mat.T
            rgb = tuple(int(fill[k:k + 2], 16) / 255 for k in (1, 3, 5))
            out.append((rgb, MPath(v[:, :2], shape.codes)))
        if tag not in ('defs', 'namedview'):
            for child in el:
                walk(child, mat, fill)

    walk(ET.parse(path).getroot(), np.eye(3), None)
    return out


def parse_svg_path(d):
    """SVG path data -> MPath (M L H V C S Q T Z, absolute and relative)."""
    toks = re.findall(r'[MmLlHhVvCcSsQqTtZz]|[-+]?(?:\d*\.\d+|\d+\.?)(?:[eE][-+]?\d+)?', d)
    verts, codes = [], []
    cur = start = np.zeros(2)
    ctrl, prev, cmd, k = None, '', None, 0

    def num():
        nonlocal k
        k += 1
        return float(toks[k - 1])

    while k < len(toks):
        if re.fullmatch('[A-Za-z]', toks[k]):
            cmd = toks[k]
            k += 1
        rel = cmd.islower()
        c = cmd.upper()
        base = cur if rel else np.zeros(2)
        if c == 'Z':
            verts.append(start)
            codes.append(MPath.CLOSEPOLY)
            cur, ctrl = start, None
            prev = c
            continue
        if c == 'M':
            cur = start = base + (num(), num())
            verts.append(cur)
            codes.append(MPath.MOVETO)
            cmd = 'l' if rel else 'L'                   # further pairs are line-tos
            ctrl = None
        elif c in 'LHV':
            if c == 'L':
                p = base + (num(), num())
            elif c == 'H':
                p = np.array([num() + (cur[0] if rel else 0), cur[1]])
            else:
                p = np.array([cur[0], num() + (cur[1] if rel else 0)])
            verts.append(p)
            codes.append(MPath.LINETO)
            cur, ctrl = p, None
        elif c in 'CS':
            c1 = (2 * cur - ctrl if prev in 'CS' and ctrl is not None else cur) if c == 'S' \
                else base + (num(), num())
            c2 = base + (num(), num())
            p = base + (num(), num())
            verts += [c1, c2, p]
            codes += [MPath.CURVE4] * 3
            cur, ctrl = p, c2
        elif c in 'QT':
            c1 = (2 * cur - ctrl if prev in 'QT' and ctrl is not None else cur) if c == 'T' \
                else base + (num(), num())
            p = base + (num(), num())
            verts += [c1, p]
            codes += [MPath.CURVE3] * 2
            cur, ctrl = p, c1
        else:
            raise SystemExit(f'unsupported svg path command {cmd}')
        prev = c
    return MPath(np.array(verts, float), codes)


def logos(fl):
    """[(rgb, MPath)] logo shapes in page mm (y down) on the free columns of strip piece C,
    each scaled to fit LOGO_MARGIN_MM inside C's edges and clear of the dock tags' masks,
    turned so its bottom faces the given side."""
    try:
        pieces = {name[0]: box for name, box, _ in strip_plan(fl)}
    except SystemExit:
        return []
    if not fl.dock:
        return []
    here = os.path.dirname(os.path.abspath(__file__))
    mh = TAG_MM / 2 + TAG_MM / 8 + LINE_GAP_MM
    m = LOGO_MARGIN_MM
    w0, e1 = fl.arm_ends
    cx0, _, cx1, _ = pieces['C']
    y0, y1 = pieces['A'][3], pieces['E'][1]             # C shows between A and E

    def col(i):
        return PITCH_MM / 2 + i * PITCH_MM

    boxes = {'west': (cx0 + m, y0 + m, col(w0) - mh - m, y1 - m),
             'east': (col(e1) + mh + m, y0 + m, cx1 - m, y1 - m)}
    turn = {'west': np.array([[0, -1], [1, 0]]),        # svg down -> west, svg right -> south
            'east': np.array([[0, 1], [-1, 0]])}        # svg down -> east, svg right -> north
    out = []
    for f, side, bottom, height, sub in LOGOS:
        shapes = svg_shapes(os.path.join(here, f))
        base = np.vstack([p.vertices for _, p in shapes])
        s = height / (base[:, 1].max() - base[:, 1].min())        # mm per svg unit
        if sub:
            shapes = logo_lockup(shapes, sub)
        allv = np.vstack([p.vertices for _, p in shapes])
        lo, hi = allv.min(axis=0), allv.max(axis=0)
        bx0, by0, bx1, by1 = boxes[side]
        if (hi[0] - lo[0]) * s > by1 - by0 or (hi[1] - lo[1]) * s > bx1 - bx0:
            raise SystemExit(f'{f}: logo does not fit its {bx1 - bx0:.0f} x {by1 - by0:.0f} mm box')
        centre = np.array([(bx0 + bx1) / 2, (by0 + by1) / 2])
        for rgb, p in shapes:
            v = (p.vertices - (lo + hi) / 2) * s @ turn[bottom].T + centre
            out.append((rgb, MPath(v, p.codes)))
    return out


def logo_lockup(shapes, text):
    """The logo with text as a sub-line under its black lettering, LOGO_SUB_WIDTH of its
    width, right-aligned to it, LOGO_SUB_GAP x-heights under its baseline; the lettering and the sub-line
    together are moved to sit centred on the logo's other shapes (the ball) vertically.
    Shapes in SVG units, y down."""
    from matplotlib.font_manager import FontProperties
    from matplotlib.textpath import TextPath
    black = [p.vertices for rgb, p in shapes if rgb == (0.0, 0.0, 0.0)]
    other = [p.vertices for rgb, p in shapes if rgb != (0.0, 0.0, 0.0)]
    if not black or not other:
        raise SystemExit('logo lockup: the logo needs black lettering and a mark beside it')
    first = black[0]
    base, xh = first[:, 1].max(), first[:, 1].max() - first[:, 1].min()
    left = min(v[:, 0].min() for v in black)
    right = max(v[:, 0].max() for v in black)
    top = min(v[:, 1].min() for v in black)
    tp = TextPath((0, 0), text, size=1, prop=FontProperties(fname=LOGO_SUB_FONT))
    v = tp.vertices.copy()
    k = LOGO_SUB_WIDTH * (right - left) / (v[:, 0].max() - v[:, 0].min())
    v = (v - [v[:, 0].max(), 0]) * k
    v[:, 0] += right
    v[:, 1] = base + LOGO_SUB_GAP * xh + v[:, 1].max() - v[:, 1]   # y down, top under baseline
    mark = np.vstack(other)
    dy = (mark[:, 1].min() + mark[:, 1].max()) / 2 - (top + v[:, 1].max()) / 2
    out = [(rgb, MPath(p.vertices + [0, dy], p.codes) if rgb == (0.0, 0.0, 0.0) else p)
           for rgb, p in shapes]
    return out + [((0.0, 0.0, 0.0), MPath(v + [0, dy], tp.codes))]


def cut_masks(fl):
    """White boxes (page mm, y down) over the few mm between the A / C cut and the nearest
    tag's white mask on the A side, so a lane line crossing the cut leaves no stub on the
    narrow side: it starts at the paper edge of C instead. (B's and D's inner edges leave
    a long enough piece of line on both sides.)"""
    try:
        pieces = {name[0]: box for name, box, _ in strip_plan(fl)}
    except SystemExit:                  # grid sizes the plan does not cover: no cuts
        return []
    mh = TAG_MM / 2 + TAG_MM / 8 + LINE_GAP_MM

    def col(i):
        return PITCH_MM / 2 + i * PITCH_MM

    xa, _, xe, cut1 = pieces['A']
    out = [(xa, col(ROAD) + mh, xe, cut1)]
    return [(a, b, c, d) for a, b, c, d in out if a < c and b < d]


def write_pdf(path, fl, plan=None, view=None, extra=()):
    """The floor at 1:1. plan: strip pieces to outline. view: (x0, y0, x1, y1) page mm, y
    down, to print only that part (a strip piece), at its size. extra: [(box, rgb)] filled
    boxes (page mm, y down) drawn over everything."""
    w, h = fl.width_mm, fl.height_mm
    q = TAG_MM / 8
    vx0, vy0, vx1, vy1 = view or (0, 0, w, h)
    fig = plt.figure(figsize=((vx1 - vx0) / 25.4, (vy1 - vy0) / 25.4))
    ax = fig.add_axes([0, 0, 1, 1])
    ax.set_xlim(vx0, vx1)
    ax.set_ylim(h - vy1, h - vy0)
    ax.set_aspect('equal')
    ax.axis('off')

    def page_xy(gi, gj):
        # page y grows up; grid row j = 0 is the top edge (y = 0, rows go to -y)
        return gi * PITCH_MM + PITCH_MM / 2, (fl.ny - 1 - gj) * PITCH_MM + PITCH_MM / 2

    # 1. lane lines, 2. stop / trap bars, 3. white masks over every tag + quiet zone + gap, 4. tags
    lw_pt = LINE_MM / 25.4 * 72
    segments, arcs, stops, labels = fl.lines()
    for (gi, gj), text in labels:
        ax.text(*page_xy(gi, gj), text, fontsize=LABEL_PT, color=ARROW_RGB, ha='center', va='center',
                fontweight='bold', zorder=1)
    for a, b in segments:
        (x0, y0), (x1, y1) = page_xy(*a), page_xy(*b)
        ax.plot([x0, x1], [y0, y1], color='black', lw=lw_pt, solid_capstyle='butt', zorder=1)
    span = {'tr': (0, 90), 'tl': (90, 180), 'bl': (180, 270), 'br': (270, 360)}
    for c, r, quad in arcs:
        d = 2 * r * PITCH_MM
        ax.add_patch(Arc(page_xy(*c), d, d, theta1=span[quad][0], theta2=span[quad][1],
                         color='black', lw=lw_pt, capstyle='butt', zorder=1))
    for a, b, kind in stops:
        for poly in bar_polys(a, b, kind):
            pts = np.array([page_xy(*p) for p in poly])
            ax.fill(pts[:, 0], pts[:, 1], color=BAR_RGB[kind], lw=0, zorder=1.5)
    for tail, head, both in fl.arrows():
        pts = np.array([page_xy(*p) for p in Floor.arrow_poly(tail, head, both)])
        ax.fill(pts[:, 0], pts[:, 1], color=ARROW_RGB, lw=0, zorder=1)
    for rgb, p in logos(fl):                           # page mm, y down -> y up
        ax.add_patch(PathPatch(MPath(np.c_[p.vertices[:, 0], h - p.vertices[:, 1]], p.codes),
                               fc=rgb, ec='none', lw=0, zorder=1))
    mask = TAG_MM + 2 * q + 2 * LINE_GAP_MM
    for i, j in fl.cells:
        x, y = page_xy(i, j)
        ax.add_patch(Rectangle((x - mask / 2, y - mask / 2), mask, mask,
                               fc='white', ec='none', zorder=2))
    for a, b, c, d in cut_masks(fl):
        ax.add_patch(Rectangle((a, h - d), c - a, d - b, fc='white', ec='none', zorder=2))
    for poly in fl.brackets():
        pts = np.array([page_xy(*p) for p in poly])
        ax.fill(pts[:, 0], pts[:, 1], color='black', lw=0, zorder=2.5)

    for i, j in fl.cells:
        cx, cy = i * PITCH_MM, (fl.ny - 1 - j) * PITCH_MM
        x0 = cx + (PITCH_MM - TAG_MM) / 2
        y0 = cy + (PITCH_MM - TAG_MM) / 2
        bits = tag_bits(fl.tag_id(i, j))
        for r in range(8):
            c = 0
            while c < 8:                     # merge horizontal runs of black modules
                if bits[r, c]:
                    c += 1
                    continue
                c1 = c
                while c1 < 8 and not bits[r, c1]:
                    c1 += 1
                ax.add_patch(Rectangle((x0 + c * q, y0 + (7 - r) * q), (c1 - c) * q, q,
                                       fc='black', ec='black', lw=0.05, zorder=3))
                c = c1

    if plan:                                            # strip plan: dashed outlines, page y up
        for name, (a, b, c, d), at in plan:
            ax.add_patch(Rectangle((a, h - d), c - a, d - b, fill=False, ec=(1, 0, 1), lw=8,
                                   ls=(0, (6, 4)), zorder=4))
            ax.text(*page_xy(*at), name[0], fontsize=300, color=(1, 0, 1), ha='center',
                    va='center', fontweight='bold', zorder=4)
        extra = list(extra) + [(box, ALIGN_RGB) for boxes in fl.plan_align.values() for box in boxes]
    for (a, b, c, d), rgb in extra:
        ax.add_patch(Rectangle((a, h - d), c - a, d - b, fc=rgb, ec='none', lw=0, zorder=5))

    with PdfPages(path) as pdf:
        pdf.savefig(fig)
    plt.close(fig)


def edge_ticks(fl, box):
    """Grey cut ticks (page mm, y down) on the four edges of a strip piece: TICK_MM long from
    the edge inward, near each corner and at most TICK_EVERY_MM apart, none on a tag's mask."""
    x0, y0, x1, y1 = box
    half = (TAG_MM + 2 * TAG_MM / 8 + 2 * LINE_GAP_MM) / 2
    masks = [(PITCH_MM / 2 + i * PITCH_MM, PITCH_MM / 2 + j * PITCH_MM) for i, j in fl.cells]
    out = []

    def along(a, b):
        n = max(1, int(np.ceil((b - a - 60) / TICK_EVERY_MM)))
        return np.linspace(a + 30, b - 30, n + 1)

    for x in along(x0, x1):
        out += [(x - TICK_W_MM / 2, y0, x + TICK_W_MM / 2, y0 + TICK_MM),
                (x - TICK_W_MM / 2, y1 - TICK_MM, x + TICK_W_MM / 2, y1)]
    for y in along(y0, y1):
        out += [(x0, y - TICK_W_MM / 2, x0 + TICK_MM, y + TICK_W_MM / 2),
                (x1 - TICK_MM, y - TICK_W_MM / 2, x1, y + TICK_W_MM / 2)]
    return [t for t in out if not any(t[0] < cx + half and t[2] > cx - half and
                                      t[1] < cy + half and t[3] > cy - half for cx, cy in masks)]


def write_strips(base, fl):
    """One PDF per strip piece, at its size (PRINT_MM wide): base_A.pdf .. base_E.pdf. Each
    is blank where another piece lies over it, carries the grey alignment marks for the
    piece laid over it, and has cut ticks on its edges."""
    out = []
    for name, box, _ in strip_plan(fl):
        k = name[0]
        extra = [(b, (1.0, 1.0, 1.0)) for b in fl.plan_hidden.get(k, [])] + \
                [(b, ALIGN_RGB) for b in fl.plan_align.get(k, [])] + \
                [(b, ALIGN_RGB) for b in edge_ticks(fl, box)]
        path = f'{base}_{name[0]}.pdf'
        write_pdf(path, fl, view=box, extra=extra)
        out.append((name, box, path))
    return out


def make_texture(fl, px_per_module=8):
    """BGR image of the whole floor, row 0 = grid row j = 0 (y = 0)."""
    tag_px = 8 * px_per_module
    cell_px = int(round(tag_px * PITCH_MM / TAG_MM))
    off = (cell_px - tag_px) // 2
    img = np.full((fl.ny * cell_px, fl.nx * cell_px, 3), 205, np.uint8)  # off-road: light grey
    for j in range(fl.ny):
        for i in range(fl.nx):
            if fl.is_ring(i, j):
                img[j * cell_px:(j + 1) * cell_px, i * cell_px:(i + 1) * cell_px] = 255
    for i, j in fl.cells:                                                 # spur and dock too
        img[j * cell_px:(j + 1) * cell_px, i * cell_px:(i + 1) * cell_px] = 255
    # lane lines and stop lines (same geometry as the PDF), then white masks, then tags
    ppm = cell_px / PITCH_MM                       # pixels per mm
    sh = 4                                         # cv2 fixed-point fraction bits

    def px(gi, gj):
        return (int(round((gi + 0.5) * cell_px * 2 ** sh)), int(round((gj + 0.5) * cell_px * 2 ** sh)))

    black = (0, 0, 0)
    thick = max(1, int(round(LINE_MM * ppm)))
    segments, arcs, stops, labels = fl.lines()
    for (gi, gj), text in labels:
        digit_mm = LABEL_PT / 72 * 25.4 * 0.72        # cap height of the PDF font
        (_, h1), _ = cv2.getTextSize('8', cv2.FONT_HERSHEY_SIMPLEX, 1.0, 1)
        scale = digit_mm * ppm / h1
        thick_t = max(1, int(round(scale * 2.5)))
        (tw, th), _ = cv2.getTextSize(text, cv2.FONT_HERSHEY_SIMPLEX, scale, thick_t)
        org = (int((gi + 0.5) * cell_px - tw / 2), int((gj + 0.5) * cell_px + th / 2))
        cv2.putText(img, text, org, cv2.FONT_HERSHEY_SIMPLEX, scale,
                    tuple(int(255 * v) for v in reversed(ARROW_RGB)), thick_t, cv2.LINE_AA)
    for a, b in segments:
        cv2.line(img, px(*a), px(*b), black, thick, cv2.LINE_AA, sh)
    span = {'tr': (270, 360), 'tl': (180, 270), 'bl': (90, 180), 'br': (0, 90)}   # image y down
    for c, r, quad in arcs:
        rad = int(round(r * cell_px * 2 ** sh))
        cv2.ellipse(img, px(*c), (rad, rad), 0, span[quad][0], span[quad][1], black, thick,
                    cv2.LINE_AA, sh)
    for a, b, kind in stops:
        for poly in bar_polys(a, b, kind):
            pts = (np.array(poly) + 0.5) * cell_px * 2 ** sh
            cv2.fillPoly(img, [pts.round().astype(np.int32)],
                         tuple(int(255 * v) for v in reversed(BAR_RGB[kind])), cv2.LINE_AA, sh)
    grey = tuple(int(255 * v) for v in reversed(ARROW_RGB))
    for tail, head, both in fl.arrows():
        poly = (Floor.arrow_poly(tail, head, both) + 0.5) * cell_px * 2 ** sh
        cv2.fillPoly(img, [poly.round().astype(np.int32)], grey, cv2.LINE_AA, sh)
    for rgb, p in logos(fl):
        polys = MPath(p.vertices * ppm * 2 ** sh, p.codes).to_polygons()
        cv2.fillPoly(img, [q.round().astype(np.int32) for q in polys],
                     tuple(int(255 * v) for v in reversed(rgb)), cv2.LINE_AA, sh)
    half = int(round((TAG_MM / 2 + TAG_MM / 8 + LINE_GAP_MM) * ppm))
    for i, j in fl.cells:
        x, y = int((i + 0.5) * cell_px), int((j + 0.5) * cell_px)
        img[y - half:y + half, x - half:x + half] = 255
    for a, b, c, d in cut_masks(fl):
        img[int(round(b * ppm)):int(round(d * ppm)), int(round(a * ppm)):int(round(c * ppm))] = 255
    for poly in fl.brackets():
        pts = (np.array(poly) + 0.5) * cell_px * 2 ** sh
        cv2.fillPoly(img, [pts.round().astype(np.int32)], black, cv2.LINE_AA, sh)

    for i, j in fl.cells:
        bits = np.kron(tag_bits(fl.tag_id(i, j)), np.ones((px_per_module, px_per_module), bool))
        y, x = j * cell_px + off, i * cell_px + off
        img[y:y + tag_px, x:x + tag_px] = np.where(bits, 255, 0)[..., None]
    return img


MODEL_SDF = """<?xml version="1.0" ?>
<sdf version="1.8">
  <model name="{name}">
    <static>1</static>
    <!-- model origin = centre of tag (0,0); +x along i, -y along j, as apriltag_localization -->
    <link name="link">
      <visual name="visual">
        <pose>{cx:.4f} {cy:.4f} 0 0 0 0</pose>
        <cast_shadows>0</cast_shadows>
        <geometry>
          <plane>
            <normal>0 0 1</normal>
            <size>{w:.4f} {h:.4f}</size>
          </plane>
        </geometry>
        <material>
          <ambient>1 1 1 1</ambient>
          <diffuse>1 1 1 1</diffuse>
          <specular>0 0 0 1</specular>
          <pbr>
            <metal>
              <albedo_map>materials/textures/{texture}</albedo_map>
              <roughness>0.8</roughness>
              <metalness>0.1</metalness>
            </metal>
          </pbr>
        </material>
      </visual>
    </link>
  </model>
</sdf>
"""

MODEL_CONFIG = """<?xml version="1.0"?>
<model>
  <name>{name}</name>
  <version>1.0</version>
  <sdf version="1.8">model.sdf</sdf>
  <description>
    AprilTag two-lane loop floor, {nx} x {ny} cells of {pitch:.0f} mm, tag36h11 {tag:.0f} mm,
    id = j * {nx} + i. Generated by rosrider_image/floor/make_floor.py.
  </description>
</model>
"""


def write_model(model_dir, fl):
    name = os.path.basename(os.path.normpath(model_dir))
    tex_dir = os.path.join(model_dir, 'materials', 'textures')
    os.makedirs(tex_dir, exist_ok=True)
    texture = f'{name}.png'
    cv2.imwrite(os.path.join(tex_dir, texture), make_texture(fl))
    w, h, half = fl.width_mm / 1000, fl.height_mm / 1000, PITCH_MM / 2000
    with open(os.path.join(model_dir, 'model.sdf'), 'w') as f:
        f.write(MODEL_SDF.format(name=name, texture=texture, w=w, h=h,
                                 cx=w / 2 - half, cy=-(h / 2 - half)))
    with open(os.path.join(model_dir, 'model.config'), 'w') as f:
        f.write(MODEL_CONFIG.format(name=name, nx=fl.nx, ny=fl.ny, pitch=PITCH_MM, tag=TAG_MM))


def main():
    here = os.path.dirname(os.path.abspath(__file__))
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[1])
    ap.add_argument('--nx', type=int, default=NX, help=f'cells along x (default {NX})')
    ap.add_argument('--ny', type=int, default=NY, help=f'cells along -y (default {NY})')
    ap.add_argument('--pdf', help='output PDF (default floor_NXxNY.pdf next to this script)')
    ap.add_argument('--png', help='also write the Gazebo texture here')
    ap.add_argument('--model', help='also write a Gazebo model into this directory')
    ap.add_argument('--corner-fill', action='store_true', help='add the 4 inner-corner cells')
    ap.add_argument('--no-dock', action='store_true', help='plain loop: no junction, spur or dock')
    ap.add_argument('--plan', action='store_true',
                    help=f'also write the strip plan for a {PAPER_MM:.0f} mm roll (_plan.pdf)')
    ap.add_argument('--track', nargs='?', const='', metavar='YAML',
                    help='also write the road for programs: lanes and zones in metres '
                         '(default floor_NXxNY_track.yaml)')
    ap.add_argument('--strips', action='store_true',
                    help='also write one PDF per strip piece, ready to print (_A.pdf .. _E.pdf)')
    ap.add_argument('--add', action='append', default=[], metavar='I,J',
                    help='extra cell to print (repeatable)')
    args = ap.parse_args()

    if min(args.nx, args.ny) < 2 * ROAD + 1:
        raise SystemExit(f'grid must be at least {2 * ROAD + 1} cells each way')
    if args.nx * args.ny - 1 > MAX_FLOOR_ID:
        raise SystemExit(f'{args.nx} x {args.ny} needs ids up to {args.nx * args.ny - 1}, '
                         f'floor ids must stay <= {MAX_FLOOR_ID}')
    extra = []
    for text in args.add:
        i, j = (int(v) for v in text.split(','))
        if not (0 <= i < args.nx and 0 <= j < args.ny):
            raise SystemExit(f'cell {text} is outside the {args.nx} x {args.ny} grid')
        extra.append((i, j))

    fl = Floor(args.nx, args.ny, args.corner_fill, extra, dock=not args.no_dock)
    pdf = args.pdf or os.path.join(here, f'floor_{fl.nx}x{fl.ny}.pdf')
    write_pdf(pdf, fl)
    print(f'{len(fl.cells)} tags, ids {fl.tag_id(*fl.cells[0])}..{fl.tag_id(*fl.cells[-1])}, '
          f'{fl.width_mm / 1000:g} x {fl.height_mm / 1000:g} m -> {pdf}')
    if args.plan:
        pieces = strip_plan(fl)
        plan = pdf[:-4] + '_plan.pdf'
        write_pdf(plan, fl, pieces)
        roll = 0.0
        for name, (a, b, c, d), _ in pieces:
            long, short = max(c - a, d - b), min(c - a, d - b)
            roll += short if long <= PRINT_MM else long       # long side across the roll if it fits
            print(f'  {name:9s} {(c - a) / 1000:.3f} x {(d - b) / 1000:.3f} m')
        print(f'strip plan, {roll / 1000:.2f} m of {PAPER_MM:.0f} mm roll ({PRINT_MM:.0f} mm printed), '
              f'C goes {fl.plan_under[0]:.0f} mm under A and {fl.plan_under[1]:.0f} mm under E, '
              f'A and E {OVERLAP_MM:.0f} mm under B and D -> {plan}')
    if args.strips:
        for name, (a, b, c, d), path in write_strips(pdf[:-4], fl):
            print(f'  {name:9s} {(c - a) / 1000:.3f} x {(d - b) / 1000:.3f} m -> {path}')
    if args.track is not None:
        path = args.track or pdf[:-4] + '_track.yaml'
        write_track(path, fl)
        print(f'track -> {path}')
    if args.png:
        cv2.imwrite(args.png, make_texture(fl))
        print(f'texture -> {args.png}')
    if args.model:
        write_model(args.model, fl)
        print(f'gazebo model -> {args.model}')


if __name__ == '__main__':
    main()

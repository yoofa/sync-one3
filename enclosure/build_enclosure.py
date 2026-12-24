#!/usr/bin/env python3
"""
Parametric 3D-printable enclosure generator for sync-one3 (v3.1 frozen PCB).

Built with build123d (OpenCASCADE B-Rep kernel) for Bambu Lab FDM printers (0.4 mm nozzle).
Coordinate convention matches AGENTS.md Section 4:
  - Origin (0, 0, 0) = PCB bottom-left corner, PCB TOP surface (Z = 0.0 mm).
  - PCB occupies X = 0..58.0 mm, Y = 0..90.0 mm, Z = -1.6..0.0 mm.

Outputs:
  enclosure/output/
    - sync-one3_top_shell.{step,stl}     (print-oriented: face-down, Z_min = 0, support-free)
    - sync-one3_bottom_shell.{step,stl}  (print-oriented: back-down, Z_min = 0, support-free)
    - sync-one3_keycaps.{step,stl}       (print-oriented: skirt-down, Z_min = 0, support-free)
    - sync-one3_assembly.step            (full assembly in PCB coordinates for CAD inspection)
  enclosure/preview/
    - enclosure_overview.png             (multi-angle 3D renders + exploded view)
    - enclosure_sections.png             (exact 2D engineering cross-sections)
"""

from __future__ import annotations

import math
from pathlib import Path
from typing import Iterable

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d.art3d import Poly3DCollection
import numpy as np

from build123d import (
    Align,
    Axis,
    Box,
    BuildPart,
    BuildSketch,
    Circle,
    Color,
    Compound,
    Cone,
    Cylinder,
    Locations,
    Mesher,
    Mode,
    Part,
    Plane,
    Pos,
    Rectangle,
    RectangleRounded,
    Rot,
    SlotOverall,
    Unit,
    chamfer,
    export_step,
    export_stl,
    extrude,
    fillet,
)

# =============================================================================
# 1. FROZEN v3.1 PCB GEOMETRY (AGENTS.md + PickAndPlace.csv)
# =============================================================================

PCB_W = 58.0
PCB_H = 90.0
PCB_T = 1.6
PCB_R = 3.0
PCB_CX = PCB_W / 2.0  # 29.0
PCB_CY = PCB_H / 2.0  # 45.0

MOUNT_HOLES = [
    (3.8, 3.8),
    (54.2, 3.8),
    (3.8, 86.2),
    (54.2, 86.2),
]

# Top-face sensor & UI coordinates (exact centers in mm)
POS_BPW34 = (17.5, 85.0)
POS_MIC = (40.5, 84.5)
POS_LED4_LIGHT = (10.5, 84.5)
POS_LED3_STATUS = (29.0, 86.2)
POS_LED5_AUDIO = (47.5, 84.5)
POS_LED1_CHG = (43.0, 5.0)
POS_LED2_FULL = (43.0, 2.0)

# OLED HS96L03W2C03 (outer module 27.8 x 27.2 mm centered at (29.0, 63.4))
OLED_MOD_CENTER = (29.0, 63.4)
OLED_MOD_W = 27.8
OLED_MOD_H = 27.2
OLED_WIN_CENTER = (29.0, 62.8)  # Active 0.96" glass window center
OLED_WIN_W = 24.4               # Active area 21.74 mm + generous margin
OLED_WIN_H = 14.8               # Active area 10.86 mm + generous margin

# 2x2 Tactile switches (TS666TP 6x6x6 mm)
KEY_POSITIONS = [
    (19.0, 35.5),  # SW2 UP/+
    (19.0, 23.0),  # SW3 DN/-
    (39.0, 35.5),  # SW4 OK/0
    (39.0, 23.0),  # SW5 MENU
]
SW_BODY_W = 6.0
SW_HEIGHT = 6.0

# Reset switch SW6 (TS-1187A-B-A-B, height 1.5 mm)
POS_SW6_RESET = (50.5, 39.2)

# Edge interfaces
POS_USBC = (29.0, 3.8)
POS_SW1_PWR = (54.2, 29.0)

# Rear LiPo battery (FLYOUNG FLY.503040.600: 5.0 x 30 x 40 mm, Scheme 1 rear bay)
BAT_X_MIN, BAT_X_MAX = 14.0, 44.0  # 30.0 mm wide centered at X = 29.0
BAT_Y_MIN, BAT_Y_MAX = 9.5, 49.5   # 40.0 mm long centered at Y = 29.5
BAT_CX = (BAT_X_MIN + BAT_X_MAX) / 2.0
BAT_CY = (BAT_Y_MIN + BAT_Y_MAX) / 2.0
BAT_W = 30.0
BAT_L = 40.0
BAT_T = 5.0
BAT_TAPE_T = 0.4  # Thin foam double-sided tape

# =============================================================================
# 2. ENCLOSURE PARAMETERS (Bambu Lab P1S/P2S 0.4 mm nozzle tolerances)
# =============================================================================

USE_HEATSET_INSERTS = False  # False = M2.5 direct self-tap (2.2 mm), True = M2.5 brass insert (3.5 mm)
INCLUDE_RESET_PINHOLE = True  # Ø1.8 mm SIM-ejector pinhole over SW6

PCB_XY_CLEARANCE = 0.40  # Per-side clearance around PCB
WALL_XY = 2.20           # Outer wall thickness (5 perimeters @ 0.42 mm)
TOP_WALL_T = 1.80        # Front face wall thickness
BOT_WALL_T = 1.80        # Rear face wall thickness

INNER_W = PCB_W + 2.0 * PCB_XY_CLEARANCE  # 58.8 mm
INNER_H = PCB_H + 2.0 * PCB_XY_CLEARANCE  # 90.8 mm
INNER_R = PCB_R + PCB_XY_CLEARANCE        # 3.4 mm

OUTER_W = INNER_W + 2.0 * WALL_XY         # 63.2 mm
OUTER_H = INNER_H + 2.0 * WALL_XY         # 95.2 mm
OUTER_R = INNER_R + WALL_XY               # 5.6 mm

# Z-stack (Z = 0.0 is PCB top surface, PCB is Z = -1.6..0.0)
Z_PCB_TOP = 0.0
Z_PCB_BOT = -PCB_T                        # -1.6 mm
Z_TOP_INNER = 7.40                        # Clears 6.0 mm switches + 1.2 mm skirt + 0.2 mm gap
Z_TOP_OUTER = Z_TOP_INNER + TOP_WALL_T    # +9.20 mm
Z_BOT_INNER = Z_PCB_BOT - 5.80            # -7.40 mm (5.8 mm rear bay for 5.0+0.4 mm battery)
Z_BOT_OUTER = Z_BOT_INNER - BOT_WALL_T    # -9.20 mm

OUTER_EDGE_FILLET = 1.20  # Clean ergonomic perimeter chamfer/fillet on top & bottom exterior

# M2.5 screw bosses (4 corners)
BOSS_OD_TOP = 5.60
BOSS_OD_BOT = 5.80
SCREW_TAP_D = 3.50 if USE_HEATSET_INSERTS else 2.20
SCREW_CLEAR_D = 2.80
SCREW_HEAD_D = 5.20
SCREW_HEAD_DEPTH = 2.40

# 2x2 Keycaps (Bambu 0.4 mm FDM tuned)
KEYCAP_HOLE_D = 8.40          # Hole in top shell
KEYCAP_STEM_D = 7.80          # 0.30 mm radial clearance per side
KEYCAP_SKIRT_D = 10.20        # +1.2 mm radial anti-dropout skirt
KEYCAP_SKIRT_T = 1.15         # Skirt thickness
KEYCAP_GAP_TO_SW = 0.18       # Free vertical gap above 6.0 mm switch (no pre-loading!)
KEYCAP_PROTRUSION = 1.35      # Protrudes 1.35 mm above front face (Z_TOP_OUTER)
KEYCAP_WEB_T = 0.80           # Flexible 0.8 mm connecting web joining all 4 caps
KEYCAP_WEB_W = 1.80           # Web width

Z_KEYCAP_BOT = SW_HEIGHT + KEYCAP_GAP_TO_SW          # +6.18 mm
Z_KEYCAP_SKIRT_TOP = Z_KEYCAP_BOT + KEYCAP_SKIRT_T   # +7.33 mm (0.07 mm free below ceiling 7.40)
Z_KEYCAP_TOP = Z_TOP_OUTER + KEYCAP_PROTRUSION       # +10.55 mm


# =============================================================================
# 3. GEOMETRY BUILDERS
# =============================================================================

def _rounded_prism(w: float, h: float, r: float, z0: float, z1: float, cx: float = PCB_CX, cy: float = PCB_CY) -> Part:
    """Create a vertical rounded-rectangle prism from z0 to z1."""
    with BuildPart() as p:
        with BuildSketch(Plane.XY.offset(z0)):
            with Locations((cx, cy)):
                RectangleRounded(w, h, r)
        extrude(amount=z1 - z0)
    return p.part


def build_top_shell() -> Part:
    """Build top cover (Z = 0.0 .. +9.20 mm), 100% support-free when printed face-down."""
    outer = _rounded_prism(OUTER_W, OUTER_H, OUTER_R, Z_PCB_TOP, Z_TOP_OUTER)
    # Ergonomic chamfer on top exterior perimeter (safe, prints cleaner than fillet on PEI bed)
    top_edges = outer.edges().filter_by(lambda e: abs(e.center().Z - Z_TOP_OUTER) < 0.05)
    outer = chamfer(top_edges, length=OUTER_EDGE_FILLET)

    # Hollow interior cavity (Z = 0.0 .. +7.40 mm)
    cavity = _rounded_prism(INNER_W, INNER_H, INNER_R, Z_PCB_TOP - 0.1, Z_TOP_INNER)
    shell = outer - cavity

    # Shallow internal OLED glass pocket (+0.4 mm into ceiling) so glass never gets crushed
    with BuildPart() as oled_pocket:
        with BuildSketch(Plane.XY.offset(Z_TOP_INNER - 0.05)):
            with Locations(OLED_WIN_CENTER):
                RectangleRounded(28.2, 20.6, 1.0)
        extrude(amount=0.45)
    shell = shell - oled_pocket.part

    # 4 corner M2.5 top screw bosses (clamp PCB at Z = 0.0, grow down from Z = +7.40)
    bosses = []
    for hx, hy in MOUNT_HOLES:
        with BuildPart() as b:
            with BuildSketch(Plane.XY.offset(Z_PCB_TOP)):
                with Locations((hx, hy)):
                    Circle(BOSS_OD_TOP / 2.0)
            extrude(amount=Z_TOP_INNER - Z_PCB_TOP + 0.2)
            # Blind screw tap / heat-set hole stopping 1.4 mm below top face
            with BuildSketch(Plane.XY.offset(Z_PCB_TOP - 0.1)):
                with Locations((hx, hy)):
                    Circle(SCREW_TAP_D / 2.0)
            extrude(amount=(Z_TOP_OUTER - 1.4) - (Z_PCB_TOP - 0.1), mode=Mode.SUBTRACT)
        bosses.append(b.part)
    for b in bosses:
        shell = shell + b

    # --- Front-face cutouts (all straight vertical bores + clean exterior chamfers) ---

    # 1) OLED visible display window + 45° front bezel flare
    with BuildPart() as oled_cut:
        with BuildSketch(Plane.XY.offset(Z_TOP_INNER - 0.2)):
            with Locations(OLED_WIN_CENTER):
                RectangleRounded(OLED_WIN_W, OLED_WIN_H, 0.8)
        extrude(amount=TOP_WALL_T + 1.0)
        # Beveled outer frame opening (larger by 1.2 mm at Z_TOP_OUTER)
        with BuildSketch(Plane.XY.offset(Z_TOP_OUTER - 0.7)):
            with Locations(OLED_WIN_CENTER):
                RectangleRounded(OLED_WIN_W, OLED_WIN_H, 0.8)
        extrude(amount=0.9, taper=-45.0)
    shell = shell - oled_cut.part

    # 2) & 3) Scheme A: BPW34 optical window & MK1 acoustic grille moved to FRONT NOSE (+Y wall)!
    # Keeping the +Z ceiling solid over BPW34 acts as a built-in hood blocking overhead room lights.

    # 4) Status & Trigger LED holes (LED3, LED4, LED5 top; LED1, LED2 bottom-right charge)
    led_specs = [
        (POS_LED4_LIGHT, 2.2, 0.5),
        (POS_LED3_STATUS, 2.2, 0.5),
        (POS_LED5_AUDIO, 2.2, 0.5),
        (POS_LED1_CHG, 1.8, 0.4),
        (POS_LED2_FULL, 1.8, 0.4),
    ]
    for pos, diam, flare in led_specs:
        with BuildPart() as lcut:
            with BuildSketch(Plane.XY.offset(Z_TOP_INNER - 0.2)):
                with Locations(pos):
                    Circle(diam / 2.0)
            extrude(amount=TOP_WALL_T + 1.0)
            with BuildSketch(Plane.XY.offset(Z_TOP_OUTER - flare)):
                with Locations(pos):
                    Circle(diam / 2.0)
            extrude(amount=flare + 0.2, taper=-45.0)
        shell = shell - lcut.part

    # 5) 2x2 Keycap holes (Ø8.4 mm + 0.4 mm outer chamfer)
    for kpos in KEY_POSITIONS:
        with BuildPart() as kcut:
            with BuildSketch(Plane.XY.offset(Z_TOP_INNER - 0.2)):
                with Locations(kpos):
                    Circle(KEYCAP_HOLE_D / 2.0)
            extrude(amount=TOP_WALL_T + 1.0)
            with BuildSketch(Plane.XY.offset(Z_TOP_OUTER - 0.45)):
                with Locations(kpos):
                    Circle(KEYCAP_HOLE_D / 2.0)
            extrude(amount=0.65, taper=-45.0)
        shell = shell - kcut.part

    # 6) Optional Reset pinhole over SW6 (TS-1187A-B-A-B)
    if INCLUDE_RESET_PINHOLE:
        with BuildPart() as rcut:
            with BuildSketch(Plane.XY.offset(Z_TOP_INNER - 0.2)):
                with Locations(POS_SW6_RESET):
                    Circle(1.8 / 2.0)
            extrude(amount=TOP_WALL_T + 1.0)
        shell = shell - rcut.part

    # --- Side/End skirt U-notches (open at Z = 0.0 -> 0 supports when printed face-down!) ---

    # 7) USB Type-C bottom-edge U-notch + outer plug-boot recess (so thick cables click fully)
    y_bot_outer = -PCB_XY_CLEARANCE - WALL_XY  # -2.6 mm
    with BuildPart() as usbc_cut:
        # Through-slot across the wall (X = 29.0 ± 5.2 mm, Z = -0.1 .. +4.4 mm)
        with BuildSketch(Plane.XZ.offset(-y_bot_outer + 0.2)):
            with Locations((POS_USBC[0], 2.15)):
                RectangleRounded(10.4, 4.5, 1.8)
        extrude(amount=-(WALL_XY + 1.5))
        # Outer cable-boot relief pocket (1.2 mm deep from outer face, 13.0 x 6.0 mm)
        with BuildSketch(Plane.XZ.offset(-y_bot_outer + 0.2)):
            with Locations((POS_USBC[0], 2.0)):
                RectangleRounded(13.0, 6.2, 2.2)
        extrude(amount=-1.4)
    shell = shell - usbc_cut.part

    # 8) Power slide switch SW1 right-edge U-notch (X = 58.0+, Y = 29.0 ± 4.5 mm, Z = 0..4.2 mm)
    x_right_outer = PCB_W + PCB_XY_CLEARANCE + WALL_XY  # 60.6 mm
    with BuildPart() as sw1_cut:
        # Through-slot (9.2 mm wide along Y, 4.3 mm tall along Z)
        with BuildSketch(Plane.YZ.offset(x_right_outer + 0.2)):
            with Locations((POS_SW1_PWR[1], 2.1)):
                RectangleRounded(9.2, 4.4, 1.0)
        extrude(amount=-(WALL_XY + 1.5))
        # Outer thumb-relief pocket (1.0 mm deep, 12.0 mm wide along Y)
        with BuildSketch(Plane.YZ.offset(x_right_outer + 0.2)):
            with Locations((POS_SW1_PWR[1], 2.1)):
                RectangleRounded(12.2, 5.4, 1.2)
        extrude(amount=-1.2)
    shell = shell - sw1_cut.part

    # 9) Front-Nose (+Y wall) Optical Window (BPW34 bent 90° forward) & Acoustic Grille (MK1 flat)
    # Both are open U-notches from Z = 0.0 -> 100% support-free when printed face-down!
    y_top_outer = PCB_H + PCB_XY_CLEARANCE + WALL_XY  # 92.6 mm

    # 9a) BPW34 hooded front optical window at X = 17.5 mm (7.6 W x 6.4 H mm + 0.8 mm outer hood recess)
    with BuildPart() as front_opt_cut:
        # Through-aperture (Z = -0.2 .. +6.4 mm, rounded top corners R = 1.4 mm)
        with BuildSketch(Plane.XZ.offset(-y_top_outer - 0.2)):
            with Locations((POS_BPW34[0], 3.1)):
                RectangleRounded(7.6, 6.6, 1.4)
        extrude(amount=WALL_XY + 1.5)
        # Outer light-hood bezel step (0.8 mm deep from outer face, 9.2 x 7.4 mm)
        with BuildSketch(Plane.XZ.offset(-y_top_outer - 0.2)):
            with Locations((POS_BPW34[0], 3.3)):
                RectangleRounded(9.2, 7.6, 1.6)
        extrude(amount=1.0)
    shell = shell - front_opt_cut.part

    # 9b) MK1 front 3-slot acoustic grille at X = 40.5 mm (3 slots of 1.8 W x 5.2 H mm = 28 mm^2 open area)
    with BuildPart() as front_mic_cut:
        for dx in (-3.0, 0.0, 3.0):
            with BuildSketch(Plane.XZ.offset(-y_top_outer - 0.2)):
                with Locations((POS_MIC[0] + dx, 2.5)):
                    RectangleRounded(1.8, 5.4, 0.85)
            extrude(amount=WALL_XY + 1.5)
        # Subtle recessed outer grille frame (0.6 mm deep, 9.6 x 6.0 mm)
        with BuildSketch(Plane.XZ.offset(-y_top_outer - 0.2)):
            with Locations((POS_MIC[0], 2.7)):
                RectangleRounded(9.6, 6.2, 1.2)
        extrude(amount=0.8)
    shell = shell - front_mic_cut.part

    # 10) Stepped tongue-and-groove alignment grooves on Left & Top-Center inner rims (Z = 0.0..1.25 mm)
    # Top groove sits cleanly between BPW34 (X=17.5) and MK1 (X=40.5) at X = 24.3..33.7 mm.
    groove_w = 1.25
    groove_h = 1.25
    x_left_in = -PCB_XY_CLEARANCE
    y_top_in = PCB_H + PCB_XY_CLEARANCE
    with BuildPart() as grooves:
        # Left groove (Y = 13.5..76.5)
        with BuildSketch(Plane.XY.offset(Z_PCB_TOP - 0.05)):
            with Locations((x_left_in - groove_w / 2.0 + 0.05, PCB_CY)):
                Rectangle(groove_w + 0.1, 63.0)
        extrude(amount=groove_h + 0.05)
        # Top-center groove (X = 24.3..33.7)
        with BuildSketch(Plane.XY.offset(Z_PCB_TOP - 0.05)):
            with Locations((PCB_CX, y_top_in + groove_w / 2.0 - 0.05)):
                Rectangle(9.4, groove_w + 0.1)
        extrude(amount=groove_h + 0.05)
    shell = shell - grooves.part

    return shell


def build_bottom_shell() -> Part:
    """Build bottom shell (Z = -9.20 .. 0.0 mm), 100% support-free when printed back-down."""
    outer = _rounded_prism(OUTER_W, OUTER_H, OUTER_R, Z_BOT_OUTER, Z_PCB_TOP)
    bot_edges = outer.edges().filter_by(lambda e: abs(e.center().Z - Z_BOT_OUTER) < 0.05)
    outer = chamfer(bot_edges, length=OUTER_EDGE_FILLET)

    # Interior cavity (Z = -7.40 .. 0.0 mm) — PCB drops right inside and rests at Z = -1.60 mm
    cavity = _rounded_prism(INNER_W, INNER_H, INNER_R, Z_BOT_INNER, Z_PCB_TOP + 0.2)
    shell = outer - cavity

    # 4 corner PCB support standoffs (Z = -7.40 .. -1.60 mm) with support-free counterbored M2.5 holes
    for hx, hy in MOUNT_HOLES:
        with BuildPart() as st:
            with BuildSketch(Plane.XY.offset(Z_BOT_INNER - 0.1)):
                with Locations((hx, hy)):
                    Circle(BOSS_OD_BOT / 2.0)
            extrude(amount=(Z_PCB_BOT - Z_BOT_INNER) + 0.1)
        shell = shell + st.part

    # Cut M2.5 through-holes + bottom counterbores with 45° conical bridge transition (support-free!)
    for hx, hy in MOUNT_HOLES:
        with BuildPart() as shole:
            # Through clearance bore Ø2.8 mm
            with BuildSketch(Plane.XY.offset(Z_BOT_OUTER - 0.2)):
                with Locations((hx, hy)):
                    Circle(SCREW_CLEAR_D / 2.0)
            extrude(amount=(Z_PCB_BOT - Z_BOT_OUTER) + 0.4)
            # Counterbore Ø5.2 mm from Z_BOT_OUTER up by SCREW_HEAD_DEPTH
            with BuildSketch(Plane.XY.offset(Z_BOT_OUTER - 0.1)):
                with Locations((hx, hy)):
                    Circle(SCREW_HEAD_D / 2.0)
            extrude(amount=SCREW_HEAD_DEPTH + 0.1)
            # 45° conical transition from Ø5.2 down to Ø2.8 (height = (5.2-2.8)/2 = 1.2 mm) -> 0 overhang!
            cone_h = (SCREW_HEAD_D - SCREW_CLEAR_D) / 2.0
            with Locations((hx, hy, Z_BOT_OUTER + SCREW_HEAD_DEPTH + cone_h / 2.0)):
                Cone(
                    bottom_radius=SCREW_HEAD_D / 2.0,
                    top_radius=SCREW_CLEAR_D / 2.0,
                    height=cone_h,
                )
        shell = shell - shole.part

    # Rear 503040 LiPo battery retainer ribs (2.2 mm tall on inner floor, 1.0 mm wall)
    # Battery bay: X = 14..44, Y = 9.5..49.5; leave +0.6 mm clearance -> inner 13.4..44.6, 8.9..50.1
    # Leave wide 10 mm wire-exit gap on right side (Y = 8.9..19.0) for Scheme 1 bare leads to J3 (51.8, 11.2)!
    rib_h = 2.2
    rib_t = 1.2
    bx0, bx1 = BAT_X_MIN - 0.6, BAT_X_MAX + 0.6  # 13.4 .. 44.6
    by0, by1 = BAT_Y_MIN - 0.6, BAT_Y_MAX + 0.6  # 8.9 .. 50.1

    ribs_spec = [
        # (cx, cy, lx, ly) — full overlap at corners to guarantee strictly manifold B-Rep & 3MF!
        (bx0 - rib_t / 2.0, (by0 + by1) / 2.0, rib_t, (by1 - by0) + 2.0 * rib_t),  # Left full rib
        (bx1 + rib_t / 2.0, (19.0 + by1 + rib_t) / 2.0, rib_t, (by1 + rib_t) - 19.0),  # Right rib (gap below Y=19 for J3 leads!)
        ((bx0 + bx1) / 2.0, by0 - rib_t / 2.0, (bx1 - bx0) + 2.0 * rib_t, rib_t),  # Bottom rib
        ((bx0 + bx1) / 2.0, by1 + rib_t / 2.0, (bx1 - bx0) + 2.0 * rib_t, rib_t),  # Top rib
    ]
    for rcx, rcy, rlx, rly in ribs_spec:
        with BuildPart() as rib:
            with BuildSketch(Plane.XY.offset(Z_BOT_INNER - 0.1)):
                with Locations((rcx, rcy)):
                    Rectangle(rlx, rly)
            extrude(amount=rib_h + 0.1)
        shell = shell + rib.part

    # Matching outer USB-C cable-boot relief on bottom shell (Z = -1.6 .. 0.0 mm, 1.2 mm deep)
    y_bot_outer = -PCB_XY_CLEARANCE - WALL_XY  # -2.6 mm
    with BuildPart() as usbc_bot_relief:
        with BuildSketch(Plane.XZ.offset(-y_bot_outer + 0.2)):
            with Locations((POS_USBC[0], -0.4)):
                RectangleRounded(13.0, 2.8, 1.0)
        extrude(amount=-1.4)
    shell = shell - usbc_bot_relief.part

    # Matching subtle thumb-relief on right side below SW1 (Z = -1.0 .. 0.0 mm, 1.0 mm deep)
    x_right_outer = PCB_W + PCB_XY_CLEARANCE + WALL_XY
    with BuildPart() as sw1_bot_relief:
        with BuildSketch(Plane.YZ.offset(x_right_outer + 0.2)):
            with Locations((POS_SW1_PWR[1], -0.3)):
                RectangleRounded(12.2, 2.0, 0.8)
        extrude(amount=-1.2)
    shell = shell - sw1_bot_relief.part

    # Stepped alignment tongues on Left & Top-Center inner rims (Z = 0.0..1.0 mm, 1.0 mm thick)
    # Top-center tongue (X = 24.8..33.2) clears both BPW34 (X=17.5) and MK1 (X=40.5) front ports!
    tongue_w = 1.00
    tongue_h = 1.00
    x_left_in = -PCB_XY_CLEARANCE
    y_top_in = PCB_H + PCB_XY_CLEARANCE
    with BuildPart() as tongues:
        with BuildSketch(Plane.XY.offset(Z_PCB_TOP - 0.1)):
            with Locations((x_left_in - tongue_w / 2.0, PCB_CY)):
                Rectangle(tongue_w, 62.0)
        extrude(amount=tongue_h + 0.1)
        with BuildSketch(Plane.XY.offset(Z_PCB_TOP - 0.1)):
            with Locations((PCB_CX, y_top_in + tongue_w / 2.0)):
                Rectangle(8.4, tongue_w)
        extrude(amount=tongue_h + 0.1)
    shell = shell + tongues.part

    return shell


def build_keycaps() -> Part:
    """
    Build 2x2 handheld-style single-piece drop-in keycap array with 0.8 mm living-hinge web.
    Prints 100% support-free when placed skirt-down (Z_KEYCAP_BOT on build plate).
    """
    with BuildPart() as kc:
        # 4 individual caps: anti-dropout skirt + cylindrical stem + chamfered tactile top
        for kx, ky in KEY_POSITIONS:
            # Anti-dropout flange skirt (Z = 6.18 .. 7.33 mm)
            with BuildSketch(Plane.XY.offset(Z_KEYCAP_BOT)):
                with Locations((kx, ky)):
                    Circle(KEYCAP_SKIRT_D / 2.0)
            extrude(amount=KEYCAP_SKIRT_T)

            # Main button shaft rising through top shell hole to +1.35 mm protrusion
            with BuildSketch(Plane.XY.offset(Z_KEYCAP_BOT)):
                with Locations((kx, ky)):
                    Circle(KEYCAP_STEM_D / 2.0)
            extrude(amount=(Z_KEYCAP_TOP - Z_KEYCAP_BOT))

        # Flexible 0.8 mm H-frame connecting web at Z = Z_KEYCAP_BOT .. Z_KEYCAP_BOT + 0.80 mm
        # (sits cleanly flat on print bed when printed skirt-down, ZERO supports!)
        x_l, x_r = KEY_POSITIONS[0][0], KEY_POSITIONS[2][0]  # 19.0, 39.0
        y_b, y_t = KEY_POSITIONS[1][1], KEY_POSITIONS[0][1]  # 23.0, 35.5
        xm = (x_l + x_r) / 2.0                               # 29.0
        ym = (y_b + y_t) / 2.0                               # 29.25

        with BuildSketch(Plane.XY.offset(Z_KEYCAP_BOT)):
            # Left vertical bar (connects UP & DN)
            with Locations((x_l, ym)):
                Rectangle(KEYCAP_WEB_W, y_t - y_b)
            # Right vertical bar (connects OK & MENU)
            with Locations((x_r, ym)):
                Rectangle(KEYCAP_WEB_W, y_t - y_b)
            # Center horizontal bridge (connects left & right columns in open PCB center)
            with Locations((xm, ym)):
                Rectangle(x_r - x_l, KEYCAP_WEB_W)
        extrude(amount=KEYCAP_WEB_T)

    part = kc.part
    # Smooth ergonomic 0.7 mm chamfer on all 4 button top rims
    top_rims = part.edges().filter_by(lambda e: abs(e.center().Z - Z_KEYCAP_TOP) < 0.05)
    part = chamfer(top_rims, length=0.70)
    return part


def build_virtual_hardware() -> dict[str, Part]:
    """Build accurate virtual PCB + components + battery solely for mathematical collision checks & renders."""
    hw: dict[str, Part] = {}

    # PCB (58 x 90 x 1.6 mm with 4 M2.5 mounting holes)
    pcb = _rounded_prism(PCB_W, PCB_H, PCB_R, Z_PCB_BOT, Z_PCB_TOP)
    for hx, hy in MOUNT_HOLES:
        with BuildPart() as mh:
            with BuildSketch(Plane.XY.offset(Z_PCB_BOT - 0.1)):
                with Locations((hx, hy)):
                    Circle(2.7 / 2.0)
            extrude(amount=PCB_T + 0.2)
        pcb = pcb - mh.part
    hw["pcb"] = pcb

    # Rear LiPo battery (30 x 40 x 5.0 mm + 0.4 mm tape below PCB bottom)
    with BuildPart() as bat:
        with BuildSketch(Plane.XY.offset(Z_PCB_BOT - BAT_TAPE_T - BAT_T)):
            with Locations((BAT_CX, BAT_CY)):
                RectangleRounded(BAT_W, BAT_L, 1.0)
        extrude(amount=BAT_T)
    hw["battery"] = bat.part

    # OLED HS96L03W2C03 module (elevated on header over U1 -> glass top ~7.1 mm)
    with BuildPart() as oled:
        with BuildSketch(Plane.XY.offset(4.2)):
            with Locations(OLED_MOD_CENTER):
                Rectangle(OLED_MOD_W, OLED_MOD_H)
        extrude(amount=1.6)  # OLED carrier PCB (Z = 4.2..5.8)
        with BuildSketch(Plane.XY.offset(5.8)):
            with Locations(OLED_WIN_CENTER):
                Rectangle(26.7, 19.3)
        extrude(amount=1.3)  # OLED glass panel (Z = 5.8..7.1)
    hw["oled"] = oled.part

    # 4x Tactile switches (6 x 6 x 6 mm)
    sw_parts = []
    for kx, ky in KEY_POSITIONS:
        with BuildPart() as sw:
            with BuildSketch(Plane.XY.offset(0.0)):
                with Locations((kx, ky)):
                    Rectangle(SW_BODY_W, SW_BODY_W)
            extrude(amount=3.5)
            with BuildSketch(Plane.XY.offset(3.5)):
                with Locations((kx, ky)):
                    Circle(3.5 / 2.0)
            extrude(amount=SW_HEIGHT - 3.5)
        sw_parts.append(sw.part)
    sw_all = sw_parts[0]
    for s in sw_parts[1:]:
        sw_all = sw_all + s
    hw["switches"] = sw_all

    # USB Type-C receptacle (8.94 x 7.35 x 3.16 mm)
    with BuildPart() as usbc:
        with BuildSketch(Plane.XY.offset(0.0)):
            with Locations((POS_USBC[0], 3.4)):
                Rectangle(8.94, 7.35)
        extrude(amount=3.16)
    hw["usbc"] = usbc.part

    # Power slide switch SW1 (SK-12D07VG3 body + actuator sticking out right edge)
    with BuildPart() as sw1:
        with BuildSketch(Plane.XY.offset(0.0)):
            with Locations((54.5, POS_SW1_PWR[1])):
                Rectangle(4.5, 8.6)
        extrude(amount=3.5)
        with BuildSketch(Plane.XY.offset(0.9)):
            with Locations((58.5, POS_SW1_PWR[1])):
                Rectangle(4.0, 2.0)
        extrude(amount=1.8)
    hw["sw1"] = sw1.part

    # BPW34 (Scheme A: leads bent 90° forward facing +Y nose) & MK1 (flat facing +Z)
    with BuildPart() as sensors:
        # BPW34 vertical body (5.4 W x 1.2 T x 4.3 H) facing +Y at Y = 87.6 mm, Z = 1.5..5.8 mm
        with BuildSketch(Plane.XY.offset(1.5)):
            with Locations((POS_BPW34[0], 87.6)):
                Rectangle(5.4, 1.2)
        extrude(amount=4.3)
        # MK1 omnidirectional mic flat on PCB
        with BuildSketch(Plane.XY.offset(0.0)):
            with Locations(POS_MIC):
                Circle(6.0 / 2.0)
        extrude(amount=2.7)
    hw["sensors"] = sensors.part

    return hw


# =============================================================================
# 4. INTERFERENCE & CLEARANCE VERIFICATION
# =============================================================================

def check_interferences(top: Part, bot: Part, keycaps: Part, hw: dict[str, Part]) -> list[tuple[str, float]]:
    """Compute exact B-Rep boolean intersection volumes between every critical pair."""
    pairs = [
        ("top_shell <-> bottom_shell", top, bot),
        ("top_shell <-> keycaps", top, keycaps),
        ("keycaps <-> switches", keycaps, hw["switches"]),
        ("top_shell <-> pcb", top, hw["pcb"]),
        ("bottom_shell <-> pcb", bot, hw["pcb"]),
        ("bottom_shell <-> battery", bot, hw["battery"]),
        ("top_shell <-> oled", top, hw["oled"]),
        ("top_shell <-> usbc", top, hw["usbc"]),
        ("bottom_shell <-> usbc", bot, hw["usbc"]),
        ("top_shell <-> sw1", top, hw["sw1"]),
        ("top_shell <-> sensors", top, hw["sensors"]),
    ]
    results = []
    for label, a, b in pairs:
        inter = a & b
        vol = float(inter.volume) if inter is not None else 0.0
        results.append((label, vol))
    return results


# =============================================================================
# 5. VISUALIZATION (3D multi-view + exact 2D cross-sections)
# =============================================================================

def _plot_part_3d(ax, part: Part, color: str, alpha: float = 0.95, tol: float = 0.25, z_shift: float = 0.0):
    verts, tris = part.tessellate(tol)
    v_arr = np.array([[v.X, v.Y, v.Z + z_shift] for v in verts], dtype=float)
    t_arr = np.array(tris, dtype=int)
    mesh = v_arr[t_arr]

    # Simple directional Lambertian shading for crisp 3D depth perception
    v1 = mesh[:, 1] - mesh[:, 0]
    v2 = mesh[:, 2] - mesh[:, 0]
    normals = np.cross(v1, v2)
    norms = np.linalg.norm(normals, axis=1, keepdims=True)
    normals = np.divide(normals, norms, out=np.zeros_like(normals), where=norms > 1e-9)

    light_dir = np.array([0.45, -0.55, 0.70])
    light_dir /= np.linalg.norm(light_dir)
    shade = 0.42 + 0.58 * np.clip(np.abs(normals @ light_dir), 0.0, 1.0)

    base_rgb = np.array(matplotlib.colors.to_rgb(color))
    face_rgba = np.zeros((len(mesh), 4))
    face_rgba[:, :3] = np.clip(base_rgb[None, :] * shade[:, None], 0.0, 1.0)
    face_rgba[:, 3] = alpha

    poly = Poly3DCollection(mesh, facecolors=face_rgba, edgecolors="none", linewidths=0.0)
    ax.add_collection3d(poly)


def _set_equal_axes(ax, xlim, ylim, zlim):
    ax.set_xlim(xlim)
    ax.set_ylim(ylim)
    ax.set_zlim(zlim)
    ax.set_box_aspect((xlim[1] - xlim[0], ylim[1] - ylim[0], zlim[1] - zlim[0]))
    ax.set_xlabel("X (mm)", fontsize=8)
    ax.set_ylabel("Y (mm)", fontsize=8)
    ax.set_zlabel("Z (mm)", fontsize=8)
    ax.tick_params(labelsize=7)


def render_overview(top: Part, bot: Part, keycaps: Part, hw: dict[str, Part], out_png: Path):
    fig = plt.figure(figsize=(14, 11), dpi=160)
    fig.patch.set_facecolor("#f8fafc")

    # Panel 1: Front-Nose Isometric (Showing +Y Optical Window, 3-Slot Mic Grille, OLED & Keycaps)
    ax1 = fig.add_subplot(221, projection="3d")
    _plot_part_3d(ax1, bot, "#64748b")
    _plot_part_3d(ax1, top, "#94a3b8")
    _plot_part_3d(ax1, keycaps, "#e11d48")
    _plot_part_3d(ax1, hw["oled"], "#0f172a")
    _plot_part_3d(ax1, hw["sensors"], "#d97706")
    _set_equal_axes(ax1, (-5, 63), (-5, 95), (-12, 14))
    ax1.view_init(elev=25, azim=65)
    ax1.set_title("Front-Nose View (+Y Optical Window & Mic Grille)\n(63.2 x 95.2 x 18.4 mm)", fontsize=10, fontweight="bold")

    # Panel 2: Bottom Shell Interior (Battery Bay, J3 Wire Gap, 4x Standoffs, Alignment Tongues)
    ax2 = fig.add_subplot(222, projection="3d")
    _plot_part_3d(ax2, bot, "#64748b")
    _plot_part_3d(ax2, hw["battery"], "#3b82f6", alpha=0.85)
    _set_equal_axes(ax2, (-5, 63), (-5, 95), (-12, 6))
    ax2.view_init(elev=42, azim=-50)
    ax2.set_title("Bottom Shell Interior + 503040 LiPo\n(4x M2.5 Standoffs, Retainer Ribs, J3 Wire Gap)", fontsize=10, fontweight="bold")

    # Panel 3: Top Shell Underside + 2x2 Drop-In Keycaps (Print Orientation Preview)
    ax3 = fig.add_subplot(223, projection="3d")
    top_flipped = orient_to_bed(top, flip_x_180=True)
    _plot_part_3d(ax3, top_flipped, "#94a3b8")
    _set_equal_axes(ax3, (-35, 35), (-50, 50), (-1, 12))
    ax3.view_init(elev=42, azim=-50)
    ax3.set_title("Top Shell Print Orientation (Face-Down)\n(4x M2.5 Bosses, OLED Pocket, U-Notches, 0 Supports)", fontsize=10, fontweight="bold")

    # Panel 4: Exploded Stack-Up
    ax4 = fig.add_subplot(224, projection="3d")
    _plot_part_3d(ax4, bot, "#64748b", z_shift=-22.0)
    _plot_part_3d(ax4, hw["battery"], "#2563eb", z_shift=-10.0)
    _plot_part_3d(ax4, hw["pcb"], "#16a34a", z_shift=0.0)
    _plot_part_3d(ax4, hw["oled"], "#0f172a", z_shift=0.0)
    _plot_part_3d(ax4, hw["switches"], "#cbd5e1", z_shift=0.0)
    _plot_part_3d(ax4, keycaps, "#e11d48", z_shift=12.0)
    _plot_part_3d(ax4, top, "#94a3b8", alpha=0.90, z_shift=24.0)
    _set_equal_axes(ax4, (-5, 63), (-5, 95), (-34, 36))
    ax4.view_init(elev=22, azim=-50)
    ax4.set_title("Exploded Assembly Stack-Up\n(Bottom -> 503040 LiPo -> PCB -> Keycaps -> Top)", fontsize=10, fontweight="bold")

    plt.tight_layout()
    fig.savefig(out_png, dpi=160)
    plt.close(fig)


def _sample_section_edges(part: Part, plane: Plane, coord_fn) -> list[np.ndarray]:
    """Slice a Part with a Plane and return 2D polyline arrays along the cut boundary."""
    sec = part.intersect(plane)
    if sec is None:
        return []
    polylines = []
    for edge in sec.edges():
        length = edge.length
        n = max(2, min(40, int(math.ceil(length / 0.5)) + 1))
        pts = [coord_fn(edge.position_at(i / (n - 1))) for i in range(n)]
        polylines.append(np.array(pts))
    return polylines


def _draw_section(ax, plane: Plane, coord_fn, items: list[tuple[str, Part, str]], xlabel: str, title: str):
    for label, part, color in items:
        lines = _sample_section_edges(part, plane, coord_fn)
        for idx, pts in enumerate(lines):
            ax.plot(pts[:, 0], pts[:, 1], color=color, linewidth=1.6, label=label if idx == 0 else None)
    ax.axhline(0.0, color="#94a3b8", linestyle="--", linewidth=0.7, alpha=0.7)
    ax.set_aspect("equal", adjustable="box")
    ax.grid(True, linestyle=":", alpha=0.5)
    ax.set_xlabel(xlabel, fontsize=9)
    ax.set_ylabel("Z (mm, 0 = PCB Top)", fontsize=9)
    ax.set_title(title, fontsize=10, fontweight="bold")
    ax.legend(loc="upper right", fontsize=7, ncol=2)


def render_sections(top: Part, bot: Part, keycaps: Part, hw: dict[str, Part], out_png: Path):
    fig, axes = plt.subplots(3, 1, figsize=(12, 10), dpi=160)
    fig.patch.set_facecolor("#ffffff")

    items_center = [
        ("Top Shell", top, "#1f2937"),
        ("Bottom Shell", bot, "#6b7280"),
        ("PCB", hw["pcb"], "#15803d"),
        ("503040 LiPo", hw["battery"], "#2563eb"),
        ("OLED", hw["oled"], "#9333ea"),
        ("Type-C", hw["usbc"], "#d97706"),
    ]
    _draw_section(
        axes[0],
        Plane.YZ.offset(PCB_CX),
        lambda v: (v.Y, v.Z),
        items_center,
        "Y (mm)",
        "Section A-A @ X = 29.0 mm (Centerline: Type-C, Battery, PCB, OLED, LED3)",
    )

    items_keys = [
        ("Top Shell", top, "#1f2937"),
        ("Bottom Shell", bot, "#6b7280"),
        ("2x2 Keycaps", keycaps, "#e11d48"),
        ("Switches (6mm)", hw["switches"], "#0891b2"),
        ("BPW34 (90deg)", hw["sensors"], "#d97706"),
        ("PCB", hw["pcb"], "#15803d"),
        ("503040 LiPo", hw["battery"], "#2563eb"),
    ]
    _draw_section(
        axes[1],
        Plane.YZ.offset(18.0),
        lambda v: (v.Y, v.Z),
        items_keys,
        "Y (mm)",
        "Section B-B @ X = 18.0 mm (Keycaps + Bent BPW34 Looking Out Front-Nose Window)",
    )

    items_sw1 = [
        ("Top Shell", top, "#1f2937"),
        ("Bottom Shell", bot, "#6b7280"),
        ("2x2 Keycaps", keycaps, "#e11d48"),
        ("PCB", hw["pcb"], "#15803d"),
        ("503040 LiPo", hw["battery"], "#2563eb"),
        ("SW1 Power", hw["sw1"], "#ea580c"),
    ]
    _draw_section(
        axes[2],
        Plane.XZ.offset(-POS_SW1_PWR[1]),
        lambda v: (v.X, v.Z),
        items_sw1,
        "X (mm)",
        "Section C-C @ Y = 29.0 mm (SW1 Power Switch Notch, Keycap Web, Rear Battery Ribs)",
    )

    plt.tight_layout()
    fig.savefig(out_png, dpi=160)
    plt.close(fig)


# =============================================================================
# 6. MAIN EXPORT PIPELINE
# =============================================================================

def orient_to_bed(part: Part, flip_x_180: bool = False) -> Part:
    """Orient a part flat for support-free printing with Z_min = 0.0 and centered at XY = (0, 0)."""
    p = part.rotate(Axis.X, 180.0) if flip_x_180 else part
    bb = p.bounding_box()
    cx = (bb.min.X + bb.max.X) / 2.0
    cy = (bb.min.Y + bb.max.Y) / 2.0
    return p.translate((-cx, -cy, -bb.min.Z))


def main() -> None:
    root = Path(__file__).resolve().parent
    out_dir = root / "output"
    preview_dir = root / "preview"
    out_dir.mkdir(parents=True, exist_ok=True)
    preview_dir.mkdir(parents=True, exist_ok=True)

    print("Building sync-one3 v3.1 enclosure parts...")
    top = build_top_shell()
    bot = build_bottom_shell()
    keycaps = build_keycaps()
    hw = build_virtual_hardware()

    # 1. Automated B-Rep interference check
    print("\n--- Geometric Interference Check (must be 0.000 mm^3) ---")
    results = check_interferences(top, bot, keycaps, hw)
    any_collision = False
    for label, vol in results:
        status = "PASS" if vol < 1e-3 else "FAIL"
        if vol >= 1e-3:
            any_collision = True
        print(f"  [{status}] {label:32s}: {vol:.4f} mm^3")
    if any_collision:
        raise RuntimeError("Interference detected! Fix clearances before exporting.")

    # 2. Export print-oriented STEP + STL + 3MF files (ready to drop into Bambu Studio!)
    top_print = orient_to_bed(top, flip_x_180=True)       # Face-down on PEI bed
    bot_print = orient_to_bed(bot, flip_x_180=False)      # Back-down on PEI bed
    key_print = orient_to_bed(keycaps, flip_x_180=False)  # Skirt-down on PEI bed

    top_print.label = "sync-one3_top_shell"
    top_print.color = Color("#475569")
    bot_print.label = "sync-one3_bottom_shell"
    bot_print.color = Color("#334155")
    key_print.label = "sync-one3_keycaps"
    key_print.color = Color("#e11d48")

    exports = [
        ("sync-one3_top_shell", top_print),
        ("sync-one3_bottom_shell", bot_print),
        ("sync-one3_keycaps", key_print),
    ]
    print("\n--- Exporting STEP + STL + 3MF (Print-Oriented, Z_min = 0) ---")
    for name, part in exports:
        step_path = out_dir / f"{name}.step"
        stl_path = out_dir / f"{name}.stl"
        threemf_path = out_dir / f"{name}.3mf"
        export_step(part, str(step_path))
        export_stl(part, str(stl_path), tolerance=0.01, angular_tolerance=0.05)
        m = Mesher(unit=Unit.MM)
        m.add_shape(part, linear_deflection=0.01, angular_deflection=0.05)
        m.write(str(threemf_path))
        bb = part.bounding_box()
        print(
            f"  {name:26s}: {bb.size.X:.2f} x {bb.size.Y:.2f} x {bb.size.Z:.2f} mm "
            f"(vol {part.volume / 1000.0:.2f} cm^3)"
        )

    # All-in-one single build-plate 3MF (139 x 127 mm footprint, ready to slice in Bambu Studio)
    plate_top = top_print.translate((-38.0, 0.0, 0.0))
    plate_top.label = "sync-one3_top_shell"
    plate_top.color = Color("#475569")
    plate_bot = bot_print.translate((38.0, 0.0, 0.0))
    plate_bot.label = "sync-one3_bottom_shell"
    plate_bot.color = Color("#334155")
    plate_key = key_print.translate((0.0, 68.0, 0.0))
    plate_key.label = "sync-one3_keycaps"
    plate_key.color = Color("#e11d48")
    plate_mesher = Mesher(unit=Unit.MM)
    plate_mesher.add_shape(
        [plate_top, plate_bot, plate_key], linear_deflection=0.01, angular_deflection=0.05
    )
    plate_mesher.write(str(out_dir / "sync-one3_all_plate.3mf"))
    print(f"  {'sync-one3_all_plate.3mf':26s}: 3 parts laid out on single plate (139 x 127 mm)")

    # Full assembly STEP in native PCB coordinates
    asm = Compound(label="sync-one3_assembly", children=[top, bot, keycaps])
    export_step(asm, str(out_dir / "sync-one3_assembly.step"))
    print(f"  {'sync-one3_assembly.step':26s}: {OUTER_W:.1f} x {OUTER_H:.1f} x {Z_TOP_OUTER - Z_BOT_OUTER:.1f} mm")

    # 3. Render preview images
    print("\n--- Rendering 3D Overview & 2D Cross-Sections ---")
    render_overview(top, bot, keycaps, hw, preview_dir / "enclosure_overview.png")
    render_sections(top, bot, keycaps, hw, preview_dir / "enclosure_sections.png")
    print("Done! All outputs verified and saved.")


if __name__ == "__main__":
    main()

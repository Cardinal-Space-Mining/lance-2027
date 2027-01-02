"""What the live window draws over the driving view."""

import math

import numpy as np
from PIL import Image, ImageDraw

from ..sensors.lidar_errors import ERROR_CLASS
from . import stats
from .navigation import project, project_all
from .theme import BG, FAINT, GOLD, INK, MUTED, TEAL, TONES, font, rgb

TITLE, BIG, SMALL = font(15, True), font(24, True), font(13)
CARD_W, PAD = 330, 14
CLOUD_LOW, CLOUD_HIGH = -0.1, 0.5  # m: the LiDAR's points go from teal to amber
CLOUD_FALSE = (255, 70, 90)
CLOUD_POINTS_ACROSS = 350  # points that would fill the picture's width
CLOUD_HIDDEN = 0.25  # opacity of points behind something
CLOUD_NEAR = 0.03  # m that a point may lie behind what is drawn and still show
ZONES = (
    ('MINE', 'excavation', (75, 233, 187)),
    ('START', 'start', (253, 210, 116)),
    ('OFFLOAD', 'construction', (122, 193, 255)),
    ('BERM', 'berm', (255, 103, 86)),
)
DRIVING_KEYS = (
    ('W A S D', 'drive'),
    ('E', 'dig'),
    ('Q', 'unload'),
    ('Z / X', 'lower / raise the hopper'),
    ('C / B', 'chain forward / reverse'),
    ('N / M', 'belt out / in'),
    ('5 6 / 7 8', 'chain / belt speed'),
    ('9 / 0', 'assisted mining / offload'),
    ('P', 'hopper limit in assisted mining'),
    ('H', 'cover'),
)
VIEW_KEYS = (
    ('1  2  3  4', 'chase, overhead, robot camera, whole arena'),
    ('V', "next of the arena's cameras"),
    ('Drag, wheel', 'orbit, zoom; right drag pans'),
    ('G / T', 'follow the robot / look straight down'),
    ('Tab', 'full screen'),
    ('L', "the LiDAR's points in the view"),
    ('Y', 'sound on / off'),
)
RUN_KEYS = (
    ('Space', 'pause'),
    ('R', 'start over'),
    ('F1', 'these keys'),
    ('Escape', 'menu'),
)
KEYS = (*DRIVING_KEYS, ('', ''), *VIEW_KEYS, ('', ''), *RUN_KEYS)


def blend(im, box, paint):
    """Draw translucently on one region of im: blending the whole frame takes
    9 ms at 2560 x 1234. paint(draw) draws in the region's coordinates."""
    x0, y0, x1, y1 = (int(v) for v in box)
    box = max(0, x0), max(0, y0), min(im.width, x1), min(im.height, y1)
    if box[0] >= box[2] or box[1] >= box[3]:
        return
    layer = Image.new('RGBA', (box[2] - box[0], box[3] - box[1]))
    paint(ImageDraw.Draw(layer))
    im.paste(Image.alpha_composite(im.crop(box).convert('RGBA'), layer).convert('RGB'), box)


def plate(draw, width, height):
    draw.rounded_rectangle((0, 0, width - 1, height - 1), radius=10, fill=(*rgb(BG), 205))


def numbers(a, run, score):
    """The card's lines when the panel, which has them too, is hidden."""
    speed = math.copysign(run.speed, a.chassis.speed)
    lines = [
        f'{speed:+.2f} m/s    Lift {a.rig.position:.0%}    Chain {stats.chain_rps(a):+.0f}'
        f'    Cut {1000 * a.cut_depth:.0f} mm'
    ]
    if score:
        lines.append(f'Berm {score["scored_l"]:.1f} L    Unloaded {score["unloaded_l"]:.1f} L')
    else:
        lines.append(f'Unloaded {a.rig.delivered:.1f} kg')
    return lines


def driving(im, a, run, state, color, detailed=True, low=False):
    """The card in the corner (low: the bottom one): what the robot is doing,
    the clock, the hopper and, detailed, the numbers and motor temperatures."""
    full = stats.hopper_full(a)
    score = a.match.report(a) if a.match else None
    lines = numbers(a, run, score) if detailed else []
    motors = (('Chain', a.power.chain), ('L track', a.power.left), ('R track', a.power.right))
    height = 122 + 20 * len(lines) if detailed else 86

    def paint(d):
        plate(d, CARD_W, height)
        d.text((PAD, 11), state, font=TITLE, fill=color)
        if score:
            # A match without a clock counts up.
            timed = math.isfinite(a.match.duration)
            d.text(
                (PAD, 33),
                stats.clock(score['remaining_s'] if timed else a.match.elapsed),
                font=BIG,
                fill=INK if timed else MUTED,
            )
        else:
            d.text((PAD, 33), stats.clock(run.elapsed_s), font=BIG, fill=MUTED)
        load = f'{a.rig.load_l:.0f} / {a.rig.bin.capacity_l:.0f} L    {a.hopper:.0f} kg'
        d.text((CARD_W - PAD, 40), load, font=SMALL, fill=INK, anchor='ra')
        d.rounded_rectangle((PAD, 66, CARD_W - PAD, 73), radius=3, fill=(*rgb(FAINT), 150))
        share = min(1.0, a.rig.load_l / a.rig.bin.capacity_l)
        if share > 0.02:
            end = PAD + (CARD_W - 2 * PAD) * share
            d.rounded_rectangle((PAD, 66, end, 73), radius=3, fill=GOLD if full else TEAL)
        for k, line in enumerate(lines):
            d.text((PAD, 82 + 20 * k), line, font=SMALL, fill=INK)
        x, y = PAD, height - 28
        for name, motor in motors if detailed else ():
            tone = stats.heat_tone(motor)
            words = f'{name} {motor.temperature:.0f}°'
            d.text((x, y), words, font=SMALL, fill=MUTED if tone == stats.CALM else TONES[tone])
            x += 104

    top = im.height - height - 14 if low else 14
    blend(im, (14, top, 14 + CARD_W, top + height), paint)


def message(im, words, color=INK):
    """One line at the bottom of the view."""
    width = int(TITLE.getlength(words)) + 36
    x, y = (im.width - width) // 2, im.height - 62

    def paint(d):
        plate(d, width, 38)
        d.text((width / 2, 19), words, font=TITLE, fill=color, anchor='mm')

    blend(im, (x, y, x + width, y + 38), paint)


def table(im, title, rows, width, note=''):
    """A card in the middle of the view: rows of (name, text)."""
    height = 74 + 22 * len(rows) + (26 if note else 0)
    x, y = (im.width - width) // 2, max(8, (im.height - height) // 2)

    def paint(d):
        plate(d, width, height)
        d.text((24, 20), title, font=BIG, fill=GOLD)
        for k, (name, words) in enumerate(rows):
            d.text((24, 62 + 22 * k), name, font=SMALL, fill=MUTED)
            d.text((width - 24, 62 + 22 * k), words, font=SMALL, fill=INK, anchor='ra')
        if note:
            d.text((24, height - 32), note, font=SMALL, fill=TEAL)

    blend(im, (x, y, x + width, y + height), paint)


def camera_name(im, words):
    """Which of the arena's cameras this is, in the corner."""
    width = int(SMALL.getlength(words)) + 24
    x = im.width - width - 14

    def paint(d):
        plate(d, width, 28)
        d.text((12, 6), words, font=SMALL, fill=INK)

    blend(im, (x, 14, x + width, 42), paint)


def centre(rect):
    x0, y0, x1, y1 = rect
    return (x0 + x1) / 2, (y0 + y1) / 2


def widest_gap(outer, inner):
    """The centre of the widest strip of outer beside inner: where a label for
    outer stays clear of inner's."""
    x0, y0, x1, y1 = outer
    u0, v0, u1, v1 = inner
    strips = [
        (u0 - x0, (x0, y0, u0, y1)),
        (x1 - u1, (u1, y0, x1, y1)),
        (v0 - y0, (x0, y0, x1, v0)),
        (y1 - v1, (x0, v1, x1, y1)),
    ]
    return centre(max(strips, key=lambda strip: strip[0])[1])


def zones(im, frame, plan):
    """The match's zones on the ground of the displayed frame. Observer views
    only: training images and point clouds stay clean."""
    d = ImageDraw.Draw(im, 'RGBA')
    anchors = {
        'excavation': widest_gap(plan.excavation, plan.start),
        'start': (centre(plan.start)[0], plan.start[1] + 0.42),
        'construction': widest_gap(plan.construction, plan.berm),
        'berm': centre(plan.berm),
    }
    for title, name, color in ZONES:
        x0, y0, x1, y1 = getattr(plan, name)
        corners = [(x0, y0), (x1, y0), (x1, y1), (x0, y1)]
        points = [project(frame, (x, y, 0.0), *im.size) for x, y in corners]
        if None not in points:
            d.polygon(points, fill=(*color, 23), outline=(*color, 230), width=3)
        spot = project(frame, (*anchors[name], 0.01), *im.size)
        if spot:
            d.text(spot, title, anchor='mm', font=SMALL, fill=color, stroke_width=2, stroke_fill=BG)


def cloud(picture, frame, sweep, points):
    """The LiDAR's returns drawn over a picture (an array): coloured from low (teal) to
    high (amber), its false points red, those on the robot grey. Points behind
    something that the picture shows are dim. points: where to put them
    (scene.reported)."""
    height, width = picture.shape[:2]
    semantic = sweep['semantic']
    u, v, ahead, seen = project_all(frame, points, width, height)
    share = np.clip((points[:, 2] - CLOUD_LOW) / (CLOUD_HIGH - CLOUD_LOW), 0, 1)[:, None]
    color = (1 - share) * rgb(TEAL) + share * rgb(GOLD)
    color[semantic == 8] = rgb(FAINT)
    color[semantic == ERROR_CLASS] = CLOUD_FALSE
    opacity = np.where(ahead < seen + CLOUD_NEAR + 0.01 * ahead, 1.0, CLOUD_HIDDEN)
    # False points last, so that they lie on top.
    order = np.argsort(semantic == ERROR_CLASS, kind='stable')
    order = order[np.isfinite(u[order])]
    size = max(2, round(width / CLOUD_POINTS_ACROSS))
    column, row = u[order].round().astype(int), v[order].round().astype(int)
    for down in range(size):
        for right in range(size):
            j, i = np.minimum(row + down, height - 1), np.minimum(column + right, width - 1)
            under, some = picture[j, i], opacity[order, None]
            picture[j, i] = some * color[order] + (1 - some) * under
    return picture


def pivot(im, spot):
    """The point an orbiting camera turns around, while it matters."""
    if spot is None:
        return
    u, v = spot
    d = ImageDraw.Draw(im)
    d.ellipse((u - 12, v - 12, u + 12, v + 12), outline=BG, width=5)
    d.ellipse((u - 11, v - 11, u + 11, v + 11), outline=GOLD, width=3)
    d.ellipse((u - 3, v - 3, u + 3, v + 3), fill=GOLD)

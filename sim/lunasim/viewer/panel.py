"""The live window's side panel: the run's numbers, a map of how the ground
has changed, the robot's sensors and the settings that change mid-run."""

import tkinter as tk
from functools import lru_cache

import numpy as np
from PIL import Image, ImageDraw, ImageTk

from ..sensors.lidar_errors import ERROR_CLASS
from ..sensors.scene import Scene, camera, intrinsics, reported
from . import settings as config
from . import stats
from .replay import PALETTE
from .theme import (
    BG,
    CARD,
    FAINT,
    GOLD,
    INK,
    LINE,
    MUTED,
    PANEL,
    TONES,
    Choice,
    Switch,
    redraw,
    rgb,
    text,
)

WIDTH = 330
INNER = WIDTH - 28
BAR_H = 4
MAP_RANGE_M = 0.12  # height change drawn at full colour
REDRAW_MS = 200  # after the page's last change of size
MAP_LEVELS = 250  # of colour up to there
SENSORS = (('camera', 'Front camera'), ('lidar', 'LiDAR'), (None, 'Off'))


def put(canvas, im):
    """Show im on a canvas. Pasting into its image is twice as fast as making
    a new one (9 ms against 22 ms at 2560 x 1234)."""
    photo = getattr(canvas, 'photo', None)
    if photo is not None and (photo.width(), photo.height()) == im.size:
        photo.paste(im)
        return
    canvas.photo = ImageTk.PhotoImage(im)
    canvas.itemconfig(canvas.item, image=canvas.photo)


def picture(parent, width, height):
    canvas = tk.Canvas(parent, width=width, height=height, bg=PANEL, highlightthickness=0)
    canvas.item = canvas.create_image(0, 0, anchor='nw')
    return canvas


@lru_cache(maxsize=1)
def map_colors():
    """The map's colours, from the deepest cut to the highest pile; rock last."""
    delta = np.arange(-MAP_LEVELS, MAP_LEVELS + 1)[:, None] / MAP_LEVELS
    share = np.sqrt(np.abs(delta))
    color = np.where(delta > 0, rgb(GOLD), rgb(TONES['calm']))
    shown = (1 - share) * rgb('#22303c') + share * color
    return np.vstack([shown, rgb('#5d6b79')]).astype(np.uint8)


def change_map(a, width):
    """The bed from above, north up: teal where it is lower than at the start,
    amber where it is higher, with LANCE on it."""
    height = round(width * a.height_m / a.width_m)
    rows, cols = a.z.shape
    j = np.linspace(rows - 1, 0, height).round().astype(int)
    i = np.linspace(0, cols - 1, width).round().astype(int)
    pick = np.ix_(j, i)
    delta = (a.z[pick] - a.initial[pick]) * (MAP_LEVELS / MAP_RANGE_M)
    level = MAP_LEVELS + np.clip(np.rint(delta), -MAP_LEVELS, MAP_LEVELS).astype(int)
    level[a.fixed[pick] > 0] = 2 * MAP_LEVELS + 1
    im = Image.fromarray(map_colors()[level])
    draw = ImageDraw.Draw(im)
    scale = width / a.width_m
    x, y, yaw = a.pose
    c, s = np.cos(yaw), np.sin(yaw)

    def pixel(u, v):
        return (x + u * c - v * s) * scale, height - (y + u * s + v * c) * scale

    draw.polygon([pixel(*p) for p in ((0.45, 0.31), (-0.45, 0.31), (-0.45, -0.31), (0.45, -0.31))],
                 outline=INK)  # fmt: skip
    draw.line([pixel(0, 0), pixel(0.62, 0)], fill=INK, width=2)
    return im


class Block(tk.Frame):
    """A titled card. Clicking the title folds it away; its contents go in
    body."""

    def __init__(self, parent, title):
        super().__init__(parent, bg=CARD, padx=10, pady=7)
        self.title = text(self, '', GOLD, 8, True, anchor='w', cursor='hand2')
        self.title.pack(fill='x')
        self.title.bind('<Button-1>', lambda e: self.fold(not self.folded))
        self.words = title
        self.body = tk.Frame(self, bg=CARD)
        self.fold(False)

    def fold(self, folded):
        self.folded = folded
        self.title.config(text=f'{"▸" if folded else "▾"}  {self.words}')
        if folded:
            self.body.pack_forget()
        else:
            self.body.pack(fill='x', pady=(3, 0))


class Group(Block):
    """A block of rows, made once and then only updated."""

    def __init__(self, parent, title):
        super().__init__(parent, title)
        self.rows = []

    def update_rows(self, rows):
        while len(self.rows) < len(rows):
            self.rows.append(self.make_row(rows[len(self.rows)].fill is not None))
        for (name, value, bar), row in zip(self.rows, rows):
            change(name, text=row.label)
            change(value, text=row.text, fg=INK if row.tone == stats.CALM else TONES[row.tone])
            if bar:
                bar.coords(1, 0, 0, round((INNER - 20) * (row.fill or 0)), BAR_H)
                bar.itemconfig(1, fill=TONES[row.tone])

    def make_row(self, with_bar):
        line = tk.Frame(self.body, bg=CARD)
        line.pack(fill='x')
        name, value = text(line, '', MUTED, 9), text(line, '', INK, 9)
        name.pack(side='left')
        value.pack(side='right')
        if not with_bar:
            return name, value, None
        bar = tk.Canvas(self.body, height=BAR_H, width=INNER - 20, bg=LINE, highlightthickness=0)
        bar.create_rectangle(0, 0, 0, BAR_H, width=0)
        bar.pack(fill='x', pady=(1, 3))
        return name, value, bar


def change(label, **options):
    """Configure a label only when it differs: Tk redraws it either way."""
    if any(str(label.cget(key)) != str(value) for key, value in options.items()):
        label.config(**options)


class Panel(tk.Frame):
    """set_option(name, value) changes a setting of the running session."""

    def __init__(self, parent, settings, set_option):
        super().__init__(parent, bg=BG, width=WIDTH)
        self.pack_propagate(False)
        self.shown_sensor = None
        # Scrolls when the window is too short for all of it.
        self.view = tk.Canvas(self, bg=BG, highlightthickness=0, width=WIDTH)
        self.view.pack(fill='both', expand=True)
        self.body = tk.Frame(self.view, bg=BG)
        self.view.create_window(0, 0, anchor='nw', window=self.body, width=WIDTH)
        self.body.bind('<Configure>', lambda e: self.resized(e.height))
        self.redrawing = None
        self.groups = {}
        self.numbers = tk.Frame(self.body, bg=BG)
        self.numbers.pack(fill='x')
        ground = self.block('GROUND')
        self.map = picture(ground, INNER - 8, 10)
        self.map.pack()
        text(ground, 'teal: lower than at the start     amber: higher', FAINT, 8).pack(anchor='w')
        sensors = self.block('SENSORS')
        self.sensor = Choice(sensors, SENSORS, None, self.pick_sensor, 9)
        self.sensor.pack(anchor='w')
        self.sensor_view = picture(sensors, INNER - 8, 1)
        self.cloud = Switch(
            sensors,
            "LiDAR's points in the view (L)",
            settings.cloud,
            lambda on: set_option('cloud', on),
            9,
        )
        self.cloud.pack(anchor='w', pady=(6, 0), side='bottom')
        options = self.block('SETTINGS')
        self.thermal = Switch(
            options,
            'Motor thermal cutoff',
            settings.thermal_cutoff,
            lambda on: set_option('thermal_cutoff', on),
            9,
        )
        self.thermal.pack(anchor='w', pady=2)
        self.timed = Switch(
            options, 'Match clock', settings.timed, lambda on: set_option('timed', on), 9
        )
        self.timed.pack(anchor='w', pady=2)
        text(options, 'Resolution', MUTED, 9).pack(anchor='w', pady=(4, 1))
        titles = [(r, 'Adaptive' if r == config.AUTO else f'{r}%') for r in config.RESOLUTIONS]
        self.resolution = Choice(
            options, titles, settings.resolution, lambda r: set_option('resolution', r), 9
        )
        self.resolution.pack(anchor='w')
        text(options, 'Sound', MUTED, 9).pack(anchor='w', pady=(4, 1))
        self.volume = Choice(
            options,
            list(config.VOLUMES.items()),
            settings.volume,
            lambda v: set_option('volume', v),
            9,
        )
        self.volume.pack(anchor='w')
        self.scrolls(self)

    def resized(self, height):
        """The page grew or shrank, and moved the blocks further down."""
        self.view.config(scrollregion=(0, 0, WIDTH, height))
        if self.redrawing:
            self.after_cancel(self.redrawing)
        self.redrawing = self.after(REDRAW_MS, self.redraw)

    def redraw(self):
        self.redrawing = None
        redraw(self.body)

    def destroy(self):
        if self.redrawing:
            self.after_cancel(self.redrawing)
        super().destroy()

    def scrolls(self, widget):
        """Let the wheel scroll the panel over widget and all it holds."""
        for kind in ('<MouseWheel>', '<Button-4>', '<Button-5>'):
            widget.bind(kind, self.scroll)
        for child in widget.winfo_children():
            self.scrolls(child)

    def scroll(self, event):
        if self.body.winfo_height() > self.view.winfo_height():
            down = event.num == 5 or event.delta < 0
            self.view.yview_scroll(1 if down else -1, 'units')
        return 'break'

    def block(self, title):
        block = Block(self.body, title)
        block.pack(fill='x', padx=4, pady=3)
        return block.body

    def pick_sensor(self, name):
        self.shown_sensor = name
        if name is None:
            self.sensor_view.pack_forget()
        else:
            self.sensor_view.pack(pady=(4, 0))

    def follow(self, settings):
        """Show settings changed elsewhere."""
        self.thermal.set(settings.thermal_cutoff)
        self.timed.set(settings.timed)
        self.cloud.set(settings.cloud)
        self.resolution.set(settings.resolution)
        self.volume.set(settings.volume)

    def update_numbers(self, sections):
        titles = [title for title, _ in sections]
        if titles != list(self.groups):
            for group in self.groups.values():
                group.destroy()
            self.groups = {}
            for title in titles:
                self.groups[title] = Group(self.numbers, title)
                self.groups[title].pack(fill='x', padx=4, pady=3)
        for title, rows in sections:
            group = self.groups[title]
            known = len(group.rows)
            group.update_rows(rows)
            if len(group.rows) != known:
                self.scrolls(group)

    def update_map(self, a):
        im = change_map(a, INNER - 8)
        if self.map.winfo_reqheight() != im.height:
            self.map.config(height=im.height)
        put(self.map, im)

    def update_sensor(self, a, sweep, frame):
        """The chosen sensor's picture: the camera's costs a render of its own, the
        LiDAR's is of the sweep given."""
        width = INNER - 8
        if self.shown_sensor == 'camera':
            height = round(width * 9 / 16)
            K = intrinsics(width, height, 90)
            noise = np.random.default_rng(frame)
            im = Image.fromarray(camera(Scene(a), K, width, height, noise)['rgb'])
        elif self.shown_sensor == 'lidar':
            im = self.returns(a, sweep, width)
        else:
            return
        if self.sensor_view.winfo_reqheight() != im.height:
            self.sensor_view.config(height=im.height)
        put(self.sensor_view, im)

    def returns(self, a, cloud, width):
        """The LiDAR's returns from above, less those on the robot itself. Its false
        points (sensors/lidar_errors.py) lie on top, in red."""
        height = round(width * a.height_m / a.width_m)
        im = Image.new('RGB', (width, height), PANEL)
        last = np.argsort(cloud['semantic'] == ERROR_CLASS, kind='stable')
        semantic, (x, y, z) = cloud['semantic'][last], reported(cloud, a)[last].T
        kept = (semantic != 8) & (z <= 1.5)
        u = (x[kept] / a.width_m * width).astype(int)
        v = (height - y[kept] / a.height_m * height).astype(int)
        inside = (u >= 0) & (u < width - 1) & (v >= 0) & (v < height - 1)
        pixels = np.array(im)
        colors = np.asarray(PALETTE, np.uint8)[semantic[kept][inside]]
        for du in (0, 1):
            for dv in (0, 1):
                pixels[v[inside] + dv, u[inside] + du] = colors
        return Image.fromarray(pixels)

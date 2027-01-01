"""A plan of an arena layout as a picture."""

import numpy as np
from PIL import Image, ImageDraw

from .routes import ROUTE_CELL_M

SCALE = 4  # pixels per cell of the layout's surface
ZONES = {
    'excavation': (80, 170, 255),
    'start': (60, 220, 60),
    'obstacle': (255, 200, 40),
    'construction': (255, 140, 0),
    'berm': (230, 30, 30),
}
LIGHT = np.array([-0.5, 0.5, 0.7]) / np.linalg.norm([-0.5, 0.5, 0.7])
BLOCKED, UNREACHED = np.array([200, 40, 40]), np.array([200, 0, 200])


def ground(layout):
    """The shaded surface: red where the robot's middle can't be, magenta where it
    could but can't get to."""
    grid, height = layout.grid, layout.base
    dy, dx = np.gradient(height, grid.res)
    normal = np.stack([-dx, -dy, np.ones_like(height)], -1)
    shade = np.clip(normal @ LIGHT / np.linalg.norm(normal, axis=-1), 0, 1)
    level = (height - height.min()) / max(np.ptp(height), 1e-6)
    rgb = np.repeat((255 * (0.6 * shade + 0.4 * level))[..., None], 3, axis=2)
    routes, res = layout.routes, ROUTE_CELL_M
    x0, y0, x1, y1 = layout.bounds
    row = np.rint((np.clip(grid.Y, y0, y1) - y0) / res).astype(int)
    column = np.rint((np.clip(grid.X, x0, x1) - x0) / res).astype(int)
    blocked = routes.blocked[row, column]
    alone = ~blocked & ~routes.reachable[row, column]
    rgb[blocked] = 0.7 * rgb[blocked] + 0.3 * BLOCKED
    rgb[alone] = 0.4 * rgb[alone] + 0.6 * UNREACHED
    return Image.fromarray(np.flipud(rgb).astype(np.uint8))


def render_preview(path, layout):
    grid, config = layout.grid, layout.config
    image = ground(layout).resize((grid.nx * SCALE, grid.ny * SCALE), Image.NEAREST)
    pen = ImageDraw.Draw(image)

    def at(x, y):
        return (x - grid.x0) / grid.res * SCALE, (grid.ny - 1 - (y - grid.y0) / grid.res) * SCALE

    def rect(corners, **look):
        x0, y0, x1, y1 = corners
        pen.rectangle([*at(x0, y1), *at(x1, y0)], **look)

    def circle(x, y, radius, **look):
        pen.ellipse([*at(x - radius, y + radius), *at(x + radius, y - radius)], **look)

    rect(config['bounds'], outline=(255, 255, 255))
    for corners in config['fixed_obstacles']:
        rect(corners, fill=(90, 90, 90), outline=(20, 20, 20))
    for name, corners in config['zones'].items():
        rect(corners, outline=ZONES[name], width=2)
        x, y = at(corners[0], corners[3])
        pen.text((x + 5, y + 4), name, fill=ZONES[name])
    for divot in layout.divots:
        pen.polygon([at(*p) for p in divot.outline()], outline=(150, 170, 250))
    for hump in layout.humps:
        circle(hump.x, hump.y, hump.radius, outline=(250, 240, 150), width=2)
    for trench in layout.trenches:
        c, s = np.cos(trench.yaw), np.sin(trench.yaw)
        a, b = trench.length / 2, trench.width / 2
        corners = [(a, b), (-a, b), (-a, -b), (a, -b)]
        pen.polygon(
            [at(trench.x + c * u - s * v, trench.y + s * u + c * v) for u, v in corners],
            fill=(70, 60, 50), outline=(200, 160, 110),
        )  # fmt: skip
    for crater in layout.craters:
        circle(crater.x, crater.y, crater.diameter / 2, fill=(60, 50, 45), outline=(200, 120, 50))
    for rock in layout.rocks:
        circle(rock.x, rock.y, rock.radius, fill=(40, 200, 230), outline=(0, 90, 120))
    pen.line([at(*point) for point in layout.route], fill=(0, 255, 120), width=3)
    x, y, yaw = layout.spawn
    pen.polygon([at(*p) for p in layout.footprint.corners(x, y, yaw)], outline=(255, 255, 0))
    pen.line([at(x, y), at(x + np.cos(yaw) / 2, y + np.sin(yaw) / 2)], fill=(255, 255, 0), width=3)
    if layout.cases:
        pen.text((8, 6), ', '.join(layout.cases), fill=(255, 255, 255))
    image.save(path)

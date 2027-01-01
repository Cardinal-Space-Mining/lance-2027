/*******************************************************************************
*   Copyright (C) 2025-2026 Cardinal Space Mining Club                         *
*                                                                              *
*                                 ;xxxxxxx:                                    *
*                                ;$$$$$$$$$       ...::..                      *
*                                $$$$$$$$$$x   .:::::::::::..                  *
*                             x$$$$$$$$$$$$$$::::::::::::::::.                 *
*                         :$$$$$&X;      .xX:::::::::::::.::...                *
*                 .$$Xx++$$$$+  :::.     :;:   .::::::.  ....  :               *
*                :$$$$$$$$$  ;:      ;xXXXXXXXx  .::.  .::::. .:.              *
*               :$$$$$$$$: ;      ;xXXXXXXXXXXXXx: ..::::::  .::.              *
*              ;$$$$$$$$ ::   :;XXXXXXXXXXXXXXXXXX+ .::::.  .:::               *
*               X$$$$$X : +XXXXXXXXXXXXXXXXXXXXXXXX; .::  .::::.               *
*                .$$$$ :xXXXXXXXXXXXXXXXXXXXXXXXXXXX.   .:::::.                *
*                 X$$X XXXXXXXXXXXXXXXXXXXXXXXXXXXXx:  .::::.                  *
*                 $$$:.XXXXXXXXXXXXXXXXXXXXXXXXXXX  ;; ..:.                    *
*                 $$& :XXXXXXXXXXXXXXXXXXXXXXXX;  +XX; X$$;                    *
*                 $$$: XXXXXXXXXXXXXXXXXXXXXX; :XXXXX; X$$;                    *
*                 X$$X XXXXXXXXXXXXXXXXXXX; .+XXXXXXX; $$$                     *
*                 $$$$ ;XXXXXXXXXXXXXXX+  +XXXXXXXXx+ X$$$+                    *
*               x$$$$$X ;XXXXXXXXXXX+ :xXXXXXXXX+   .;$$$$$$                   *
*              +$$$$$$$$ ;XXXXXXx;;+XXXXXXXXX+    : +$$$$$$$$                  *
*               +$$$$$$$$: xXXXXXXXXXXXXXX+      ; X$$$$$$$$                   *
*                :$$$$$$$$$. +XXXXXXXXX;      ;: x$$$$$$$$$                    *
*                ;x$$$$XX$$$$+ .;+X+      :;: :$$$$$xX$$$X                     *
*               ;;;;;;;;;;X$$$$$$$+      :X$$$$$$&.                            *
*               ;;;;;;;:;;;;;x$$$$$$$$$$$$$$$$x.                               *
*               :;;;;;;;;;;;;.  :$$$$$$$$$$X                                   *
*                .;;;;;;;;:;;    +$$$$$$$$$                                    *
*                  .;;;;;;.       X$$$$$$$:                                    *
*                                                                              *
*   Unless required by applicable law or agreed to in writing, software        *
*   distributed under the License is distributed on an "AS IS" BASIS,          *
*   WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.   *
*   See the License for the specific language governing permissions and        *
*   limitations under the License.                                             *
*                                                                              *
*******************************************************************************/
/* What surfaces look like. The CPU and CUDA cameras both call paintSurface, so
   their pictures match. Colours are linear RGB; the soil's was read off the
   2026 KSC broadcast (docs/physics.md, "How the arena looks"). */
#pragma once
#ifndef __CUDACC_RTC__
    #include "geometry.h"
#endif

/* A triangle of dusty clear sheet on the robot, in the hopper's frame. haze.x is
   the share of what is behind that its dust hides, seen straight on. */
struct Sheet
{
    V corner, u, v, haze;
};

/* Everything beside the hit itself that a surface's colour depends on.
   Mirrored field by field by sensors/surface.py Look. */
struct Look
{
    const float* bed;                   // height of each cell
    const double* tint;                 // slow variation of the soil's colour
    const float* sky;                   // share of the sky each cell sees
    const float* finish;                // FINISH_FIELDS per cell, see Finish
    const V* pigments;                  // one per rock, from 1
    const V* paints;                    // the CAD's colours, or null
    const V* lamps;                     // LAMPS positions
    const Sheet* sheets;                // clear covers, numSheets
    V eye;                              // of the camera
    V sheetsMiddle;                     // in the hopper's frame
    double sheetsReach;                 // from there
    V loadOrigin, loadX, loadY, loadZ;  // the hopper's frame
    double loadTravel;                  // how far its belt has carried the load
    double lampPower;                   // of each lamp, against skyPower
    double skyPower;
    double cleatPitch, cleatLength;  // of the robot's track shoes
    int w, h, numSheets;
};
#define LAMPS         3
#define FINISH_FIELDS 6

/* How the surface of a cell was left: from -1 pressed smooth over 0 an old
   crust to 1 freshly loosened; and the print on it. heading, along and across
   place a point in the print's own frame, so that neighbouring cells draw one
   continuous pattern. A positive print is a track's, a negative one a boot's.
   turned is the thickness (m) of all soil that has come or gone there. */
struct Finish
{
    float state, heading, along, across, print, turned;
};

DEVICE inline float clamp01(float x) { return SMALL(1.f, LARGE(0.f, x)); }
DEVICE inline float mixed(float a, float b, float t) { return a + (b - a) * t; }
DEVICE inline float ramp(float low, float high, float x)
{
    float t = clamp01((x - low) / (high - low));
    return t * t * (3 - 2 * t);
}

/* --- Noise --- */

/* A field's value and its gradient. */
struct Relief
{
    float value, x, y;
};

/* The soil that has come or gone at each place, which decides the crumbs that
   show there: new soil brings its own and buries the old ones, so that a rising
   pile does not lift a painted sheet. */
struct Turnover
{
    const float* cells;  // Finish of the bed, or null where nothing moves
    int w, h;
    DEVICE float at(float x, float y) const
    {
        if (!cells)
        {
            return 0;
        }
        int i = int(SMALL(w - 1.f, LARGE(0.f, x * 100 + .5f)));
        int j = int(SMALL(h - 1.f, LARGE(0.f, y * 100 + .5f)));
        return cells[(j * w + i) * FINISH_FIELDS + 5];
    }
};

/* Another key for each layer of soil. The first keeps its own. */
DEVICE inline unsigned layerKey(unsigned key, int layer)
{
    return key ^ unsigned(layer) * 83492791u;
}

/* A grain or chunk gives way to another once soil this thick has come or gone:
   each at its own moment. */
DEVICE inline unsigned renewed(unsigned key, float turned, float thickness)
{
    return turned > 0 ? layerKey(
                            key,
                            FLOOR_INT(turned / thickness + random01(key + 41)))
                      : key;
}

/* Smooth noise from -1 to 1, one lattice cell per unit. layers, one for each
   corner of the cell, count the layers of soil that have come or gone there: a
   corner changes smoothly from one to the next. */
DEVICE inline Relief bumps(float x, float y, const float* layers = nullptr)
{
    int i = FLOOR_INT(x), j = FLOOR_INT(y);
    float u = x - i, v = y - j, corner[4];
    for (int k = 0; k < 4; k++)
    {
        unsigned key =
            unsigned(i + k % 2) * 73856093u ^ unsigned(j + k / 2) * 19349663u;
        corner[k] = random01(key);
        if (layers && layers[k] > 0)
        {
            int layer = FLOOR_INT(layers[k]);
            float next = layers[k] - layer;
            next *= next * (3 - 2 * next);
            float now = random01(layerKey(key, layer));
            corner[k] = mixed(now, random01(layerKey(key, layer + 1)), next);
        }
    }
    float a = corner[0], b = corner[1] - a, c = corner[2] - a;
    float d = corner[3] - a - b - c;
    float s = u * u * (3 - 2 * u), t = v * v * (3 - 2 * v);
    return {
        2 * (a + b * s + c * t + d * s * t) - 1,
        12 * u * (1 - u) * (b + d * t),
        12 * v * (1 - v) * (c + d * s)};
}

/* The same turned by a fixed angle, which hides the lattice when octaves are
   added up. The gradient is per metre for a given length in metres. Each corner
   of the lattice follows the soil at its own place. One layer for the point that
   is drawn would show how much soil had moved as contour lines. */
DEVICE inline Relief turnedBumps(
    float x,
    float y,
    float length,
    int turn,
    const Turnover* soil = nullptr)
{
    const float COSINES[4] = {.9553f, .3624f, .7648f, -.5885f};
    const float SINES[4] = {.2955f, .9320f, -.6442f, .8085f};
    float c = COSINES[turn & 3], s = SINES[turn & 3], scale = 1 / length;
    float across = 17.3f * turn, along = -9.1f * turn;
    float u = (c * x + s * y) * scale + across;
    float v = (c * y - s * x) * scale + along;
    float layers[4] = {0, 0, 0, 0};
    bool moves = soil && soil->cells;
    for (int k = 0; moves && k < 4; k++)
    {
        float east = (FLOOR_INT(u) + k % 2 - across) * length;
        float north = (FLOOR_INT(v) + k / 2 - along) * length;
        layers[k] = soil->at(c * east - s * north, s * east + c * north) /
                    LARGE(.7f * length, .020f);
    }
    Relief r = bumps(u, v, moves ? layers : nullptr);
    return {r.value, (c * r.x - s * r.y) * scale, (s * r.x + c * r.y) * scale};
}

/* --- Soil --- */

/* How a point is looked at: the size of a pixel there (m), the level part of
   the unit vector to the viewer and the slope of the ground. What stands up
   shows its near side only, and that side is the dark one under light from
   above. */
struct Sight
{
    float pixel, x, y, slopeX, slopeY;
    float calm;   // 1 on level ground and plain faces, 0 where it is bent
    float rough;  // how thick lumps lie in loose soil here, 0 to 1
    DEVICE float side(float nx, float ny) const
    {
        return clamp01(1.7f * (nx * x + ny * y));
    }
};

/* The share of a pattern of this length that pixels this size still show. */
DEVICE inline float resolved(float length, float pixel)
{
    return clamp01(1.7f - 1.8f * pixel / length);
}

/* Crumbs of about one size, a share of the places for them filled. They are
   small angular bodies seen from where the viewer stands, not a pattern in the
   plane of the ground, which would look flat and drawn out from low down.
   Slopes and shade are mixed into those of the ground, by strength. */
DEVICE inline void grains(
    float x,
    float y,
    float size,
    float filled,
    float strength,
    int turn,
    const Sight& sight,
    const Turnover& soil,
    Relief& ground)
{
    const float SUNK = .25f;   // height of their middle over the ground, radii
    const float ROUND = .45f;  // 0 has flat faces, 1 the shade of a ball
    float u = x / size + 11.3f * turn, v = y / size - 27.7f * turn;
    int i = FLOOR_INT(u), j = FLOOR_INT(v);
    // To the viewer, never so low that crumbs of cells further off would show.
    float up = sqrtf(LARGE(.12f, 1 - sight.x * sight.x - sight.y * sight.y));
    float unit = 1 / sqrtf(up * up + sight.x * sight.x + sight.y * sight.y);
    float ex = unit * sight.x, ey = unit * sight.y, ez = unit * up;
    float lean =
        1 /
        sqrtf(1 + sight.slopeX * sight.slopeX + sight.slopeY * sight.slopeY);
    float front = 0, nx = 0, ny = 0, nz = 0, foot = 0, tone = 0;
    for (int k = 0; k < 9; k++)
    {
        int column = i + k % 3 - 1, row = j + k / 3 - 1;
        unsigned key = unsigned(column) * 73856093u ^ unsigned(row) * 19349663u;
        float turned = soil.at(
            (column + .5f - 11.3f * turn) * size,
            (row + .5f + 27.7f * turn) * size);
        key = renewed(key, turned, LARGE(1.5f * size, .012f));
        if (random01(key) > filled)
        {
            continue;
        }
        float radius = .25f + .20f * random01(key + 3) * random01(key + 5);
        // From its middle to the point of the ground that is drawn.
        float dx = u - column - .15f - .7f * random01(key + 1);
        float dy = v - row - .15f - .7f * random01(key + 2);
        float dz = sight.slopeX * dx + sight.slopeY * dy;
        float rise = SUNK * radius * lean;
        dx += rise * sight.slopeX;
        dy += rise * sight.slopeY;
        dz -= rise;
        float depth = dx * ex + dy * ey + dz * ez;
        dx -= depth * ex;
        dy -= depth * ey;
        dz -= depth * ez;
        float inside = radius * radius - dx * dx - dy * dy - dz * dz;
        // It keeps the light from the ground at its foot.
        float away = sqrtf(radius * radius - inside) / radius - 1;
        float below = (dx * ex + dy * ey) / radius;
        float shade = clamp01(1 - away / .6f) * clamp01(.6f + below);
        if (inside <= 0)
        {
            foot = LARGE(foot, shade);
            continue;
        }
        // Six faces, two and two apart, cut it out of a ball.
        float near = sqrtf(inside), far = -near, fx = 0, fy = 0, fz = 0;
        float angle = 6.28f * random01(key + 4), c = cosf(angle),
              n = sinf(angle);
        float tip = .9f * random01(key + 6) - .45f;
        const float FACES[3][3] = {
            {                                       c,        n,                            tip},
            {                                      -n,        c, .9f * random01(key + 7) - .45f},
            {.9f * random01(key + 8) - .45f - tip * c, -tip * n,                              1}
        };
        for (int face = 0; face < 6; face++)
        {
            const float* f = FACES[face / 2];
            float sign = face % 2 ? -1.f : 1.f;
            float wide = 1 / sqrtf(f[0] * f[0] + f[1] * f[1] + f[2] * f[2]);
            float off = radius * (.45f + .45f * random01(key + 9 + face));
            float facing = sign * wide * (f[0] * ex + f[1] * ey + f[2] * ez);
            float left =
                off - sign * wide * (f[0] * dx + f[1] * dy + f[2] * dz);
            if (ABS(facing) < 1e-3f)
            {
                near = left < 0 ? far - 1 : near;
            }
            else if (facing < 0)
            {
                far = LARGE(far, left / facing);
            }
            else if (left / facing < near)
            {
                near = left / facing;
                fx = sign * wide * f[0];
                fy = sign * wide * f[1];
                fz = sign * wide * f[2];
            }
        }
        if (near <= far)
        {
            foot = LARGE(foot, shade);
        }
        else if (near - depth > front)
        {
            front = near - depth;
            tone = .16f * random01(key + 15) - .08f;
            nx = fx + ROUND * ((dx + near * ex) / radius - fx);
            ny = fy + ROUND * ((dy + near * ey) / radius - fy);
            nz = fz + ROUND * ((dz + near * ez) / radius - fz);
        }
    }
    if (front <= 0)
    {
        ground.value -= .34f * strength * foot;
        return;
    }
    float flat = 1 / LARGE(.45f, nz);
    ground.x =
        mixed(ground.x, .4f * ground.x - nx * flat - sight.slopeX, strength);
    ground.y =
        mixed(ground.y, .4f * ground.y - ny * flat - sight.slopeY, strength);
    ground.value =
        mixed(ground.value, .05f + tone - .50f * clamp01(.60f - nz), strength);
}

/* Broken ground: flat angular pieces of about one size, each leaning its own
   way and standing a little higher or lower than the next. Slopes for a lean of
   1, and in value from -1, in the shade at the foot of a higher piece, to +1
   on the lip above a lower one. */
DEVICE inline Relief pieces(
    float x,
    float y,
    float size,
    int turn,
    const Sight& sight,
    const Turnover& soil)
{
    float u = x / size - 7.3f * turn, v = y / size + 23.1f * turn;
    int i = FLOOR_INT(u), j = FLOOR_INT(v);
    float first = 9, second = 9, ax = 0, ay = 0, bx = 0, by = 0;
    unsigned own = 0, other = 0;
    for (int k = 0; k < 9; k++)
    {
        int column = i + k % 3 - 1, row = j + k / 3 - 1;
        unsigned key = unsigned(column) * 73856093u ^ unsigned(row) * 19349663u;
        float turned = soil.at(
            (column + .5f + 7.3f * turn) * size,
            (row + .5f - 23.1f * turn) * size);
        key = renewed(key, turned, .3f * size);
        float dx = column + random01(key + 21) - u;
        float dy = row + random01(key + 22) - v;
        float squared = dx * dx + dy * dy;
        if (squared < first)
        {
            second = first;
            other = own;
            bx = ax;
            by = ay;
            first = squared;
            own = key;
            ax = dx;
            ay = dy;
        }
        else if (squared < second)
        {
            second = squared;
            other = key;
            bx = dx;
            by = dy;
        }
    }
    float nx = bx - ax, ny = by - ay;
    float apart = sqrtf(nx * nx + ny * ny) + 1e-6f;
    float edge = (second - first) / (2 * apart);  // to the border between them
    float step = random01(other + 23) - random01(own + 23);
    float near = clamp01(1 - edge / (step > 0 ? .20f : .10f));
    float bank = 2.2f * step * near / apart;
    float seen = .15f + .85f * sight.side(-nx / apart, -ny / apart);
    return {
        step > 0 ? -near * SMALL(1.f, 1.8f * step) * seen : -.5f * near * step,
        2 * random01(own + 24) - 1 + bank * nx,
        2 * random01(own + 25) - 1 + bank * ny};
}

/* Lumps of about one size with steep sides and rounded tops: their slopes, and
   in value how much darker the sides that face the viewer are (-) and how much
   lighter the backs. */
DEVICE inline Relief lumps(
    float x,
    float y,
    float size,
    int turn,
    const Sight& sight,
    const Turnover& soil)
{
    Relief r = turnedBumps(x, y, size, turn, &soil);
    float side = size / (1 + 7 * r.value * r.value);
    float across = side * r.x, along = side * r.y;
    float back = across * sight.x + along * sight.y;
    return {back * (back < 0 ? 1.6f : .7f), across, along};
}

/* Where loose soil lies in rough lumps (1) and where its fines have settled
   flat (0), in patches of 10 to 25 cm: mostly rough on heaps and banks, mostly
   settled on level ground such as the floor of a trench. Seen from afar this
   is what tells worked soil from a grey sheet: rough patches are dark and full
   of contrast, settled ones pale and plain. */
DEVICE inline float
    roughness(float x, float y, float uneven, const Turnover& soil)
{
    float patch = turnedBumps(x, y, .21f, 2, &soil).value +
                  .7f * turnedBumps(x, y, .085f, 3, &soil).value;
    return ramp(-.45f, .60f, patch + mixed(-.55f, .35f, uneven));
}

/* Detail finer than the 1 cm bed: its slopes, and in value how much lighter
   (+) or darker (-) a point is for standing out of its surroundings.

   Each table has one entry for ground as it lay and one for soil that was just
   dug, pushed or dumped: a matte powder full of crumbs of 2 to 6 mm, with few
   pieces larger than a centimetre. */
DEVICE inline Relief crumbs(
    float x,
    float y,
    float state,
    const Sight& sight,
    const Turnover& soil)
{
    float pixel = sight.pixel;
    float loose = clamp01(state), pressed = clamp01(-state);
    float keep = 1 - pressed;
    Relief sum{0, 0, 0};
    // The unevenness every surface keeps, faintest where it is pressed.
    const float LENGTH[4] = {.083f, .031f, .0105f, .0042f};
    const float STEEP[4] = {.17f, .13f, .11f, .12f};
    const float SOFT[4] = {.18f, .24f, .20f, .30f};
    for (int k = 0; k < 4; k++)
    {
        float seen = resolved(LENGTH[k], pixel);
        if (seen <= 0)
        {
            break;
        }
        float slope =
            seen * mixed(STEEP[k], SOFT[k], loose) * (1 - .7f * pressed);
        Relief r = turnedBumps(x, y, LENGTH[k], k, &soil);
        sum.x += slope * LENGTH[k] * r.x;
        sum.y += slope * LENGTH[k] * r.y;
        sum.value += (k < 2 ? .25f : .45f) * slope * r.value;
    }
    // Lumps, thick in one place and trodden or blown smooth in the next.
    const float LUMP[5] = {.045f, .021f, .0095f, .0050f, .0028f};
    const float RAISED[5] = {.10f, .19f, .22f, .15f, .08f};
    const float BROKEN[5] = {.11f, .15f, .12f, .10f, .10f};
    float rough = turnedBumps(x, y, .23f, 2, &soil).value;
    float lumpy = mixed(.30f, 1.6f, sight.rough);
    rough = keep * mixed(.25f + .75f * ramp(-.4f, .4f, rough), lumpy, loose);
    for (int k = 0; k < 5; k++)
    {
        float seen = rough * mixed(RAISED[k], BROKEN[k], loose) *
                     resolved(.7f * LUMP[k], pixel);
        if (seen <= 0)
        {
            continue;
        }
        Relief r = lumps(x, y, LUMP[k], k + 1, sight, soil);
        sum.x += .5f * seen * r.x;
        sum.y += .5f * seen * r.y;
        sum.value += seen * r.value;
    }
    // Crumbs and gaps gather along rims and at the foot of a slope. Elsewhere
    // fines half bury them, and from afar only the fines are seen.
    float settled = 1 - .75f * sight.calm * ramp(.0013f, .0024f, pixel);
    // Loose soil has gaps where grains fell away from each other.
    float open = loose * resolved(.0050f, pixel) * settled;
    if (open > 0)
    {
        float gap = turnedBumps(x, y, .0072f, 2, &soil).value +
                    .8f * turnedBumps(x, y, .0034f, 3, &soil).value;
        sum.value -= .34f * open * ramp(.35f, 1.0f, gap);
    }
    // Crumbs, from the finest, and a few chunks lie loose on top.
    float ragged = turnedBumps(x, y, .013f, 1, &soil).value;
    const float CRUMB[6] = {.0600f, .0260f, .0120f, .0070f, .0045f, .0029f};
    const float STREWN[6] = {.02f, .04f, .08f, .16f, .25f, .25f};
    const float POURED[6] = {.002f, .025f, .16f, .55f, .90f, 1.f};
    for (int k = 5; k >= 0; k--)
    {
        float seen = keep * resolved(.32f * CRUMB[k], pixel) * settled;
        if (seen <= 0)
        {
            continue;
        }
        // Where some have rolled to, others have too.
        float gather = turnedBumps(x, y, 5.3f * CRUMB[k], k, &soil).value;
        float filled = mixed(STREWN[k], POURED[k], loose) *
                       (1 + mixed(.6f, .3f, loose) * gather);
        float bent = .0008f * ragged;
        grains(x + bent, y - bent, CRUMB[k], filled, seen, k, sight, soil, sum);
    }
    return sum;
}

/* An old crust breaks into flat plates a few millimetres apart in height. */
DEVICE inline Relief
    plates(float x, float y, const Sight& sight, const Turnover& soil)
{
    Relief sum{0, 0, 0};
    const float PLATE[2] = {.21f, .085f};
    Relief ragged = turnedBumps(x, y, .038f, 1),
           fine = turnedBumps(x, y, .012f, 2);
    for (int k = 0; k < 2; k++)
    {
        float seen = resolved(.13f * PLATE[k], sight.pixel);
        if (seen <= 0)
        {
            break;
        }
        float where = ramp(
            -.25f,
            .30f,
            turnedBumps(x, y, 1.9f * PLATE[k], 3 - k).value +
                .5f * turnedBumps(x, y, .5f, k).value);
        if (where <= 0)
        {
            continue;
        }
        float bent = .011f * ragged.value + .0035f * fine.value;
        // Narrower edges than fresh pieces have.
        Relief r = pieces(x + bent, y - bent, PLATE[k], k + 4, sight, soil);
        float drop = r.value < 0 ? -r.value * r.value * r.value * r.value
                                 : r.value * r.value;
        sum.x += seen * where * .035f * r.x;
        sum.y += seen * where * .035f * r.y;
        sum.value += seen * where * (drop < 0 ? .5f : .3f) * drop;
    }
    return sum;
}

/* A row of raised ribs every pitch, thick: how far down between them a point
   lies (0 on a rib, 1 on the floor) and the slope of the ribs' walls. */
DEVICE inline float
    ribs(float at, float pitch, float thick, float wall, float& slope)
{
    float from = at - pitch * FLOOR_INT(at / pitch + .5f);
    float t = clamp01((ABS(from) - .5f * thick) / wall);
    slope = (from > 0 ? -6.f : 6.f) * t * (1 - t) / wall;
    return t * t * (3 - 2 * t);
}

/* What a boot leaves: the floor its lugs pressed flat, with ribs of soil between
   them. Crews wear soles with bars, soles with blocks and smooth covers. */
DEVICE inline Relief
    sole(const Finish& f, float along, float across, float pixel)
{
    const float RIB_M = .0075f, WALL_M = .0045f, PITCH_M = .034f,
                HEIGHT_M = .008f;
    unsigned key = unsigned(FLOOR_INT(f.along * 1000)) * 73856093u ^
                   unsigned(FLOOR_INT(f.across * 1000)) * 19349663u;
    float kind = random01(key);
    float seen = resolved(.5f * PITCH_M, pixel) * ABS(f.print);
    if (kind < .3f || seen <= 0)
    {
        return {0, 0, 0};
    }
    bool bars = kind < .7f;
    float lean = bars ? (across > 0 ? .75f : -.75f) : 0, a, b;
    float down = ribs(along + lean * across, PITCH_M, RIB_M, WALL_M, a);
    float row = bars ? ribs(across, .2f, RIB_M, WALL_M, b)
                     : ribs(across + .018f, .036f, RIB_M, WALL_M, b);
    float height = HEIGHT_M * seen;
    if (down < row)
    {
        return {seen * down, a * height, a * height * lean};
    }
    return {seen * row, 0, b * height};
}

/* The tread of a print: how dark it is for lying low, 0 to 1, and its slopes. */
DEVICE inline Relief tread(const Finish& f, V p, const Look& look, float pixel)
{
    float c = cosf(f.heading), s = sinf(f.heading);
    float along = c * float(p.x) + s * float(p.y) + f.along;
    float across = c * float(p.y) - s * float(p.x) + f.across;
    if (f.print < 0)
    {
        Relief r = sole(f, along, across, pixel);
        return {r.value, c * r.x - s * r.y, s * r.x + c * r.y};
    }
    // The cleat's groove, and the joint between shoes as a thin rib.
    const float WALL_M = .0045f, DEPTH_M = .0055f;
    float pitch = float(look.cleatPitch), groove = float(look.cleatLength);
    float seen = resolved(pitch, pixel) * f.print;
    float at = along - pitch * FLOOR_INT(along / pitch) - .5f * pitch;
    float inside = .5f * groove - ABS(at);
    float t = clamp01((inside + WALL_M) / (2 * WALL_M));
    // The plates press everything pale and smooth. Only the walls of the groove
    // are dark, the one the shoe pushes against more than the other.
    float wall = 4 * t * (1 - t);
    float down = .16f * t + (at > 0 ? .95f : .40f) * wall * wall;
    float steep = seen * DEPTH_M * 1.5f * wall / (2 * WALL_M);
    float rise = at > 0 ? steep : -steep;
    // The joint between two shoes leaves a thin ridge half way between.
    float joint = (.5f * pitch - ABS(at)) / .0035f;
    if (joint < 1)
    {
        down += .45f * (1 - joint);
        rise += (at > 0 ? .45f : -.45f) * seen;
    }
    return {seen * down, c * rise, s * rise};
}

#define SOIL_REFLECTS .35  // share of the light, as in the broadcast's crust

DEVICE inline V soilColor() { return {.286, .284, .254}; }

/* Pale where it is pressed smooth, darker where fresh crumbs shade each other
   or damp soil came up. */
DEVICE inline float soilTone(float state)
{
    return state < 0 ? 1 - .20f * state : 1 - .14f * state;
}

struct Surface
{
    V normal, albedo;
};

/* A per-cell map between cell centres. */
template<typename T>
DEVICE inline float between(const T* map, const Look& look, V p, int step = 1)
{
    float gx = SMALL(look.w - 1.001f, LARGE(0.f, float(p.x) * 100));
    float gy = SMALL(look.h - 1.001f, LARGE(0.f, float(p.y) * 100));
    int i = int(gx), j = int(gy), k = j * look.w + i;
    float u = gx - i, v = gy - j;
    return (1 - v) * ((1 - u) * float(map[k * step]) +
                      u * float(map[(k + 1) * step])) +
           v * ((1 - u) * float(map[(k + look.w) * step]) +
                u * float(map[(k + look.w + 1) * step]));
}

/* How steep the bed itself is between cell corners. */
DEVICE inline void bedSlope(const Look& look, V p, float& x, float& y)
{
    const double HALF = .01;
    x = 50 * (between(look.bed, look, p + V{HALF, 0, 0}) -
              between(look.bed, look, p + V{-HALF, 0, 0}));
    y = 50 * (between(look.bed, look, p + V{0, HALF, 0}) -
              between(look.bed, look, p + V{0, -HALF, 0}));
}

/* Ground as it is drawn at a point: where the bed is looked up, its slopes
   there, how far the ground around stands above it (m), how much of a wall it
   is part of and how far from level it lies, both 0 to 1. */
struct Broken
{
    V at;
    float slopeX, slopeY, hollow, wall, uneven;
};

/* The bed is one height per centimetre, and slides leave every edge as a smooth
   ramp. A cut edge breaks along lumps a few centimetres across. So the bed is
   looked up a little aside, by smooth noise that belongs to the soil: edges and
   walls turn ragged, and level ground stays as it is. Heaps of loose soil,
   which are no steeper than it rests, keep most of their smooth shape. */
DEVICE inline Broken
    brokenGround(const Look& look, V p, float pixel, const Turnover& soil)
{
    const float LENGTH[2] = {.062f, .023f};
    const float ASIDE[2] = {.0130f, .0042f};
    const double HALF = .005, WIDE = .028;
    const V AROUND[4] = {
        { WIDE,     0, 0},
        {-WIDE,     0, 0},
        {    0,  WIDE, 0},
        {    0, -WIDE, 0}
    };
    float here = between(look.bed, look, p), drop[2] = {0, 0};
    for (int k = 0; k < 4; k++)
    {
        float there = between(look.bed, look, p + AROUND[k]);
        drop[k / 2] = LARGE(drop[k / 2], ABS(there - here));
    }
    float rise = sqrtf(drop[0] * drop[0] + drop[1] * drop[1]) / float(WIDE);
    // Loose soil rests at 0.63 on average.
    float wall = ramp(.74f, 1.08f, rise);
    float x = float(p.x), y = float(p.y);
    V at = p;
    float xx = 1, xy = 0, yx = 0, yy = 1;  // how the place moves with x and y
    for (int k = 0; k < 2; k++)
    {
        float aside = ASIDE[k] * resolved(LENGTH[k], pixel);
        aside *= mixed(.35f, 1, wall);
        if (aside <= 0)
        {
            break;
        }
        Relief east = turnedBumps(x, y, LENGTH[k], k, &soil);
        Relief north = turnedBumps(x, y, LENGTH[k], k + 2, &soil);
        at.x += aside * east.value;
        at.y += aside * north.value;
        xx += aside * east.x;
        xy += aside * east.y;
        yx += aside * north.x;
        yy += aside * north.y;
    }
    float slopeX = 100 * (between(look.bed, look, at + V{HALF, 0, 0}) -
                          between(look.bed, look, at + V{-HALF, 0, 0}));
    float slopeY = 100 * (between(look.bed, look, at + V{0, HALF, 0}) -
                          between(look.bed, look, at + V{0, -HALF, 0}));
    float around = 0;
    for (int k = 0; k < 4; k++)
    {
        around += .25f * between(look.bed, look, at + AROUND[k]);
    }
    // Overhangs and cracks aside, soil stands no steeper than this.
    float east = xx * slopeX + yx * slopeY, north = xy * slopeX + yy * slopeY;
    float steep = sqrtf(east * east + north * north);
    float most = steep > 1.6f ? 1.6f / steep : 1;
    return {
        at,
        most * east,
        most * north,
        around - between(look.bed, look, at),
        wall,
        ramp(.10f, .42f, rise)};
}

DEVICE inline int nearestCell(const Look& look, V p)
{
    int i = int(SMALL(look.w - 1., LARGE(0., FLOOR_INT(p.x * 100 + .5))));
    int j = int(SMALL(look.h - 1., LARGE(0., FLOOR_INT(p.y * 100 + .5))));
    return j * look.w + i;
}

/* Soil at p, and the share of the sky it sees. */
DEVICE inline Surface
    soilSurface(const Look& look, V p, V ray, float pixel, double& sky)
{
    float x = float(p.x), y = float(p.y);
    Turnover soil{look.finish, look.w, look.h};
    Broken ground = brokenGround(look, p, pixel, soil);
    float slopeX = ground.slopeX, slopeY = ground.slopeY;
    float state = between(look.finish, look, ground.at, FINISH_FIELDS);
    const float* cell = look.finish + FINISH_FIELDS * nearestCell(look, p);
    // The pale sides of a hollow light each other.
    sky = between(look.sky, look, ground.at);
    sky /= 1 - SOIL_REFLECTS * (1 - sky);
    // Creases below an edge are darker than their cell, and lips paler.
    float crease = SMALL(1.f, LARGE(-1.f, ground.hollow / .012f));
    sky *=
        1 - (crease > 0 ? .34f : .20f) * mixed(.45f, 1, ground.wall) * crease;
    float bend = ABS(ground.hollow) / .010f;
    float steep = sqrtf(slopeX * slopeX + slopeY * slopeY);
    // What a wall loses beyond the ceiling's light: it is rough and its foot is
    // in the shade. 23% on air.
    sky *= 1 - .20f * ground.wall * ramp(.35f, 1.1f, steep);
    float calm = 1 - clamp01(1.2f * bend - .25f);
    float acrossX, acrossY;
    bedSlope(look, p, acrossX, acrossY);
    float rough = roughness(x, y, ground.uneven, soil);
    Sight sight{
        pixel,
        -float(ray.x),
        -float(ray.y),
        acrossX,
        acrossY,
        calm,
        rough};
    float steepX = ABS(acrossX), steepY = ABS(acrossY);
    bool face = LARGE(steepX, steepY) > 1.2f;
    V normal{-slopeX, -slopeY, 1};
    float shade = 1;
    if (face)
    {
        // Seen from above a steep face is narrow: its crumbs would be drawn out
        // into streaks. They lie on the upright plane it faces most instead.
        bool east = steepX > steepY;
        V level = east ? V{0, 1, 0} : V{1, 0, 0};
        float along = east ? y : x, up = float(p.z);
        sight.x = -float(ray.dot(level));
        sight.y = -float(ray.z);
        sight.slopeX = sight.slopeY = 0;
        Turnover still{nullptr, 0, 0};
        Relief detail = crumbs(along, up, state, sight, still);
        normal = normal.unit();
        normal = normal + level * (-detail.x) + V{0, 0, 1} * (-detail.y);
        shade += detail.value;
    }
    else
    {
        Relief detail = crumbs(x, y, state, sight, soil);
        Relief crust = plates(x, y, sight, soil);
        float old = clamp01(1 - 2 * ABS(state));
        normal.x -= detail.x + old * crust.x;
        normal.y -= detail.y + old * crust.y;
        shade += detail.value + old * crust.value;
    }
    // Along a rim, and where soil was heaped up, it lies in broken lumps.
    float broken = ramp(.0010f, .0070f, -ground.hollow) *
                   (1 - clamp01(-state)) * mixed(.3f, 1, ground.wall);
    if (broken > 0)
    {
        const float LUMP[2] = {.036f, .017f};
        for (int k = 0; k < 2; k++)
        {
            float seen = broken * resolved(.5f * LUMP[k], pixel);
            if (seen <= 0)
            {
                break;
            }
            Relief r = lumps(x, y, LUMP[k], k + 2, sight, soil);
            normal.x -= .45f * seen * r.x;
            normal.y -= .45f * seen * r.y;
            shade += .38f * seen * SMALL(.35f, LARGE(-.55f, r.value));
        }
    }
    if (cell[4] != 0)
    {
        Finish print{cell[0], cell[1], cell[2], cell[3], cell[4], cell[5]};
        // Fade over the print's edge instead of stopping at a cell.
        float strength = between(look.finish + 4, look, p, FINISH_FIELDS);
        print.print = strength * cell[4] > 0 ? strength : 0;
        Relief mark = tread(print, p, look, pixel);
        normal.x -= mark.x;
        normal.y -= mark.y;
        shade *= 1 - (print.print < 0 ? .10f : .48f) * mark.value;
        if (print.print < 0)
        {
            // The wall around a sole, narrower than the bed's cells.
            float edge = clamp01(strength / cell[4]);
            float deep = SMALL(1.f, 2 * ABS(cell[4]));  // not yet buried
            shade *= 1 - 1.1f * deep * edge * (1 - edge);
            float back = mark.x * sight.x + mark.y * sight.y;
            shade *= 1 + .55f * SMALL(.45f, LARGE(-.9f, back));
        }
    }
    normal = normal.unit();
    // Lumps shade each other, so rough patches are darker as a whole.
    float loose = clamp01(state);
    float patch = 1 + loose * mixed(.09f, -.09f, sight.rough);
    float tone = soilTone(state) * between(look.tint, look, p) * patch *
                 (1 + .04f * turnedBumps(x, y, .47f, 3, &soil).value +
                  .03f * turnedBumps(x, y, .23f, 2, &soil).value +
                  .03f * turnedBumps(x, y, .09f, 1, &soil).value);
    // Drier and damper patches differ a little in hue too.
    float warm = .022f * turnedBumps(x, y, .61f, 1, &soil).value;
    V color = soilColor() * (tone * LARGE(.35f, shade));
    return {
        normal,
        {color.x * (1 + warm), color.y, color.z * (1 - warm)}
    };
}

/* Soil riding in the hopper or falling off it, as broken as fresh soil on the
   bed. The belt carries the crumbs of the load along; those of falling soil
   stay in place, so that they flicker while it pours and rest when it does. */
DEVICE inline Surface
    looseSurface(const Look& look, V p, V normal, V ray, float pixel)
{
    V rel = p + look.loadOrigin * (-1);
    V place{rel.dot(look.loadX), rel.dot(look.loadY), rel.dot(look.loadZ)};
    bool carried = place.x > -.05 && place.x < .75 && ABS(place.y) < .25 &&
                   place.z > 0 && place.z < .5;
    V axes[3] = {look.loadX, look.loadY, look.loadZ};
    place.x += look.loadTravel;
    if (!carried)
    {
        axes[0] = V{1, 0, 0};
        axes[1] = V{0, 1, 0};
        axes[2] = V{0, 0, 1};
        place = p;
    }
    // Crumbs are drawn on the plane that the surface faces most.
    double x = ABS(normal.dot(axes[0])), y = ABS(normal.dot(axes[1]));
    double z = ABS(normal.dot(axes[2]));
    int face = z >= x && z >= y ? 2 : x >= y ? 0 : 1;
    V u = axes[face == 0], v = axes[face == 2 ? 1 : 2];
    float along = float(face == 0 ? place.y : place.x);
    float up = float(face == 2 ? place.y : place.z);
    Relief detail = crumbs(
        along,
        up,
        1,
        {pixel, -float(ray.dot(u)), -float(ray.dot(v)), 0, 0, 0, .5f},
        {nullptr, 0, 0});
    normal = (normal + u * (-detail.x) + v * (-detail.y)).unit();
    float shade = LARGE(.35f, 1 + detail.value);
    return {normal, soilColor() * (soilTone(1) * shade)};
}

/* --- Rocks and fixtures --- */

/* Bumps on a solid: noise on the three planes through p, each weighed by how
   far the surface faces it, so that nothing stretches or jumps at an edge. */
DEVICE inline Relief faceBumps(V p, V n, float length, int turn, V& tilt)
{
    float x = float(n.x * n.x), y = float(n.y * n.y), z = float(n.z * n.z);
    x *= x;
    y *= y;
    z *= z;
    float total = 1 / (x + y + z);
    Relief top = turnedBumps(float(p.x), float(p.y), length, turn);
    Relief side = turnedBumps(float(p.y) + 3.1f, float(p.z), length, turn);
    Relief front = turnedBumps(float(p.x) - 5.7f, float(p.z), length, turn);
    x *= total;
    y *= total;
    z *= total;
    V bend{
        z * top.x + y * front.x,
        z * top.y + x * side.x,
        x * side.y + y * front.y};
    bend = bend + n * (-bend.dot(n));
    tilt = tilt + bend * (-length);
    return {z * top.value + x * side.value + y * front.value, 0, 0};
}

DEVICE inline float dustNoise(V p, float length)
{
    float x = float(p.x) / length, y = float(p.y) / length;
    float z = float(p.z) / length;
    return .5f * bumps(x + .31f * z, y - .67f * z).value +
           .5f * bumps(y * 1.7f + .8f * z, x * 1.7f + z).value;
}

/* A broken stone under a coat of regolith: pale dust on its ledges and foot,
   the stone's own colour on steep faces. */
DEVICE inline Surface
    stoneSurface(V p, V normal, V pigment, float clearance, float pixel)
{
    V tilt{0, 0, 0};
    float tone = 1;
    const float LENGTH[4] = {.055f, .021f, .008f, .0032f};
    const float SLOPE[4] = {.10f, .12f, .12f, .10f};
    for (int k = 0; k < 4; k++)
    {
        float seen = resolved(LENGTH[k], pixel);
        if (seen <= 0)
        {
            break;
        }
        V bend{0, 0, 0};
        Relief r = faceBumps(p, normal, LENGTH[k], k, bend);
        tilt = tilt + bend * (seen * SLOPE[k]);
        tone += .055f * seen * r.value;
    }
    // Stained patches and the odd pit.
    tone += .10f * dustNoise(p, .09f);
    tone -=
        .30f * ramp(.62f, .8f, dustNoise(p, .012f)) * resolved(.012f, pixel);
    float ledge = ramp(.25f, .85f, float(normal.z) + .25f * dustNoise(p, .05f));
    float foot = clamp01(1 - clearance / .05f);
    float dust = clamp01(.75f * ledge + .6f * foot);
    V coat = soilColor() * 1.04;
    V albedo = pigment * (1 - dust) + coat * dust;
    return {(normal + tilt).unit(), albedo * tone};
}

/* Walls, pipes and truss: painted grey, dusty wherever dust can lie. */
DEVICE inline Surface fixtureSurface(V p, V normal, float pixel)
{
    if (p.z > 2.65)
    {
        return {
            normal,
            {.62, .64, .62}
        };
    }
    V paint{.315, .325, .325};
    float low = 1 - ramp(.05f, .55f, float(p.z));
    float cling = .45f * dustNoise(p, .31f) + .3f * dustNoise(p, .06f);
    float dust = clamp01(
        (.15f + .55f * low) * (.55f + cling) +
        .65f * ramp(.2f, .9f, float(normal.z)) * (.6f + cling));
    float speck = .03f * dustNoise(p, .006f) * resolved(.006f, pixel);
    return {
        normal,
        (paint * (1 - dust) + soilColor() * (1.02 * dust)) * (1 + speck)};
}

DEVICE inline V polePaint(double z)
{
    return (z > .91 || (z > .69 && z < .81)) ? V{.82, .83, .78}
                                             : V{.65, .02, .026};
}

/* The robot without its CAD (ids 8 to 14 of sensors/observer.py). */
DEVICE inline V standInPaint(int id)
{
    const V PAINT[7] = {
        {.042,  .05,  .06},
        { .50,  .50,  .48},
        {  .9, .265, .026},
        { .85, .023,  .01},
        {.065,  .18,  .25},
        { .14,  .16,  .18},
        {.248, .226,  .19}
    };
    return PAINT[id - 8];
}

/* The robot's lower parts pick up dust from the bed. */
DEVICE inline V dusted(V paint, V p, V normal, float clearance)
{
    float low = clamp01(1 - clearance / .28f);
    float dust = .62f * low * (.75f + .5f * dustNoise(p, .05f)) +
                 .22f * clamp01(float(normal.z)) * (1 - low);
    return paint * (1 - dust) + soilColor() * dust;
}

/* --- Light --- */

/* Light from the evenly lit ceiling on a face whose normal rises nz, with
   what the pale bed throws back up. */
DEVICE inline double skyLight(double nz)
{
    double above = nz > 0 ? .42 + .58 * nz : .42 * (1 + nz);
    return above + .10 * (1 - nz);
}

DEVICE inline double lampLight(const Look& look, V p, V normal, int k)
{
    V l = look.lamps[k] + p * (-1);
    double squared = l.dot(l);
    double cosine = normal.dot(l) / ROOT(squared);
    return cosine > 0 ? look.lampPower * cosine / (1 + .035 * squared) : 0;
}

/* What the camera sees of colour at p through the robot's clear sheets. Dust on
   them scatters the light and hides more at a slant; they mirror the ceiling. */
DEVICE inline V throughSheets(const Look& look, V p, V color)
{
    if (!look.numSheets)
    {
        return color;
    }
    V axes[3] = {look.loadX, look.loadY, look.loadZ};
    V from = look.eye + look.loadOrigin * (-1), way = p + look.eye * (-1);
    V o{from.dot(axes[0]), from.dot(axes[1]), from.dot(axes[2])};
    V d{way.dot(axes[0]), way.dot(axes[1]), way.dot(axes[2])};
    double length = ROOT(d.dot(d));
    V middle = look.sheetsMiddle + o * (-1);
    double nearest = SMALL(1., LARGE(0., middle.dot(d) / (length * length)));
    V aside = middle + d * (-nearest);
    if (aside.dot(aside) > look.sheetsReach * look.sheetsReach)
    {
        return color;
    }
    for (int k = 0; k < look.numSheets; k++)
    {
        const Sheet& sheet = look.sheets[k];
        V h = d.cross(sheet.v), s = o + sheet.corner * (-1);
        double det = sheet.u.dot(h);
        if (ABS(det) < 1e-12)
        {
            continue;
        }
        double u = s.dot(h) / det;
        V q = s.cross(sheet.u);
        double v = d.dot(q) / det, t = sheet.v.dot(q) / det;
        // Two triangles share a diagonal: only one takes it.
        if (u < 0 || v < 0 || u + v >= 1 || t <= 0 ||
            t * length > length - .001)
        {
            continue;
        }
        V n = sheet.u.cross(sheet.v).unit();
        double facing = ABS(n.dot(d)) / length;
        V at = o + d * t;
        float across = float(at.y + 1.3 * at.x), up = float(at.z - .36 * at.x);
        float film = 1 + .30f * bumps(across / .013f, up / .16f).value +
                     .22f * bumps(across / .055f + 7, up / .07f).value;
        double clear = 1 - clamp01(float(sheet.haze.x) * film);
        double hidden = 1 - pow(clear, 1 / LARGE(.25, facing));
        double rise = n.x * axes[0].z + n.y * axes[1].z + n.z * axes[2].z;
        V world = axes[0] * n.x + axes[1] * n.y + axes[2] * n.z;
        V place = look.eye + way * t;
        double light = .5 * look.skyPower * (skyLight(rise) + skyLight(-rise));
        for (int j = 0; j < LAMPS; j++)
        {
            light += .5 * (lampLight(look, place, world, j) +
                           lampLight(look, place, world * (-1), j));
        }
        color = color * (1 - hidden) + soilColor() * (light * hidden);
        // The mirrored ray meets the lit ceiling, or the ground.
        double mirrored = way.z / length;
        mirrored -= 2 * rise * n.dot(d) / length;
        double glance = 1 - facing;
        double share = .06 + .75 * glance * glance * glance * glance * glance;
        V seen = mirrored > 0 ? V{1, 1, 1} * look.skyPower
                              : soilColor() * look.skyPower;
        color = color * (1 - share) + seen * share;
    }
    return color;
}

/* The colour of what a ray hit at p: ids as in Hit, ray the unit
   direction it came along, pixel the size of a pixel
   there (m), and lit the share of each lamp that reaches it. overhead dims the
   ceiling's light, for something wide above the point. */
DEVICE inline V paintSurface(
    const Look& look,
    V p,
    V normal,
    V ray,
    int id,
    float pixel,
    const float* lit,
    float overhead)
{
    Surface s{
        normal,
        {0, 0, 0}
    };
    double sky = 1;
    float clearance = float(p.z) - between(look.bed, look, p);
    if (id == 1)
    {
        s = soilSurface(look, p, ray, pixel, sky);
    }
    else if (id >= 100)
    {
        s = stoneSurface(p, normal, look.pigments[id - 99], clearance, pixel);
        // The bed hides the sky from a stone's flanks, hardly from its top.
        float open = .58f + .4f * LARGE(0.f, float(normal.z));
        sky = mixed(open, 1, ramp(-.01f, .07f, clearance));
    }
    else if (id == 6)
    {
        s.albedo = polePaint(p.z);
    }
    else if (id == 15)
    {
        s.albedo = {.98, .97, .88};
    }
    else if (id == 7)
    {
        s = fixtureSurface(p, normal, pixel);
        sky = mixed(.55f, 1, ramp(-.02f, .10f, clearance));
    }
    else if (id == 14)
    {
        s = looseSurface(look, p, normal, ray, pixel);
    }
    else if (id >= 8 && id < 14)
    {
        s.albedo = dusted(standInPaint(id), p, normal, clearance);
    }
    else if (id >= 16 && look.paints)
    {
        s.albedo = dusted(look.paints[id - 16], p, normal, clearance);
        sky = mixed(.6f, 1, ramp(-.01f, .15f, clearance));
    }
    double light = look.skyPower * sky * overhead * skyLight(s.normal.z);
    for (int k = 0; k < LAMPS; k++)
    {
        light += lit[k] * lampLight(look, p, s.normal, k);
    }
    return throughSheets(look, p, s.albedo * light);
}

/* --- Sky occlusion --- */

#define SKY_DIRECTIONS 8
#define SKY_STEPS      7
#define SKY_REACH      34  // cells: the longest step

/* The share of an evenly bright sky that a cell of the bed sees over the
   ground and rocks around it (surface: the higher of the two). Under a rock's
   overhang it sees out sideways only. */
DEVICE inline float
    skyShare(const float* surface, const float* bed, int w, int h, int x, int y)
{
    const int STEP[SKY_STEPS] = {1, 2, 4, 7, 12, 20, SKY_REACH};
    const int EAST[SKY_DIRECTIONS] = {1, 1, 0, -1, -1, -1, 0, 1};
    const int NORTH[SKY_DIRECTIONS] = {0, 1, 1, 1, 0, -1, -1, -1};
    float here = bed[y * w + x], open = 0;
    for (int d = 0; d < SKY_DIRECTIONS; d++)
    {
        float highest = 0, cell = d % 2 ? .0141421f : .01f;
        for (int k = 0; k < SKY_STEPS; k++)
        {
            int i = x + EAST[d] * STEP[k], j = y + NORTH[d] * STEP[k];
            if (i < 0 || j < 0 || i >= w || j >= h)
            {
                break;
            }
            highest =
                LARGE(highest, (surface[j * w + i] - here) / (cell * STEP[k]));
        }
        open += 1 / (1 + highest * highest);  // cos^2 of the horizon
    }
    float covered = clamp01((surface[y * w + x] - here) / .02f);
    return open / SKY_DIRECTIONS * (1 - .45f * covered);
}

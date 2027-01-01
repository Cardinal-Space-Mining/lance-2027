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

/* Shared CPU and CUDA ray intersections in arena coordinates. */
#pragma once
// Rays and convex half-spaces are in arena metres. Cell diagonal joins
// (1,0) to (0,1). A triangle's z is affine along a ray.
#ifdef __CUDACC_RTC__
    #define DEVICE    __device__
    #define SMALL     fmin
    #define LARGE     fmax
    #define ROOT      sqrt
    #define ABS       fabs
    #define FLOOR_INT floor
#else
    #define DEVICE
    #define SMALL     std::min
    #define LARGE     std::max
    #define ROOT      std::sqrt
    #define ABS       std::abs
    #define FLOOR_INT std::floor
    #include <algorithm>
    #include <cmath>
    #include <cstddef>
#endif
struct V
{
    double x, y, z;
    DEVICE V operator+(V q) const { return {x + q.x, y + q.y, z + q.z}; }
    DEVICE V operator-(V q) const { return {x - q.x, y - q.y, z - q.z}; }
    DEVICE V operator*(double s) const { return {x * s, y * s, z * s}; }
    DEVICE double dot(V q) const { return x * q.x + y * q.y + z * q.z; }
    DEVICE V cross(V q) const
    {
        return {y * q.z - z * q.y, z * q.x - x * q.z, x * q.y - y * q.x};
    }
    DEVICE V unit() const { return *this * (1 / ROOT(dot(*this))); }
};
struct Hit
{
    double t;
    V normal;
    double id;
};
struct Solid
{
    V lo, hi;
    double first, end, id;
};
struct Plane
{
    V n;
    double b;
};
// A box around count triangles from first on or, where count is 0, around
// the nodes first and first + 1.
struct Node
{
    V lo, hi;
    double first, count;
};
struct Triangle
{
    V a, u, v;
    double id;
    V na, nb, nc;
};
constexpr double FAR = 1e30;
struct Scene
{
    int w, h, count;
    double cell, top;
    const float* z;
    const Solid* objects;
    const Plane* planes;
    const Node* nodes;
    const Triangle* tris;
    const Node* cadNodes;
    const Triangle* cadTris;
    const V* links;
    const Node* movingNodes;
    const Triangle* movingTris;
    // The arena's walls, column and divider: static, and always ray cast
    // like the solids, also where the CUDA camera rasterizes the rest.
    const Node* structureNodes;
    const Triangle* structureTris;
    // Optional, CPU only: the highest corner in each BLOCK x BLOCK group of
    // cells, blockWidth groups per row, so rays well above skip the tests.
    const float* blocks = nullptr;
    int blockWidth = 0;
    static constexpr int BLOCK = 8;

    // Where a ray enters a box, or FAR where it misses it or enters it beyond
    // reach.
    DEVICE static double enter(const Node& node, V o, V inv, double reach)
    {
        double near = 0, far = reach;
        auto clip = [&](double a, double b, double start, double reciprocal)
        {
            double l = (a - start) * reciprocal, h = (b - start) * reciprocal;
            near = LARGE(near, SMALL(l, h));
            far = SMALL(far, LARGE(l, h));
        };
        clip(node.lo.x, node.hi.x, o.x, inv.x);
        clip(node.lo.y, node.hi.y, o.y, inv.y);
        clip(node.lo.z, node.hi.z, o.z, inv.z);
        return near <= far ? near : FAR;
    }

    // The nearest hit in a triangle tree, or with any the first one found.
    // twoSided turns the normal of a face hit from behind. Nearer boxes are
    // opened first, so most of those behind the hit never are.
    DEVICE static void mesh(
        V o,
        V d,
        V inv,
        Hit& hit,
        const Node* nodes,
        const Triangle* tris,
        bool any = false,
        bool twoSided = false)
    {
        if (!nodes)
        {
            return;
        }
        int stack[64] = {0}, size = 1;
        double entry[64] = {enter(nodes[0], o, inv, hit.t)};
        while (size)
        {
            int i = stack[--size];
            if (entry[size] > hit.t)
            {
                continue;
            }
            const Node& node = nodes[i];
            if (!node.count)
            {
                const int left = node.first;
                const double t0 = enter(nodes[left], o, inv, hit.t);
                const double t1 = enter(nodes[left + 1], o, inv, hit.t);
                const int nearest = t1 < t0;
                const double first = nearest ? t1 : t0,
                             last = nearest ? t0 : t1;
                if (last < FAR)
                {
                    stack[size] = left + 1 - nearest;
                    entry[size++] = last;
                }
                if (first < FAR)
                {
                    stack[size] = left + nearest;
                    entry[size++] = first;
                }
                continue;
            }
            for (int j = node.first; j < node.first + node.count; j++)
            {
                const Triangle& tr = tris[j];
                V h = d.cross(tr.v);
                double det = tr.u.dot(h);
                if (ABS(det) < 1e-14)
                {
                    continue;
                }
                V s = o + tr.a * (-1);
                double u = s.dot(h) / det;
                if (u < 0 || u > 1)
                {
                    continue;
                }
                V q = s.cross(tr.u);
                double v = d.dot(q) / det;
                if (v < 0 || u + v > 1)
                {
                    continue;
                }
                double t = tr.v.dot(q) / det;
                if (t > 1e-6 && t < hit.t)
                {
                    V n = (tr.na * (1 - u - v) + tr.nb * u + tr.nc * v).unit();
                    hit = {t, twoSided && det < 0 ? n * (-1) : n, tr.id};
                    if (any)
                    {
                        return;
                    }
                }
            }
        }
    }

    /* The nearest hit along a ray within limit. solidsOnly skips the meshes
       the CUDA camera rasterizes; structure = false skips the arena structure,
       for shadow rays, as the old box walls never shadowed the lit bed. The
       structure is searched last, only up to what the rest already hit, so a
       ray that meets the soil opens few of its boxes. any returns the first
       hit found instead of the nearest: shadow rays only ask whether
       something is in the way. */
    DEVICE Hit cast(
        V o,
        V d,
        double limit,
        bool solidsOnly = false,
        bool structure = true,
        bool any = false) const
    {
        Hit hit = castScene(o, d, limit, solidsOnly, any);
        if (any && hit.t < limit)
        {
            return hit;
        }
        if (structure && structureNodes)
        {
            V inv{
                1 / (d.x ? d.x : 1e-20),
                1 / (d.y ? d.y : 1e-20),
                1 / (d.z ? d.z : 1e-20)};
            mesh(o, d, inv, hit, structureNodes, structureTris);
        }
        return hit;
    }

    // Solids, the robot, the rocks and the soil.
    DEVICE Hit
        castScene(V o, V d, double limit, bool solidsOnly, bool any) const
    {
        Hit hit{
            limit,
            {0, 0, 0},
            0
        };
        V inv{
            1 / (d.x ? d.x : 1e-20),
            1 / (d.y ? d.y : 1e-20),
            1 / (d.z ? d.z : 1e-20)};
        for (int k = 0; k < count; k++)
        {
            const auto& s = objects[k];
            auto outside =
                [](double a, double b, double pos, double v, double t)
            {
                return (pos < a && pos + t * v < a) ||
                       (pos > b && pos + t * v > b);
            };
            if (outside(s.lo.x, s.hi.x, o.x, d.x, hit.t) ||
                outside(s.lo.y, s.hi.y, o.y, d.y, hit.t) ||
                outside(s.lo.z, s.hi.z, o.z, d.z, hit.t))
            {
                continue;
            }
            double enter = 0, exit = hit.t;
            V n{};
            for (int j = int(s.first); j < int(s.end) && enter < exit; j++)
            {
                Plane p = planes[j];
                double f = -p.b - p.n.dot(o), v = p.n.dot(d);
                if (v < 0)
                {
                    if (f / v > enter)
                    {
                        enter = f / v;
                        n = p.n;
                    }
                }
                else if (v > 0)
                {
                    exit = SMALL(exit, f / v);
                }
                else if (f < 0)
                {
                    exit = -1;
                }
            }
            if (enter > 1e-6 && enter < exit)
            {
                hit = {enter, n, s.id};
                if (any)
                {
                    return hit;
                }
            }
        }
        if (solidsOnly)
        {
            return hit;
        }
        mesh(o, d, inv, hit, nodes, tris, any);
        mesh(o, d, inv, hit, movingNodes, movingTris, any, true);
        if (any && hit.t < limit)
        {
            return hit;
        }
        if (links)
        {
            // Rigid link-local trees stay resident while the chassis and
            // hopper rotate independently. Transform only the ray and normal.
            for (int k = 0; k < 2; k++)
            {
                const V* frame = links + 1 + 4 * k;
                V delta = o + frame[0] * (-1);
                V u{frame[1].dot(delta),
                    frame[2].dot(delta),
                    frame[3].dot(delta)};
                V v{frame[1].dot(d), frame[2].dot(d), frame[3].dot(d)};
                V reciprocal{
                    1 / (v.x ? v.x : 1e-20),
                    1 / (v.y ? v.y : 1e-20),
                    1 / (v.z ? v.z : 1e-20)};
                double prior = hit.t;
                mesh(
                    u,
                    v,
                    reciprocal,
                    hit,
                    cadNodes + k * int(links[0].x),
                    cadTris + k * int(links[0].y),
                    any);
                if (hit.t < prior)
                {
                    V n = hit.normal;
                    hit.normal =
                        frame[1] * n.x + frame[2] * n.y + frame[3] * n.z;
                    if (hit.normal.dot(d) > 0)
                    {
                        hit.normal = hit.normal * (-1);
                    }
                }
            }
        }
        if (o.z > top && d.z >= 0)
        {
            return hit;
        }
        double t = o.z > top ? (top - o.z) / d.z : 0;
        if (t >= hit.t)
        {
            return hit;
        }
        // Free cameras can start outside the open arena. Enter the grid
        // at its first x/y boundary before starting cell traversal.
        if (o.x < 0 || o.x >= (w - 1) * cell)
        {
            if (!d.x || (o.x < 0) != (d.x > 0))
            {
                return hit;
            }
            t = LARGE(t, ((o.x < 0 ? 0 : (w - 1) * cell) - o.x) * inv.x + 1e-9);
        }
        if (o.y < 0 || o.y >= (h - 1) * cell)
        {
            if (!d.y || (o.y < 0) != (d.y > 0))
            {
                return hit;
            }
            t = LARGE(t, ((o.y < 0 ? 0 : (h - 1) * cell) - o.y) * inv.y + 1e-9);
        }
        V a = o + d * t;
        int x = FLOOR_INT(a.x / cell), y = FLOOR_INT(a.y / cell);
        int sx = d.x > 0 ? 1 : -1, sy = d.y > 0 ? 1 : -1;
        double tx = d.x ? ((x + (sx > 0)) * cell - o.x) * inv.x : 1e30;
        double ty = d.y ? ((y + (sy > 0)) * cell - o.y) * inv.y : 1e30;
        // A rising ray is done with the bed once it is above all of it.
        const double above = d.z > 0 ? (top + 1e-6 - o.z) * inv.z : FAR;
        while (x >= 0 && y >= 0 && x < w - 1 && y < h - 1 && t < hit.t &&
               t < above)
        {
            if (blocks)
            {
                // Above the whole block (with a margin over the cell test's
                // 1e-7 for rounding in the accumulated crossings), step
                // through its cells without reading them: the walk is the
                // same, so the hits are too.
                int bx = x / BLOCK, by = y / BLOCK;
                double ex = ((bx + (sx > 0)) * BLOCK * cell - o.x) * inv.x;
                double ey = ((by + (sy > 0)) * BLOCK * cell - o.y) * inv.y;
                double exit =
                    SMALL(SMALL(d.x ? ex : 1e30, d.y ? ey : 1e30), hit.t);
                if (o.z + d.z * (d.z < 0 ? exit : t) >
                    blocks[by * blockWidth + bx] + 1e-6)
                {
                    while (x >= 0 && y >= 0 && x / BLOCK == bx &&
                           y / BLOCK == by && t < hit.t)
                    {
                        if (tx < ty)
                        {
                            x += sx;
                            t = tx;
                            tx += ABS(cell * inv.x);
                        }
                        else
                        {
                            y += sy;
                            t = ty;
                            ty += ABS(cell * inv.y);
                        }
                    }
                    continue;
                }
            }
            const float* p = z + y * w + x;
            double end = SMALL(SMALL(tx, ty), hit.t);
            if (o.z + d.z * (d.z < 0 ? end : t) <=
                LARGE(LARGE(p[0], p[1]), LARGE(p[w], p[w + 1])) + 1e-7)
            {
                for (int b = 0; b < 2; b++)
                {
                    double gx = (b ? p[w + 1] - p[w] : p[1] - p[0]) / cell;
                    double gy = (b ? p[w + 1] - p[1] : p[w] - p[0]) / cell;
                    V n{-gx, -gy, 1};
                    double denom = n.dot(d);
                    if (!denom)
                    {
                        continue;
                    }
                    double r = (p[b * (w + 1)] + gx * (o.x - (x + b) * cell) +
                                gy * (o.y - (y + b) * cell) - o.z) /
                               denom;
                    if (r < t - 1e-8 || r > end + 1e-8 || r <= 1e-6 ||
                        r >= hit.t)
                    {
                        continue;
                    }
                    double split =
                        o.x + o.y + r * (d.x + d.y) - (x + y + 1) * cell;
                    if ((b ? split : -split) >= -1e-8)
                    {
                        hit = {r, n.unit(), 1};
                    }
                }
                if (hit.t <= end)
                {
                    break;
                }
            }
            if (tx < ty)
            {
                x += sx;
                t = tx;
                tx += ABS(cell * inv.x);
            }
            else
            {
                y += sy;
                t = ty;
                ty += ABS(cell * inv.y);
            }
        }
        return hit;
    }
};

DEVICE inline float random01(unsigned x)
{
    x ^= x >> 16;
    x *= 0x7feb352d;
    x ^= x >> 15;
    x *= 0x846ca68b;
    return (x ^ (x >> 16)) * 2.3283064e-10f;
}

// Integrated loose-equivalent thickness, as in sim/packing.py. The upper
// layer grades linearly into compact soil over twice the mixing length.
struct SoilTransfer
{
    double height, mobile, damaged, returned;
};
DEVICE inline SoilTransfer takeSoil(
    double& z,
    double& loose,
    double& damage,
    double& returned,
    double depth,
    double floor_z,
    double mix,
    double work,
    double ratio,
    bool slide = false,
    double settle_share = 0.)
{
    double d = SMALL(LARGE(depth, 0.), LARGE(0., z - floor_z));
    double cap = LARGE(0., loose - mix);
    double span = SMALL(2 * mix, LARGE(d - cap, 0.));
    double top =
        SMALL(cap, d) + SMALL(1., loose / mix) * span * (1 - span / (4 * mix));
    // On a free face fines run over the clods first. A cutting tool
    // instead takes a slice of the mixed layer, including intact clods.
    if (slide)
    {
        top = SMALL(loose, d);
    }
    top = SMALL(SMALL(loose, d), LARGE(top, loose - (z - floor_z - d)));
    z -= d;
    loose -= top;
    double keep = exp(-work);
    double mass = d - (1 - ratio) * top;
    double broken = damage * SMALL(1., mass / LARGE(damage, 2 * mix));
    if (slide)
    {
        // Preferentially carry broken grains out with the mobile fraction.
        broken = LARGE(broken, SMALL(damage, top * ratio));
    }
    double recut = returned * SMALL(1., mass / LARGE(returned, 2 * mix));
    double remaining = LARGE(0., z - floor_z - (1 - ratio) * loose);
    broken = LARGE(broken, damage - remaining);
    recut = LARGE(recut, returned - remaining);
    damage -= broken;
    returned -= recut;
    // Gravity does work on both phases. Disturbed loose grains can pack
    // on landing, while the same work fragments intact clods.
    double closed = top * (1 - keep) * settle_share;
    double mobile = top - closed + (d - top) * ((1 - keep) / ratio);
    return {
        mobile + ratio * closed + keep * (d - top),
        mobile,
        broken + (mass - broken) * (1 - keep),
        recut};
}

// How far around a cell (cells) the foot of its bank is looked for.
#define BANK_REACH 6

// Height of the lowest ground around a cell. Rocks and the robot are no ground.
// z holds a height every `stride` numbers.
DEVICE inline double bankFoot(
    const double* z,
    int stride,
    const unsigned char* fixed,
    int i,
    int w,
    int h)
{
    int x = i % w, y = i / w;
    double low = z[(size_t)stride * i];
    for (int v = y - BANK_REACH; v <= y + BANK_REACH; v++)
    {
        for (int u = x - BANK_REACH; u <= x + BANK_REACH; u++)
        {
            if (u >= 0 && u < w && v >= 0 && v < h && !fixed[v * w + u])
            {
                low = SMALL(low, z[(size_t)stride * (v * w + u)]);
            }
        }
    }
    return low;
}

// How much of the ground down to a depth is soil that was moved, that is loose
// but was not moved, and that is firm (m). Moved soil lies on top.
struct Layers
{
    double thick[3];
};
DEVICE inline Layers
    layersOf(double depth, double loose, double damage, double ratio)
{
    double moved =
        SMALL(depth, damage + (1. - ratio) * SMALL(loose, damage / ratio));
    double soft = LARGE(0., SMALL(depth, loose) - moved);
    return {
        {moved, soft, depth - moved - soft}
    };
}

// The pressure (Pa) that the ground bears under a strip `width` metres wide on
// top of a bump that stands `height` over the lowest ground around it, `reach`
// metres away: Terzaghi's bearing capacity with Vesic's factors for the weight
// of the soil and for a slope beside the strip.
DEVICE inline double bearingCapacity(
    double height,
    double loose,
    double damage,
    double free_slope,
    double packed_slope,
    double ratio,
    const double* heads,  // c / (rho g) of moved, loose and firm soil
    double weight,        // rho g of firm soil
    double width,
    double reach)
{
    // Under flat ground the failure runs about half as deep as the strip is wide.
    double depth = LARGE(height, width / 2);
    Layers soil = layersOf(depth, loose, damage, ratio);
    double softness = (soil.thick[0] + soil.thick[1]) / depth;
    double friction = packed_slope + (free_slope - packed_slope) * softness;
    double cohesion = (heads[0] * soil.thick[0] + heads[1] * soil.thick[1] +
                       heads[2] * soil.thick[2]) /
                      depth * weight;
    double dense = 1. - (1. - ratio) * SMALL(loose, depth) / depth;
    double steep = friction + sqrt(1. + friction * friction);
    double passive = steep * steep;  // tan^2(45 deg + phi / 2)
    double surcharge = exp(3.14159265358979 * friction) * passive;  // N_q
    double bonded = (surcharge - 1.) / friction;                    // N_c
    double heavy = 2. * (surcharge + 1.) * friction;                // N_gamma
    double beside = LARGE(0., 1. - height / reach);
    beside *= beside;
    double held = beside - (1. - beside) / (bonded * friction);
    double borne =
        cohesion * bonded * held + .5 * dense * weight * width * heavy * beside;
    // Without anything around it soil still has its unconfined strength.
    return LARGE(borne, 2. * cohesion * steep);
}

// Whether soil on a slope stands, by Culmann's plane wedge: with a friction
// angle phi, a face of slope beta stands up to the height
// 4 c / (rho g) sin(beta) cos(phi) / (1 - cos(beta - phi)).
DEVICE inline bool bankStands(
    double rise,
    double dx,
    double height,
    double friction,  // tan(phi)
    double head)      // c / (rho g) in metres
{
    double face = sqrt(rise * rise + dx * dx);
    double sine = rise / face, cosine = dx / face;
    double level = 1. / sqrt(1. + friction * friction);
    double open = 1. - level * (cosine + sine * friction);
    return height * open <= 4. * head * sine * level;
}

// The foot of the bank that has to stand at a cell: the lowest ground near it,
// or, where a tall heap is too steep as a whole though every low face of it
// would stand, the foot of the heap.
DEVICE inline double heapFoot(
    const double* z,
    int stride,
    const unsigned char* fixed,
    int i,
    int w,
    int h,
    double cell,
    double loose,
    double damage,
    double free_slope,
    double packed_slope,
    double ratio,
    const double* heads)
{
    double top = z[(size_t)stride * i];
    double foot = bankFoot(z, stride, fixed, i, w, h);
    for (int far = 2; far <= 4; far += 2)
    {
        for (int way = 0; way < 9; way++)
        {
            int dx = way % 3 - 1, dy = way / 3 - 1;
            // As far along the diagonals as along the axes.
            int step = dx && dy ? far * BANK_REACH * 17 / 24 : far * BANK_REACH;
            int x = i % w + dx * step, y = i / w + dy * step;
            if (way == 4 || x < 0 || x >= w || y < 0 || y >= h ||
                fixed[y * w + x])
            {
                continue;
            }
            double drop = top - z[(size_t)stride * (y * w + x)];
            double run = cell * step * (dx && dy ? 1.41421356 : 1.);
            if (drop <= run * free_slope)
            {
                continue;
            }
            Layers soil = layersOf(drop, loose, damage, ratio);
            double packed = soil.thick[2] / drop;
            double friction = free_slope + (packed_slope - free_slope) * packed;
            double head = (heads[0] * soil.thick[0] + heads[1] * soil.thick[1] +
                           heads[2] * soil.thick[2]) /
                          drop;
            if (drop > run * friction &&
                !bankStands(drop, run, drop, friction, head))
            {
                foot = SMALL(foot, top - drop);
            }
        }
    }
    return foot;
}

// How much soil slides from a cell to a lower neighbour. A wedge may fail in
// the soil that was moved, which lies on top, or down to the bottom of the
// loose soil, or through the whole bank: friction and cohesion are the means
// over its height.
DEVICE inline double slideDepth(
    double rise,
    double dx,
    double height,  // of the upper cell above the foot of its bank
    double loose,
    double damage,
    double free_slope,
    double packed_slope,
    double ratio,
    const double* heads)  // c / (rho g) of moved, loose and firm soil
{
    if (rise - dx * free_slope < .00015)
    {
        return 0.;
    }
    Layers soil = layersOf(LARGE(height, rise), loose, damage, ratio);
    double top = 0., held = 0., rubbed = 0.;
    for (int k = 0; k < 3; k++)
    {
        double thick = soil.thick[k];
        if (thick <= 0.)
        {
            continue;
        }
        held += thick * heads[k];
        rubbed += thick * (k == 2 ? packed_slope : free_slope);
        top += thick;
        double excess = rise - dx * rubbed / top;
        if (excess >= .00015 &&
            !bankStands(rise, dx, top, rubbed / top, held / top))
        {
            return SMALL(.43 * excess, top);
        }
    }
    return 0.;
}

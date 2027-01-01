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

/* CUDA sensor rendering. */
// geometry.h and surface.h are prepended by the runtime compiler.

/* Which lamps reach p: 1 or 0 each. */
__device__ void
    lampsReaching(const Scene& s, V p, V normal, const V* lamps, float* lit)
{
    V src = p + normal * .0002;
    for (int k = 0; k < LAMPS; k++)
    {
        V l = lamps[k] + src * (-1);
        double dist = sqrt(l.dot(l));
        l = l * (1 / dist);
        lit[k] =
            normal.dot(l) > 0 && !s.cast(src, l, dist, false, false, true).id;
    }
}
#define SCENE_ARGS                                                             \
    int w, int h, int count, double top, const float *z, const Solid *objects, \
        const Plane *planes, const Node *nodes, const Triangle *tris,          \
        const Node *cadNodes, const Triangle *cadTris, const V *links,         \
        const Node *movingNodes, const Triangle *movingTris,                   \
        const Node *structureNodes, const Triangle *structureTris
#define WORLD                                                             \
    Scene s                                                               \
    {                                                                     \
        w, h, count, .01, top, z, objects, planes, nodes, tris, cadNodes, \
            cadTris, links, movingNodes, movingTris, structureNodes,      \
            structureTris                                                 \
    }
extern "C" __global__ void cast_rays(
    SCENE_ARGS,
    int n,
    const V* o,
    const V* d,
    Hit* hits,
    const V* lamps,
    float* lit)
{
    int i = blockIdx.x * blockDim.x + threadIdx.x;
    if (i >= n)
    {
        return;
    }
    WORLD;
    Hit a = hits[i] = s.cast(o[i], d[i], 20);
    if (lamps && a.id)
    {
        lampsReaching(s, o[i] + d[i] * a.t, a.normal, lamps, lit + LAMPS * i);
    }
}

__device__ unsigned char encode(float x, unsigned seed, bool clean)
{
    if (!clean)
    {
        float n = 0;
        for (int k = 0; k < 6; k++)
        {
            n += random01(seed + k * 192341u) - .5f;
        }
        x += n * 1.414f * (.003f + .012f * sqrtf(fmaxf(0, x)));
    }
    return (unsigned char)(255 * powf(fminf(1, fmaxf(x, 0)), 1 / 2.2f) + .5f);
}
// Interactive CAD pass. Pack positive optical depth and the primitive index
// into one atomic update, so simultaneous writes cannot mismatch the normal.
using Pixel = unsigned long long;
__device__ V cameraSpace(V p, const V* m)
{
    V r = p + m[0] * (-1);
    return {r.dot(m[1]), r.dot(m[2]), r.dot(m[3])};
}
__device__ V worldVector(V v, const V* frame)
{
    return frame[1] * v.x + frame[2] * v.y + frame[3] * v.z;
}
// Match the diagonal and winding used by Scene::cast on the live height grid.
__device__ void groundFace(int i, int w, const float* z, V& a, V& b, V& c)
{
    int cell = i / 2, corner = i % 2;
    int x = cell % (w - 1) + corner, y = cell / (w - 1) + corner;
    int k = y * w + x, step = 1 - 2 * corner;
    a = {.01 * x, .01 * y, z[k]};
    b = {.01 * (x + step), a.y, z[k + step]};
    c = {a.x, .01 * (y + step), z[k + step * w]};
}

// Smallest optical depth the raster keeps; nearer geometry is clipped.
#define NEAR_DEPTH .015

/* Screen rectangle and edge vectors of a camera-space triangle. */
struct Footprint
{
    float x, y, u, v, s, r, det;
    int left, right, top, bottom;
};

// Triangles covering more pixels than this are filled by rasterDeferred,
// a block of threads each, instead of one thread looping over them all.
#define DEFER_PIXELS   512
#define DEFER_CAPACITY 32768

/* A triangle handed from raster to rasterDeferred, with its footprint, so
   the threads filling it don't each recompute it in double precision. */
struct Deferred
{
    V a, b, c;
    Footprint f;
    int index;
};
static_assert(sizeof(Deferred) == 120, "DEFERRED_BYTES in cuda_backend.py");

/* False when the triangle covers no pixel centre or is edge-on. */
__device__ bool footprint(V a, V b, V c, int w, int h, Footprint& f)
{
    f.x = a.x / a.z;
    f.y = a.y / a.z;
    f.u = b.x / b.z;
    f.v = b.y / b.z;
    f.s = c.x / c.z;
    f.r = c.y / c.z;
    f.left = max(0, (int)ceilf(fminf(f.x, fminf(f.u, f.s))));
    f.right = min(w - 1, (int)floorf(fmaxf(f.x, fmaxf(f.u, f.s))));
    f.top = max(0, (int)ceilf(fminf(f.y, fminf(f.v, f.r))));
    f.bottom = min(h - 1, (int)floorf(fmaxf(f.y, fmaxf(f.v, f.r))));
    if (f.left > f.right || f.top > f.bottom)
    {
        return false;
    }
    f.u -= f.x;
    f.v -= f.y;
    f.s -= f.x;
    f.r -= f.y;
    f.det = f.u * f.r - f.s * f.v;
    return fabsf(f.det) >= 1e-7f;
}

/* Depth test pixel (k, j) against the triangle under index i. */
__device__ void fillPixel(
    V a,
    V b,
    V c,
    const Footprint& f,
    int j,
    int k,
    int i,
    int w,
    Pixel* buffer)
{
    float l = ((k - f.x) * f.r - (j - f.y) * f.s) / f.det;
    float m = ((j - f.y) * f.u - (k - f.x) * f.v) / f.det;
    if (l < 0 || m < 0 || l + m > 1)
    {
        return;
    }
    float depth =
        1.f / ((1 - l - m) / float(a.z) + l / float(b.z) + m / float(c.z));
    atomicMin(
        buffer + j * w + k,
        (Pixel(__float_as_uint(depth)) << 32) | unsigned(i));
}

/* Write one camera-space triangle into the depth buffer under index i, or
   queue it for rasterDeferred when it is large and the queue has room. */
__device__ void fill(
    V a,
    V b,
    V c,
    int i,
    int w,
    int h,
    Pixel* buffer,
    int* numDeferred,
    Deferred* deferred)
{
    Footprint f;
    if (!footprint(a, b, c, w, h, f))
    {
        return;
    }
    int pixels = (f.right - f.left + 1) * (f.bottom - f.top + 1);
    if (pixels > DEFER_PIXELS)
    {
        int slot = atomicAdd(numDeferred, 1);
        if (slot < DEFER_CAPACITY)
        {
            deferred[slot] = {a, b, c, f, i};
            return;
        }
    }
    for (int j = f.top; j <= f.bottom; j++)
    {
        for (int k = f.left; k <= f.right; k++)
        {
            fillPixel(a, b, c, f, j, k, i, w, buffer);
        }
    }
}

/* The large triangles raster queued: blockIdx.x picks one, and the threads of
   gridDim.y blocks share its pixels. Blocks past a triangle's pixels have
   nothing to do: most triangles are far smaller than all the blocks. */
extern "C" __global__ void rasterDeferred(
    const int* numDeferred,
    const Deferred* deferred,
    int w,
    int h,
    Pixel* buffer)
{
    if (blockIdx.x >= min(*numDeferred, DEFER_CAPACITY))
    {
        return;
    }
    const Deferred& t = deferred[blockIdx.x];
    const Footprint& f = t.f;
    int width = f.right - f.left + 1;
    int pixels = width * (f.bottom - f.top + 1);
    if (blockIdx.y * blockDim.x >= pixels)
    {
        return;
    }
    int stride = gridDim.y * blockDim.x;
    for (int p = blockIdx.y * blockDim.x + threadIdx.x; p < pixels; p += stride)
    {
        fillPixel(
            t.a,
            t.b,
            t.c,
            f,
            f.top + p / width,
            f.left + p % width,
            t.index,
            w,
            buffer);
    }
}

/* Clip a camera-space triangle at the near plane and fill what is left: no
   triangle, the same one, or a quadrilateral as two. For the arena
   structure, whose large faces often pass beside or behind the camera. */
__device__ void fillClipped(
    V a,
    V b,
    V c,
    int i,
    int w,
    int h,
    Pixel* buffer,
    int* numDeferred,
    Deferred* deferred)
{
    V in[3] = {a, b, c}, out[4];
    int count = 0;
    for (int k = 0; k < 3; k++)
    {
        V p = in[k], q = in[(k + 1) % 3];
        bool pInside = p.z >= NEAR_DEPTH, qInside = q.z >= NEAR_DEPTH;
        if (pInside)
        {
            out[count++] = p;
        }
        if (pInside != qInside)
        {
            double f = (NEAR_DEPTH - p.z) / (q.z - p.z);
            out[count++] = p + (q + p * (-1)) * f;
        }
    }
    for (int k = 1; k + 1 < count; k++)
    {
        fill(
            out[0],
            out[k],
            out[k + 1],
            i,
            w,
            h,
            buffer,
            numDeferred,
            deferred);
    }
}

/* Depth buffer of the robot CAD and its moving parts, the rocks, the arena
   structure (structure > 0, preview only) and the height grid, in that index
   order. Only the structure is clipped at the near plane; the rest keeps
   dropping triangles that cross it. */
extern "C" __global__ void raster(
    int count,
    int cad,
    int rocks,
    int structure,
    const Triangle* mesh,
    const Triangle* moving,
    const V* links,
    const Triangle* tris,
    const Triangle* structureTris,
    int cols,
    const float* z,
    const V* matrix,
    int w,
    int h,
    Pixel* buffer,
    int* numDeferred,
    Deferred* deferred)
{
    int i = blockIdx.x * blockDim.x + threadIdx.x;
    if (i >= count)
    {
        return;
    }
    V a, b, c;
    bool clipped = false;
    if (i < cad && i >= int(links[0].z))
    {
        const Triangle& t = moving[i - int(links[0].z)];
        a = t.a;
        b = a + t.u;
        c = a + t.v;
    }
    else if (i < cad)
    {
        const V* f = links + 1 + (i >= int(links[0].y) ? 4 : 0);
        const Triangle& t = mesh[i];
        a = f[0] + worldVector(t.a, f);
        b = a + worldVector(t.u, f);
        c = a + worldVector(t.v, f);
    }
    else if (i < cad + rocks)
    {
        const Triangle& t = tris[i - cad];
        a = t.a;
        b = a + t.u;
        c = a + t.v;
    }
    else if (i < cad + rocks + structure)
    {
        const Triangle& t = structureTris[i - cad - rocks];
        a = t.a;
        b = a + t.u;
        c = a + t.v;
        clipped = true;
    }
    else
    {
        groundFace(i - cad - rocks - structure, cols, z, a, b, c);
    }
    b = cameraSpace(b, matrix);
    c = cameraSpace(c, matrix);
    a = cameraSpace(a, matrix);
    if (clipped)
    {
        fillClipped(a, b, c, i, w, h, buffer, numDeferred, deferred);
        return;
    }
    if (a.z < NEAR_DEPTH || b.z < NEAR_DEPTH || c.z < NEAR_DEPTH)
    {
        return;
    }
    fill(a, b, c, i, w, h, buffer, numDeferred, deferred);
}

/* A wide-angle picture (sensors/scene.py Lens): each pixel's ray, and the
   pinhole depth buffer raster drew for it to be looked up in. */
struct Lens
{
    double corner, steps, focal, centerX, centerY, width, height;
    double stretch[1];
};

/* The ray of pixel (u, v) as x right and y down at depth 1, and its pixel in
   the pinhole buffer. */
__device__ int lensRay(
    const Lens& lens,
    int u,
    int v,
    int width,
    int height,
    double& x,
    double& y)
{
    x = (u - (width - 1) * .5) / width;
    y = (v - (height - 1) * .5) / width;
    double at = sqrt(x * x + y * y) / lens.corner * (lens.steps - 1);
    int k = min(int(lens.steps) - 2, int(at));
    double stretch =
        lens.stretch[k] + (at - k) * (lens.stretch[k + 1] - lens.stretch[k]);
    x *= stretch;
    y *= stretch;
    int column = int(round(lens.focal * x + lens.centerX));
    int row = int(round(lens.focal * y + lens.centerY));
    column = min(int(lens.width) - 1, max(0, column));
    row = min(int(lens.height) - 1, max(0, row));
    return row * int(lens.width) + column;
}

/* The robot's shadow in the preview: from a lamp as wide as the lit ceiling,
   seen from SHADOW_SIZE pixels a side (cuda_backend.py) around the robot. */
#define SHADOW_SIZE   1024
#define SHADOW_DEPTH  .80  /* share of the light a full shadow takes */
#define SHADOW_OFFSET .012 /* m the surface is lifted along its normal ... */
#define SHADOW_BIAS   .010 /* ... and nearer, or it shades itself; ... */
#define ROBOT_BIAS    .06  /* ... the robot's thin panels need more */
#define ROBOT_SHADE   .55  /* of the shadow the robot casts on itself */
#define LAMP_WIDTH    1.5  /* m, of the ceiling over the robot that lights it */
#define SHADOW_LOOKS  24
#define SHADOW_TAPS   48

/* Point k of n spread evenly over the unit disk. */
__device__ void diskPoint(int k, int n, float& x, float& y)
{
    float radius = sqrtf((k + .5f) / n), angle = 2.3999632f * k;
    x = radius * cosf(angle);
    y = radius * sinf(angle);
}

/* Depth of what the map holds at a pixel; far away where that is nothing. */
__device__ float shadowDepth(const Pixel* map, float u, float v)
{
    int i = int(roundf(u)), j = int(roundf(v));
    if (i < 0 || j < 0 || i >= SHADOW_SIZE || j >= SHADOW_SIZE)
    {
        return 1e9f;
    }
    Pixel sample = map[j * SHADOW_SIZE + i];
    return sample == ~Pixel(0) ? 1e9f : __uint_as_float(unsigned(sample >> 32));
}

/* The share of the lamp that p can't see. The farther the robot is above a
   point, the wider and softer the edge of its shadow there. */
__device__ float shadowed(
    V p,
    V normal,
    const Pixel* map,
    const V* lightMatrix,
    float focal,
    float bias)
{
    V q = cameraSpace(p + normal * SHADOW_OFFSET, lightMatrix);
    if (q.z <= .01)
    {
        return 0;
    }
    float u = q.x / q.z, v = q.y / q.z, depth = q.z - bias;
    // Blockers are at most a robot's height nearer: look that far around.
    float widest = LAMP_WIDTH * .5f * .55f / (depth - .55f) * focal / depth;
    float nearest = 0;
    int found = 0;
    for (int k = 0; k < SHADOW_LOOKS; k++)
    {
        float x, y;
        diskPoint(k, SHADOW_LOOKS, x, y);
        float d = shadowDepth(map, u + widest * x, v + widest * y);
        if (d < depth)
        {
            nearest += d;
            found++;
        }
    }
    if (!found)
    {
        return 0;
    }
    nearest /= found;
    float edge = LAMP_WIDTH * .5f * (depth - nearest) / nearest * focal / depth;
    edge = fmaxf(edge, 1.5f);
    int covered = 0;
    for (int k = 0; k < SHADOW_TAPS; k++)
    {
        float x, y;
        diskPoint(k, SHADOW_TAPS, x, y);
        covered += shadowDepth(map, u + edge * x, v + edge * y) < depth;
    }
    return float(covered) / SHADOW_TAPS;
}

/* The share of the sky each cell of the bed sees (surface.h). rocks holds
   their tops, below the bed where there is none. */
extern "C" __global__ void
    bedHorizon(const float* z, const float* rocks, int count, float* surface)
{
    int i = blockIdx.x * blockDim.x + threadIdx.x;
    if (i < count)
    {
        surface[i] = fmaxf(z[i], rocks[i]);
    }
}
extern "C" __global__ void
    bedSky(const float* surface, const float* bed, int w, int h, float* sky)
{
    int i = blockIdx.x * blockDim.x + threadIdx.x;
    if (i < w * h)
    {
        sky[i] = skyShare(surface, bed, w, h, i % w, i / w);
    }
}

/* A triangle's smoothed normal at the ray's u, v. The raster gives a pixel to a
   triangle its ray can just miss: hold those to its edge. */
__device__ inline V blended(const Triangle& tri, double u, double v)
{
    u = fmin(1., fmax(0., u));
    v = fmin(1. - u, fmax(0., v));
    return (tri.na * (1 - u - v) + tri.nb * u + tri.nc * v).unit();
}

extern "C" __global__ void render(
    SCENE_ARGS,
    int width,
    int height,
    const V* view,
    Look look,
    double pixelAngle,
    const unsigned char* labels,
    double exposure,
    unsigned seed,
    int clean,
    int background,
    unsigned char* rgb,
    float* depth,
    unsigned char* semantic,
    unsigned short* instance,
    const Pixel* visible,
    const Pixel* shadow,
    const V* lightMatrix,
    double lightFocal,
    int cad,
    int rocks,
    int structure,
    const Lens* lens)
{
    int i = blockIdx.x * blockDim.x + threadIdx.x;
    if (i >= width * height)
    {
        return;
    }
    WORLD;
    double u0 = i % width, v0 = i / width;
    int seen = i;
    if (lens)
    {
        seen = lensRay(*lens, i % width, i / width, width, height, u0, v0);
    }
    V o = view[0], d = view[1] * u0 + view[2] * v0 + view[3];
    double inv = 1 / sqrt(d.dot(d));
    d = d * inv;
    // In the preview, rasterized meshes already give the nearest depth here.
    // Cast only up to it: anything farther loses to the raster anyway. The
    // limit admits a hit at exactly that depth, which still wins the tie.
    bool rastered = visible && visible[seen] != ~Pixel(0);
    double t =
        rastered ? __uint_as_float(unsigned(visible[seen] >> 32)) / inv : 0;
    double limit = rastered ? fmin(20.0, nextafter(t, 1e300)) : 20;
    // A rasterized structure needs no ray tracing; structure = 0 when it
    // wasn't rasterized, as in sensor frames.
    Hit a = s.cast(o, d, limit, visible != nullptr, structure == 0);
    if (rastered)
    {
        if (t < a.t)
        {
            int index = int(unsigned(visible[seen]));
            V n;
            bool away = false;
            double material = 1;
            bool moving = index < cad && index >= int(links[0].z);
            if (moving || (index >= cad && index < cad + rocks))
            {
                const Triangle& tri = moving
                                          ? movingTris[index - int(links[0].z)]
                                          : tris[index - cad];
                material = tri.id;
                V hvec = d.cross(tri.v), rel = o + tri.a * (-1);
                double det = tri.u.dot(hvec);
                double u = rel.dot(hvec) / det,
                       v = d.dot(rel.cross(tri.u)) / det;
                n = blended(tri, u, v);
                // The face's own side counts: at the rim of a rock its
                // smoothed normal can lean away from the view.
                away = det < 0;
            }
            else if (index < cad)
            {
                const Triangle& tri = cadTris[index];
                material = tri.id;
                n = worldVector(
                    tri.na,
                    links + 1 + (index >= int(links[0].y) ? 4 : 0));
                away = n.dot(d) > 0;
            }
            else if (index < cad + rocks + structure)
            {
                // Depth and normal as Scene::mesh traces them, not the
                // raster's float depth, so walls shade as in a traced frame.
                const Triangle& tri = structureTris[index - cad - rocks];
                material = tri.id;
                V hvec = d.cross(tri.v), rel = o + tri.a * (-1);
                double det = tri.u.dot(hvec);
                double u = rel.dot(hvec) / det;
                V q = rel.cross(tri.u);
                double v = d.dot(q) / det;
                t = tri.v.dot(q) / det;
                n = blended(tri, u, v);
                away = n.dot(d) > 0;
            }
            else
            {
                V origin, b, c;
                groundFace(index - cad - rocks - structure, w, z, origin, b, c);
                n = (b + origin * (-1)).cross(c + origin * (-1)).unit();
                away = n.dot(d) > 0;
            }
            if (away)
            {
                n = n * (-1);
            }
            a = {t, n, material};
        }
    }
    V p = o + d * a.t;
    int ix = min(w - 1, max(0, (int)round(p.x * 100)));
    int iy = min(h - 1, max(0, (int)round(p.y * 100)));
    int idx = iy * w + ix;
    int id = (int)a.id;
    instance[i] = id >= 100 ? id - 99 : 0;
    // Corner reflector (id 15, REFLECTOR_ID) and offload poles (id 6,
    // POLE_ID): structure class.
    semantic[i] = (id == 6 || id == 15) ? 7
                  : id >= 100           ? 2
                                        : (id == 1 ? labels[idx] : min(id, 8));
    depth[i] = id ? a.t * inv : 0;
    if (!id)
    {
        for (int k = 0; k < 3; k++)
        {
            rgb[3 * i + k] = background >> 8 * k & 255;
        }
        return;
    }
    float lit[LAMPS] = {1, 1, 1}, overhead = 1;
    if (!visible)
    {
        lampsReaching(s, p, a.normal, look.lamps, lit);
    }
    else if (shadow)
    {
        bool soil = id == 1 || id >= 100;
        float cover = shadowed(
            p,
            a.normal,
            shadow,
            lightMatrix,
            lightFocal,
            soil ? SHADOW_BIAS : ROBOT_BIAS);
        if (!soil)
        {
            // A panel edge on to the lamp would be shaded by its own grid of
            // samples. The robot hides little of the ceiling from itself.
            float edgeOn = fabs(a.normal.dot(lightMatrix[3].unit()));
            cover *= ROBOT_SHADE * ramp(.1f, .45f, edgeOn);
        }
        overhead = 1 - SHADOW_DEPTH * cover;
        lit[0] = lit[1] = lit[2] = 1 - cover;
    }
    float facing = sqrtf(fmaxf(.09f, fabs(a.normal.dot(d))));
    float pixel = pixelAngle * a.t / facing;
    V color =
        paintSurface(look, p, a.normal, d, id, pixel, lit, overhead) * exposure;
    rgb[3 * i] = encode(color.x, seed + 3 * i, clean);
    rgb[3 * i + 1] = encode(color.y, seed + 3 * i + 1, clean);
    rgb[3 * i + 2] = encode(color.z, seed + 3 * i + 2, clean);
}

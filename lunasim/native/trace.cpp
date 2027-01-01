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

/* CPU reference implementation for sensor rays and terrain relaxation. */
#include "geometry.h"
#include "surface.h"

#include <atomic>
#include <thread>
#include <vector>

/* Run body(i) for every i below count on up to threads threads. Rays differ
   widely in cost, so threads take blocks of 256 as they finish the last. */
template<typename Body>
static void parallelFor(int count, int threads, Body body)
{
    constexpr int BLOCK = 256;
    std::atomic<int> next{0};
    auto work = [&]
    {
        for (int start; (start = next.fetch_add(BLOCK)) < count;)
        {
            for (int i = start; i < std::min(count, start + BLOCK); i++)
            {
                body(i);
            }
        }
    };
    int helpers = std::min(threads, (count + BLOCK - 1) / BLOCK) - 1;
    std::vector<std::thread> pool;
    for (int k = 0; k < helpers; k++)
    {
        pool.emplace_back(work);
    }
    work();
    for (auto& thread : pool)
    {
        thread.join();
    }
}

// The highest corner of each block of cells (Scene::blocks). Cell (x, y) spans
// corners x..x+1, y..y+1, so neighbouring blocks share a row or column.
static std::vector<float> highestCorners(const float* z, int w, int h)
{
    const int block_width = (w - 2) / Scene::BLOCK + 1;
    const int block_height = (h - 2) / Scene::BLOCK + 1;
    std::vector<float> blocks(block_width * block_height, -1e30f);
    std::vector<float> highest(w);
    for (int j = 0; j < block_height; j++)
    {
        const int first = j * Scene::BLOCK;
        std::copy(z + first * w, z + (first + 1) * w, highest.begin());
        for (int y = first + 1; y <= std::min(first + Scene::BLOCK, h - 1); y++)
        {
            for (int x = 0; x < w; x++)
            {
                const float corner = z[y * w + x];
                highest[x] = highest[x] < corner ? corner : highest[x];
            }
        }
        for (int x = 0; x < w - 1; x++)
        {
            float& top = blocks[j * block_width + x / Scene::BLOCK];
            top = std::max({top, highest[x], highest[x + 1]});
        }
    }
    return blocks;
}

extern "C" void trace(
    int w,
    int h,
    int count,
    double cell,
    double top,
    const float* z,
    const Solid* s,
    const Plane* p,
    int nr,
    const V* origins,
    const V* rays,
    Hit* out,
    const V* lights,
    float* lit,
    int threads,
    const Node* nodes,
    const Triangle* tris,
    const Node* cadNodes,
    const Triangle* cadTris,
    const V* links,
    const Node* movingNodes,
    const Triangle* movingTris,
    const Node* structureNodes,
    const Triangle* structureTris,
    int shadowed)
{
    // Lights from shadowed on are taken as unblocked: 3 casts every shadow,
    // 1 only the key light's, for the live window's preview.
    Scene scene{
        w,
        h,
        count,
        cell,
        top,
        z,
        s,
        p,
        nodes,
        tris,
        cadNodes,
        cadTris,
        links,
        movingNodes,
        movingTris,
        structureNodes,
        structureTris};
    const std::vector<float> blocks = highestCorners(z, w, h);
    scene.blocks = blocks.data();
    scene.blockWidth = (w - 2) / Scene::BLOCK + 1;
    parallelFor(
        nr,
        threads,
        [&](int i)
        {
            Hit a = out[i] = scene.cast(origins[i], rays[i], 20);
            if (!lights || !a.id)
            {
                return;
            }
            V src = origins[i] + rays[i] * a.t + a.normal * 0.0002;
            for (int k = 0; k < LAMPS; k++)
            {
                V l = lights[k] + src * (-1);
                double dist = std::sqrt(l.dot(l));
                l = l * (1 / dist);
                bool blocked =
                    a.normal.dot(l) <= 0 ||
                    (k < shadowed &&
                     scene.cast(src, l, dist, false, false, true).id);
                lit[LAMPS * i + k] = blocked ? 0 : 1;
            }
        });
}

// Marks the cells whose pairs can differ from the last look at them after the
// soil of cell changed: its own and those of the neighbours that look at it.
static void wake(std::vector<unsigned char>& awake, int cell, int w)
{
    awake[cell] = 1;
    for (int offset : {1, w - 1, w, w + 1})
    {
        if (cell >= offset)
        {
            awake[cell - offset] = 1;
        }
    }
}

// The cells with a neighbour far enough above or below for soil to slide at
// all. A slide needs a rise beyond the loose slope of the higher cell, so the
// gentler slope of the two and a little slack never miss one.
static void wakeSteep(
    std::vector<unsigned char>& awake,
    int w,
    int h,
    double cell,
    const double* z,
    const double* slope)
{
    const int offsets[4] = {1, w, w + 1, w - 1};
    for (int k = 0; k < 4; k++)
    {
        const int offset = offsets[k];
        const double dx = cell * (k < 2 ? 1 : 1.41421356);
        const int first = k == 3, last = w - (k == 0 || k == 2);
        for (int y = 0; y + (k > 0) < h; y++)
        {
            const double* z0 = z + y * w;
            const double* slope0 = slope + y * w;
            unsigned char* row = awake.data() + y * w;
            for (int x = first; x < last; x++)
            {
                const double rise = std::abs(z0[x] - z0[x + offset]);
                const double s0 = slope0[x], s1 = slope0[x + offset];
                row[x] |= rise - dx * (s0 < s1 ? s0 : s1) > .000149;
            }
        }
    }
}

static const double UNKNOWN = 1e9;

// z is surface elevation, loose is physical thickness. Densities in kg/m³.
// A broken compact bank swells as it becomes loose. Alternate sweep order.
// Most of the bed is at rest: a sweep only looks at cells whose surroundings
// changed since it last did, which gives the same result as looking at all.
extern "C" void slump(
    int w,
    int h,
    double cell,
    double* z,
    double* loose,
    const unsigned char* fixed,
    int passes,
    double floor_z,
    const double* loose_repose_slope,  // of each cell, rise over run
    double compact_repose_slope,
    double ratio,
    double mix,
    double fall_damage_per_m,
    const double* cohesion_heads,
    double settle_share,
    double* damage,
    double* returned)
{
    // ratio is loose over compact density (parameters.json).
    std::vector<unsigned char> awake(w * h, 0);
    wakeSteep(awake, w, h, cell, z, loose_repose_slope);
    // The feet of banks as the ground lies before anything slides.
    const std::vector<double> ground(z, z + w * h);
    const std::vector<double> cover(loose, loose + w * h);
    const std::vector<double> moved_before(damage, damage + w * h);
    std::vector<double> toe(w * h, UNKNOWN);
    for (int it = 0; it < passes; it++)
    {
        bool changed = false;
        for (int k = 0; k < w * h; k++)
        {
            int i = it % 2 ? w * h - 1 - k : k;
            if (!awake[i])
            {
                continue;
            }
            awake[i] = 0;
            if (fixed[i])
            {
                continue;
            }
            for (int off : {1, w, w + 1, w - 1})
            {
                if (i + off >= w * h ||
                    (i % w == w - 1 && off != w && off != w - 1) ||
                    (i % w == 0 && off == w - 1) || fixed[i + off])
                {
                    continue;
                }
                int a = i, b = i + off;
                if (z[a] < z[b])
                {
                    std::swap(a, b);
                }
                double dx = cell * ((off == 1 || off == w) ? 1 : 1.41421356);
                if (z[a] - z[b] - dx * loose_repose_slope[a] < .00015)
                {
                    continue;
                }
                if (toe[a] == UNKNOWN)
                {
                    toe[a] = heapFoot(
                        ground.data(),
                        1,
                        fixed,
                        a,
                        w,
                        h,
                        cell,
                        cover[a],
                        moved_before[a],
                        loose_repose_slope[a],
                        compact_repose_slope,
                        ratio,
                        cohesion_heads);
                }
                double depth = slideDepth(
                    z[a] - z[b],
                    dx,
                    z[a] - toe[a],
                    loose[a],
                    damage[a],
                    loose_repose_slope[a],
                    compact_repose_slope,
                    ratio,
                    cohesion_heads);
                if (depth <= 0)
                {
                    continue;
                }
                SoilTransfer moved = takeSoil(
                    z[a],
                    loose[a],
                    damage[a],
                    returned[a],
                    depth,
                    floor_z,
                    mix,
                    depth * fall_damage_per_m,
                    ratio,
                    true,
                    settle_share);
                damage[b] += moved.damaged;
                returned[b] += moved.returned;
                z[b] += moved.height;
                loose[b] += moved.mobile;
                wake(awake, a, w);
                wake(awake, b, w);
                changed = true;
            }
        }
        if (!changed)
        {
            break;
        }
    }
}

// The pressure (Pa) that some cells of the bed bear under a strip of that width.
extern "C" void groundStrength(
    int w,
    int h,
    double cell,
    const double* z,
    const double* loose,
    const double* damage,
    const double* loose_repose_slope,
    const unsigned char* fixed,
    double compact_repose_slope,
    double ratio,
    const double* cohesion_heads,
    double weight,
    double width,
    int count,
    const int64_t* cells,
    double* strength)
{
    for (int k = 0; k < count; k++)
    {
        int i = (int)cells[k];
        strength[k] = bearingCapacity(
            z[i] - bankFoot(z, 1, fixed, i, w, h),
            loose[i],
            damage[i],
            loose_repose_slope[i],
            compact_repose_slope,
            ratio,
            cohesion_heads,
            weight,
            width,
            cell * BANK_REACH);
    }
}

// The colours of ray hits (surface.h). pixels are their sizes on the surface.
extern "C" void paint(
    const Look* look,
    int count,
    const V* points,
    const V* normals,
    const V* rays,
    const int* ids,
    const float* pixels,
    const float* lit,
    V* rgb,
    int threads)
{
    parallelFor(
        count,
        threads,
        [&](int i)
        {
            rgb[i] = paintSurface(
                *look,
                points[i],
                normals[i],
                rays[i],
                ids[i],
                pixels[i],
                lit + LAMPS * i,
                1);
        });
}

// The sky each cell of a window of the bed sees (skyShare), in place.
extern "C" void skyShares(
    const float* surface,
    const float* bed,
    int w,
    int h,
    int left,
    int top,
    int right,
    int bottom,
    float* sky,
    int threads)
{
    parallelFor(
        (bottom - top) * (right - left),
        threads,
        [&](int i)
        {
            int x = left + i % (right - left), y = top + i / (right - left);
            sky[y * w + x] = skyShare(surface, bed, w, h, x, y);
        });
}

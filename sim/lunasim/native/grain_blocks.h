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

/* The CPU's work on a block of grains at once (grain_motion.h), and on the
   nodes between their steps. grains.cpp includes this once for every kind of
   processor, each time in a namespace of its own. */

#include "grain_motion.h"

using Block = GrainOf<Reals>;
constexpr int BLOCK_GRAINS = sizeof(Reals) / sizeof(float);

/* Adds the whole parts of four values to a node. */
GRAIN_FN void addTo(GrainNode& node, const Lanes& value)
{
#ifdef __x86_64__
    // Spelled out, because GCC takes detours through memory.
    const __m128 later = _mm_movehl_ps(value, value);
    const __m128i mass_x = _mm_set_epi64x(
        _mm_cvttss_si64(_mm_shuffle_ps(value, value, 1)),
        _mm_cvttss_si64(value));
    const __m128i y_z = _mm_set_epi64x(
        _mm_cvttss_si64(_mm_shuffle_ps(later, later, 1)),
        _mm_cvttss_si64(later));
    __m128i* sums = (__m128i*)&node;
    _mm_store_si128(sums, _mm_add_epi64(_mm_load_si128(sums), mass_x));
    _mm_store_si128(sums + 1, _mm_add_epi64(_mm_load_si128(sums + 1), y_z));
#else
    node.mass += (long long)value[0];
    node.x += (long long)value[1];
    node.y += (long long)value[2];
    node.z += (long long)value[3];
#endif
}

/* The same for values below 2^51. */
GRAIN_FN void addSmallTo(GrainNode& node, const Lanes& value)
{
#ifdef __AVX2__
    // AVX2 cannot turn floats into 64-bit integers. But added to this number,
    // the last bits of a double count ones.
    const __m256d ones = _mm256_set1_pd(0x1.8p52);
    const __m128 whole =
        _mm_round_ps(value, _MM_FROUND_TO_ZERO | _MM_FROUND_NO_EXC);
    const __m256d counted = _mm256_add_pd(_mm256_cvtps_pd(whole), ones);
    const __m256i bits = _mm256_sub_epi64(
        _mm256_castpd_si256(counted),
        _mm256_castpd_si256(ones));
    __m256i* sums = (__m256i*)&node;
    _mm256_storeu_si256(sums, _mm256_add_epi64(_mm256_loadu_si256(sums), bits));
#else
    addTo(node, value);
#endif
}

/* Whether everything the grains give their nodes is below 2^51: a grain of a
   gram would have to do 100 km/s. */
GRAIN_FN bool isSmall(const PushOf<Reals>& push, const GrainStep& s)
{
    const Reals limit = Reals{} + 0x1p51f / GRAIN_FIXED;
    Wholes small = ~Wholes{};
    for (int i = 0; i < 4; ++i)
    {
        Reals most = larger<Reals>(push.still[i], -push.still[i]);
        for (const auto& per_m : push.per_m)
        {
            // No node is further than a cell and a half.
            most += 1.5f * s.cell * larger<Reals>(per_m[i], -per_m[i]);
        }
        small &= most < limit;
    }
    for (int lane = 0; lane < BLOCK_GRAINS; ++lane)
    {
        if (!small[lane])
        {
            return false;
        }
    }
    return true;
}

/* The nodes around the grains of a block: the first one of each grain, how far the
   three along each axis are, in cells, and their weights. */
struct Neighbours
{
    Wholes first;
    Reals distance[3][3];
    Reals weight[3][3];
};

template<class Node>
GRAIN_FN Neighbours
    neighboursOf(const Block& g, const Box<Node>& box, const GrainStep& s)
{
    Neighbours near;
    Wholes base[3];
    for (int axis = 0; axis < 3; ++axis)
    {
        const SplineOf<Reals> spline =
            splineAt(g.position[axis], 1.0f / s.cell);
        base[axis] = spline.base - box.first[axis];
        for (int i = 0; i < 3; ++i)
        {
            near.distance[axis][i] = (float)i - spline.offset;
            near.weight[axis][i] = spline.weight[i];
        }
    }
    near.first = base[0] * box.row_size + base[1] * box.column_size + base[2];
    return near;
}

GRAIN_FN Lanes laneOf(const Reals (&rows)[4], int lane)
{
    return Lanes{rows[0][lane], rows[1][lane], rows[2][lane], rows[3][lane]};
}

/* Add the first count grains' mass and momentum to their nodes. */
template<bool SMALL>
GRAIN_FN void scatterLanes(
    const PushOf<Reals>& push,
    const Neighbours& near,
    int count,
    const Box<GrainNode>& box,
    const GrainStep& s)
{
    Reals reach[3][3], weight[3][3][3];
    for (int i = 0; i < 9; ++i)
    {
        reach[i / 3][i % 3] = near.distance[i / 3][i % 3] * s.cell;
        const Reals across = near.weight[0][i / 3] * near.weight[1][i % 3];
        for (int k = 0; k < 3; ++k)
        {
            weight[i / 3][i % 3][k] = across * near.weight[2][k] * GRAIN_FIXED;
        }
    }
    for (int lane = 0; lane < count; ++lane)
    {
        const Lanes still = laneOf(push.still, lane);
        const Lanes per_x = laneOf(push.per_m[0], lane);
        const Lanes per_y = laneOf(push.per_m[1], lane);
        const Lanes per_z = laneOf(push.per_m[2], lane);
        const Lanes by_y[3] = {
            per_y * reach[1][0][lane],
            per_y * reach[1][1][lane],
            per_y * reach[1][2][lane]};
        const Lanes by_z[3] = {
            per_z * reach[2][0][lane],
            per_z * reach[2][1][lane],
            per_z * reach[2][2][lane]};
        for (int i = 0; i < 3; ++i)
        {
            const Lanes at_x = still + per_x * reach[0][i][lane];
            for (int j = 0; j < 3; ++j)
            {
                const Lanes at_y = at_x + by_y[j];
                GrainNode* row = box.nodes + near.first[lane] +
                                 i * box.row_size + j * box.column_size;
                for (int k = 0; k < 3; ++k)
                {
                    const Lanes value =
                        (at_y + by_z[k]) * weight[i][j][k][lane];
                    SMALL ? addSmallTo(row[k], value) : addTo(row[k], value);
                }
            }
        }
    }
}

/* The velocity around one grain, and its products with the distance along each
   axis: sums over the 27 nodes, always in the same order. */
struct Around
{
    Lanes sum, by[3];
};

GRAIN_FN Around velocityAround(
    const Lanes* nodes,
    const Neighbours& near,
    const Reals (&weight)[3][3][3],
    int lane,
    int row_size,
    int column_size)
{
    const Lanes one = Lanes{} + 1.0f;
    Lanes far[3][3];
    for (int i = 0; i < 9; ++i)
    {
        far[i / 3][i % 3] = one * near.distance[i / 3][i % 3][lane];
    }
#ifdef __AVX2__
    // Two of the four sums at once.
    Floats still_x{}, y_z{};
    for (int i = 0; i < 3; ++i)
    {
        const Floats one_x = _mm256_set_m128(far[0][i], one);
        for (int j = 0; j < 3; ++j)
        {
            const Lanes* row = nodes + i * row_size + j * column_size;
            for (int k = 0; k < 3; ++k)
            {
                const Floats u =
                    _mm256_broadcast_ps(row + k) * weight[i][j][k][lane];
                still_x += u * one_x;
                y_z += u * _mm256_set_m128(far[2][k], far[1][j]);
            }
        }
    }
    return Around{
        _mm256_castps256_ps128(still_x),
        {_mm256_extractf128_ps(still_x, 1),
                   _mm256_castps256_ps128(y_z),
                   _mm256_extractf128_ps(y_z, 1)}
    };
#else
    Around a{};
    for (int i = 0; i < 3; ++i)
    {
        for (int j = 0; j < 3; ++j)
        {
            const Lanes* row = nodes + i * row_size + j * column_size;
            for (int k = 0; k < 3; ++k)
            {
                const Lanes u = row[k] * weight[i][j][k][lane];
                a.sum += u;
                a.by[0] += u * far[0][i];
                a.by[1] += u * far[1][j];
                a.by[2] += u * far[2][k];
            }
        }
    }
    return a;
#endif
}

/* Move the first count grains with the nodes around them, and deform them. */
GRAIN_FN void gatherLanes(
    Block& g,
    const Neighbours& near,
    int count,
    const Box<const Lanes>& box,
    const GrainStep& s)
{
    Reals weight[3][3][3];
    for (int i = 0; i < 9; ++i)
    {
        const Reals across = near.weight[0][i / 3] * near.weight[1][i % 3];
        for (int k = 0; k < 3; ++k)
        {
            weight[i / 3][i % 3][k] = across * near.weight[2][k];
        }
    }
    Reals sum[3]{}, by[3][3]{};
    for (int lane = 0; lane < count; ++lane)
    {
        const Around a = velocityAround(
            box.nodes + near.first[lane],
            near,
            weight,
            lane,
            box.row_size,
            box.column_size);
        for (int axis = 0; axis < 3; ++axis)
        {
            sum[axis][lane] = a.sum[axis];
            by[0][axis][lane] = a.by[0][axis];
            by[1][axis][lane] = a.by[1][axis];
            by[2][axis][lane] = a.by[2][axis];
        }
    }
    moveGrain(g, s, sum, by);
}

GRAIN_FN void scatterBlock(
    const Block& g,
    int count,
    const Box<GrainNode>& box,
    const GrainStep& s)
{
    const PushOf<Reals> push = pushOf(g, s);
    const Neighbours near = neighboursOf(g, box, s);
    isSmall(push, s) ? scatterLanes<true>(push, near, count, box, s)
                     : scatterLanes<false>(push, near, count, box, s);
}

/* Work on count grains: move them if there is a velocity, then add them to the
   nodes if there are any. */
void moveBlocks(
    Block* blocks,
    int count,
    const Box<const Lanes>* velocity,
    const Box<GrainNode>* nodes,
    const GrainStep& s)
{
    const int num_blocks = (count + BLOCK_GRAINS - 1) / BLOCK_GRAINS;
    const int num_last = count - (num_blocks - 1) * BLOCK_GRAINS;
    for (int i = 0; i < num_blocks; ++i)
    {
        if (velocity)
        {
            gatherLanes(
                blocks[i],
                neighboursOf(blocks[i], *velocity, s),
                i + 1 < num_blocks ? BLOCK_GRAINS : num_last,
                *velocity,
                s);
        }
        // One block behind, so that the processor need not wait for the long
        // sums of this one.
        if (nodes && i > 0)
        {
            scatterBlock(blocks[i - 1], BLOCK_GRAINS, *nodes, s);
        }
    }
    if (nodes)
    {
        scatterBlock(blocks[num_blocks - 1], num_last, *nodes, s);
    }
}

/* Adds nodes to others, and empties them. */
void takeNodes(GrainNode* sums, GrainNode* nodes, int count)
{
    for (int i = 0; i < count; ++i)
    {
        sums[i].mass += nodes[i].mass;
        sums[i].x += nodes[i].x;
        sums[i].y += nodes[i].y;
        sums[i].z += nodes[i].z;
        nodes[i] = GrainNode{};
    }
}

/* What acts on the nodes of column i, j. */
void findKinds(
    NodeKind* kinds,
    const GrainColumn& column,
    const GrainStep& s,
    int i,
    int j)
{
    for (int k = 0; k < s.nz; ++k)
    {
        kinds[k] = kindOf(column, s, i, j, k);
    }
}

/* nodeVelocity of a node that nothing but gravity acts on. */
GRAIN_FN Lanes fallingVelocity(const GrainNode& node, const Lanes& gravity)
{
#ifdef __AVX2__
    // The reverse of addSmallTo, for sums below 2^51.
    const __m256i sums = _mm256_load_si256((const __m256i*)&node);
    const __m256i half = _mm256_set1_epi64x(1LL << 51);
    const __m256i outside = _mm256_srli_epi64(_mm256_add_epi64(sums, half), 52);
    if (_mm256_testz_si256(outside, outside))
    {
        const __m256d ones = _mm256_set1_pd(0x1.8p52);
        const __m256d counted = _mm256_castsi256_pd(
            _mm256_add_epi64(sums, _mm256_castpd_si256(ones)));
        const Lanes values = _mm256_cvtpd_ps(_mm256_sub_pd(counted, ones));
        // Mass, x, y, z over the mass, moved up to x, y, z, 0.
        const Lanes shares = values / _mm_shuffle_ps(values, values, 0);
        return (Lanes)_mm_srli_si128((__m128i)shares, 4) - gravity;
    }
#endif
    const float mass = (float)node.mass;
    return Lanes{
               (float)node.x / mass,
               (float)node.y / mass,
               (float)node.z / mass,
               0.0f} -
           gravity;
}

/* Turns the momentum of a column's nodes into velocities, and empties them.
   Returns the largest speed along an axis, m/s. */
float settleNodes(
    GrainNode* nodes,
    Lanes* velocity,
    const NodeKind* kinds,
    const GrainColumn& column,
    const GrainStep& s,
    int count)
{
    const Lanes gravity{0.0f, 0.0f, s.gravity * s.dt, 0.0f};
    Lanes fastest{};
    for (int k = 0; k < count; ++k)
    {
        Lanes v{};
        if (nodes[k].mass > 0)
        {
            v = kinds[k] == NodeKind::Free
                    ? fallingVelocity(nodes[k], gravity)
                    : nodeVelocity(nodes[k], kinds[k], column, s);
        }
        velocity[k] = v;
        nodes[k] = GrainNode{};
        const Lanes speed = v < 0.0f ? -v : v;
        fastest = fastest > speed ? fastest : speed;
    }
    return larger(larger(fastest[0], fastest[1]), fastest[2]);
}

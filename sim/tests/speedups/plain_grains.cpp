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
/* The plain loop over the grains, one value at a time. tests/speedups/test_grains_native.py holds grains.cpp to its bits. */
#ifdef __clang__
    #pragma STDC FP_CONTRACT OFF
#endif

#include "../../lunasim/native/grains.h"
#include "../../lunasim/native/grain_motion.h"

#include <vector>

namespace
{

Lanes lanesAt(const float (&a)[4]) { return Lanes{a[0], a[1], a[2], a[3]}; }

/* Add a grain's mass and momentum to its 27 nodes. */
void scatterGrain(const Grain& g, const GrainStep& s, GrainNode* nodes)
{
    const float inverse = 1.0f / s.cell;
    const SplineOf<float> sx = splineAt(g.position[0], inverse);
    const SplineOf<float> sy = splineAt(g.position[1], inverse);
    const SplineOf<float> sz = splineAt(g.position[2], inverse);
    const PushOf<float> push = pushOf(g, s);
    const Lanes still = lanesAt(push.still);
    const Lanes per_x = lanesAt(push.per_m[0]);
    const Lanes per_y = lanesAt(push.per_m[1]);
    const Lanes per_z = lanesAt(push.per_m[2]);
    for (int i = 0; i < 3; ++i)
    {
        const Lanes at_x = still + per_x * (((float)i - sx.offset) * s.cell);
        for (int j = 0; j < 3; ++j)
        {
            const Lanes at_y = at_x + per_y * (((float)j - sy.offset) * s.cell);
            const float wxy = sx.weight[i] * sy.weight[j];
            const int row =
                ((sx.base + i) * s.ny + sy.base + j) * s.nz + sz.base;
            for (int k = 0; k < 3; ++k)
            {
                const float rz = ((float)k - sz.offset) * s.cell;
                const float w = wxy * sz.weight[k] * GRAIN_FIXED;
                const Lanes value = (at_y + per_z * rz) * w;
                GrainNode& node = nodes[row + k];
                node.mass += (long long)value[0];
                node.x += (long long)value[1];
                node.y += (long long)value[2];
                node.z += (long long)value[3];
            }
        }
    }
}

/* Read the grid back, move the grain and deform it. */
void gatherGrain(Grain& g, const Lanes* velocity, const GrainStep& s)
{
    const float inverse = 1.0f / s.cell;
    const SplineOf<float> sx = splineAt(g.position[0], inverse);
    const SplineOf<float> sy = splineAt(g.position[1], inverse);
    const SplineOf<float> sz = splineAt(g.position[2], inverse);
    // The velocity, and its products with the distance along each axis.
    Lanes sum{}, by_x{}, by_y{}, by_z{};
    for (int i = 0; i < 3; ++i)
    {
        const float rx = (float)i - sx.offset;
        for (int j = 0; j < 3; ++j)
        {
            const float ry = (float)j - sy.offset;
            const float wxy = sx.weight[i] * sy.weight[j];
            const int row =
                ((sx.base + i) * s.ny + sy.base + j) * s.nz + sz.base;
            for (int k = 0; k < 3; ++k)
            {
                const float rz = (float)k - sz.offset;
                const float w = wxy * sz.weight[k];
                const Lanes u = velocity[row + k] * w;
                sum = sum + u;
                by_x = by_x + u * rx;
                by_y = by_y + u * ry;
                by_z = by_z + u * rz;
            }
        }
    }
    const float v[3] = {sum[0], sum[1], sum[2]};
    const float by[3][3] = {
        {by_x[0], by_x[1], by_x[2]},
        {by_y[0], by_y[1], by_y[2]},
        {by_z[0], by_z[1], by_z[2]}
    };
    moveGrain(g, s, v, by);
}

}  // namespace



extern "C" void plainGrains(
    Grain* grains,
    int count,
    const GrainStep* step,
    const GrainColumn* columns,
    int substeps)
{
    const GrainStep& s = *step;
    std::vector<Lanes> velocity((size_t)s.nx * s.ny * s.nz);
    for (int n = 0; n < substeps; ++n)
    {
        std::vector<GrainNode> nodes(velocity.size());
        for (int g = 0; g < count; ++g)
        {
            scatterGrain(grains[g], s, nodes.data());
        }
        for (int i = 0; i < s.nx * s.ny * s.nz; ++i)
        {
            const int column = i / s.nz;
            const NodeKind kind = kindOf(
                columns[column],
                s,
                column / s.ny,
                column % s.ny,
                i % s.nz);
            velocity[i] = nodeVelocity(nodes[i], kind, columns[column], s);
        }
        for (int g = 0; g < count; ++g)
        {
            gatherGrain(grains[g], velocity.data(), s);
        }
    }
}

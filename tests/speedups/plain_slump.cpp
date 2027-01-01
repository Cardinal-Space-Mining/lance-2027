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
/* The plain sweeps of sliding soil: every pair of cells, every time.
   tests/speedups/test_slide_skip.py holds the skipping sweeps of trace.cpp to its
   bits. */
#include "../../lunasim/native/geometry.h"

#include <algorithm>
#include <vector>

extern "C" void slump(
    int w,
    int h,
    double cell,
    double* z,
    double* loose,
    const unsigned char* fixed,
    int passes,
    double floorZ,
    const double* slope,
    double compactSlope,
    double ratio,
    double mix,
    double fallDamage,
    const double* heads,
    double settleShare,
    double* damage,
    double* returned)
{
    const std::vector<double> ground(z, z + w * h);
    const std::vector<double> cover(loose, loose + w * h);
    const std::vector<double> moved_before(damage, damage + w * h);
    for (int pass = 0; pass < passes; ++pass)
    {
        for (int k = 0; k < w * h; ++k)
        {
            const int i = pass % 2 ? w * h - 1 - k : k;
            const int x = i % w, y = i / w;
            const int steps[4][2] = {
                { 1, 0},
                { 0, 1},
                { 1, 1},
                {-1, 1}
            };
            for (const auto& [dx, dy] : steps)
            {
                if (x + dx < 0 || x + dx >= w || y + dy >= h)
                {
                    continue;
                }
                int upper = i, lower = i + dy * w + dx;
                if (fixed[upper] || fixed[lower])
                {
                    continue;
                }
                if (z[upper] < z[lower])
                {
                    std::swap(upper, lower);
                }
                const int a = upper, b = lower;
                const double depth = slideDepth(
                    z[a] - z[b],
                    cell * (dx && dy ? 1.41421356 : 1),
                    z[a] - heapFoot(
                               ground.data(),
                               1,
                               fixed,
                               a,
                               w,
                               h,
                               cell,
                               cover[a],
                               moved_before[a],
                               slope[a],
                               compactSlope,
                               ratio,
                               heads),
                    loose[a],
                    damage[a],
                    slope[upper],
                    compactSlope,
                    ratio,
                    heads);
                if (depth <= 0)
                {
                    continue;
                }
                const SoilTransfer moved = takeSoil(
                    z[a],
                    loose[a],
                    damage[a],
                    returned[a],
                    depth,
                    floorZ,
                    mix,
                    depth * fallDamage,
                    ratio,
                    true,
                    settleShare);
                damage[b] += moved.damaged;
                returned[b] += moved.returned;
                z[b] += moved.height;
                loose[b] += moved.mobile;
            }
        }
    }
}

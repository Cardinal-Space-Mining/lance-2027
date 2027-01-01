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

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>

// Query only mobile cells in narrow gaps. Return to the full distance
// transform for deep pockets so the local search has bounded cost.
extern "C" int spillTargets(
    int w,
    int h,
    const unsigned char* roomy,
    const unsigned char* belts,
    int reach,
    int count,
    const int32_t* rows,
    const int32_t* cols,
    int32_t* targetRows,
    int32_t* targetCols,
    unsigned char* beside)
{
    constexpr int radius = 24;
    for (int i = 0; i < count; ++i)
    {
        const int x = cols[i], y = rows[i];
        int best = radius * radius;
        int bx = w, by = h;
        if (x < 0 || y < 0 || x >= w || y >= h)
        {
            return 0;
        }
        // Visit nearby columns first. SciPy breaks distance ties by
        // choosing the lower column, then the lower row.
        for (int dx = 0; dx * dx <= best && dx <= radius; ++dx)
        {
            for (int col : {x - dx, x + dx})
            {
                if (col < 0 || col >= w)
                {
                    continue;
                }
                for (int dy = 0; dx * dx + dy * dy <= best; ++dy)
                {
                    int row = y - dy;
                    if (row < 0 || !roomy[row * w + col])
                    {
                        row = y + dy;
                        if (row >= h || !roomy[row * w + col])
                        {
                            continue;
                        }
                    }
                    int dist = dx * dx + dy * dy;
                    if (dist < best || col < bx)
                    {
                        best = dist;
                        bx = col;
                        by = row;
                    }
                    break;
                }
                if (!dx)
                {
                    break;
                }
            }
        }
        if (bx == w)
        {
            return 0;
        }
        targetCols[i] = bx;
        targetRows[i] = by;
        // Repeated cross dilation is a Manhattan ball.
        beside[i] = 0;
        for (int row = std::max(0, y - reach);
             row <= std::min(h - 1, y + reach);
             ++row)
        {
            int span = reach - std::abs(row - y);
            int left = std::max(0, x - span), right = std::min(w - 1, x + span);
            if (std::memchr(belts + row * w + left, 1, right - left + 1))
            {
                beside[i] = 1;
                break;
            }
        }
    }
    return 1;
}

// Neither compiler may fuse multiplications with additions here: the results
// would depend on the machine.
#if defined(__clang__)
    #pragma clang fp contract(off)
#elif defined(__GNUC__)
    #pragma GCC optimize("fp-contract=off")
#endif

// The cells under two bands along the robot, each halfWidth to either side of
// its line and between rear and front.
extern "C" void underBands(
    size_t count,
    const double* along,
    const double* across,
    double halfGauge,
    double halfWidth,
    double rear,
    double front,
    unsigned char* mask)
{
    for (size_t i = 0; i < count; ++i)
    {
        const double offset = std::abs(std::abs(across[i]) - halfGauge);
        mask[i] = (offset < halfWidth) & (along[i] > rear) & (along[i] < front);
    }
}

// Which cells no soil slides into (settling.py, standing_cells): rigid ones,
// and those where a belt or, behind the middle of a working robot, the hull
// stands in the soil.
extern "C" void slumpMask(
    int w,
    int h,
    int stride,
    const double* z,
    const double* plane,
    const double* limit,
    const double* along,
    const unsigned char* belt,
    const unsigned char* fixed,
    double headroom,
    bool behind,
    unsigned char* mask)
{
    for (int y = 0; y < h; ++y)
    {
        for (int x = 0; x < w; ++x)
        {
            const int i = y * w + x;
            const double clear = plane[i] - z[y * stride + x];
            const bool hull =
                (clear + limit[i] <= headroom) & (!behind | (along[i] < 0));
            const unsigned char locked = fixed[y * stride + x];
            mask[i] = locked | (belt[i] & (clear < headroom)) | hull;
        }
    }
}

// Scatter all layers in one pass. Multiple sources can land in the same
// cell, so retain NumPy add.at's row-major order and separate rounding
// of multiplication and addition. Heap shares also reset local repose.
extern "C" int scatterSoil(
    int width,
    int height,
    int stride,
    int sources,
    int destinations,
    const intptr_t* rows,
    const intptr_t* cols,
    const double* shares,
    const double* bulk,
    const double* mobile,
    const double* broken,
    const double* recut,
    double* z,
    double* loose,
    double* damage,
    double* returned,
    double* deposited,
    double* peak,
    double* repose,
    const double* initialRepose,
    double resetDepth)
{
    for (int source = 0; source < sources; ++source)
    {
        for (int k = 0; k < destinations; ++k)
        {
            const int j = source * destinations + k;
            if (rows[j] < 0 || rows[j] >= height || cols[j] < 0 ||
                cols[j] >= width)
            {
                return 0;
            }
            const int i = rows[j] * stride + cols[j];
            const double share = shares[j];
            const double depth = bulk[source] * share;
            z[i] += depth;
            loose[i] += mobile[source] * share;
            damage[i] += broken[source] * share;
            returned[i] += recut[source] * share;
            deposited[i] += depth;
            if (repose && share > 0)
            {
                repose[i] = initialRepose[i];
                peak[i] = 0.;
            }
            else if (!repose && depth > resetDepth)
            {
                peak[i] = 0.;
            }
        }
    }
    return 1;
}

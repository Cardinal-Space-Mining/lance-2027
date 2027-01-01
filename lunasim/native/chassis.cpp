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
#include <limits>

// Each profile plate has inclusive bounds in the chassis frame. The
// hopper, guard and parked cutter each have a varying height. Evaluate
// those only at cells covered by the corresponding plate.
#if defined(__clang__)
    #pragma clang fp contract(off)
#elif defined(__GNUC__)
    #pragma GCC optimize("fp-contract=off")
#endif
static inline bool covers(const double* bounds, double u, double side)
{
    return u >= bounds[0] && u <= bounds[1] && side >= bounds[2] &&
           side <= bounds[3];
}

extern "C" void lowerEnvelope(
    size_t count,
    const double* along,
    const double* across,
    double* result,
    size_t plates,
    const double* fixed,
    const double* bounds,
    const double* hopper,
    const double* guard,
    const double* teeth,
    bool circular)
{
    for (size_t i = 0; i < count; ++i)
    {
        double u = along[i], side = std::abs(across[i]);
        double height = std::numeric_limits<double>::infinity();
        if (covers(bounds, u, side))
        {
            for (size_t k = 0; k < plates; ++k)
            {
                const double* plate = fixed + 5 * k;
                if (covers(plate, u, side))
                {
                    height = std::min(height, plate[4]);
                }
            }
            if (covers(hopper, u, side))
            {
                const double floor = hopper[4] - (u - hopper[5]) * hopper[6];
                height = std::min(height, floor);
            }
            if (covers(guard, u, side))
            {
                const double floor =
                    guard[4] - guard[5] * (u - guard[6] - guard[7]) + guard[8];
                height = std::min(height, floor);
            }
            if (teeth && covers(teeth, u, side))
            {
                const double dx = u - teeth[5] - teeth[6];
                const double offset =
                    circular ? -std::sqrt(std::max(0., teeth[7] - dx * dx))
                             : teeth[7] * (dx * dx);
                height = std::min(height, teeth[4] + offset);
            }
        }
        result[i] = height;
    }
}

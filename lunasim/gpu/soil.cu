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

/* CUDA ground deformation and material exchange for LANCE.
 * Physical constants (COMPACT_KG_PER_CELL_M, LOOSE_KG_PER_CELL_M, ...) come
 * from parameters.json: cuda_backend.parameter_constants() defines them
 * ahead of this source. */
// Local soil window in metres. Double precision keeps the material budget
// stable over repeated excavations. One block owns each track footprint.
struct Column
{
    double z, loose, peak, track, damage, returned, deposited, mobilized;
    __device__ SoilTransfer take(double depth, double work, bool slide = false)
    {
        double removed = fmin(depth, z + .45);
        SoilTransfer moved = takeSoil(
            z,
            loose,
            damage,
            returned,
            depth,
            -.45,
            SOIL_MIX,
            work,
            SOIL_RATIO,
            slide,
            slide ? SOIL_SETTLE_SHARE : 0.);
        if (removed > .001)
        {
            peak = 0;
        }
        return moved;
    }
    __device__ void add(SoilTransfer moved)
    {
        z += moved.height;
        loose += moved.mobile;
        damage += moved.damaged;
        returned += moved.returned;
        if (moved.height > .0005)
        {
            peak = 0;
        }
    }
};
struct Step
{
    double x, y, c, s, base, dx, dy, velocity, omega, left, right, travelL,
        travelR, dt;
    double load[2], offset[2][NUM_SUPPORT_STATIONS], originX, originY,
        trackMobility;
    __device__ double u(int i, int w) const
    {
        return c * (.01 * (i % w) - x) + s * (.01 * (i / w) - y);
    }
    __device__ double v(int i, int w) const
    {
        return c * (.01 * (i / w) - y) - s * (.01 * (i % w) - x);
    }
};
__device__ double reduce256(double x)
{
    __shared__ double work[256];
    int t = threadIdx.x;
    work[t] = x;
    __syncthreads();
    for (int k = 128; k; k >>= 1)
    {
        if (t < k)
        {
            work[t] += work[t + k];
        }
        __syncthreads();
    }
    double total = work[0];
    __syncthreads();
    return total;
}
// Pressure under a shoe `sunk` metres into soil that has borne as much as sinks it by
// `borne`. It gives little until it bears more, and gives way at its strength.
__device__ double
    shoePressure(double stiffness, double borne, double strength, double sunk)
{
    if (sunk <= 0)
    {
        return 0;
    }
    double pressure = sunk < REBOUND_M
                          ? stiffness * pow(borne + REBOUND_M, SINKAGE_POWER) *
                                sunk / REBOUND_M
                          : stiffness * pow(borne + sunk, SINKAGE_POWER);
    return fmin(pressure, strength);
}
constexpr double CREEP_MPS = .02;
// The cells under a belt, by where they are along and across it.
struct Bin
{
    double count, room;
    // For the soil that moves across (0) and along (1) the belt: what is torn loose here,
    // later how much of that passes all bins after this one; and what lands here.
    double dragged[2], landed[2];
};
// The most lines of cells in either direction.
constexpr int NUM_LINES = NUM_ROWS > NUM_COLUMNS ? NUM_ROWS : NUM_COLUMNS;
#define SOIL_ARGS                                                          \
    Column *a, const unsigned char *fixed, int w, int h, const Step *plan, \
        double *heaps
extern "C" __global__ void press(
    SOIL_ARGS,
    const double* surface,
    const double* feet,
    const double* loose_repose_slope,
    Bin* footprints)
{
    int t = threadIdx.x;
    Step p = *plan;
    double side = blockIdx.x ? -1. : 1.;
    if (p.load[blockIdx.x] < 1.)
    {
        return;
    }
    double travel = blockIdx.x ? p.travelR : p.travelL;
    double slip = (blockIdx.x ? p.right : p.left) -
                  (p.velocity - p.omega * side * HALF_GAUGE_M);
    __shared__ int num, cells[1024];
    // Two more arrays than quantities: the second half reuses them.
    __shared__ double height[1024], k[1024], borne[1024], strength[1024];
    if (!t)
    {
        num = 0;
    }
    __syncthreads();
    for (int i = t; i < w * h; i += 256)
    {
        double u = p.u(i, w), v = p.v(i, w);
        if (fabs(u) >= CONTACT_HALF_LENGTH_M ||
            fabs(v - side * HALF_GAUGE_M) >= SHOE_HALF_WIDTH_M || fixed[i])
        {
            continue;
        }
        int j = atomicAdd(&num, 1);
        cells[j] = i;
        double phase = u + travel;
        bool cleat = phase - CLEAT_PITCH_M * floor(phase / CLEAT_PITCH_M) <
                     CLEAT_LENGTH_M;
        double pos = fmin(
            NUM_SUPPORT_STATIONS - 1.,
            fmax(0., (u - SUPPORT_FIRST_X_M) * SUPPORT_STATIONS_PER_M));
        int left = min(NUM_SUPPORT_STATIONS - 2, int(pos));
        const double* offsets = p.offset[blockIdx.x];
        double sag =
            offsets[left] + (pos - left) * (offsets[left + 1] - offsets[left]);
        height[j] = a[i].z - (p.base + p.dx * u + p.dy * v) - sag +
                    CLEAT_HEIGHT_M * cleat;
        double scale = SINKAGE_FIRM_M +
                       SINKAGE_LOOSE_M * fmin(a[i].loose / LOOSE_DEEP_M, 1.);
        double peak = a[i].peak < FLOWING_PA ? a[i].peak : 0.;
        k[j] = SINKAGE_PA / pow(scale, SINKAGE_POWER);
        borne[j] = scale * pow(peak / SINKAGE_PA, 1 / SINKAGE_POWER);
        const double heads[3] = {HEAD_MOVED, HEAD_LOOSE, HEAD_FIRM};
        strength[j] = bearingCapacity(
            a[i].z - feet[i],
            a[i].loose,
            a[i].damage,
            loose_repose_slope[i],
            COMPACT_REPOSE_SLOPE,
            SOIL_RATIO,
            heads,
            SOIL_WEIGHT,
            2 * SHOE_HALF_WIDTH_M,
            .01 * BANK_REACH);
    }
    __syncthreads();
    if (!num)
    {
        return;
    }
    __shared__ double bounds[2];
    if (!t)
    {
        double lo = 1., hi = -1.;
        for (int j = 0; j < num; j++)
        {
            lo = fmin(lo, -height[j]);
            hi = fmax(hi, .08 - height[j]);
        }
        bounds[0] = lo;
        bounds[1] = hi;
    }
    __syncthreads();
    double lo = bounds[0], hi = bounds[1], mid = 0;
    for (int it = 0; it < 15; it++)
    {
        mid = (lo + hi) / 2;
        double total = 0;
        for (int j = t; j < num; j += 256)
        {
            total += shoePressure(k[j], borne[j], strength[j], mid + height[j]);
        }
        if (reduce256(total) * .0001 > p.load[blockIdx.x])
        {
            hi = mid;
        }
        else
        {
            lo = mid;
        }
    }
    // Match sim/treads.py. First the shoes sink in and tear soil loose. From here on
    // height is the room below the soles, k the soil that moves and borne the work on it.
    // Then that soil moves across (0) and along (1) the belt, the way the shoes slide, and
    // falls into the room it finds on its way.
    Bin* bins = footprints + blockIdx.x * NUM_ROWS * NUM_COLUMNS;
    __shared__ double fallen[4][2][NUM_LINES];
    for (int n = t; n < NUM_ROWS * NUM_COLUMNS; n += 256)
    {
        bins[n] = {};
    }
    for (int n = t; n < NUM_LINES; n += 256)
    {
        for (int part = 0; part < 4; part++)
        {
            fallen[part][0][n] = fallen[part][1][n] = 0;
        }
    }
    __syncthreads();
    auto rowOf = [&](int i)
    { return int((p.u(i, w) + CONTACT_HALF_LENGTH_M) / .01); };
    auto columnOf = [&](int i)
    {
        return int((p.v(i, w) - side * HALF_GAUGE_M + SHOE_HALF_WIDTH_M) / .01);
    };
    double skid = fabs(p.omega) * CONTACT_HALF_LENGTH_M;
    double spin =
        fmax(0., fabs(slip) - skid) /
        fmax(
            fabs(slip) + fabs(p.velocity - p.omega * side * HALF_GAUGE_M),
            1e-12);
    // The shares of a cell's moving soil that go across and along the belt.
    auto shareOf = [&](double u, int way)
    {
        double shear = fabs(p.omega * (u - TURN_CENTER_X_M));
        double across =
            (shear + CREEP_MPS) / (shear + fabs(slip) + 2 * CREEP_MPS);
        return way ? (1 - spin) * (1 - across) : across;
    };
    auto isCleat = [&](double u)
    {
        double phase = u + travel;
        return phase - CLEAT_PITCH_M * floor(phase / CLEAT_PITCH_M) <
               CLEAT_LENGTH_M;
    };
    double settling = -expm1(-p.dt / BEARING_TIME_S);
    for (int j = t; j < num; j += 256)
    {
        int i = cells[j];
        double u = p.u(i, w), shear = fabs(p.omega * (u - TURN_CENTER_X_M));
        bool cleat = isCleat(u);
        double depth = fmax(0., mid + height[j]);
        double pressure = shoePressure(k[j], borne[j], strength[j], depth);
        double sunk = fmax(0., depth - REBOUND_M);
        double old = a[i].peak < FLOWING_PA ? a[i].peak : 0.;
        double fresh = fmax(0., pressure - old) / fmax(pressure, 1.);
        a[i].peak = fmax(a[i].peak, old + settling * fmax(0., pressure - old));
        // A bump that bears no more is crushed, however firm it is.
        double lowered = settling * sunk;
        lowered = pressure >= strength[j] ? lowered : fmin(lowered, a[i].loose);
        if (pressure > 50)
        {
            a[i].track = 1;
        }
        double mobility =
            fmin(1., a[i].loose / .065 + (shear + fabs(slip)) / .09);
        double entrain = .18 + .82 * mobility;
        double slide =
            SOIL_SCOUR_ACROSS * shear + SOIL_SCOUR_ALONG * fabs(slip);
        slide += .1 * SOIL_SCOUR_ACROSS * (fabs(slip) + shear) * fresh;
        double bite = fmin(1.6, pressure / 5200) * (.8 + .4 * cleat);
        double packed = fmax(0., 1. - a[i].loose / SOIL_MIX) *
                        fmax(0., 1. - a[i].damage / (2 * SOIL_MIX));
        double threshold = SOIL_YIELD * packed;
        double plastic = fmax(0., a[i].mobilized - threshold) / (1 - threshold);
        double work =
            plastic *
            (pressure * (LOOSE_REPOSE_SLOPE +
                         (COMPACT_REPOSE_SLOPE - LOOSE_REPOSE_SLOPE) * packed) +
             SOIL_COHESION * packed) *
            hypot(shear, slip) * p.dt / (2 * SOIL_MIX);
        double scour =
            pressure > 50 ? fmin(slide * p.dt * bite * plastic, .006) : 0;
        height[j] = fmax(0., CLEAT_HEIGHT_M * cleat - mid - height[j]);
        k[j] = p.trackMobility * entrain * scour + lowered;
        // The plug between the cleats goes with the packing, which is not kept.
        borne[j] = pressure > 50 ? work : -1 - work;
        Bin& bin = bins[rowOf(i) * NUM_COLUMNS + columnOf(i)];
        atomicAdd(&bin.count, 1.);
        atomicAdd(&bin.room, height[j]);
        for (int way = 0; way < 2; way++)
        {
            atomicAdd(&bin.dragged[way], shareOf(u, way) * k[j]);
        }
    }
    __syncthreads();
    for (int way = 0; way < 2; way++)
    {
        int length = way ? NUM_ROWS : NUM_COLUMNS;
        for (int n = t; n < (way ? NUM_COLUMNS : NUM_ROWS); n += 256)
        {
            double row = (n + .5) * .01 - CONTACT_HALF_LENGTH_M;
            bool forward =
                way ? slip < 0 : p.omega * (row - TURN_CENTER_X_M) > 0;
            auto along = [&](int step) -> Bin&
            {
                step = forward ? step : length - 1 - step;
                return bins
                    [way ? step * NUM_COLUMNS + n : n * NUM_COLUMNS + step];
            };
            double carried = 0, total = 0, passing = 1;
            for (int step = 0; step < length; step++)
            {
                Bin& bin = along(step);
                double falls = fmin(
                    fmin(1., bin.room / (fmax(bin.count, 1.) * DRAG_LAYER_M)),
                    bin.room / fmax(carried, 1e-12));
                double landed = falls * carried;
                carried += bin.dragged[way] - landed;
                total += landed;
                bin.landed[way] = landed;
                bin.dragged[way] = falls;
            }
            for (int step = length - 1; step >= 0; step--)
            {
                Bin& bin = along(step);
                double falls = bin.dragged[way];
                bin.dragged[way] = passing;
                passing *= 1 - falls;
                bin.landed[way] = bin.landed[way] > 0
                                      ? bin.landed[way] / (total * bin.room)
                                      : 0.;
            }
        }
    }
    __syncthreads();
    for (int j = t; j < num; j += 256)
    {
        int i = cells[j];
        double u = p.u(i, w), offset = p.v(i, w) - side * HALF_GAUGE_M;
        double shear = fabs(p.omega * (u - TURN_CENTER_X_M));
        bool pressed = borne[j] >= 0;
        double work = pressed ? borne[j] : -1 - borne[j];
        double packed = fmax(0., 1. - a[i].loose / SOIL_MIX) *
                        fmax(0., 1. - a[i].damage / (2 * SOIL_MIX));
        int line[2] = {rowOf(i), columnOf(i)};
        const Bin& bin = bins[line[0] * NUM_COLUMNS + line[1]];
        double into[2], kept = 0;
        for (int way = 0; way < 2; way++)
        {
            into[way] = shareOf(u, way) * (1 - bin.dragged[way]);
            kept += into[way];
        }
        // Read a snapshot so concurrent track blocks never sample a
        // partially updated destination.
        double plug = (1 - spin) * (CLEAT_HEIGHT_M / CLEAT_PITCH_M) * packed *
                      fabs(slip) / fmax(fabs(slip) + shear, 1e-12);
        int destination[3];
        double weight[3] = {};
        for (int edge = 0; edge < 3; edge++)
        {
            int sign = edge == 2 ? 0 : 2 * edge - 1;
            double share =
                sign ? (1 - plug) *
                           (.5 + sign * .46 *
                                     tanh(p.omega * (u - TURN_CENTER_X_M) * 14))
                     : plug;
            double lateral =
                sign ? sign * (SPOIL_EDGE_OFFSET_M + fabs(offset) * .90)
                     : offset;
            double x = u - slip * p.dt, y = side * HALF_GAUGE_M + lateral;
            int ix = __double2int_rn(100 * (p.x + x * p.c - y * p.s));
            int iy = __double2int_rn(100 * (p.y + x * p.s + y * p.c));
            int dest = iy * w + ix;
            if (ix < 0 || iy < 0 || ix >= w || iy >= h || fixed[dest])
            {
                continue;
            }
            double rise = surface[dest] - a[i].z;
            if (!sign && dest == i)
            {
                continue;
            }
            destination[edge] = dest;
            double bank = (rise - CLEAT_HEIGHT_M) / SOIL_BANK_RISE_M;
            weight[edge] = (1 - kept) * share * fmax(0., fmin(1., 1 - bank));
        }
        double total = kept + weight[0] + weight[1] + weight[2];
        SoilTransfer moved = a[i].take(k[j] * total, work / SOIL_BREAKUP);
        const double parts[4] = {
            moved.height,
            moved.mobile,
            moved.damaged,
            moved.returned};
        for (int part = 0; part < 4; part++)
        {
            for (int way = 0; way < 2 && total > 0; way++)
            {
                atomicAdd(
                    &fallen[part][way][line[way]],
                    parts[part] * into[way] / total);
            }
            for (int edge = 0; edge < 3; edge++)
            {
                if (weight[edge] > 0)
                {
                    atomicAdd(
                        heaps + part * w * h + destination[edge],
                        parts[part] * weight[edge] / total);
                }
            }
        }
        // Sliding loosens the soil that stays under the belt.
        double sliding =
            pressed ? hypot(shear, slip) * p.dt * a[i].mobilized : 0;
        double opened = fmax(0., SOIL_CRITICAL * SOIL_CHURNED - a[i].loose) *
                        -expm1(-sliding / SOIL_CHURN_SLIDE);
        a[i].loose += opened;
        a[i].z += (1 - SOIL_RATIO) * opened;
        a[i].damage += SOIL_RATIO * opened;
        // Its bonds break over a longer slide.
        a[i].damage += fmax(0., 2 * SOIL_MIX - a[i].damage) *
                       -expm1(-sliding / SOIL_WORN_SLIDE);
    }
    __syncthreads();
    for (int j = t; j < num; j += 256)
    {
        int i = cells[j];
        int line[2] = {rowOf(i), columnOf(i)};
        const Bin& bin = bins[line[0] * NUM_COLUMNS + line[1]];
        for (int way = 0; way < 2; way++)
        {
            double into = height[j] * bin.landed[way];
            for (int part = 0; part < 4; part++)
            {
                atomicAdd(
                    heaps + part * w * h + i,
                    fallen[part][way][line[way]] * into);
            }
        }
    }
}
extern "C" __global__ void scatter_soil(SOIL_ARGS)
{
    int i = blockIdx.x * blockDim.x + threadIdx.x;
    if (i < w * h && heaps[i] > 0)
    {
        a[i].add(
            {heaps[i],
             heaps[w * h + i],
             heaps[2 * w * h + i],
             heaps[3 * w * h + i]});
        a[i].deposited += heaps[i];
    }
}
// Heights of the feet of banks, before anything slides.
extern "C" __global__ void find_feet(
    const Column* a,
    const unsigned char* fixed,
    int w,
    int h,
    double* feet)
{
    int i = blockIdx.x * blockDim.x + threadIdx.x;
    if (i < w * h)
    {
        feet[i] =
            bankFoot(&a->z, sizeof(Column) / sizeof(double), fixed, i, w, h);
    }
}

// The same for soil that slides, which may be a heap too steep as a whole.
extern "C" __global__ void find_heap_feet(
    const Column* a,
    const unsigned char* fixed,
    int w,
    int h,
    double* feet,
    const double* loose_repose_slope)
{
    int i = blockIdx.x * blockDim.x + threadIdx.x;
    if (i < w * h)
    {
        const double heads[3] = {HEAD_MOVED, HEAD_LOOSE, HEAD_FIRM};
        feet[i] = heapFoot(
            &a->z,
            sizeof(Column) / sizeof(double),
            fixed,
            i,
            w,
            h,
            .01,
            a[i].loose,
            a[i].damage,
            loose_repose_slope[i],
            COMPACT_REPOSE_SLOPE,
            SOIL_RATIO,
            heads);
    }
}

// Each subpass selects disjoint pairs. Reversing the order on alternate
// sweeps avoids a preferred downhill direction and makes exchanges race free.
extern "C" __global__ void avalanche(
    Column* a,
    const unsigned char* fixed,
    int w,
    int h,
    const double* feet,
    const double* loose_repose_slope,
    int phase)
{
    int i = blockIdx.x * blockDim.x + threadIdx.x;
    if (i >= w * h || fixed[i])
    {
        return;
    }
    int axis = phase / 2, dx = axis == 1 ? 0 : (axis == 3 ? -1 : 1),
        dy = axis ? 1 : 0;
    int x = i % w, y = i / w;
    if (((dx ? x : y) & 1) != (phase & 1) || x + dx < 0 || x + dx >= w ||
        y + dy >= h)
    {
        return;
    }
    int j = i + dx + dy * w;
    if (fixed[j])
    {
        return;
    }
    if (a[i].z < a[j].z)
    {
        int k = j;
        j = i;
        i = k;
    }
    double dist = axis >= 2 ? .0141421356 : .01;
    const double heads[3] = {HEAD_MOVED, HEAD_LOOSE, HEAD_FIRM};
    double depth = slideDepth(
        a[i].z - a[j].z,
        dist,
        a[i].z - feet[i],
        a[i].loose,
        a[i].damage,
        loose_repose_slope[i],
        COMPACT_REPOSE_SLOPE,
        SOIL_RATIO,
        heads);
    if (depth > 0)
    {
        a[j].add(a[i].take(depth, depth * SOIL_FALL, true));
    }
}

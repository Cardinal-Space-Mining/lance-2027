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

/* What is made ready on the host for every picture the viewer or a camera
   draws: the triangles of the soil in the air and of all that moves, and the
   finished picture, enlarged to its window. */
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <thread>
#include <vector>

namespace
{

constexpr double PI = 3.14159265358979323846;
constexpr int NUM_CORNERS = 6;
constexpr int NUM_FACES = 8;
// The corners of an octahedron: an axis and a way along it.
constexpr int CORNER_AXES[NUM_CORNERS] = {0, 1, 0, 1, 2, 2};
constexpr double CORNER_SIGNS[NUM_CORNERS] = {1, 1, -1, -1, 1, -1};
constexpr int OCTAHEDRON_FACES[NUM_FACES][3] = {
    {0, 1, 4},
    {1, 2, 4},
    {2, 3, 4},
    {3, 0, 4},
    {1, 0, 5},
    {2, 1, 5},
    {3, 2, 5},
    {0, 3, 5}
};
constexpr double UNEVENNESS = 0.25;
// Of the light a crumb's own faces take; the rest it takes as the ground does.
constexpr double HAZE = 0.35;

// Numbers per triangle in a list that is drawn: a corner, two sides, the
// material and a normal at each corner.
constexpr int TRIANGLE_SIZE = 19;
constexpr int FIRST_NORMAL = 10;

constexpr int FRACTION_BITS = 7;
constexpr int ONE = 1 << FRACTION_BITS;

double fraction(double value) { return value - std::floor(value); }

// The matrix that turns by b about z, then by c about y.
void turn(double b, double c, double (&matrix)[3][3])
{
    const double cos_b = std::cos(b), sin_b = std::sin(b);
    const double cos_c = std::cos(c), sin_c = std::sin(c);
    const double rows[3][3] = {
        { cos_c * cos_b, -cos_c * sin_b, sin_c},
        {         sin_b,          cos_b,     0},
        {-sin_c * cos_b,  sin_c * sin_b, cos_c}
    };
    std::copy(&rows[0][0], &rows[0][0] + 9, &matrix[0][0]);
}

// Draws a corner out along a direction and as much thinner across it.
void drawOut(double (&corner)[3], const double (&along)[3], double longer)
{
    const double thinner = 1 / std::sqrt(longer);
    const double part =
        corner[0] * along[0] + corner[1] * along[1] + corner[2] * along[2];
    for (int k = 0; k < 3; k++)
    {
        const double lengthwise = part * along[k];
        corner[k] = thinner * (corner[k] - lengthwise) + longer * lengthwise;
    }
}

// The surface where the values at the points of a grid cross a level. Along an
// axis, two neighbouring points on different sides are a crossing, around which
// lie the four cells of a square of the surface.
struct SurfaceGrid
{
    int size[3];
    int stride[3];
    const double* values;
    double level;
    std::vector<char> inside;
    std::vector<char> has_inside;  // by row along the last axis

    SurfaceGrid(const int* size, const double* values, double level) :
        size{size[0], size[1], size[2]},
        stride{size[1] * size[2], size[2], 1},
        values(values),
        level(level),
        inside((size_t)size[0] * size[1] * size[2]),
        has_inside((size_t)size[0] * size[1])
    {
        for (size_t i = 0; i < this->inside.size(); i++)
        {
            this->inside[i] = values[i] - level > 0;
            this->has_inside[i / size[2]] |= this->inside[i];
        }
    }

    // Calls visit(axis, place) for each crossing. The grid's outermost points
    // must be outside.
    template<class Visit>
    void visitCrossings(Visit visit) const
    {
        for (int axis = 0; axis < 3; axis++)
        {
            const int to_next = this->stride[axis] / this->size[2];
            int place[3];
            for (place[0] = 0; place[0] < this->size[0] - 1; place[0]++)
            {
                for (place[1] = 0; place[1] < this->size[1] - 1; place[1]++)
                {
                    const int row = place[0] * this->size[1] + place[1];
                    if (!this->has_inside[row] &&
                        !this->has_inside[row + to_next])
                    {
                        continue;
                    }
                    const char* here = &this->inside[row * this->size[2]];
                    const char* ahead = here + this->stride[axis];
                    for (place[2] = 0; place[2] < this->size[2] - 1; place[2]++)
                    {
                        if (here[place[2]] != ahead[place[2]])
                        {
                            visit(axis, place);
                        }
                    }
                }
            }
        }
    }
};

// Where the pixels of an enlarged row or column lie between those of the
// original: the first of two, and the share of the second.
struct Between
{
    int first;
    int share;
};

std::vector<Between> placeBetween(int count, int original)
{
    std::vector<Between> places(count);
    for (int i = 0; i < count; i++)
    {
        const double at =
            std::clamp((i + 0.5) * original / count - 0.5, 0.0, original - 1.0);
        const int first = std::min((int)at, std::max(original - 2, 0));
        places[i] = {first, (int)std::lround((at - first) * ONE)};
    }
    return places;
}

}  // namespace



// --- Triangles --------------------------------------------------------------

// The share of each cell of a grid that soil fills, and the same around each
// grain. A grain's soil is shared between the eight cells around it. Points are
// in cells.
extern "C" void fillCells(
    int num_grains,
    const double* points,
    const double* volumes,
    const int* size,
    double* filled,
    double* around)
{
    constexpr int NUM_CELLS = 8;
    std::vector<int> cells((size_t)num_grains * NUM_CELLS);
    std::vector<double> shares(cells.size());
    for (int i = 0; i < num_grains; i++)
    {
        const double* point = points + 3 * i;
        for (int corner = 0; corner < NUM_CELLS; corner++)
        {
            int cell = 0;
            double share = 1;
            for (int axis = 0; axis < 3; axis++)
            {
                const double base = std::floor(point[axis]);
                const int ahead = corner >> (2 - axis) & 1;
                const double part = point[axis] - base;
                cell = cell * size[axis] + (int)base + ahead;
                share *= ahead ? part : 1 - part;
            }
            cells[i * NUM_CELLS + corner] = cell;
            shares[i * NUM_CELLS + corner] = share;
            filled[cell] += share * volumes[i];
        }
    }
    for (int i = 0; i < num_grains; i++)
    {
        const int* cell = &cells[i * NUM_CELLS];
        const double* share = &shares[i * NUM_CELLS];
        around[i] = 0;
        for (int corner = 0; corner < NUM_CELLS; corner++)
        {
            around[i] += filled[cell[corner]] * share[corner];
        }
    }
}

// How many squares surfaceNets makes.
extern "C" int countSquares(const int* size, const double* values, double level)
{
    int count = 0;
    SurfaceGrid(size, values, level)
        .visitCrossings([&](int, const int*) { count++; });
    return count;
}

// The surface where the values cross a level, as squares of two triangles of 3
// points, in cells. Each cell it passes through has one corner of them, the
// mean of the crossings on the cell's edges.
extern "C" void surfaceNets(
    const int* size,
    const double* values,
    double level,
    double* out)
{
    struct Mean
    {
        double sum[3];
        int count;
    };
    const SurfaceGrid grid(size, values, level);
    std::vector<int> number(grid.inside.size());  // of a cell's mean, from 1
    std::vector<Mean> means;
    std::vector<int> squares;
    grid.visitCrossings(
        [&](int axis, const int* place)
        {
            const int at = place[0] * grid.stride[0] +
                           place[1] * grid.stride[1] + place[2];
            const double here = values[at] - level;
            const double there = values[at + grid.stride[axis]] - level;
            const int u = grid.stride[(axis + 1) % 3];
            const int v = grid.stride[(axis + 2) % 3];
            int cells[4] = {at, at - u, at - u - v, at - v};
            for (int& cell : cells)
            {
                if (!number[cell])
                {
                    means.push_back({});
                    number[cell] = (int)means.size();
                }
                cell = number[cell] - 1;
                Mean& mean = means[cell];
                for (int k = 0; k < 3; k++)
                {
                    const double on = k == axis ? here / (here - there) : 0;
                    mean.sum[k] += place[k] + on;
                }
                mean.count++;
            }
            // Wound so that its normal points out of the soil.
            if (!grid.inside[at])
            {
                std::reverse(cells, cells + 4);
            }
            squares.insert(squares.end(), cells, cells + 4);
        });
    for (size_t i = 0; i < squares.size(); i += 4)
    {
        for (const int corner : {0, 1, 2, 0, 2, 3})
        {
            const Mean& mean = means[squares[i + corner]];
            for (int k = 0; k < 3; k++)
            {
                *out++ = mean.sum[k] / mean.count;
            }
        }
    }
}

// An irregular octahedron of the given volume at each center. Its shape and
// attitude follow from the volume, so it keeps them while it falls. With
// velocities, it is drawn out along its way over exposure_s and as much
// thinner. out holds 8 triangles of 3 points for each.
extern "C" void shapeClods(
    int num_clods,
    const double* centers,
    const double* volumes,
    const double* velocities,
    double exposure_s,
    double* out)
{
    for (int i = 0; i < num_clods; i++)
    {
        const double* center = centers + 3 * i;
        const double radius = std::cbrt(3.0 / 4 * volumes[i]);
        const double a = 2 * PI * fraction(volumes[i] * 1.3e7);
        const double b = 2 * PI * fraction(volumes[i] * 3.1e7);
        const double c = 2 * PI * fraction(volumes[i] * 7.7e7);
        // Corners at uneven distances on the three axes, their product 1.
        double reach[3] = {std::cos(a), std::cos(a + 2.1), std::cos(a + 4.2)};
        const double mean = (reach[0] + reach[1] + reach[2]) / 3;
        for (double& axis : reach)
        {
            axis = radius * std::exp(UNEVENNESS * (axis - mean));
        }

        double along[3] = {0, 0, 0}, longer = 1;
        if (velocities)
        {
            const double* velocity = velocities + 3 * i;
            const double speed = std::sqrt(
                velocity[0] * velocity[0] + velocity[1] * velocity[1] +
                velocity[2] * velocity[2]);
            for (int k = 0; k < 3; k++)
            {
                along[k] = velocity[k] / std::max(speed, 1e-6);
            }
            longer = 1 + speed * exposure_s / (2 * radius);
        }

        double turned[3][3], corners[NUM_CORNERS][3];
        turn(b, c, turned);
        for (int corner = 0; corner < NUM_CORNERS; corner++)
        {
            const int axis = CORNER_AXES[corner];
            for (int k = 0; k < 3; k++)
            {
                corners[corner][k] =
                    CORNER_SIGNS[corner] * reach[axis] * turned[k][axis];
            }
            if (velocities)
            {
                drawOut(corners[corner], along, longer);
            }
        }
        for (const auto& face : OCTAHEDRON_FACES)
        {
            for (const int corner : face)
            {
                for (int k = 0; k < 3; k++)
                {
                    *out++ = center[k] + corners[corner][k];
                }
            }
        }
    }
}

// Triangles of three points as they are drawn: a corner, two sides, room for
// the material and the triangle's own normal at its corners. Hazy ones, too
// fine and quick to show their shaded sides, take the light almost as the
// ground does.
extern "C" void packTriangles(
    int num_triangles,
    const double* points,
    int hazy,
    double* out)
{
    for (int i = 0; i < num_triangles; i++)
    {
        const double* p = points + 9 * i;
        double* packed = out + (size_t)TRIANGLE_SIZE * i;
        double* u = packed + 3;
        double* v = packed + 6;
        for (int k = 0; k < 3; k++)
        {
            packed[k] = p[k];
            u[k] = p[3 + k] - p[k];
            v[k] = p[6 + k] - p[k];
        }
        double normal[3] = {
            u[1] * v[2] - u[2] * v[1],
            u[2] * v[0] - u[0] * v[2],
            u[0] * v[1] - u[1] * v[0]};
        for (int pass = 0; pass < (hazy ? 2 : 1); pass++)
        {
            const double length = std::sqrt(
                normal[0] * normal[0] + normal[1] * normal[1] +
                normal[2] * normal[2]);
            for (double& axis : normal)
            {
                axis /= std::max(length, 1e-15);
            }
            if (hazy && pass == 0)
            {
                normal[0] *= HAZE;
                normal[1] *= HAZE;
                normal[2] = HAZE * normal[2] + 1;
            }
        }
        for (int corner = 0; corner < 3; corner++)
        {
            std::copy(normal, normal + 3, packed + FIRST_NORMAL + 3 * corner);
        }
    }
}



// --- Pictures ---------------------------------------------------------------

// A picture of three bytes a pixel, enlarged smoothly.
extern "C" void enlarge(
    int width,
    int height,
    const uint8_t* picture,
    int new_width,
    int new_height,
    uint8_t* out,
    int num_threads)
{
    const std::vector<Between> columns = placeBetween(new_width, width);
    const std::vector<Between> rows = placeBetween(new_height, height);
    const int next = width > 1 ? 3 : 0;

    // One row of the original, as wide as the new one.
    const auto widen = [&](int row, uint16_t* wide)
    {
        const uint8_t* pixels = picture + (size_t)3 * width * row;
        for (const Between& column : columns)
        {
            const uint8_t* pixel = pixels + 3 * column.first;
            for (int k = 0; k < 3; k++)
            {
                *wide++ = (uint16_t)(pixel[k] * (ONE - column.share) +
                                     pixel[next + k] * column.share);
            }
        }
    };
    const auto fillRows = [&](int first, int last)
    {
        std::vector<uint16_t> upper(3 * new_width), lower(3 * new_width);
        int held = -1;
        for (int y = first; y < last; y++)
        {
            const Between row = rows[y];
            if (row.first != held)
            {
                widen(row.first, upper.data());
                widen(std::min(row.first + 1, height - 1), lower.data());
                held = row.first;
            }
            uint8_t* line = out + (size_t)3 * new_width * y;
            for (int x = 0; x < 3 * new_width; x++)
            {
                const uint32_t sum = (uint32_t)upper[x] * (ONE - row.share) +
                                     (uint32_t)lower[x] * row.share;
                line[x] =
                    (uint8_t)((sum + ONE * ONE / 2) >> (2 * FRACTION_BITS));
            }
        }
    };

    std::vector<std::thread> pool;
    for (int i = 1; i < num_threads; i++)
    {
        pool.emplace_back(
            fillRows,
            new_height * i / num_threads,
            new_height * (i + 1) / num_threads);
    }
    fillRows(0, new_height / std::max(num_threads, 1));
    for (std::thread& thread : pool)
    {
        thread.join();
    }
}

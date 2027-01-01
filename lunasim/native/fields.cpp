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

/* Work on fields of the bed, a value per cell, that NumPy and SciPy do more
   slowly (lunasim/sim/fields.py). Each gives the same bits as they do. */

// Clang on Apple silicon would otherwise fuse them.
#ifdef __clang__
    #pragma STDC FP_CONTRACT OFF
#endif

#include <algorithm>
#include <cstddef>
#include <vector>

// Compiled twice, for processors with and without 256-bit vectors. Neither
// fuses multiplications with additions, so both give the same results.
#if defined(__x86_64__) && defined(__GNUC__) && !defined(__clang__) && \
    defined(__linux__)
    #define WIDE_VECTORS __attribute__((target_clones("avx2", "default")))
#else
    #define WIDE_VECTORS
#endif

namespace
{

// sum[i] += (a[i] + b[i]) * weight
WIDE_VECTORS void addPairs(
    double* __restrict sum,
    const double* a,
    const double* b,
    double weight,
    int count)
{
    for (int i = 0; i < count; i++)
    {
        sum[i] += (a[i] + b[i]) * weight;
    }
}

// Each cell and the one shift after it, both or either.
WIDE_VECTORS void join(
    unsigned char* __restrict out,
    const unsigned char* cells,
    int shift,
    int count,
    bool both)
{
    for (int i = 0; i < count; i++)
    {
        const unsigned char a = cells[i], b = cells[i + shift];
        out[i] = both ? a & b : a | b;
    }
}

// Whether all, or any, of the size cells from each one on along step are set.
void slideWindow(
    std::vector<unsigned char>& cells,
    std::vector<unsigned char>& spare,
    int step,
    int size,
    bool all)
{
    const int count = (int)cells.size();
    for (int covered = 1; covered < size;)
    {
        const int more = std::min(covered, size - covered);
        const int within = count - more * step;
        join(spare.data(), cells.data(), more * step, within, all);
        std::copy(cells.begin() + within, cells.end(), spare.begin() + within);
        cells.swap(spare);
        covered += more;
    }
}

}  // namespace



// A Gaussian blur, as scipy.ndimage.gaussian_filter with zeros beyond the
// field. weights are those of the cell itself and of the radius ones beside it.
extern "C" void blur(
    int w,
    int h,
    const double* field,
    int radius,
    const double* weights,
    double* out)
{
    const std::vector<double> nothing(w, 0.0);
    std::vector<double> line(w + 2 * radius, 0.0);
    for (int y = 0; y < h; y++)
    {
        const auto row = [&](int at)
        { return at < 0 || at >= h ? nothing.data() : field + at * w; };
        double* middle = line.data() + radius;
        for (int x = 0; x < w; x++)
        {
            middle[x] = row(y)[x] * weights[0];
        }
        for (int k = radius; k > 0; k--)
        {
            if (y - k >= 0 || y + k < h)
            {
                addPairs(middle, row(y - k), row(y + k), weights[k], w);
            }
        }
        double* sum = out + y * w;
        for (int x = 0; x < w; x++)
        {
            sum[x] = middle[x] * weights[0];
        }
        for (int k = radius; k > 0; k--)
        {
            addPairs(sum, middle - k, middle + k, weights[k], w);
        }
    }
}

// The free cells that lie in some square of size x size free cells. Beyond the
// field all is free. size is odd.
extern "C" void openSquares(
    int w,
    int h,
    int size,
    const unsigned char* free,
    unsigned char* open)
{
    const int margin = size - 1, width = w + 2 * margin;
    std::vector<unsigned char> cells(width * (h + 2 * margin), 1);
    std::vector<unsigned char> spare(cells.size());
    for (int y = 0; y < h; y++)
    {
        std::copy_n(
            free + y * w,
            w,
            cells.begin() + (y + margin) * width + margin);
    }
    // Squares with their first corner at each cell that are free throughout,
    slideWindow(cells, spare, 1, size, true);
    slideWindow(cells, spare, width, size, true);
    // of those whose middle is in the field,
    const int half = size / 2;
    for (int y = 0; y < h + 2 * margin; y++)
    {
        for (int x = 0; x < width; x++)
        {
            const int row = y + half - margin, col = x + half - margin;
            cells[y * width + x] &= row >= 0 && row < h && col >= 0 && col < w;
        }
    }
    // and then the cells that any of them covers.
    std::reverse(cells.begin(), cells.end());
    slideWindow(cells, spare, 1, size, false);
    slideWindow(cells, spare, width, size, false);
    std::reverse(cells.begin(), cells.end());
    for (int y = 0; y < h; y++)
    {
        for (int x = 0; x < w; x++)
        {
            open[y * w + x] =
                free[y * w + x] & cells[(y + margin) * width + x + margin];
        }
    }
}

// fields[k][rows[i], cols[i]] += amounts[k][i] for every i in turn. stride is
// from a row to the next, in values.
extern "C" void addAt(
    int num_fields,
    double* const* fields,
    const double* const* amounts,
    std::ptrdiff_t stride,
    int count,
    const std::ptrdiff_t* rows,
    const std::ptrdiff_t* cols)
{
    for (int k = 0; k < num_fields; k++)
    {
        double* field = fields[k];
        const double* amount = amounts[k];
        for (int i = 0; i < count; i++)
        {
            field[rows[i] * stride + cols[i]] += amount[i];
        }
    }
}

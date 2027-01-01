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

/* The CPU's loop over the grains (grains.h): which thread works on which of
   them, and when. What it does to them is in grain_blocks.h. */

#include <algorithm>
#include <atomic>
#include <climits>
#include <thread>
#include <vector>

// GCC uses fused multiply-add only when the target has it, which plain x86-64
// does not. Clang on Apple silicon needs telling.
#ifdef __clang__
    #pragma STDC FP_CONTRACT OFF
#else
    // Only functions of this file pass vectors to each other.
    #pragma GCC diagnostic ignored "-Wpsabi"
#endif
#if defined(__x86_64__) && !defined(__clang__)
    #define HAS_AVX2_BUILD
#endif

#include "grains.h"

namespace any_processor
{
#include "grain_blocks.h"
}

#ifdef HAS_AVX2_BUILD
    #pragma GCC push_options
    #pragma GCC target("avx2")
namespace with_avx2
{
    #include "grain_blocks.h"
}
    #pragma GCC pop_options
#endif

namespace
{

/* Threads wait here for each other several hundred times per tick, too often
   to sleep in between. */
class Barrier
{
public:
    explicit Barrier(int count) : count(count) {}

    /* Waits for all threads. The last one to arrive runs the task before any
       of them goes on. */
    template<class Task>
    void wait(Task task)
    {
        const int turn = this->turn.load(std::memory_order_relaxed);
        if (this->arrived.fetch_add(1, std::memory_order_acq_rel) + 1 ==
            this->count)
        {
            task();
            this->arrived.store(0, std::memory_order_relaxed);
            this->turn.store(turn + 1, std::memory_order_release);
            return;
        }
        for (int spins = 0; this->turn.load(std::memory_order_acquire) == turn;
             ++spins)
        {
            if (spins > 2000)
            {
                std::this_thread::yield();
            }
        }
    }

protected:
    const int count;
    std::atomic<int> arrived{0};
    std::atomic<int> turn{0};
};

// With fewer grains each, threads would mostly wait for each other.
constexpr int GRAINS_PER_THREAD = 250;
// Grains are worked on in tiles, by the column they are in.
constexpr int TILE_COLUMNS = 4;
// Columns that a thread settles at a time.
constexpr int COLUMNS_PER_TURN = 8;
constexpr int GRAIN_FLOATS = sizeof(Grain) / sizeof(float);

/* Nodes along one axis, from first to before end. */
struct Span
{
    int first{INT_MAX}, end{0};

    void add(int first, int end)
    {
        this->first = std::min(this->first, first);
        this->end = std::max(this->end, end);
    }

    /* The nodes that grains write to until they are sorted again, if their
       lowest ones are in this span now: those, the next two, and one further
       both ways because the grains move. */
    Span reach(int limit) const
    {
        return Span{this->first - 1, std::min(this->end + 3, limit)};
    }
};

/* Grains that are worked on together. Every tile has nodes of its own to add
   them to, so that threads never meet. The nodes of all tiles are added up
   column by column. */
struct Tile
{
    int first_block;
    int count;  // of grains; only the last block has empty lanes
    Span across[2];
    Box<GrainNode> box;
};

/* A tile's nodes in one column of the grid. */
struct Piece
{
    int column;
    Span heights;
    GrainNode* nodes;
};

/* A column of the grid with all pieces that belong to it. */
struct Column
{
    int first_piece, end_piece;
    Span heights;
};



/* Grains in blocks, sorted by tile. */
template<class Block>
class SortedGrains
{
public:
    using Reals = decltype(Block::mass);
    static constexpr int BLOCK_GRAINS = sizeof(Reals) / sizeof(float);

    std::vector<Tile> tiles;  // the fullest first
    std::vector<Piece> pieces;
    std::vector<Column> columns;

public:
    void load(const Grain* grains, int count, const GrainStep& s);
    void store(Grain* grains) const;

    /* Finds every grain's new place. Then each tile must be filled, by any
       thread, before finishSort. */
    void startSort(const GrainStep& s);
    void fillTile(const Tile& tile);
    void finishSort();

    Block* blocksOf(const Tile& tile)
    {
        return this->blocks.data() + tile.first_block;
    }

protected:
    void findColumns(const GrainStep& s);
    void listTiles(const GrainStep& s);
    void addTile(const Span& rows, const Span& cols, const GrainStep& s);
    void placeGrains();
    void listPieces(const GrainStep& s);
    void listPiecesOf(Tile& tile, GrainNode* nodes, const GrainStep& s);
    void listColumns(const GrainStep& s);

protected:
    std::vector<Block> blocks, sorted_blocks;
    // The number of the grain in each lane, or -1, and its column.
    std::vector<int> number, sorted_number;
    std::vector<int> column;
    std::vector<int> source;  // the lane that a sorted lane's grain is in

    // --- By column of the grid ---
    std::vector<int> count;      // of grains
    std::vector<int> next_lane;  // for its next grain
    std::vector<Span> lowest;    // nodes of its grains
    std::vector<int> num_pieces;

    std::vector<Piece> unsorted_pieces;
    std::vector<GrainNode> nodes;  // of all tiles; zero while sorting
};

template<class Block>
void SortedGrains<Block>::load(
    const Grain* grains,
    int count,
    const GrainStep& s)
{
    // As far inside the grid as moveGrain keeps them: a grain outside would
    // write to memory that is not its own. The caller's grid holds them all.
    const float low = 2.0f * s.cell;
    const float high[3] = {
        (float)(s.nx - 3) * s.cell,
        (float)(s.ny - 3) * s.cell,
        (float)(s.nz - 3) * s.cell};
    const int num_blocks = (count + BLOCK_GRAINS - 1) / BLOCK_GRAINS;
    this->blocks.assign(num_blocks, Block{});
    this->number.assign((size_t)num_blocks * BLOCK_GRAINS, -1);
    for (int i = 0; i < count; ++i)
    {
        Reals* values = (Reals*)&this->blocks[i / BLOCK_GRAINS];
        for (int j = 0; j < GRAIN_FLOATS; ++j)
        {
            values[j][i % BLOCK_GRAINS] = ((const float*)&grains[i])[j];
        }
        for (int axis = 0; axis < 3; ++axis)
        {
            // In this order, which puts a position that is no number at low.
            const float at = std::max(low, grains[i].position[axis]);
            this->blocks[i / BLOCK_GRAINS].position[axis][i % BLOCK_GRAINS] =
                std::min(high[axis], at);
        }
        this->number[i] = i;
    }
}

template<class Block>
void SortedGrains<Block>::store(Grain* grains) const
{
    for (size_t i = 0; i < this->number.size(); ++i)
    {
        if (this->number[i] < 0)
        {
            continue;
        }
        const Reals* values = (const Reals*)&this->blocks[i / BLOCK_GRAINS];
        float* grain = (float*)&grains[this->number[i]];
        for (int j = 0; j < GRAIN_FLOATS; ++j)
        {
            grain[j] = values[j][i % BLOCK_GRAINS];
        }
    }
}

template<class Block>
void SortedGrains<Block>::startSort(const GrainStep& s)
{
    this->findColumns(s);
    this->listTiles(s);
    this->placeGrains();
    this->listPieces(s);
    this->listColumns(s);
}

template<class Block>
void SortedGrains<Block>::findColumns(const GrainStep& s)
{
    const float inverse = 1.0f / s.cell;
    const size_t num_columns = (size_t)s.nx * s.ny;
    this->column.resize(this->number.size());
    this->count.assign(num_columns, 0);
    this->lowest.assign(num_columns, Span{});
    for (size_t i = 0; i < this->number.size(); ++i)
    {
        if (this->number[i] < 0)
        {
            continue;
        }
        const Reals* position = this->blocks[i / BLOCK_GRAINS].position;
        int base[3];
        for (int axis = 0; axis < 3; ++axis)
        {
            const float at = position[axis][i % BLOCK_GRAINS];
            base[axis] = any_processor::splineAt(at, inverse).base;
        }
        const int column = base[0] * s.ny + base[1];
        this->column[i] = column;
        ++this->count[column];
        this->lowest[column].add(base[2], base[2] + 1);
    }
}

template<class Block>
void SortedGrains<Block>::listTiles(const GrainStep& s)
{
    this->tiles.clear();
    this->next_lane.resize(this->count.size());
    for (int i = 0; i < s.nx; i += TILE_COLUMNS)
    {
        for (int j = 0; j < s.ny; j += TILE_COLUMNS)
        {
            this->addTile(
                Span{i, std::min(i + TILE_COLUMNS, s.nx)},
                Span{j, std::min(j + TILE_COLUMNS, s.ny)},
                s);
        }
    }
}

// Lays out the grains of these columns, if there are any, after all others.
template<class Block>
void SortedGrains<Block>::addTile(
    const Span& rows,
    const Span& cols,
    const GrainStep& s)
{
    Tile tile{};
    if (!this->tiles.empty())
    {
        const Tile& last = this->tiles.back();
        tile.first_block =
            last.first_block + (last.count + BLOCK_GRAINS - 1) / BLOCK_GRAINS;
    }
    for (int i = rows.first; i < rows.end; ++i)
    {
        for (int j = cols.first; j < cols.end; ++j)
        {
            const int column = i * s.ny + j;
            if (this->count[column] > 0)
            {
                this->next_lane[column] =
                    tile.first_block * BLOCK_GRAINS + tile.count;
                tile.count += this->count[column];
                tile.across[0].add(i, i + 1);
                tile.across[1].add(j, j + 1);
            }
        }
    }
    if (tile.count > 0)
    {
        this->tiles.push_back(tile);
    }
}

template<class Block>
void SortedGrains<Block>::placeGrains()
{
    const Tile& last = this->tiles.back();
    const int num_blocks =
        last.first_block + (last.count + BLOCK_GRAINS - 1) / BLOCK_GRAINS;
    this->source.assign((size_t)num_blocks * BLOCK_GRAINS, -1);
    for (size_t i = 0; i < this->number.size(); ++i)
    {
        if (this->number[i] >= 0)
        {
            this->source[this->next_lane[this->column[i]]++] = (int)i;
        }
    }
    this->sorted_blocks.resize(num_blocks);
    this->sorted_number.resize(this->source.size());
}

template<class Block>
void SortedGrains<Block>::listPieces(const GrainStep& s)
{
    size_t num_nodes = 0;
    for (Tile& tile : this->tiles)
    {
        Span heights;
        for (int i = tile.across[0].first; i < tile.across[0].end; ++i)
        {
            for (int j = tile.across[1].first; j < tile.across[1].end; ++j)
            {
                const Span& lowest = this->lowest[i * s.ny + j];
                heights.add(lowest.first, lowest.end);
            }
        }
        const Span x = tile.across[0].reach(s.nx);
        const Span y = tile.across[1].reach(s.ny);
        const Span z = heights.reach(s.nz);
        const int column_size = z.end - z.first;
        const int row_size = (y.end - y.first) * column_size;
        tile.box = {
            nullptr,
            {x.first, y.first, z.first},
            row_size,
            column_size
        };
        num_nodes += (size_t)row_size * (x.end - x.first);
    }
    if (this->nodes.size() < num_nodes)
    {
        this->nodes.resize(num_nodes);
    }
    this->unsorted_pieces.clear();
    GrainNode* nodes = this->nodes.data();
    for (Tile& tile : this->tiles)
    {
        const Span x = tile.across[0].reach(s.nx);
        this->listPiecesOf(tile, nodes, s);
        nodes += (size_t)tile.box.row_size * (x.end - x.first);
    }
    std::sort(
        this->tiles.begin(),
        this->tiles.end(),
        [](const Tile& a, const Tile& b) { return a.count > b.count; });
}

template<class Block>
void SortedGrains<Block>::listPiecesOf(
    Tile& tile,
    GrainNode* nodes,
    const GrainStep& s)
{
    tile.box.nodes = nodes;
    // One before the tile's columns, and three after.
    Span reach[TILE_COLUMNS + 4][TILE_COLUMNS + 4];
    const int first_row = tile.box.first[0], first_col = tile.box.first[1];
    for (int i = tile.across[0].first; i < tile.across[0].end; ++i)
    {
        for (int j = tile.across[1].first; j < tile.across[1].end; ++j)
        {
            if (this->count[i * s.ny + j] == 0)
            {
                continue;
            }
            const Span heights = this->lowest[i * s.ny + j].reach(s.nz);
            for (int k = 0; k < 25; ++k)
            {
                reach[i - 1 - first_row + k / 5][j - 1 - first_col + k % 5].add(
                    heights.first,
                    heights.end);
            }
        }
    }
    const int num_rows = tile.across[0].reach(s.nx).end - first_row;
    const int num_cols = tile.across[1].reach(s.ny).end - first_col;
    for (int i = 0; i < num_rows; ++i)
    {
        for (int j = 0; j < num_cols; ++j)
        {
            const Span heights = reach[i][j];
            if (heights.end > 0)
            {
                this->unsorted_pieces.push_back(
                    {(first_row + i) * s.ny + first_col + j,
                     heights,
                     nodes + i * tile.box.row_size + j * tile.box.column_size +
                         heights.first - tile.box.first[2]});
            }
        }
    }
}

// Puts the pieces of each column together.
template<class Block>
void SortedGrains<Block>::listColumns(const GrainStep& s)
{
    this->num_pieces.assign((size_t)s.nx * s.ny, 0);
    for (const Piece& piece : this->unsorted_pieces)
    {
        ++this->num_pieces[piece.column];
    }
    this->columns.clear();
    std::vector<int>& which = this->num_pieces;
    int end = 0;
    for (int& pieces : this->num_pieces)
    {
        if (pieces > 0)
        {
            this->columns.push_back({end, end, Span{}});
            end += pieces;
            pieces = (int)this->columns.size() - 1;
        }
    }
    this->pieces.resize(this->unsorted_pieces.size());
    for (const Piece& piece : this->unsorted_pieces)
    {
        Column& column = this->columns[which[piece.column]];
        this->pieces[column.end_piece++] = piece;
        column.heights.add(piece.heights.first, piece.heights.end);
    }
}

template<class Block>
void SortedGrains<Block>::fillTile(const Tile& tile)
{
    const int num_blocks = (tile.count + BLOCK_GRAINS - 1) / BLOCK_GRAINS;
    Block* blocks = this->sorted_blocks.data() + tile.first_block;
    std::fill_n(blocks, num_blocks, Block{});
    for (int i = 0; i < num_blocks * BLOCK_GRAINS; ++i)
    {
        const int lane = tile.first_block * BLOCK_GRAINS + i;
        const int source = this->source[lane];
        this->sorted_number[lane] = source < 0 ? -1 : this->number[source];
        if (source < 0)
        {
            continue;
        }
        const Reals* from = (const Reals*)&this->blocks[source / BLOCK_GRAINS];
        Reals* to = (Reals*)&blocks[i / BLOCK_GRAINS];
        for (int j = 0; j < GRAIN_FLOATS; ++j)
        {
            to[j][i % BLOCK_GRAINS] = from[j][source % BLOCK_GRAINS];
        }
    }
}

template<class Block>
void SortedGrains<Block>::finishSort()
{
    this->blocks.swap(this->sorted_blocks);
    this->number.swap(this->sorted_number);
}



/* What is done to the grains and nodes (grain_blocks.h), for any processor or
   one with AVX2. */
struct AnyWork
{
    using Block = any_processor::Block;
    static constexpr auto moveBlocks = any_processor::moveBlocks;
    static constexpr auto takeNodes = any_processor::takeNodes;
    static constexpr auto findKinds = any_processor::findKinds;
    static constexpr auto settleNodes = any_processor::settleNodes;
};

#ifdef HAS_AVX2_BUILD
struct Avx2Work
{
    using Block = with_avx2::Block;
    static constexpr auto moveBlocks = with_avx2::moveBlocks;
    static constexpr auto takeNodes = with_avx2::takeNodes;
    static constexpr auto findKinds = with_avx2::findKinds;
    static constexpr auto settleNodes = with_avx2::settleNodes;
};
#endif



/* The falling soil during one tick. */
template<class Work>
class GrainLoop
{
public:
    void run(
        Grain* grains,
        int count,
        const GrainStep& step,
        const GrainColumn* ground,
        int substeps,
        int threads);

protected:
    void moveAll(Barrier& barrier);
    void sort(Barrier& barrier);
    void settleColumns();
    float settleColumn(const Column& column, GrainNode* sums);
    void planMove(int substep);
    void moveTiles(bool with_velocity, bool to_nodes);

protected:
    GrainStep step;
    const GrainColumn* ground;
    int substeps;

    SortedGrains<typename Work::Block> grains;

    // --- Of the grid's nodes ---
    std::vector<Lanes> velocity;
    std::vector<NodeKind> kinds;
    std::vector<char> has_kinds;  // by column

    // --- Shared by the threads, set while they wait ---
    bool must_sort{true};
    float moved_m{0.0f};  // since the grains were sorted, at most
    std::atomic<int> next{0};
    std::atomic<float> fastest{0.0f};  // m/s along an axis
};

template<class Work>
void GrainLoop<Work>::run(
    Grain* grains,
    int count,
    const GrainStep& step,
    const GrainColumn* ground,
    int substeps,
    int threads)
{
    this->step = step;
    this->ground = ground;
    this->substeps = substeps;
    const size_t num_nodes = (size_t)step.nx * step.ny * step.nz;
    if (this->velocity.size() < num_nodes)
    {
        this->velocity.resize(num_nodes);
        this->kinds.resize(num_nodes);
    }
    this->has_kinds.assign((size_t)step.nx * step.ny, false);
    this->grains.load(grains, count, step);
    this->planMove(0);

    threads = std::max(1, std::min(threads, 1 + count / GRAINS_PER_THREAD));
    Barrier barrier(threads);
    std::vector<std::thread> pool;
    for (int i = 1; i < threads; ++i)
    {
        pool.emplace_back([&] { this->moveAll(barrier); });
    }
    this->moveAll(barrier);
    for (std::thread& thread : pool)
    {
        thread.join();
    }
    this->grains.store(grains);
}

/* Each substep turns the nodes' momentum into velocities, moves the grains
   with those and adds them to the nodes again. The latter two are done in one
   go, unless the grains must be sorted in between. */
template<class Work>
void GrainLoop<Work>::moveAll(Barrier& barrier)
{
    const auto restart = [&] { this->next = 0; };
    for (int substep = 0; substep <= this->substeps; ++substep)
    {
        if (substep > 0)
        {
            this->settleColumns();
            barrier.wait([&] { this->planMove(substep); });
        }
        const bool is_last = substep == this->substeps;
        bool must_move = substep > 0;
        if (must_move && (this->must_sort || is_last))
        {
            this->moveTiles(true, false);
            must_move = false;
        }
        if (is_last)
        {
            return;
        }
        if (this->must_sort)
        {
            this->sort(barrier);
        }
        this->moveTiles(must_move, true);
        barrier.wait(restart);
    }
}

// Hand out numbers below limit to whichever thread is free.
#define FOR_SHARED(name, limit)                                 \
    for (int name; (name = this->next.fetch_add(1)) < (limit);)

template<class Work>
void GrainLoop<Work>::sort(Barrier& barrier)
{
    barrier.wait(
        [&]
        {
            this->grains.startSort(this->step);
            this->next = 0;
        });
    FOR_SHARED(i, (int)this->grains.tiles.size())
    {
        this->grains.fillTile(this->grains.tiles[i]);
    }
    barrier.wait(
        [&]
        {
            this->grains.finishSort();
            this->next = 0;
        });
}

template<class Work>
void GrainLoop<Work>::settleColumns()
{
    const std::vector<Column>& columns = this->grains.columns;
    const int num_columns = (int)columns.size();
    std::vector<GrainNode> sums(this->step.nz);
    float fastest = 0.0f;
    FOR_SHARED(turn, (num_columns + COLUMNS_PER_TURN - 1) / COLUMNS_PER_TURN)
    {
        const int first = turn * COLUMNS_PER_TURN;
        for (int i = first; i < std::min(first + COLUMNS_PER_TURN, num_columns);
             ++i)
        {
            fastest =
                std::max(fastest, this->settleColumn(columns[i], sums.data()));
        }
    }
    float known = this->fastest;
    while (known < fastest &&
           !this->fastest.compare_exchange_weak(known, fastest))
    {
    }
}

// Adds up a column's pieces in sums, which are zero before and after.
template<class Work>
float GrainLoop<Work>::settleColumn(const Column& column, GrainNode* sums)
{
    const GrainStep& s = this->step;
    const int first = column.heights.first;
    for (int i = column.first_piece; i < column.end_piece; ++i)
    {
        const Piece& piece = this->grains.pieces[i];
        Work::takeNodes(
            sums + piece.heights.first - first,
            piece.nodes,
            piece.heights.end - piece.heights.first);
    }
    const int index = this->grains.pieces[column.first_piece].column;
    const size_t start = (size_t)index * s.nz;
    NodeKind* kinds = this->kinds.data() + start;
    if (!this->has_kinds[index])
    {
        Work::findKinds(
            kinds,
            this->ground[index],
            s,
            index / s.ny,
            index % s.ny);
        this->has_kinds[index] = true;
    }
    return Work::settleNodes(
        sums,
        this->velocity.data() + start + first,
        kinds + first,
        this->ground[index],
        s,
        column.heights.end - first);
}

// A grain moves no faster than the nodes around it. It must stay within a cell
// of where it was sorted; a little less because sums are rounded.
template<class Work>
void GrainLoop<Work>::planMove(int substep)
{
    this->moved_m += this->fastest * this->step.dt;
    this->must_sort =
        substep == 0 || !(this->moved_m < 0.99f * this->step.cell);
    if (this->must_sort)
    {
        this->moved_m = 0.0f;
    }
    this->fastest = 0.0f;
    this->next = 0;
}

template<class Work>
void GrainLoop<Work>::moveTiles(bool with_velocity, bool to_nodes)
{
    const GrainStep& s = this->step;
    const Box<const Lanes> velocity{
        this->velocity.data(),
        {0, 0, 0},
        s.ny * s.nz,
        s.nz
    };
    FOR_SHARED(i, (int)this->grains.tiles.size())
    {
        const Tile& tile = this->grains.tiles[i];
        Work::moveBlocks(
            this->grains.blocksOf(tile),
            tile.count,
            with_velocity ? &velocity : nullptr,
            to_nodes ? &tile.box : nullptr,
            s);
    }
}
#undef FOR_SHARED

/* Kept from tick to tick: making room for it anew would take longer than the
   small loads need to move. */
template<class Work>
GrainLoop<Work>& keptLoop()
{
    static thread_local GrainLoop<Work> loop;
    return loop;
}

}  // namespace



/* Moves the grains by a number of substeps. any_processor leaves out what only
   some processors can do, for tests. */
extern "C" void moveGrains(
    Grain* grains,
    int count,
    const GrainStep* step,
    const GrainColumn* ground,
    int substeps,
    int threads,
    [[maybe_unused]] int any_processor)
{
    if (count == 0)
    {
        return;
    }
#ifdef HAS_AVX2_BUILD
    if (!any_processor && __builtin_cpu_supports("avx2"))
    {
        keptLoop<Avx2Work>()
            .run(grains, count, *step, ground, substeps, threads);
        return;
    }
#endif
    keptLoop<AnyWork>().run(grains, count, *step, ground, substeps, threads);
}

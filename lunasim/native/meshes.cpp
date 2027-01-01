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

/* What is worked out from meshes before or besides tracing rays at them.

   The tree of boxes finds a ray's triangle among those of the arena's walls
   (geometry.h, Scene::mesh). They never move, so the tree can take time to
   build: it is split where a ray is expected to open the fewest boxes and test
   the fewest triangles (the surface area heuristic, in bins). */

// Clang on Apple silicon would otherwise fuse them.
#ifdef __clang__
    #pragma STDC FP_CONTRACT OFF
#endif

#include "geometry.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <map>
#include <memory>
#include <numeric>
#include <queue>
#include <thread>
#include <vector>

namespace
{

constexpr int NUM_BINS = 32;
constexpr int LARGEST_LEAF = 8;
// Deeper than this, nodes split in the middle: Scene::mesh's stack has 64.
constexpr int DEEPEST_CUT = 32;
constexpr double BOX_COST = 1.0;  // of opening a box, in triangle tests

struct Box
{
    double low[3]{INFINITY, INFINITY, INFINITY};
    double high[3]{-INFINITY, -INFINITY, -INFINITY};

    void add(const Box& other)
    {
        for (int axis = 0; axis < 3; axis++)
        {
            this->low[axis] = std::min(this->low[axis], other.low[axis]);
            this->high[axis] = std::max(this->high[axis], other.high[axis]);
        }
    }

    void add(const double (&point)[3])
    {
        for (int axis = 0; axis < 3; axis++)
        {
            this->low[axis] = std::min(this->low[axis], point[axis]);
            this->high[axis] = std::max(this->high[axis], point[axis]);
        }
    }

    double middle(int axis) const
    {
        return (this->low[axis] + this->high[axis]) / 2;
    }

    // Half the surface, which the share of rays that meet the box follows.
    double area() const
    {
        const double x = this->high[0] - this->low[0];
        const double y = this->high[1] - this->low[1];
        const double z = this->high[2] - this->low[2];
        return x < 0 ? 0 : x * y + y * z + z * x;
    }
};

// A triangle's box while the tree is built. They are sorted themselves, not
// only their numbers: each pass then reads memory in order.
struct Item
{
    Box box;
    double middle[3];
    int triangle;
};

struct Bin
{
    Box box;
    int count{0};
};

// Triangles whose middle lies below position along axis go to the left.
struct Cut
{
    int axis{-1};
    double position{0};
    double cost{INFINITY};
};

struct Task
{
    int node, first, end, depth;
};

// Threads are not worth starting for fewer triangles.
constexpr int TRIANGLES_PER_THREAD = 3000;

Box boxAround(const Triangle& triangle)
{
    Box box;
    const V a = triangle.a, b = a + triangle.u, c = a + triangle.v;
    for (const V& corner : {a, b, c})
    {
        box.add({corner.x, corner.y, corner.z});
    }
    return box;
}

// The cheapest of the evenly spaced cuts across one axis, between low and high.
void tryAxis(
    Cut& best,
    int axis,
    const Item* items,
    int count,
    double low,
    double high,
    double area)
{
    if (!(high > low))
    {
        return;
    }
    const double per_bin = (high - low) / NUM_BINS;
    Bin bins[NUM_BINS];
    for (int i = 0; i < count; i++)
    {
        const int at = int((items[i].middle[axis] - low) / per_bin);
        Bin& bin = bins[std::min(at, NUM_BINS - 1)];
        bin.box.add(items[i].box);
        bin.count++;
    }
    double right_cost[NUM_BINS];
    Bin side;
    for (int i = NUM_BINS - 1; i > 0; i--)
    {
        side.box.add(bins[i].box);
        side.count += bins[i].count;
        right_cost[i] = side.box.area() * side.count;
    }
    side = {};
    for (int i = 1; i < NUM_BINS; i++)
    {
        side.box.add(bins[i - 1].box);
        side.count += bins[i - 1].count;
        const double cost =
            2 * BOX_COST +
            (side.box.area() * side.count + right_cost[i]) / area;
        if (side.count && side.count < count && cost < best.cost)
        {
            best = {axis, low + i * per_bin, cost};
        }
    }
}

// Visits points on each triangle of three corners, no farther apart than
// spacing along an edge, so that a large one covers every cell below it
// (robot/envelope.py, sample_points).
template<class Visit>
void visitSamples(const V* corners, int count, double spacing, Visit visit)
{
    for (int corner = 0; corner < 3; corner++)
    {
        for (int i = 0; i < count; i++)
        {
            visit(corners[3 * i + corner]);
        }
    }
    std::map<int, std::vector<const V*>> by_steps;
    for (int i = 0; i < count; i++)
    {
        const V* p = corners + 3 * i;
        double longest = 0;
        for (const V& edge : {p[1] - p[0], p[2] - p[1], p[0] - p[2]})
        {
            longest = std::max(longest, std::sqrt(edge.dot(edge)));
        }
        const int steps = (int)std::ceil(longest / spacing);
        if (steps > 1)
        {
            by_steps[steps].push_back(p);
        }
    }
    for (const auto& [steps, triangles] : by_steps)
    {
        for (int i = 0; i <= steps; i++)
        {
            for (int j = 0; i + j <= steps; j++)
            {
                const double s = i / (double)steps, t = j / (double)steps;
                for (const V* p : triangles)
                {
                    visit(p[0] + (p[1] - p[0]) * s + (p[2] - p[0]) * t);
                }
            }
        }
    }
}

// The numbers seen so far, none of them negative.
class NumberSet
{
public:
    NumberSet() : slots(1 << 20, EMPTY) {}

public:
    // Whether the number is new.
    bool add(int64_t number)
    {
        size_t slot = this->slotOf(number);
        if (this->slots[slot] == number)
        {
            return false;
        }
        this->slots[slot] = number;
        if (++this->count * 2 > this->slots.size())
        {
            this->grow();
        }
        return true;
    }

protected:
    size_t slotOf(int64_t number) const
    {
        const size_t last = this->slots.size() - 1;
        size_t slot = (uint64_t)number * 0x9E3779B97F4A7C15u >> 20 & last;
        while (this->slots[slot] != EMPTY && this->slots[slot] != number)
        {
            slot = (slot + 1) & last;
        }
        return slot;
    }

    void grow()
    {
        std::vector<int64_t> old(this->slots.size() * 2, EMPTY);
        old.swap(this->slots);
        for (const int64_t number : old)
        {
            if (number != EMPTY)
            {
                this->slots[this->slotOf(number)] = number;
            }
        }
    }

protected:
    static constexpr int64_t EMPTY = -1;
    std::vector<int64_t> slots;
    size_t count{0};
};

// Where to divide a node's triangles, or their end to keep them together.
int divide(Item* items, const Task& task, const Box& box, const Box& middles)
{
    const int count = task.end - task.first;
    if (count <= 1)
    {
        return task.end;
    }
    Cut best;
    if (task.depth < DEEPEST_CUT)
    {
        for (int axis = 0; axis < 3; axis++)
        {
            tryAxis(
                best,
                axis,
                items + task.first,
                count,
                middles.low[axis],
                middles.high[axis],
                box.area());
        }
    }
    if (count <= LARGEST_LEAF && best.cost >= count)
    {
        return task.end;
    }
    if (best.axis >= 0)
    {
        const auto below = [&](const Item& item)
        { return item.middle[best.axis] < best.position; };
        const int middle =
            std::partition(items + task.first, items + task.end, below) - items;
        if (middle > task.first && middle < task.end)
        {
            return middle;
        }
    }
    return count <= LARGEST_LEAF ? task.end : (task.first + task.end) / 2;
}

// Fills the task's node and returns where to divide its triangles, or their end
// if it is a leaf.
int fillNode(Node& node, Item* items, const Task& task)
{
    Box box, middles;
    for (int i = task.first; i < task.end; i++)
    {
        box.add(items[i].box);
        middles.add(items[i].middle);
    }
    node.lo = {box.low[0], box.low[1], box.low[2]};
    node.hi = {box.high[0], box.high[1], box.high[2]};
    const int middle = divide(items, task, box, middles);
    if (middle == task.end)
    {
        node.first = task.first;
        node.count = task.end - task.first;
    }
    return middle;
}

// Fills nodes with a tree, its root the first of them, and returns how many.
int growTree(Node* nodes, Item* items, const Task& root)
{
    int num_nodes = 1;
    std::vector<Task> tasks{root};
    while (!tasks.empty())
    {
        const Task task = tasks.back();
        tasks.pop_back();
        Node& node = nodes[task.node];
        const int middle = fillNode(node, items, task);
        if (middle == task.end)
        {
            continue;
        }
        node.first = num_nodes;
        node.count = 0;
        tasks.push_back({num_nodes + 1, middle, task.end, task.depth + 1});
        tasks.push_back({num_nodes, task.first, middle, task.depth + 1});
        num_nodes += 2;
    }
    return num_nodes;
}

// Puts a branch's root at one place in a tree and the other nodes at another.
void graft(const Node* branch, int num_nodes, Node* nodes, int root, int others)
{
    for (int i = 0; i < num_nodes; i++)
    {
        Node& node = nodes[i ? others + i - 1 : root];
        node = branch[i];
        if (!node.count)
        {
            node.first += others - 1;
        }
    }
}

// growTree on several threads. The nodes are the same, in the same order.
int growTree(Node* nodes, Item* items, const Task& task, int threads)
{
    const int count = task.end - task.first;
    threads = std::min(threads, count / TRIANGLES_PER_THREAD);
    if (threads < 2)
    {
        return growTree(nodes, items, task);
    }
    const int middle = fillNode(nodes[0], items, task);
    if (middle == task.end)
    {
        return 1;
    }
    const int num_left = middle - task.first, num_right = task.end - middle;
    const int helpers = std::clamp(
        (int)std::lround((double)threads * num_left / count),
        1,
        threads - 1);
    const std::unique_ptr<Node[]> left(new Node[2 * num_left]);
    const std::unique_ptr<Node[]> right(new Node[2 * num_right]);
    int left_size = 0;
    std::thread helper(
        [&]
        {
            const Task part{0, task.first, middle, task.depth + 1};
            left_size = growTree(left.get(), items, part, helpers);
        });
    const Task part{0, middle, task.end, task.depth + 1};
    const int right_size =
        growTree(right.get(), items, part, threads - helpers);
    helper.join();
    nodes[0].first = 1;
    nodes[0].count = 0;
    graft(left.get(), left_size, nodes, 1, 3);
    graft(right.get(), right_size, nodes, 2, 2 + left_size);
    return 1 + left_size + right_size;
}

}  // namespace



// Fills up to 2 * count nodes and the triangles' order in the leaves, and
// returns the number of nodes. A node's children are neighbours.
extern "C" int buildTree(
    int count,
    const Triangle* triangles,
    Node* nodes,
    int* order,
    int threads)
{
    std::vector<Item> items(count);
    for (int i = 0; i < count; i++)
    {
        Item& item = items[i];
        item.box = boxAround(triangles[i]);
        for (int axis = 0; axis < 3; axis++)
        {
            item.middle[axis] = item.box.middle(axis);
        }
        item.triangle = i;
    }
    const int num_nodes =
        growTree(nodes, items.data(), Task{0, 0, count, 0}, threads);
    for (int i = 0; i < count; i++)
    {
        order[i] = items[i].triangle;
    }
    return num_nodes;
}



// Recomputes the boxes of the given leaves, whose triangles moved, and of all
// the nodes around them. A node comes before its children, so taking the last
// one first finds them done. Fills changed with the nodes, and returns how many.
extern "C" int refitTree(
    Node* nodes,
    const Triangle* triangles,
    const int* parents,
    const int* leaves,
    int num_leaves,
    int* changed)
{
    std::priority_queue<int> waiting(leaves, leaves + num_leaves);
    int last = -1, num_changed = 0;
    while (!waiting.empty())
    {
        const int i = waiting.top();
        waiting.pop();
        if (i == last)
        {
            continue;
        }
        last = i;
        changed[num_changed++] = i;
        Node& node = nodes[i];
        const int first = node.first;
        Box box;
        if (node.count)
        {
            for (int j = first; j < first + (int)node.count; j++)
            {
                box.add(boxAround(triangles[j]));
            }
            node.lo = {box.low[0], box.low[1], box.low[2]};
            node.hi = {box.high[0], box.high[1], box.high[2]};
        }
        else
        {
            const Node &a = nodes[first], &b = nodes[first + 1];
            node.lo = {
                std::min(a.lo.x, b.lo.x),
                std::min(a.lo.y, b.lo.y),
                std::min(a.lo.z, b.lo.z)};
            node.hi = {
                std::max(a.hi.x, b.hi.x),
                std::max(a.hi.y, b.hi.y),
                std::max(a.hi.z, b.hi.z)};
        }
        if (i)
        {
            waiting.push(parents[i]);
        }
    }
    return num_changed;
}



// The lowest and highest z over each cell of a grid in the robot's frame
// (robot/envelope.py), of points pitched by an angle and then moved by offset.
extern "C" void envelopeExtremes(
    int count,
    const V* points,
    const V* offset,
    double cosine,
    double sine,
    double first_x,
    double first_y,
    double cell,
    int rows,
    int cols,
    double* lowest,
    double* highest)
{
    std::fill_n(lowest, rows * cols, INFINITY);
    std::fill_n(highest, rows * cols, -INFINITY);
    for (int i = 0; i < count; i++)
    {
        const V& p = points[i];
        const double x = cosine * p.x + sine * p.z + offset->x;
        const double y = p.y + offset->y;
        const double z = -sine * p.x + cosine * p.z + offset->z;
        const long col = std::lrint((x - first_x) / cell);
        const long row = std::lrint((y - first_y) / cell);
        if (row < 0 || row >= rows || col < 0 || col >= cols)
        {
            continue;
        }
        const long at = row * cols + col;
        lowest[at] = std::min(lowest[at], z);
        highest[at] = std::max(highest[at], z);
    }
}



// --- Points on triangles ----------------------------------------------------

// The first point in each cube of side voxel, of points on triangles of three
// corners. Fills up to capacity of them and returns how many there are.
extern "C" int thinSamples(
    int count,
    const V* corners,
    double spacing,
    double voxel,
    int capacity,
    V* out)
{
    constexpr int64_t MIDDLE = 1 << 20;  // 21 bits an axis
    NumberSet cubes;
    int found = 0;
    const auto keepFirst = [&](const V& p)
    {
        const int64_t x = (int64_t)std::floor(p.x / voxel) + MIDDLE;
        const int64_t y = (int64_t)std::floor(p.y / voxel) + MIDDLE;
        const int64_t z = (int64_t)std::floor(p.z / voxel) + MIDDLE;
        if (cubes.add(x << 42 | y << 21 | z))
        {
            if (found < capacity)
            {
                out[found] = p;
            }
            found++;
        }
    };
    visitSamples(corners, count, spacing, keepFirst);
    return found;
}

// Sets a bit for each slab of height that triangles pass through over each
// cell of a grid (sim/surroundings.py, structure_slabs).
extern "C" void markSlabs(
    int count,
    const V* corners,
    double spacing,
    double margin,
    double cell,
    double floor,
    double ceiling,
    double slab,
    int num_slabs,
    int rows,
    int cols,
    int64_t* slabs)
{
    const auto mark = [&](const V& p)
    {
        if (!(p.z < ceiling && p.z > floor))
        {
            return;
        }
        const double col = std::floor((p.x + margin) / cell + 0.5);
        const double row = std::floor((p.y + margin) / cell + 0.5);
        if (row < 0 || row >= rows || col < 0 || col >= cols)
        {
            return;
        }
        const int at = (int)std::floor((p.z - floor) / slab);
        slabs[(size_t)row * cols + (size_t)col] |=
            int64_t(1) << std::clamp(at, 0, num_slabs - 1);
    };
    visitSamples(corners, count, spacing, mark);
}

// Cardinal Space Mining Club, LANCE 2027. MIT license.

// Finds returns of things that aren't there: where a beam grazes an edge, the
// sensor reports something between the near and the far side.
//
// 600 small decision trees look at a return, its 44 neighbours and the two scans
// before. Trained with ghost-ml; what they were trained on and how good they are
// says models/ghost_filter/model.yaml.

#pragma once

#include <array>
#include <cstdint>
#include <filesystem>
#include <vector>

#include "lidar/scan.hpp"


namespace lance::lidar
{

class GhostFilter
{
public:
    /* Throws if the file is damaged, or its trees expect other inputs than
     * this code computes. */
    explicit GhostFilter(const std::filesystem::path& weights);

public:
    /* Sets FLAG_GHOST on the returns that are probably none. Wants every scan,
     * in their order. */
    void mark(Scan& scan);

protected:
    /* A value per beam, by direction: row 0 is the highest layer, and the beams
     * of a column lie above each other. A border as wide as the trees look
     * around: to the sides it repeats the other end, above and below it is
     * empty. */
    static constexpr int MARGIN_ROWS = 2;
    static constexpr int MARGIN_COLUMNS = 4;
    static constexpr int WIDTH = NUM_COLUMNS + 2 * MARGIN_COLUMNS;
    static constexpr int HEIGHT = NUM_LAYERS + 2 * MARGIN_ROWS;
    using Grid = std::array<float, size_t{WIDTH} * size_t{HEIGHT}>;

    /* A scan takes half a million walks down a tree. So a node is small, and a
     * walk has no branches that a processor would have to guess: a leaf leads to
     * itself, and every walk takes as many steps as the tree is deep. Eight
     * returns go side by side, since each step waits for the one before. */
    struct Node
    {
        float split{0.f};
        uint8_t feature{0};
        uint8_t is_unknown_left{0};
        std::array<uint8_t, 2> next{};  // in this tree: right, left
    };

    struct Tree
    {
        size_t root;
        int depth;
    };

    /* After so many trees, a sum below this won't become a ghost any more. */
    struct Exit
    {
        size_t num_trees;
        double least_sum;
    };

    /* The logarithm of the distances, which makes a step of 5 % the same
     * everywhere. Not a number where there is no return. */
    struct Past
    {
        int64_t stamp_ns{0};
        Grid log_range{};
    };

    struct Features;
    struct Candidate;

protected:
    void readTrees(std::istream& file, size_t num_trees);
    static const std::array<size_t, NUM_BEAMS>& cellsOfBeams();
    static void closeCircle(Grid& grid);
    void lookAt(const Scan& scan);
    /* Adds the trees from `first` to `last` to the sums. */
    void addTrees(std::vector<Candidate>& candidates, size_t first, size_t last)
        const;

protected:
    double least_sum{0.};  // from which on it is a ghost
    double first_sum{0.};
    std::vector<Tree> trees;
    std::vector<Node> nodes;
    std::vector<double> leaves;  // what each node adds, if it is a leaf
    std::vector<Exit> exits;

    // --- The scan, and the two before it ---
    Grid range_m{};
    Grid intensity{};
    std::array<Past, 3> scans;  // newest first
    std::array<bool, 3> is_known{};
    Grid is_unsteady{};  // against the scan before: another distance, 0 or 1
    Grid is_new{};       // nothing there before, 0 or 1
};

}  // namespace lance::lidar

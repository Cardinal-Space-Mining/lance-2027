// Cardinal Space Mining Club, LANCE 2027. MIT license.

#include "lidar/filters/ghost_filter.hpp"

#include <algorithm>
#include <cmath>
#include <format>
#include <fstream>
#include <limits>
#include <map>
#include <numbers>
#include <sstream>
#include <stdexcept>
#include <string>


namespace lance::lidar
{

namespace
{

constexpr float NOTHING = std::numeric_limits<float>::quiet_NaN();

// --- The inputs of the trees. ghost-ml computes them in the same way, in
// artifact_features.py, and writes its settings into the weights file ---

constexpr float SAME_LOG = 0.05f;  // 5 % of the distance
constexpr float FAR_LOG = 0.4f;
constexpr float MOST_LOG = 4.f;
constexpr uint16_t LEAST_RANGE_MM = 200;
constexpr int64_t LONGEST_GAP_NS = 80'000'000;  // between two scans
constexpr size_t NUM_FEATURES = 69;

const std::map<std::string, std::string> EXPECTED_SETTINGS{
    {         "cols",                     "360"},
    {"use_intensity",                       "1"},
    {"intensity_max",                 "65535.0"},
    {  "min_range_m",                     "0.2"},
    { "ring_offsets",           "5 -2 -1 0 1 2"},
    {  "col_offsets", "9 -4 -3 -2 -1 0 1 2 3 4"},
    {    "close_log",                    "0.05"},
    {      "far_log",                     "0.4"},
    {         "clip",                     "4.0"},
    {    "max_dt_ns",                "80000000"},
    { "time_offsets",                 "2 -2 -1"},
    {   "n_features",                      "69"},
    {      "compare",                      "lt"}
};


/* So that a float is below the result exactly when it is below the value. */
float roundedUp(double value)
{
    const auto nearest = static_cast<float>(value);
    return double{nearest} < value
               ? std::nextafter(nearest, std::numeric_limits<float>::infinity())
               : nearest;
}

/* Keeps "nothing there" as it is. */
float limited(float difference)
{
    return std::isnan(difference) ? difference
                                  : std::clamp(difference, -MOST_LOG, MOST_LOG);
}

}  // namespace


const std::array<size_t, NUM_BEAMS>& GhostFilter::cellsOfBeams()
{
    static const auto CELLS = []()
    {
        constexpr double TURN_RAD = 2. * std::numbers::pi;
        std::array<size_t, NUM_BEAMS> cells{};
        for (size_t beam = 0; beam < NUM_BEAMS; beam++)
        {
            const size_t layer = beam / NUM_COLUMNS;
            const double first_rad = std::remainder(
                layerDirection(layer).first_azimuth_rad,
                TURN_RAD);
            const auto first_column = static_cast<size_t>(
                std::floor((first_rad / TURN_RAD + 0.5) * NUM_COLUMNS));
            const size_t column =
                (first_column + beam % NUM_COLUMNS) % NUM_COLUMNS;
            const size_t row = NUM_LAYERS - 1 - layer;
            cells[beam] = (row + MARGIN_ROWS) * WIDTH + column + MARGIN_COLUMNS;
        }

        return cells;
    }();
    return CELLS;
}

void GhostFilter::closeCircle(Grid& grid)
{
    for (size_t row = MARGIN_ROWS; row < MARGIN_ROWS + NUM_LAYERS; row++)
    {
        float* const first = grid.data() + row * WIDTH;
        std::copy_n(first + NUM_COLUMNS, MARGIN_COLUMNS, first);
        std::copy_n(
            first + MARGIN_COLUMNS,
            MARGIN_COLUMNS,
            first + MARGIN_COLUMNS + NUM_COLUMNS);
    }
}


/* The inputs for one return, in the order that the trees know them by. `at`
 * points to the return's own cell of a grid. */
struct GhostFilter::Features
{
    std::array<float, NUM_FEATURES> values;
    size_t count{0};

    void add(float value) { this->values[this->count++] = value; }

    /* How the distance goes on around it. */
    void addNeighbours(const float* at)
    {
        const float own = *at;
        float num_same = 0.f;  // of the 14 nearest
        float num_returns = 0.f;
        float num_same_in_row = 0.f;
        float num_behind = 0.f;
        float num_in_front = 0.f;
        float sum = 0.f;
        float sum_sq = 0.f;

        for (int dr = -MARGIN_ROWS; dr <= MARGIN_ROWS; dr++)
        {
            for (int dc = -MARGIN_COLUMNS; dc <= MARGIN_COLUMNS; dc++)
            {
                if (dr == 0 && dc == 0)
                {
                    continue;
                }

                const float difference = limited(at[dr * WIDTH + dc] - own);
                this->add(difference);

                const bool is_same = std::abs(difference) < SAME_LOG;
                num_same_in_row += dr == 0 && is_same;

                if (std::abs(dr) <= 1 && std::abs(dc) <= 2 &&
                    !std::isnan(difference))
                {
                    num_returns++;
                    num_same += is_same;
                    num_behind += difference > FAR_LOG;
                    num_in_front += difference < -FAR_LOG;
                    const float most_one = std::clamp(difference, -1.f, 1.f);
                    sum += most_one;
                    sum_sq += most_one * most_one;
                }
            }
        }

        const float left = limited(at[-1] - own);
        const float right = limited(at[1] - own);
        const float count = std::max(num_returns, 1.f);
        const float mean = sum / count;
        this->add(num_same);
        this->add(num_returns);
        this->add(num_same_in_row);
        this->add(std::fmin(std::abs(left), std::abs(right)));
        this->add(-left * right);  // above 0: between both, as on an edge
        this->add(num_behind);
        this->add(num_in_front);
        this->add(std::sqrt(std::max(sum_sq / count - mean * mean, 0.f)));
    }

    /* Whether it was there before: one scan ago, and two. */
    void addPast(const GhostFilter& filter, size_t cell)
    {
        const float own = filter.scans[0].log_range[cell];
        float num_same = 0.f;
        float num_known = 0.f;
        float least = 0.f;  // of the changes, and one that is none
        float sum = 0.f;
        float most = 0.f;

        for (const size_t scans_ago : {2, 1})
        {
            for (const int dc : {-1, 0, 1})
            {
                const float before =
                    filter.is_known[scans_ago]
                        ? (&filter.scans[scans_ago].log_range[cell])[dc]
                        : NOTHING;
                const float change = limited(before - own);
                this->add(change);
                if (dc == 0 && !std::isnan(change))
                {
                    num_known++;
                    num_same += std::abs(change) < SAME_LOG;
                    least = std::min(least, change);
                    most = std::max(most, change);
                    sum += change;
                }
            }
        }

        // Of up to three numbers: the middle one, or between the middle two
        const float median = num_known == 2.f ? sum - least - most : sum / 2.f;
        this->add(num_same);
        this->add(std::abs(median));
        this->add(sumAround(&filter.is_unsteady[cell]));
        this->add(sumAround(&filter.is_new[cell]));
    }

    void addIntensity(const float* at)
    {
        this->add(*at);
        this->add(at[-1] - *at);
        this->add(at[1] - *at);
        this->add(at[-WIDTH] - *at);
        this->add(at[WIDTH] - *at);
    }

    /* Over the rows above and below and two columns to each side. */
    static float sumAround(const float* at)
    {
        float sum = 0.f;

        for (int dr = -1; dr <= 1; dr++)
        {
            for (int dc = -2; dc <= 2; dc++)
            {
                sum += at[dr * WIDTH + dc];
            }
        }

        return sum;
    }
};


struct GhostFilter::Candidate
{
    size_t beam;
    double sum;
    Features features;
};


// --- The weights file --------------------------------------------------------
// Lines of a name and its values. Then "trees N NODES", and for each "tree
// NODES" with a line per node: feature, split, left, right, where to go if the
// feature is unknown, and what a leaf adds.

GhostFilter::GhostFilter(const std::filesystem::path& weights)
{
    std::ifstream file{weights};
    std::string line;
    if (!std::getline(file, line) || line != "lidar_artifact_model 1")
    {
        throw std::runtime_error{
            std::format("{}: no ghost filter", weights.string())};
    }

    size_t num_checked = 0;

    while (std::getline(file, line))
    {
        const size_t space = line.find(' ');
        const std::string name = line.substr(0, space);
        const std::string rest = line.substr(std::min(space + 1, line.size()));
        std::istringstream values{rest};

        const auto expected = EXPECTED_SETTINGS.find(name);
        if (expected != EXPECTED_SETTINGS.end())
        {
            if (expected->second != rest)
            {
                throw std::runtime_error{std::format(
                    "{}: trained with {} {}, this code has {}",
                    weights.string(),
                    name,
                    rest,
                    expected->second)};
            }

            num_checked++;
        }
        else if (name == "threshold")
        {
            double probability = 0.;
            values >> probability;
            this->least_sum = std::log(probability / (1. - probability));
        }
        else if (name == "base_margin")
        {
            values >> this->first_sum;
        }
        else if (name == "early_exit")
        {
            size_t count = 0;
            values >> count;

            for (Exit exit{}; values >> exit.num_trees >> exit.least_sum;)
            {
                this->exits.push_back(exit);
            }
        }
        else if (name == "trees")
        {
            size_t num_trees = 0;
            values >> num_trees;
            this->readTrees(file, num_trees);
            break;
        }
    }

    if (num_checked != EXPECTED_SETTINGS.size() || this->trees.empty())
    {
        throw std::runtime_error{
            std::format("{}: incomplete", weights.string())};
    }
}

void GhostFilter::readTrees(std::istream& file, size_t num_trees)
{
    for (size_t i = 0; i < num_trees; i++)
    {
        std::string word;
        size_t num_nodes = 0;
        file >> word >> num_nodes;
        const size_t root = this->nodes.size();
        int depth = 0;
        std::vector<int> depths(num_nodes, 0);

        for (size_t at = 0; at < num_nodes; at++)
        {
            int feature = 0;
            std::string split;  // as text: it can be "-inf"
            size_t left = 0;
            size_t right = 0;
            int is_unknown_left = 0;
            double leaf = 0.;
            file >> feature >> split;
            if (feature < 0)
            {
                int none = 0;
                file >> none >> none >> is_unknown_left >> leaf;
                left = right = at;
            }
            else
            {
                file >> left >> right >> is_unknown_left >> leaf;
            }

            // Below its parent, so that a walk ends
            const bool is_leaf = feature < 0;
            const bool is_below = left > at && right > at;
            if (!file || num_nodes > 255 || left >= num_nodes ||
                right >= num_nodes || (!is_leaf && !is_below) ||
                feature >= static_cast<int>(NUM_FEATURES))
            {
                throw std::runtime_error{"a damaged tree in the ghost filter"};
            }

            if (!is_leaf)
            {
                depths[left] = depths[right] = depths[at] + 1;
                depth = std::max(depth, depths[left]);
            }

            this->nodes.push_back({
                .split = is_leaf ? 0.f : roundedUp(std::stod(split)),
                .feature = static_cast<uint8_t>(std::max(feature, 0)),
                .is_unknown_left = static_cast<uint8_t>(is_unknown_left != 0),
                .next = {
                         static_cast<uint8_t>(right),
                         static_cast<uint8_t>(left)}
            });
            this->leaves.push_back(leaf);
        }

        this->trees.push_back({root, depth});
    }
}


// --- Scans -------------------------------------------------------------------

void GhostFilter::mark(Scan& scan)
{
    this->lookAt(scan);

    std::vector<Candidate> candidates;
    candidates.reserve(NUM_BEAMS);
    for (size_t beam = 0; beam < NUM_BEAMS; beam++)
    {
        const size_t cell = cellsOfBeams()[beam];
        if (std::isnan(this->range_m[cell]))
        {
            continue;
        }

        const size_t row = NUM_LAYERS - 1 - beam / NUM_COLUMNS;
        Candidate& candidate = candidates.emplace_back();
        candidate.beam = beam;
        candidate.sum = this->first_sum;

        Features& features = candidate.features;
        features.add(this->range_m[cell]);
        features.add(static_cast<float>(row));
        features.addNeighbours(&this->scans[0].log_range[cell]);
        features.addPast(*this, cell);
        features.addIntensity(&this->intensity[cell]);
    }

    // Most are clearly no ghosts after the first hundred trees
    size_t first = 0;

    for (const Exit& exit : this->exits)
    {
        this->addTrees(candidates, first, exit.num_trees);
        std::erase_if(
            candidates,
            [&exit](const Candidate& candidate)
            { return candidate.sum < exit.least_sum; });
        first = exit.num_trees;
    }

    this->addTrees(candidates, first, this->trees.size());

    for (const Candidate& candidate : candidates)
    {
        if (candidate.sum >= this->least_sum)
        {
            scan.flags[candidate.beam] |= FLAG_GHOST;
        }
    }
}

/* Everything that the features of several returns share. */
void GhostFilter::lookAt(const Scan& scan)
{
    std::ranges::rotate(this->scans, this->scans.end() - 1);
    Past& now = this->scans[0];
    now.stamp_ns = scan.stamp_ns;
    now.log_range.fill(NOTHING);
    this->intensity.fill(NOTHING);

    for (const int64_t ago : {1, 2})
    {
        const int64_t gap_ns = std::abs(
            scan.stamp_ns - this->scans[static_cast<size_t>(ago)].stamp_ns);
        this->is_known[static_cast<size_t>(ago)] =
            gap_ns <= ago * LONGEST_GAP_NS;
    }

    for (size_t beam = 0; beam < NUM_BEAMS; beam++)
    {
        const size_t cell = cellsOfBeams()[beam];
        const bool is_there = scan.range_mm[beam] >= LEAST_RANGE_MM;
        const float range_m = static_cast<float>(scan.range_mm[beam]) / 1000.f;

        // log() of a double: that of a float differs in its last digit between
        // libraries, which can send a return down another branch
        this->range_m[cell] = is_there ? range_m : NOTHING;
        this->intensity[cell] =
            is_there ? static_cast<float>(scan.intensity[beam]) / 65535.f
                     : NOTHING;
        now.log_range[cell] =
            is_there ? static_cast<float>(std::log(double{range_m})) : NOTHING;

        const float before =
            this->is_known[1] ? this->scans[1].log_range[cell] : NOTHING;
        const float change = before - now.log_range[cell];
        this->is_new[cell] = is_there && std::isnan(before);
        this->is_unsteady[cell] = std::abs(change) > SAME_LOG;
    }

    for (Grid* grid :
         {&now.log_range, &this->intensity, &this->is_new, &this->is_unsteady})
    {
        closeCircle(*grid);
    }
}

void GhostFilter::addTrees(
    std::vector<Candidate>& candidates,
    size_t first,
    size_t last) const
{
    constexpr size_t SIDE_BY_SIDE = 8;

    for (size_t start = 0; start < candidates.size(); start += SIDE_BY_SIDE)
    {
        const size_t count = std::min(SIDE_BY_SIDE, candidates.size() - start);
        Candidate* const group = &candidates[start];

        for (size_t i = first; i < last; i++)
        {
            const Tree& tree = this->trees[i];
            const Node* const nodes = &this->nodes[tree.root];
            std::array<size_t, SIDE_BY_SIDE> at{};

            for (int step = 0; step < tree.depth; step++)
            {
                for (size_t k = 0; k < count; k++)
                {
                    const Node& node = nodes[at[k]];
                    const float value = group[k].features.values[node.feature];
                    const unsigned is_left =
                        unsigned{value < node.split} |
                        (unsigned{std::isnan(value)} & node.is_unknown_left);
                    at[k] = node.next[is_left];
                }
            }
            for (size_t k = 0; k < count; k++)
            {
                group[k].sum += this->leaves[tree.root + at[k]];
            }
        }
    }
}

}  // namespace lance::lidar

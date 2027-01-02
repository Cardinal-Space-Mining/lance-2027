// Cardinal Space Mining Club, LANCE 2027. MIT license.

#include "perception/map/beam_index.hpp"

#include <algorithm>
#include <cmath>


namespace lance::perception
{

BeamIndex::BeamIndex(float radius_rad) :
    radius_rad{radius_rad},
    num_rows{std::max(1, static_cast<int>(2.f / radius_rad))},
    num_columns{std::max(1, static_cast<int>(FULL_TURN / (1.5f * radius_rad)))}
{
}

void BeamIndex::rebuild(std::vector<Beam> beams)
{
    this->beams = std::move(beams);
    this->entries.clear();

    for (auto& sector : this->sectors)
    {
        sector.clear();
    }

    for (uint32_t beam = 0; beam < this->beams.size(); beam++)
    {
        this->insert(beam);
    }

    this->sortByCell();

    for (auto& sector : this->sectors)
    {
        std::ranges::sort(sector, {}, &SectorBeam::sin_elevation);
    }
}

const Beam* BeamIndex::nextBelow(
    const Eigen::Vector3f& direction,
    float max_angle_rad) const
{
    const float sin_elevation = direction.z();
    const auto& sector = this->sectors[sectorOf(azimuthOf(direction))];
    const auto above = std::ranges::lower_bound(
        sector,
        sin_elevation,
        {},
        &SectorBeam::sin_elevation);

    if (above == sector.begin())
    {
        return nullptr;
    }

    const SectorBeam& below = *(above - 1);
    const float cos_elevation =
        std::sqrt(std::max(0.f, 1.f - sin_elevation * sin_elevation));
    const bool is_close =
        sin_elevation - below.sin_elevation <= max_angle_rad * cos_elevation;
    return is_close ? &this->beams[below.beam] : nullptr;
}

size_t BeamIndex::sectorOf(float azimuth)
{
    return static_cast<size_t>(std::min(
        static_cast<int>(azimuth * (NUM_SECTORS / FULL_TURN)),
        NUM_SECTORS - 1));
}

/* The closer to straight up, the more azimuth the radius spans. */
float BeamIndex::azimuthReach(float sin_elevation) const
{
    constexpr float MOST_PER_RADIAN = 2.f * 1.05f;

    const float highest =
        std::min(1.f, std::abs(sin_elevation) + this->radius_rad);
    const float cos_elevation = std::sqrt(1.f - highest * highest);
    return cos_elevation > this->radius_rad
               ? MOST_PER_RADIAN * this->radius_rad / cos_elevation
               : FULL_TURN;
}

void BeamIndex::insert(uint32_t beam)
{
    const Eigen::Vector3f& direction = this->beams[beam].direction;
    const float azimuth = azimuthOf(direction);
    const float sin_elevation = direction.z();
    this->sectors[sectorOf(azimuth)].push_back({sin_elevation, beam});

    const int first_row = this->rowOf(sin_elevation - this->radius_rad);
    const int last_row = this->rowOf(sin_elevation + this->radius_rad);

    const float reach = this->azimuthReach(sin_elevation);
    int first_column = this->columnOf(azimuth - reach);
    int last_column = this->columnOf(azimuth + reach);

    if (last_column - first_column >= this->num_columns)
    {
        first_column = 0;
        last_column = this->num_columns - 1;
    }

    for (int row = first_row; row <= last_row; row++)
    {
        for (int i = first_column; i <= last_column; i++)
        {
            const int column = (i + this->num_columns) % this->num_columns;
            this->entries.push_back(
                {static_cast<uint32_t>(row * this->num_columns + column),
                 beam});
        }
    }
}

/* Counts first how many there are in each cell, and so knows where they go. */
void BeamIndex::sortByCell()
{
    const int num_cells = this->num_rows * this->num_columns;
    this->first_beams.assign(static_cast<size_t>(num_cells) + 1, 0);

    for (const Entry& entry : this->entries)
    {
        this->first_beams[entry.cell]++;
    }

    uint32_t end = 0;
    for (uint32_t& first_beam : this->first_beams)
    {
        end += first_beam;
        first_beam = end;
    }

    // Filled from the back, which moves the ends to the beginnings
    this->beams_by_cell.resize(this->entries.size());
    for (const Entry& entry : this->entries)
    {
        this->beams_by_cell[--this->first_beams[entry.cell]] =
            this->beams[entry.beam];
    }
}

}  // namespace lance::perception

// Cardinal Space Mining Club, LANCE 2027. MIT license.

// A scan in about 3.4 kB: distances right to 1 mm, reflectors exact. zstd needs
// twice as much, because the last digits of a distance are noise.
//
//  1. Distances are rounded to 2 mm. The sensor's own noise is 3.6 mm.
//  2. Each is predicted from its neighbours, and only the error is sent.
//  3. How large the error may be depends on the neighbours: small on flat ground,
//     large at an edge. Hundreds of such cases have their own table of how often
//     which error comes, counted once in recordings (`train_scan_codec`).
//  4. An entropy coder (rANS) turns that into bits: -log2 of the probability.
//
// Every scan stands for itself, so a lost one costs only itself. Both sides have
// the tables compiled in. A scan from a build with others is refused.

#pragma once

#include <cstddef>
#include <cstdint>
#include <vector>

#include "lidar/scan.hpp"


namespace lance::link
{

/* Distances up to 32.7 m. What was taken for a ghost or dust isn't sent: it
 * arrives as a beam without a return. Nor are the time and the intensity. */
std::vector<uint8_t> encodeScan(const lidar::Scan& scan);

/* False if the bytes are damaged, or from a build with other tables. */
bool decodeScan(const uint8_t* data, size_t size, lidar::Scan& scan);

}  // namespace lance::link

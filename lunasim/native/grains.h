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

/* Soil in flight as grains with breakable bonds: a material point method
   (MLS-MPM with APIC transfer). The host side and the reasons are in
   lunasim/sim/stream.py.

   Every machine must give the same bits, so that a recording doesn't depend
   on it. That is why:
   - everything here is +, -, *, / and sqrt on floats, which IEEE 754 rounds
     exactly (no log, exp or trigonometry, whose libraries differ), compiled
     without fused multiply-add;
   - the grid sums are integers, so the order of addition doesn't matter.

   This file says what a grain is; grain_motion.h how it moves. */

#pragma once

#include <cmath>
#ifdef __x86_64__
    #include <immintrin.h>
#endif

// Always inlined, or the compiler passes the wide vectors through memory.
#define GRAIN_FN static inline __attribute__((always_inline))

/* Grid sums are kg and kg m/s in units of 2^-44: about 6e-14, with room for
   500,000 kg m/s in a node. */
constexpr float GRAIN_FIXED = 17592186044416.0f;

struct Vec3f
{
    float x, y, z;
};

/* One grain of about 1 cm³. Positions are relative to the grid's corner. */
template<class Real>
struct alignas(sizeof(Real)) GrainOf
{
    Real position[3];  // m
    Real velocity[3];  // m/s
    Real affine[9];    // velocity gradient, row major, 1/s
    Real strain[6];    // elastic log strain: xx, yy, zz, xy, xz, yz
    Real gap;          // volume strain by which torn soil has opened
    Real bond;         // 1 intact, 0 broken; pressure restores a part
    Real cohesion;     // Pa while intact
    Real mass;         // kg
    Real volume;       // m³ when released
};
using Grain = GrainOf<float>;

struct GrainStep
{
    int nx, ny, nz;
    int grip;  // whether the belt holds soil that is still behind its lip
    float cell, dt, gravity;
    float shear_modulus, lame;      // Pa
    float failure_strain;           // plastic strain that breaks a bond
    float firm_pressure;            // that restores half of a broken bond, Pa
    float firm_share;               // of what is missing, restored per step
    float cone_loose, cone_packed;  // Drucker-Prager slopes
    float cotangent_loose, cotangent_packed;  // of the friction angles
    float ground_friction;                    // at rest
    float ground_friction_fast;  // above fluid_speed: air trapped in the
    float fluid_speed;           // powder carries it, m/s
    float fluid_share;    // of its own friction that broken soil keeps then
    Vec3f lip;            // the belt's end, relative to the grid's corner
    float belt_axes[9];   // belt frame in the world, columns x (forward), y, z
    Vec3f belt_velocity;  // m/s
    float grip_length, grip_half_width, grip_height;  // m
};

/* What lies under one column of nodes. */
struct GrainColumn
{
    float ground;  // m
    Vec3f normal;
    float solid;  // 1 for walls, rocks and the robot's belts
};

enum class NodeKind : unsigned char
{
    Free,
    Ground,
    Belt,
    Solid
};

struct alignas(32) GrainNode
{
    long long mass, x, y, z;
};

/* Four floats that a processor can handle at once: of one node, or one of each
   of four grains. Eight if it has AVX2. */
typedef float Lanes __attribute__((vector_size(16)));
typedef float Floats __attribute__((vector_size(32)));

/* Nodes of a box in the grid, column after column. */
template<class Node>
struct Box
{
    Node* nodes;
    int first[3];               // where in the grid the box starts
    int row_size, column_size;  // nodes to the next one along x and y
};

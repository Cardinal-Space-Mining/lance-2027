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

/* How a grain moves (grains.h).

   What happens to a grain by itself is written for a type Real: a float, or
   Reals, which are several grains at once. So it has no branches, but selects.

   No #pragma once: grain_blocks.h compiles these functions for more than one
   kind of processor. */

// Several grains at once.
#ifdef __AVX2__
typedef Floats Reals;
#else
typedef Lanes Reals;
#endif
typedef decltype(Reals{} < Reals{}) Wholes;

GRAIN_FN Reals select(const Wholes& condition, const Reals& a, const Reals& b)
{
    return condition ? a : b;
}

GRAIN_FN Wholes wholeOf(const Reals& a)
{
    return __builtin_convertvector(a, Wholes);
}

GRAIN_FN Reals realOf(const Wholes& a)
{
    return __builtin_convertvector(a, Reals);
}

GRAIN_FN Reals rootOf(const Reals& a)
{
#if defined(__AVX2__)
    return _mm256_sqrt_ps(a);
#elif defined(__x86_64__)
    return _mm_sqrt_ps(a);
#else
    return Lanes{
        std::sqrt(a[0]),
        std::sqrt(a[1]),
        std::sqrt(a[2]),
        std::sqrt(a[3])};
#endif
}

GRAIN_FN float select(bool condition, float a, float b)
{
    return condition ? a : b;
}

template<class Real>
GRAIN_FN Real smaller(const Real& a, const Real& b)
{
    return select(a < b, a, b);
}

template<class Real>
GRAIN_FN Real larger(const Real& a, const Real& b)
{
    return select(a > b, a, b);
}

GRAIN_FN int wholeOf(float a) { return (int)a; }

GRAIN_FN float realOf(int a) { return (float)a; }

GRAIN_FN float rootOf(float a) { return std::sqrt(a); }

GRAIN_FN float dotOf(Vec3f a, Vec3f b)
{
    return a.x * b.x + a.y * b.y + a.z * b.z;
}

/* Quadratic B-spline weights of the three nodes from base along one axis. */
template<class Real>
struct SplineOf
{
    decltype(wholeOf(Real{})) base;
    Real offset;  // grain position relative to base, in cells
    Real weight[3];
};

template<class Real>
GRAIN_FN SplineOf<Real> splineAt(const Real& position, float inverse_cell)
{
    SplineOf<Real> s;
    const Real cells = position * inverse_cell;
    s.base = wholeOf(cells - 0.5f);  // positions stay above one cell
    s.offset = cells - realOf(s.base);
    const Real a = 1.5f - s.offset, b = s.offset - 1.0f, c = s.offset - 0.5f;
    s.weight[0] = 0.5f * a * a;
    s.weight[1] = 0.75f - b * b;
    s.weight[2] = 0.5f * c * c;
    return s;
}

/* Move the elastic strain with the flow, then return it to the yield surface:
   friction plus a cohesion that shearing or opening destroys and pressure
   restores. */
template<class Real>
GRAIN_FN void deform(GrainOf<Real>& g, const GrainStep& s)
{
    const Real none = Real{}, all = Real{} + 1.0f;
    const Real* l = g.affine;
    const float h = s.dt;
    // Half the difference of the off-diagonal gradients is the rotation.
    const Real wxy = 0.5f * h * (l[1] - l[3]);
    const Real wxz = 0.5f * h * (l[2] - l[6]);
    const Real wyz = 0.5f * h * (l[5] - l[7]);
    const Real xx = g.strain[0], yy = g.strain[1], zz = g.strain[2];
    const Real xy = g.strain[3], xz = g.strain[4], yz = g.strain[5];
    const Real e[6] = {
        xx + h * l[0] + 2.0f * (wxy * xy + wxz * xz),
        yy + h * l[4] + 2.0f * (wyz * yz - wxy * xy),
        zz + h * l[8] - 2.0f * (wxz * xz + wyz * yz),
        xy + 0.5f * h * (l[1] + l[3]) + wxy * (yy - xx) + wxz * yz + wyz * xz,
        xz + 0.5f * h * (l[2] + l[6]) + wxz * (zz - xx) + wxy * yz - wyz * xy,
        yz + 0.5f * h * (l[5] + l[7]) + wyz * (zz - yy) - wxy * xz - wxz * xy,
    };
    const Real trace = e[0] + e[1] + e[2];
    const Real mean = trace * (1.0f / 3.0f);
    const Real dx = e[0] - mean, dy = e[1] - mean, dz = e[2] - mean;
    const Real shear = rootOf(
        dx * dx + dy * dy + dz * dz +
        2.0f * (e[3] * e[3] + e[4] * e[4] + e[5] * e[5]));

    // Air trapped in broken soil at speed carries part of its weight.
    const Real* v = g.velocity;
    const Real speed = rootOf(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
    const Real fast = smaller<Real>(all, speed / s.fluid_speed);
    const Real air = (1.0f - s.fluid_share) * fast * fast * (1.0f - g.bond);
    const Real cone =
        (1.0f - air) * (s.cone_loose + (s.cone_packed - s.cone_loose) * g.bond);
    const Real cotangent =
        s.cotangent_loose + (s.cotangent_packed - s.cotangent_loose) * g.bond;
    const float bulk3 = 3.0f * s.lame + 2.0f * s.shear_modulus;
    // Volume strain at which the soil tears, and shear at which it slides.
    const Real tear = 3.0f * g.cohesion * g.bond * cotangent / bulk3;
    const Real opened = trace + g.gap;
    const Real limit =
        cone * bulk3 / (2.0f * s.shear_modulus) * (tear - opened);
    const auto torn = opened >= tear;
    const auto sliding = shear > limit;
    const Real apart = opened - tear;
    const Real plastic =
        select(torn, shear + apart, select(sliding, shear - limit, none));
    // Of the shear strain.
    const Real keep = select(torn, none, select(sliding, limit / shear, all));
    const Real volumetric = select(torn, tear, opened);
    g.gap = select(torn, smaller<Real>(apart, Real{} + 0.3f), none);
    const Real third = volumetric * (1.0f / 3.0f);
    g.strain[0] = keep * dx + third;
    g.strain[1] = keep * dy + third;
    g.strain[2] = keep * dz + third;
    g.strain[3] = keep * e[3];
    g.strain[4] = keep * e[4];
    g.strain[5] = keep * e[5];
    g.bond = larger<Real>(none, g.bond - plastic / s.failure_strain);
    // Soil pressed together sticks again, the more so the harder it is pressed.
    const Real pressure = larger<Real>(none, -third * bulk3);
    const Real firm = pressure / (pressure + s.firm_pressure);
    g.bond = g.bond + s.firm_share * larger<Real>(none, firm - g.bond);
}

/* What a grain gives a node, before the node's weight: its mass and momentum
   (m, and m v + a r) at distance r (m). */
template<class Real>
struct PushOf
{
    Real still[4];
    Real per_m[3][4];  // along x, y and z
};

template<class Real>
GRAIN_FN PushOf<Real> pushOf(const GrainOf<Real>& g, const GrainStep& s)
{
    const float inverse = 1.0f / s.cell;
    const Real* e = g.strain;
    const Real pressure = s.lame * (e[0] + e[1] + e[2]);
    const float two = 2.0f * s.shear_modulus;
    const Real scale = -s.dt * g.volume * 4.0f * inverse * inverse;
    const Real sxx = scale * (two * e[0] + pressure);
    const Real syy = scale * (two * e[1] + pressure);
    const Real szz = scale * (two * e[2] + pressure);
    const Real sxy = scale * two * e[3];
    const Real sxz = scale * two * e[4];
    const Real syz = scale * two * e[5];
    const Real* c = g.affine;
    const Real* v = g.velocity;
    const Real m = g.mass, none = Real{};
    return PushOf<Real>{
        {m, m * v[0], m * v[1], m * v[2]},
        {{none, sxx + m * c[0], sxy + m * c[3], sxz + m * c[6]},
         {none, sxy + m * c[1], syy + m * c[4], syz + m * c[7]},
         {none, sxz + m * c[2], syz + m * c[5], szz + m * c[8]}}
    };
}

/* What acts on a node, which is the same for a whole tick. */
GRAIN_FN NodeKind
    kindOf(const GrainColumn& column, const GrainStep& s, int i, int j, int k)
{
    if (column.solid > 0.5f)
    {
        return NodeKind::Solid;
    }
    const Vec3f p{(float)i * s.cell, (float)j * s.cell, (float)k * s.cell};
    if (s.grip)
    {
        const Vec3f r{p.x - s.lip.x, p.y - s.lip.y, p.z - s.lip.z};
        const float* b = s.belt_axes;
        const float x = b[0] * r.x + b[3] * r.y + b[6] * r.z;
        const float y = b[1] * r.x + b[4] * r.y + b[7] * r.z;
        const float z = b[2] * r.x + b[5] * r.y + b[8] * r.z;
        if (x >= 0.0f && x < s.grip_length && y < s.grip_half_width &&
            y > -s.grip_half_width && z > -2.5f * s.cell && z < s.grip_height)
        {
            return NodeKind::Belt;
        }
    }
    return p.z <= column.ground ? NodeKind::Ground : NodeKind::Free;
}

/* The velocity v of a node on the ground with normal n: it does not go into
   the ground, and rubs over it. */
GRAIN_FN Vec3f rubbed(Vec3f v, Vec3f n, const GrainStep& s)
{
    const float into = dotOf(v, n);
    if (!(into < 0.0f))
    {
        return v;
    }
    v = Vec3f{v.x - into * n.x, v.y - into * n.y, v.z - into * n.z};
    const float slide = rootOf(dotOf(v, v));
    const float rush = smaller(1.0f, slide / s.fluid_speed);
    const float friction =
        s.ground_friction +
        (s.ground_friction_fast - s.ground_friction) * (rush * rush);
    const float drag = -friction * into;
    const float keep = slide > drag ? 1.0f - drag / slide : 0.0f;
    return Vec3f{v.x * keep, v.y * keep, v.z * keep};
}

/* A node's velocity after gravity, the belt, the ground and obstacles. The
   grid keeps it as lanes, the last unused. */
GRAIN_FN Lanes nodeVelocity(
    const GrainNode& node,
    NodeKind kind,
    const GrainColumn& column,
    const GrainStep& s)
{
    if (node.mass <= 0 || kind == NodeKind::Solid)
    {
        return Lanes{};
    }
    if (kind == NodeKind::Belt)
    {
        const Vec3f v = s.belt_velocity;
        return Lanes{v.x, v.y, v.z, 0.0f};
    }
    const float mass = (float)node.mass;
    Vec3f v{
        (float)node.x / mass,
        (float)node.y / mass,
        (float)node.z / mass - s.gravity * s.dt};
    if (kind == NodeKind::Ground)
    {
        v = rubbed(v, column.normal, s);
    }
    return Lanes{v.x, v.y, v.z, 0.0f};
}

/* Move a grain with the velocity of the grid around it, and deform it. by[k] is
   the sum of the nodes' velocities times their distance along axis k. */
template<class Real>
GRAIN_FN void moveGrain(
    GrainOf<Real>& g,
    const GrainStep& s,
    const Real (&velocity)[3],
    const Real (&by)[3][3])
{
    const float inverse = 1.0f / s.cell;
    // Two cells from the edge, so that the 27 nodes always exist.
    const Real low = Real{} + 2.0f * s.cell;
    const int sizes[3] = {s.nx, s.ny, s.nz};
    for (int i = 0; i < 3; ++i)
    {
        for (int k = 0; k < 3; ++k)
        {
            g.affine[3 * i + k] = 4.0f * inverse * by[k][i];
        }
        g.velocity[i] = velocity[i];
        const Real high = Real{} + (float)(sizes[i] - 3) * s.cell;
        g.position[i] = smaller<Real>(
            larger<Real>(g.position[i] + s.dt * velocity[i], low),
            high);
    }
    deform(g, s);
}

#include "LbmSolver.h"

#include "RowPool.h"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <utility>

// The collision loop over a row is written branch-free so that the compiler can
// vectorize it across cells. VECTORIZE_LOOP says that the row pointers don't
// overlap, which spares the runtime overlap checks the compiler would otherwise
// give up on. UNROLL_LOOP makes sure the 9x9 MRT matrix products are unrolled
// first, so that their coefficients fold into plain arithmetic.
#if defined(__clang__)
#define VECTORIZE_LOOP _Pragma("clang loop vectorize(assume_safety)")
#define UNROLL_LOOP    _Pragma("clang loop unroll(full)")
#elif defined(__GNUC__)
#define VECTORIZE_LOOP _Pragma("GCC ivdep")
#define UNROLL_LOOP    _Pragma("GCC unroll 9")
#elif defined(_MSC_VER)
#define VECTORIZE_LOOP __pragma(loop(ivdep))
#define UNROLL_LOOP
#else
#define VECTORIZE_LOOP
#define UNROLL_LOOP
#endif

namespace {

constexpr int Q = LbmSolver::Q;

// D2Q9 velocities (rest, 4 axis directions, 4 diagonals), opposite directions, weights.
constexpr int   kEx[Q]  = { 0, 1, 0, -1,  0, 1, -1, -1,  1 };
constexpr int   kEy[Q]  = { 0, 0, 1,  0, -1, 1,  1, -1, -1 };
constexpr int   kOpp[Q] = { 0, 3, 4,  1,  2, 7,  8,  5,  6 };
constexpr float kW[Q]   = { 4.f / 9.f,
                            1.f / 9.f,  1.f / 9.f,  1.f / 9.f,  1.f / 9.f,
                            1.f / 36.f, 1.f / 36.f, 1.f / 36.f, 1.f / 36.f };

// The macroscopic velocity is limited to this speed, which keeps flows at high
// Reynolds numbers from blowing up.
constexpr float kMaxSpeed = 0.35f;

// MRT (Lallemand & Luo). Moment order: rho, e, eps, jx, qx, jy, qy, pxx, pxy.
// The rows of M are orthogonal with squared norms 9, 36, 36, 6, 12, 6, 12, 4, 4,
// so M^-1 is the transpose of M with each row scaled by 1 / norm.
constexpr float kM[Q][Q] = {
    { 1, 1, 1, 1, 1, 1, 1, 1, 1 },
    {-4,-1,-1,-1,-1, 2, 2, 2, 2 },
    { 4,-2,-2,-2,-2, 1, 1, 1, 1 },
    { 0, 1, 0,-1, 0, 1,-1,-1, 1 },
    { 0,-2, 0, 2, 0, 1,-1,-1, 1 },
    { 0, 0, 1, 0,-1, 1, 1,-1,-1 },
    { 0, 0,-2, 0, 2, 1, 1,-1,-1 },
    { 0, 1,-1, 1,-1, 0, 0, 0, 0 },
    { 0, 0, 0, 0, 0, 1,-1, 1,-1 },
};
constexpr float kInvNorm[Q] = { 1.f / 9, 1.f / 36, 1.f / 36, 1.f / 6, 1.f / 12, 1.f / 6, 1.f / 12, 1.f / 4, 1.f / 4 };

// The per-cell helpers are marked inline so that the compiler inlines them into
// the row loop, which it can then vectorize.

inline float equilibrium(int q, float rho, float ux, float uy) {
    const float eu = static_cast<float>(kEx[q]) * ux + static_cast<float>(kEy[q]) * uy;
    const float u2 = ux * ux + uy * uy;
    return kW[q] * rho * (1.f + 3.f * eu + 4.5f * eu * eu - 1.5f * u2);
}

struct Moments {
    float rho;
    float ux;
    float uy;
};

// Density and speed-limited velocity of a cell.
inline Moments moments(const float (&f)[Q]) {
    float rho = 0.f, ux = 0.f, uy = 0.f;
    for (int q = 0; q < Q; ++q) {
        rho += f[q];
        ux += f[q] * static_cast<float>(kEx[q]);
        uy += f[q] * static_cast<float>(kEy[q]);
    }
    const float inv = 1.f / rho;
    ux *= inv;
    uy *= inv;
    const float speed = std::sqrt(ux * ux + uy * uy);
    const float scale = kMaxSpeed / std::max(speed, kMaxSpeed);   // exactly 1 unless too fast
    return { rho, ux * scale, uy * scale };
}

// BGK: every population relaxes toward equilibrium at the same rate omega.
inline void collideBgk(const float (&f)[Q], const Moments& c, float omega, float (&out)[Q]) {
    for (int q = 0; q < Q; ++q)
        out[q] = f[q] + omega * (equilibrium(q, c.rho, c.ux, c.uy) - f[q]);
}

// MRT: transform to moment space, relax each moment at its own rate, transform back.
inline void collideMrt(const float (&f)[Q], const Moments& c, const float (&rates)[Q], float (&out)[Q]) {
    float m[Q];
    UNROLL_LOOP
    for (int k = 0; k < Q; ++k) {
        float acc = 0.f;
        for (int q = 0; q < Q; ++q)
            acc += kM[k][q] * f[q];
        m[k] = acc;
    }

    const float jx  = c.rho * c.ux;
    const float jy  = c.rho * c.uy;
    const float j2r = 3.f * (jx * jx + jy * jy) / c.rho;
    const float equilibriumMoments[Q] = {
        c.rho, -2.f * c.rho + j2r, c.rho - j2r,
        jx, -jx, jy, -jy,
        (jx * jx - jy * jy) / c.rho, jx * jy / c.rho
    };
    for (int k = 1; k < Q; ++k)   // k = 0 (density) is conserved
        m[k] -= rates[k] * (m[k] - equilibriumMoments[k]);

    UNROLL_LOOP
    for (int q = 0; q < Q; ++q) {
        float acc = 0.f;
        for (int k = 0; k < Q; ++k)
            acc += kM[k][q] * kInvNorm[k] * m[k];
        out[q] = acc;
    }
}

// The part of a sorted list of cell indices that lies in [begin, end).
std::span<const std::size_t> cellsIn(const std::vector<std::size_t>& cells, std::size_t begin, std::size_t end) {
    const auto first = std::ranges::lower_bound(cells, begin);
    const auto last  = std::lower_bound(first, cells.end(), end);
    return { first, last };
}

} // namespace

LbmSolver::LbmSolver(int nx, int ny) {
    resize(nx, ny);
}

void LbmSolver::resize(int nx, int ny) {
    m_nx = nx;
    m_ny = ny;
    resetScene();
}

void LbmSolver::resetScene() {
    m_solid.assign(static_cast<std::size_t>(m_nx) * static_cast<std::size_t>(m_ny), 0);
    m_linksStale = true;
    for (int x = 0; x < m_nx; ++x) {   // channel walls
        m_solid[index(x, 0)]        = 1;
        m_solid[index(x, m_ny - 1)] = 1;
    }
    // The cylinder sits slightly off-center, so that vortex shedding starts on its own.
    m_cylinderRadius = static_cast<float>(m_ny) * 0.08f;
    paintDisk(m_nx / 4, m_ny / 2 + 2, m_cylinderRadius, true);
    resetFlow();
}

void LbmSolver::resetFlow() {
    const std::size_t cells = static_cast<std::size_t>(m_nx) * static_cast<std::size_t>(m_ny);
    for (int q = 0; q < Q; ++q) {
        m_f[q].assign(cells, 0.f);
        m_post[q].assign(cells, 0.f);
    }
    m_rho.assign(cells, 1.f);
    m_ux.assign(cells, 0.f);
    m_uy.assign(cells, 0.f);
    m_dye.assign(cells, 0.f);
    m_dyeNext.assign(cells, 0.f);

    // Impulsive start: equilibrium at the inflow velocity in the fluid, at rest in obstacles.
    const float u0 = settings.inflow;
    for (std::size_t i = 0; i < cells; ++i)
        for (int q = 0; q < Q; ++q)
            m_f[q][i] = equilibrium(q, 1.f, m_solid[i] ? 0.f : u0, 0.f);
}

void LbmSolver::clearObstacles() {
    for (int y = 1; y < m_ny - 1; ++y) {   // rows 0 and ny - 1 are the walls
        for (int x = 0; x < m_nx; ++x) {
            const std::size_t i = index(x, y);
            if (m_solid[i]) {
                m_solid[i] = 0;
                makeFluidAtRest(i);
            }
        }
    }
    m_linksStale = true;
}

void LbmSolver::paintDisk(int cx, int cy, float radius, bool solid) {
    const int reach = static_cast<int>(radius) + 1;
    // Rows 0 and ny - 1 are the channel walls and stay solid.
    for (int y = std::max(1, cy - reach); y <= std::min(m_ny - 2, cy + reach); ++y) {
        for (int x = std::max(0, cx - reach); x <= std::min(m_nx - 1, cx + reach); ++x) {
            const auto dx = static_cast<float>(x - cx);
            const auto dy = static_cast<float>(y - cy);
            if (dx * dx + dy * dy > radius * radius)
                continue;
            const std::size_t i = index(x, y);
            const bool wasSolid = m_solid[i] != 0;
            if (wasSolid == solid)
                continue;
            m_solid[i] = static_cast<std::uint8_t>(solid);
            m_linksStale = true;
            if (!solid)
                makeFluidAtRest(i);
        }
    }
}

void LbmSolver::makeFluidAtRest(std::size_t i) {
    for (int q = 0; q < Q; ++q)
        m_f[q][i] = equilibrium(q, 1.f, 0.f, 0.f);
    m_rho[i] = 1.f;
    m_ux[i]  = 0.f;
    m_uy[i]  = 0.f;
    m_dye[i] = 0.f;
}

float LbmSolver::reynolds() const {
    const float nu = (1.f / settings.omega - 0.5f) / 3.f;
    return settings.inflow * (2.f * m_cylinderRadius) / std::max(nu, 1e-6f);
}

void LbmSolver::step() {
    if (m_linksStale)
        findBoundaryLinks();

    RowPool& pool = RowPool::instance();
    if (settings.collision == Collision::BGK)
        pool.run(m_ny, [this](int rowBegin, int rowEnd) { collideRows<Collision::BGK>(rowBegin, rowEnd); });
    else
        pool.run(m_ny, [this](int rowBegin, int rowEnd) { collideRows<Collision::MRT>(rowBegin, rowEnd); });
    pool.run(m_ny, [this](int rowBegin, int rowEnd) { streamRows(rowBegin, rowEnd); });
    applyInletOutlet();
}

// m_f -> m_post, and the macroscopic fields. Obstacles keep their populations
// and have no velocity.
template <Collision kind>
void LbmSolver::collideRows(int rowBegin, int rowEnd) {
    const int   nx    = m_nx;
    const float omega = settings.omega;
    // MRT relaxation rates: the conserved moments (rho, jx, jy) don't relax;
    // s_nu = omega sets the viscosity.
    const float rates[Q] = { 0.f, 1.64f, 1.54f, 0.f, 1.9f, 0.f, 1.9f, omega, omega };

    for (int y = rowBegin; y < rowEnd; ++y) {
        const std::size_t row = index(0, y);
        const float* f[Q];
        float*       post[Q];
        for (int q = 0; q < Q; ++q) {
            f[q]    = m_f[q].data() + row;
            post[q] = m_post[q].data() + row;
        }
        const std::uint8_t* solid = m_solid.data() + row;
        float* rho = m_rho.data() + row;
        float* ux  = m_ux.data() + row;
        float* uy  = m_uy.data() + row;

        // Every cell is collided; the result is then discarded for obstacles.
        VECTORIZE_LOOP
        for (int x = 0; x < nx; ++x) {
            float cell[Q];
            for (int q = 0; q < Q; ++q)
                cell[q] = f[q][x];

            const Moments c = moments(cell);
            float collided[Q];
            if constexpr (kind == Collision::BGK)
                collideBgk(cell, c, omega, collided);
            else
                collideMrt(cell, c, rates, collided);

            const bool isSolid = solid[x] != 0;
            for (int q = 0; q < Q; ++q)
                post[q][x] = isSolid ? cell[q] : collided[q];
            rho[x] = c.rho;
            ux[x]  = isSolid ? 0.f : c.ux;
            uy[x]  = isSolid ? 0.f : c.uy;
        }
    }
}

// m_post -> m_f. Every population moves on by one cell along its direction; the
// cells where that is not the whole story come from findBoundaryLinks().
void LbmSolver::streamRows(int rowBegin, int rowEnd) {
    // The walls (rows 0 and ny - 1) don't stream, so y +- 1 stays on the grid.
    const int first = std::max(rowBegin, 1);
    const int last  = std::min(rowEnd, m_ny - 1);
    if (first >= last)
        return;
    const std::size_t cellsBegin = index(0, first);
    const std::size_t cellsEnd   = index(0, last);

    for (int q = 0; q < Q; ++q) {
        const int ex = kEx[q];
        for (int y = first; y < last; ++y) {
            const float* from = m_post[q].data() + index(0, y - kEy[q]);
            float*       to   = m_f[q].data() + index(0, y);
            std::copy_n(from + std::max(0, -ex), m_nx - std::abs(ex), to + std::max(0, ex));
            // Nothing streams in from beyond the inlet or outlet: that cell keeps its
            // own population (applyInletOutlet() overwrites both columns anyway).
            if (ex != 0) {
                const int edge = ex > 0 ? 0 : m_nx - 1;
                to[edge] = m_post[q][index(edge, y)];
            }
        }
        // Half-way bounce-back: a population that would come out of an obstacle is
        // the cell's own opposite one, reflected.
        for (const std::size_t i : cellsIn(m_bounceBack[q], cellsBegin, cellsEnd))
            m_f[q][i] = m_post[kOpp[q]][i];
    }

    // Obstacles keep their populations (collideRows() passed them through).
    for (const std::size_t i : cellsIn(m_obstacleCells, cellsBegin, cellsEnd))
        for (int q = 0; q < Q; ++q)
            m_f[q][i] = m_post[q][i];
}

// Lists the cells where streaming needs more than a shift: per direction, the
// fluid cells whose population comes out of an obstacle, and the obstacle cells
// themselves. Only rows 1 .. ny - 2 stream, so the walls are not listed.
void LbmSolver::findBoundaryLinks() {
    for (auto& cells : m_bounceBack)
        cells.clear();
    m_obstacleCells.clear();

    // Rows with no obstacle in or next to them have nothing to list.
    std::vector<char> rowHasSolid(m_ny);
    for (int y = 0; y < m_ny; ++y) {
        const std::uint8_t* row = m_solid.data() + index(0, y);
        rowHasSolid[y] = std::find(row, row + m_nx, 1) != row + m_nx;
    }

    for (int y = 1; y < m_ny - 1; ++y) {
        if (!rowHasSolid[y - 1] && !rowHasSolid[y] && !rowHasSolid[y + 1])
            continue;
        for (int x = 0; x < m_nx; ++x) {
            const std::size_t i = index(x, y);
            if (m_solid[i]) {
                m_obstacleCells.push_back(i);
                continue;
            }
            for (int q = 1; q < Q; ++q) {   // q = 0 stays in the cell
                const int fromX = x - kEx[q];
                if (fromX >= 0 && fromX < m_nx && m_solid[index(fromX, y - kEy[q])])
                    m_bounceBack[q].push_back(i);
            }
        }
    }
    m_linksStale = false;
}

// Inlet: fixed equilibrium at the inflow velocity. Outlet: zero-gradient copy.
void LbmSolver::applyInletOutlet() {
    float inlet[Q];
    for (int q = 0; q < Q; ++q)
        inlet[q] = equilibrium(q, 1.f, settings.inflow, 0.f);

    for (int y = 1; y < m_ny - 1; ++y) {
        if (const std::size_t in = index(0, y); !m_solid[in])
            for (int q = 0; q < Q; ++q)
                m_f[q][in] = inlet[q];

        const std::size_t out      = index(m_nx - 1, y);
        const std::size_t previous = index(m_nx - 2, y);
        if (!m_solid[out])
            for (int q = 0; q < Q; ++q)
                m_f[q][out] = m_f[q][previous];
    }
}

void LbmSolver::advectDye(float dt) {
    const int nx = m_nx;
    const int ny = m_ny;

    if (settings.injectDye) {   // stripes at the inlet
        const int stripe = std::max(6, ny / 24);
        for (int y = 1; y < ny - 1; ++y)
            if ((y / stripe) % 2 == 0)
                for (int x = 1; x <= 3; ++x)
                    m_dye[index(x, y)] = 1.f;
    }

    // Semi-Lagrangian: trace each cell back along the velocity and sample there bilinearly.
    RowPool::instance().run(ny, [&](int rowBegin, int rowEnd) {
        for (int y = std::max(rowBegin, 1); y < std::min(rowEnd, ny - 1); ++y) {
            for (int x = 1; x < nx - 1; ++x) {
                const std::size_t i = index(x, y);
                if (m_solid[i]) {
                    m_dyeNext[i] = 0.f;
                    continue;
                }
                const float bx = std::clamp(static_cast<float>(x) - m_ux[i] * dt, 0.5f, static_cast<float>(nx) - 1.5f);
                const float by = std::clamp(static_cast<float>(y) - m_uy[i] * dt, 0.5f, static_cast<float>(ny) - 1.5f);
                const int   x0 = static_cast<int>(bx);
                const int   y0 = static_cast<int>(by);
                const float fx = bx - static_cast<float>(x0);
                const float fy = by - static_cast<float>(y0);
                const float d00 = m_dye[index(x0, y0)],     d10 = m_dye[index(x0 + 1, y0)];
                const float d01 = m_dye[index(x0, y0 + 1)], d11 = m_dye[index(x0 + 1, y0 + 1)];
                const float d = (d00 * (1.f - fx) + d10 * fx) * (1.f - fy)
                              + (d01 * (1.f - fx) + d11 * fx) * fy;
                m_dyeNext[i] = d * 0.9995f;   // slow fade
            }
        }
    });
    std::swap(m_dye, m_dyeNext);
}

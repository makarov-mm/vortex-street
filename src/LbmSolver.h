#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <span>
#include <vector>

enum class Collision : int { BGK, MRT };

// D2Q9 lattice Boltzmann channel flow: walls at the top and bottom, a fixed
// equilibrium inlet on the left, a zero-gradient outlet on the right, solid
// obstacles with half-way bounce-back, and a passive dye advected through the
// flow. Plain C++ (no Qt); the per-row work runs on RowPool.
class LbmSolver {
public:
    static constexpr int Q = 9;   // velocity directions per cell

    struct Settings {
        Collision collision = Collision::MRT;
        float     omega     = 1.92f;   // relaxation rate; viscosity nu = (1/omega - 0.5) / 3
        float     inflow    = 0.09f;   // inlet speed u0, lattice units
        bool      injectDye = true;    // feed dye stripes at the inlet
    };

    LbmSolver(int nx, int ny);

    Settings settings;

    int width() const  { return m_nx; }
    int height() const { return m_ny; }
    std::size_t index(int x, int y) const {
        return static_cast<std::size_t>(y) * static_cast<std::size_t>(m_nx) + static_cast<std::size_t>(x);
    }

    void resize(int nx, int ny);   // new grid with the default scene
    void resetScene();             // channel walls + the default cylinder, flow restarted
    void resetFlow();              // flow restarted around the current obstacles
    void clearObstacles();         // only the channel walls remain

    // Turns the cells of a disk into obstacles (solid) or back into fluid at rest.
    void paintDisk(int cx, int cy, float radius, bool solid);

    void step();                   // one time step: collision, streaming, inlet/outlet
    void advectDye(float dt);      // inject at the inlet, then carry the dye along the flow

    float reynolds() const;        // Re = u0 * D / nu for the default cylinder

    std::span<const float>        density() const   { return m_rho; }
    std::span<const float>        velocityX() const { return m_ux; }
    std::span<const float>        velocityY() const { return m_uy; }
    std::span<const float>        dye() const       { return m_dye; }
    std::span<const std::uint8_t> solid() const     { return m_solid; }

private:
    using Lattice = std::array<std::vector<float>, Q>;   // one array per direction

    template <Collision kind>
    void collideRows(int rowBegin, int rowEnd);
    void streamRows(int rowBegin, int rowEnd);
    void findBoundaryLinks();
    void applyInletOutlet();
    void makeFluidAtRest(std::size_t i);

    int   m_nx = 0;
    int   m_ny = 0;
    float m_cylinderRadius = 0.0f;

    Lattice m_f;      // populations: the state of the flow
    Lattice m_post;   // populations right after collision, before streaming
    std::vector<float> m_rho, m_ux, m_uy;
    std::vector<float> m_dye, m_dyeNext;
    std::vector<std::uint8_t> m_solid;

    // Sorted cell indices for streaming, rebuilt when the obstacles change.
    std::array<std::vector<std::size_t>, Q> m_bounceBack;   // per direction: the population comes out of an obstacle
    std::vector<std::size_t> m_obstacleCells;               // solid cells off the walls
    bool m_linksStale = true;
};

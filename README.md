# VortexStreet

[![license MIT](https://img.shields.io/badge/license-MIT-blue)](LICENSE)
![C++ 23](https://img.shields.io/badge/C%2B%2B-23-00599C?logo=cplusplus&logoColor=white)
![Qt 6](https://img.shields.io/badge/Qt-6-41CD52?logo=qt&logoColor=white)

[![GitHub Sponsors](https://img.shields.io/github/sponsors/makarov-mm?style=flat&logo=github)](https://github.com/sponsors/makarov-mm)
[![LinkedIn](https://img.shields.io/badge/LinkedIn-0A66C2?logo=linkedin&logoColor=white)](https://www.linkedin.com/in/makarov-mm/)
[![Threads](https://img.shields.io/badge/Threads-000000?logo=threads&logoColor=white)](https://www.threads.net/@m.m.makarov)
[![Instagram](https://img.shields.io/badge/Instagram-E4405F?logo=instagram&logoColor=white)](https://www.instagram.com/m.m.makarov/)

2D lattice Boltzmann fluid simulation: channel flow past a cylinder with a
Kármán vortex street, dye advection, mouse-drawn obstacles.

![preview](preview.png)

## Physics

D2Q9 lattice: nine velocity directions per cell. Each step is two local
operations — collision (relax the distribution functions toward local
equilibrium) and streaming (move them to neighboring cells). Pressure,
viscosity and the full nonlinear flow behavior emerge from these rules;
no Poisson solve, no global coupling, which is why LBM parallelizes so well.

Two collision operators, switchable at runtime:

- **BGK**: single relaxation rate `omega`; viscosity `nu = (1/omega - 0.5)/3`.
  Simple, fast, unstable at low viscosity.
- **MRT** (multiple relaxation time, Lallemand & Luo): distributions are
  transformed into moment space (density, energy, momentum, heat flux, stress),
  each moment relaxes at its own rate, `s_nu = omega` sets the viscosity.
  The moment matrix is orthogonal, so the inverse is a scaled transpose.
  Same physics, much better stability — stays sane near `omega = 1.99`,
  i.e. noticeably higher Reynolds numbers.

Boundaries: half-way bounce-back solids, fixed-equilibrium inlet,
zero-gradient outlet. A passive dye field is advected semi-Lagrangian through
the velocity field and injected in stripes at the inlet.

## Controls

| Control | Effect |
|---|---|
| Grid | lattice size: 400 x 200, 600 x 300, 900 x 450 (restarts the default scene) |
| Collision | BGK / MRT |
| Omega | relaxation rate (viscosity) |
| Inflow u0 | inlet speed, lattice units |
| Steps/frame | simulation speed |
| View | dye / speed / vorticity / density |
| Inject dye | feed dye stripes at the inlet |
| LMB / RMB drag | draw / erase obstacles |
| Clear obstacles | remove everything but the channel walls |
| Reset flow | restart the flow around the current obstacles |
| Reset flow + cylinder | restore the default scene |
| Pause / Resume | stop / continue the simulation (drawing still works) |

Live Reynolds number (`Re = u0 · D / nu`) and ms/step in the status panel.

## Implementation

- A time step is a collision pass and a streaming pass over the rows of the
  lattice, spread over a persistent thread pool.
- The collision loop is branch-free, so the compiler vectorizes it across cells
  (SSE, AVX or NEON, whatever the target has).
- Streaming shifts each row of each direction by one cell; the bounce-back links
  and the obstacle cells come from short lists that are rebuilt only when the
  obstacles change.

## Build

Requirements: **CMake ≥ 3.21**, **Qt 6.3+** (Widgets), a **C++23** compiler
(Visual Studio 2022/2026, GCC 13+, Clang 18+).

```
cmake -B build
cmake --build build --config Release -j
```

Single-config generators (Ninja, Makefiles) build Release by default.

## Project layout

```
src/
  LbmSolver.h/.cpp  — the D2Q9 solver: lattice, obstacles, collision, streaming, dye (no Qt)
  RowPool.h/.cpp    — persistent thread pool for the row loops
  LbmCanvas.h/.cpp  — timer, rendering of the four views, mouse drawing
  MainWindow.h/.cpp — parameter panel
  main.cpp
```

## License

MIT License

Copyright (c) 2026 Mykhailo Makarov

Permission is hereby granted, free of charge, to any person obtaining a copy
of this software and associated documentation files (the "Software"), to deal
in the Software without restriction, including without limitation the rights
to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
copies of the Software, and to permit persons to whom the Software is
furnished to do so, subject to the following conditions:

The above copyright notice and this permission notice shall be included in all
copies or substantial portions of the Software.

THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
SOFTWARE.

## Support

If you found this project interesting or useful, you can [support my work on GitHub Sponsors](https://github.com/sponsors/makarov-mm).

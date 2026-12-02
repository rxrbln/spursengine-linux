# Simulation on the SpursEngine's SPEs

Two programs whose data stays in card memory while the SPEs compute many
steps. The SPU programs use only mailboxes, DMA and fenced puts (libspe2
style); they have not been run on a PS3.

| File | Content |
|---|---|
| `nbody.cpp`, `nbody_spu.c`, `nbody.h` | all-pairs gravity, any number of particles |
| `lbm.cpp`, `lbm_spu.c`, `lbm.h` | D2Q9 lattice Boltzmann flow, periodic, with walls |
| `spu_job.h` | SPU helpers: job loop, DMA wait, barrier in main memory |
| `spehost.hpp` | host helpers: byte order, one job per SPE (also used by `../audio`) |
| `ref.cpp`, `ref.hpp` | plain C++ float loops, the one core x86 comparison |

    make                                        # objs/examples/simulation
    ./nbody [-n particles] [-s steps] [-e softening] [-b] nbody_spu.elf
    ./lbm [-x width] [-y height] [-s steps] [-o velocity.pgm] [-b] lbm_spu.elf

`-b` skips the checks. Both exit with 1 on a failed check. Use the card
lock and a timeout on the shared test box.

## n-body

Leapfrog (kick drift kick). Each SPE owns a range of particles; blocks of
1024 of them stay in the local store while all particles stream through in
blocks of 512 (double buffered). The new positions go to a second buffer,
then the SPEs meet at a barrier: each puts a counter line into card memory
and polls the others' lines.

32 particles per source and pass keep the SPE at 4.8 cycles per
interaction (4 is the limit of the 16 arithmetic instructions per 4
interactions). The SPU truncates single precision results, so sums are
kept short and compensated, and positions and velocities are added with
rounding to nearest. Without that the energy changed by 3e-5 in the test
run, with it by 1e-7.

Checks, against double precision host code:

| Check | Limit | Measured |
|---|---|---|
| forces, largest relative error (1, 7, 33, 1025, 16384 particles) | 2e-5 | 2.3e-6 |
| forces, RMS relative error | 3e-6 | 1.5e-6 |
| energy drift, 1500 particles, 200 steps (double precision: 4e-8) | 1e-4 | 1.0e-7 |
| energy difference to the host's run | 1e-5 | 5.9e-8 |
| RMS position difference to the host's run | 1e-4 | 1.0e-6 |
| total momentum | 1e-5 | 7e-9 |
| result on 1, 2 and 4 SPEs | identical | identical |

16384 particles, 11 force evaluations:

| | Compute s | Minteractions/s | Scaling |
|---|---|---|---|
| 1 SPE | 9.383 | 315 | 1.00 |
| 2 SPEs | 4.693 | 629 | 2.00 |
| 4 SPEs | 2.349 | 1257 | 3.99 |
| x86, one core | | 649 | |

Transfers: 4.5 ms upload, 4.1 ms readback. 65537 particles: 1256 Minteractions/s
on 4 SPEs, 20 + 15 ms transfers. Upload includes the host's byte swapping.

## Lattice Boltzmann

BGK collision, 9 floats per cell stored as deviations from the weights,
full way bounce back at walls (any cell can be one), body force. The width
is a multiple of 32 cells, the height is free.

A sweep over the grid runs 1 to 4 time steps. Strips of 256 cells stream
through the local store; stage s computes step s, s rows behind the input.
Every SPE has a range of rows and reads up to 4 rows and cells around its
part from the grid of the last sweep, computes them redundantly and writes
only its own part to the other grid. A barrier ends each sweep. So the
borders are exact: every split and sweep length gives identical results.

Several steps per sweep are needed because the card's memory is the
limit: one step per sweep stops at 67 Mcells/s, about 6 GB/s, with 2 SPEs.

1024x1024 cells (2 grids of 37.7 MB), 200 steps:

| Steps per sweep | 1 SPE | 2 SPEs | 4 SPEs | Scaling 4 / 1 |
|---|---|---|---|---|
| 1 | 46.7 Mcells/s | 69.0 | 67.1 | 1.44 |
| 2 | 51.6 | 103.0 | 132.7 | 2.57 |
| 4 | 54.4 | 108.6 | 214.2 | 3.93 |

x86, one core: 77.3 Mcells/s (with a row length which does not collide in
its caches; a row of 1024 cells gives 22). 4 SPEs, 4 steps per sweep: 0.98 s
compute, 0.32 s upload, 0.23 s readback.

| Check | Limit | Measured |
|---|---|---|
| density against double precision, 6 runs (128x128, 32x34, 608x101; 301 .. 12001 steps) | 2e-5 | 6.4e-6 |
| velocity error / largest velocity | 5e-4 | 2.8e-4 |
| change of the total mass | 1e-7 | 5.6e-8 |
| Taylor-Green vortices, energy decay against theory | 2e-3 | 1.4e-3 |
| channel flow, profile against the parabola | 3e-3 | 1.6e-3 |
| all sweep lengths and splits | identical | identical |

The velocity error is the SPU's truncation: it damps the flow a little in
every step. The same float code on x86 (rounding to nearest) is at 3.4e-5 or
better. The limit was 1e-4 first and was raised to 5e-4 for this reason.

## Measured with

Canopus MHX-C1 (4 SPEs, 1.5 GHz), host AMD FX-6100 (3.3 GHz), `ref.cpp`
with `g++ -O3 -march=bdver1 -ffast-math`, vectorised by the compiler, the
SPU programs with `spu-gcc 16.2.0 -O3`.

## Existing open source Cell code found

| Name | Licence | What | Portable |
|---|---|---|---|
| Bullet 2.82 `src/BulletMultiThreaded` (github.com/bulletphysics/bullet3) | zlib | collision detection tasks on SPEs through libspe2 (`SpuLibspe2Support`, `SpuNarrowPhaseCollisionTask`) | licence fits; needs the whole library with a newlib C++ SPU build, a host with the card's separate memory and byte order has to copy and swap its data structures |
| CellBuzz (github.com/Bader-Research/CellBuzz) | per part BSD, LGPL-2, GPL-2, CPL | `fft`: one large FFT over the SPEs; no simulation | BSD part; SPE to SPE signalling by effective address |
| cellspe-tasklib (cellspe-tasklib.sourceforge.net) | LGPL | task framework, sine / cosine and complex kernels; IBM SDK 2.1 | kernels, not looked at in detail |
| twoscomplement/cell (github) | MIT | fractals, plasma | not a simulation, host side draws on the PS3 frame buffer |

Not found as source: n-body, lattice Boltzmann and molecular dynamics for
the Cell. Papers without code: GROMACS (pdsec07), NAMD kernel (IPDPS 2008),
De Fabritiis (arXiv physics/0611201), SPaSM / Roadrunner, Stuermer et al.
and Belletti et al. on lattice Boltzmann. Nothing here is copied from them.

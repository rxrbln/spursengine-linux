# Math examples

SPE compute programs for the SpursEngine card, each with a host program that
feeds them, checks the results and exits with 1 on a mismatch. The SPU side
uses only libspe2 mechanisms (inbound mailbox, interrupting outbound mailbox,
MFC DMA, decrementer), so the ELFs should also run on a PS3 (not tested).

| Program | SPU side | Checked against |
|---|---|---|
| `sgemm` | `C = alpha op(A) op(B) + beta C`, any size, 64x64 tiles | double precision product, every element |
| `fft` | batches of complex FFTs, 16 to 8192 points (powers of two), forward | double precision FFT (checked against the direct DFT up to 4096 points) |
| `mc` | Threefry4x32-20; European call option, pi, word sums | Random123 known answers, same generator on the host, Black-Scholes formula, exact lattice count |
| `dp` | double precision: fma on registers, DAXPY, DGEMM 32x32 | `fma()` on the host, bit identical |
| `round` | single precision operations on given operands | exact model of truncation and the SPE's number range, bit identical |

## Build and run

    make -C examples/math            # into objs/examples/math
    ./sgemm [directory of the .elf files]
    ./sgemm -host                    # one host core, does not open the card

`ARCH=` sets the host CPU (default `-march=bdver1`, the FX-6100 of the test
box), `SPU=` the SPU toolchain prefix. The host programs are static. Hold
the card lock of the test box while a program runs.

`math.hpp` has the host part (`Team`: one SPE thread per job, jobs by
mailbox), `math_spu.h` the SPU part, `math_job.h` the job descriptors; their
fields swap bytes on access. The SPU programs take the space from `_end` to
0x3e000 as buffers where the size depends on the job (FFT).

## Results

Measured on an MHX-C1 (4 SPEs, 1.5 GHz), host AMD FX-6100. SPE numbers are
from the SPU decrementer (100/6 MHz, which agrees with a chain of dependent
`fma` at 1.5 GHz to 0.4 %) and include the DMA between card memory and local
store; transfers over PCIe (host to card 126..152 MB/s, card to host 157..180
MB/s) are extra. "x86 core" is one core with C in the same algorithm,
GCC 16.1 `-O3 -march=bdver1 -ffast-math`, data in host memory.

| Computation | 1 SPE | 2 SPEs | 4 SPEs | x86 core |
|---|---|---|---|---|
| SGEMM 1024^3, GFLOPS | 10.9 | 21.6 | 42.2 | 21.0 |
| SGEMM 2048^3, GFLOPS | | | 43.2 | |
| FFT 64 points, GFLOPS | 3.0 | 6.0 | 10.8 | 4.6 |
| FFT 256 | 4.4 | 8.7 | 14.5 | 5.4 |
| FFT 1024 | 5.1 | 10.1 | 18.1 | 6.3 |
| FFT 4096 | 5.4 | 10.7 | 20.5 | 4.0 |
| FFT 8192 (single buffer) | 4.4 | 7.8 | 12.4 | 3.1 |
| Option, M paths/s | 64 | 127 | 254 | 173 |
| Pi, M points/s | 150 | 300 | 600 | 504 |
| DAXPY in memory, 2 M elements, GFLOPS | 0.48 | 0.54 | 0.52 | 0.91 |
| DGEMM 32x32 in local store / cache, GFLOPS | 0.64 | | | 10.3 |

FFT GFLOPS count 5 n log2 n operations per transform.

- The SGEMM kernel needs 71537 cycles for 64x64x64 in local store: 7.33 flops
  per cycle, 91.6 % of the 8 possible (4 fused multiply-adds). With packing
  and transfers (4 n^2 words) on one host core the total is 19.4 GFLOPS for
  2048^3, a little less than the x86 core, and 11.9 for 1024^3, about half of it.
  Larger products gain more (not measured). Products which are not a multiple of 64 pay for the padding.
- 4 SPEs running FFTs of 64 to 4096 points wait 6 to 18 % of the time for DMA.
- DAXPY is limited by the card memory: 5.7 GB/s for one SPE, 6.3 to 6.5 GB/s
  for 2 and 4 (16 bytes read, 8 written per element).
- Monte Carlo moves 128 bytes per SPE and job in each direction. Threefry alone is most of the
  pi computation (644 M words/s on 4 SPEs).
- The first DMA to newly mapped card memory takes about 280 us (one case
  measured, `dp`), the following jobs waited 5 to 8 us for all of their transfers.

### Double precision

Not pipelined, as on the first Cell: 0.554 flops/cycle (0.83 GFLOPS per SPE)
for independent fused multiply-adds on registers, near the 4 flops per 7
cycles of the original SPE; 0.37 (0.55 GFLOPS) for DAXPY and 0.42 (0.64
GFLOPS) for DGEMM. About 1/15 of single precision (DGEMM to SGEMM kernel: 1/17). Results are IEEE: all bit
identical to the host's `fma()`. NaN, infinity and denormals are not tested.

### Single precision rounding

The sum, difference, product and fused multiply-add of 1.2 M operand sets per
operation, up to random bit patterns as operands, are bit identical to the model
in `round.cpp`:

- The exact result is truncated towards zero. The mean error of a product is
  -0.5 units in the last place; IEEE rounding has 0. Long sums of values of
  one sign drift down, so `mc` adds partial sums up in double precision.
- Exponent 255 is an ordinary exponent: what is infinity or NaN elsewhere is a
  number between 2^128 and 2^129. `inf - inf` is 0, `NaN > 1` is true, `x != x`
  never. Overflow gives 7fffffff (or ffffffff).
- Denormals count as 0, results below 2^-126 are +0, `-0 + -0` is +0.
- Division (estimate, one Newton step, one correction) gave the truncated
  quotient for all 800000 sets with ordinary exponents; with extreme ones
  11061 of 400000 differ by up to 3 units. 1/0 gives 7fffffff.

Data with NaN or infinity must be checked before it goes to the SPEs.

## Error limits

- `sgemm`: error of each element in units of 2^-23 (|alpha| |A| |B| + |beta C|).
  Each of the k truncating fused multiply-adds, the alpha and the beta scaling
  adds at most one unit: limit k + 2. Found: 45 for k = 1024, 65 for 2048.
- `fft`: relative L2 error of each transform at most 6.7 * 2^-23 * log2 n. This is
  Higham's bound for radix-2 (Accuracy and Stability of Numerical Algorithms,
  theorem 24.2) with truncation u = 2^-23; radix-4 does less arithmetic. Found:
  2.2e-7 (16) to 6.2e-7 (8192), about 5 times that of rounded arithmetic on
  the host for 8192 points.
- `mc`: the pi count has to equal the host's; its distance from the exact share of
  the 65536^2 lattice and that of the option price from Black-Scholes have to
  be below 4 standard errors. The lattice itself gives 3.141653, not pi. The mean
  payoff of 16 M paths against the same paths in double precision: limit
  2^-23 (10 S0 exp(rT) + 20 payoff) = 1.5e-4, found 5.9e-6.

## Existing Cell code

No third party code is in this directory. The polynomials in `mc` use the
coefficients of the Cephes library; the generator is written from its paper
(Salmon et al., SC11), the known answers are those of Random123.

| Code | Licence | What | Portable |
|---|---|---|---|
| [FFTW 3.2.2](https://www.fftw.org/cell/), directory `cell/` (IBM Austin, removed in 3.3) | GPL-2+ | SPE executor and codelets, single and double, up to large sizes with DMA transposes | SPU side likely; the host side (`cell.c`, `fftw-cell.h`) uses libspe, shared memory and problem state areas and has to be rewritten |
| [CellBuzz](https://github.com/Bader-Research/CellBuzz) `fft/` | BSD-3 | one radix-2 FFT (default 4096 points) over several SPEs | no: SPEs synchronise with signals to each other, needs the Cell SDK make system |
| [TU Dresden matmul](https://tu-dresden.de/zih/cell/matmul) (D. Hackenberg) | GPL-2+ | SGEMM with 64x64 kernel, 99.4 % of peak in their measurement, sizes a multiple of 128 | kernel yes, GPL-2 compatible; host side libspe2 with DMA lists |
| [cbesfmt](https://sourceforge.net/projects/cbesfmt/) | BSD | SFMT for PPE and SPE, pre-alpha, last change 2007 | likely, licence in the files not checked |
| [PSL1GHT](https://github.com/ps3dev/PSL1GHT) `common/libsimdmath` | BSD-3 (Sony) | vector versions of the C math functions | yes, SPU only code |
| [Course examples](https://github.com/rpetryniak/Course-Examples-for-IBM-Cell-B.E.Programming) | none stated | pi approximation, Euler particles, image filters | small teaching code, do not copy |
| [SPU_matrix](https://github.com/Hibari-K/SPU_matrix) | none stated | matrix addition | teaching code, do not copy |

Papers without code found: Kurzak, Dongarra (SGEMM, Cholesky, QR tile kernels
on the Cell), Bader et al. (LCG and Mersenne Twister on the Cell). IBM's
SDK BLAS is not open.

None of this code was built or run on the card.

## Left out

Inverse and real FFTs (swap real and imaginary parts for the inverse), FFTs
larger than the local store, SGEMM with tiles of variable size, the host
packing on several cores, more than one card, 64-bit card addresses.

# Image processing on the SPEs

8-bit images, 1 or 4 interleaved channels, any size; 1 to 4 SPEs.

| Program | SPU program | Does |
|---|---|---|
| `img-filter blur\|sobel` | `spu_filter.c` | separable Gaussian blur (2.14 bit weights, 8.6 bit intermediate), Sobel magnitude min(255, \|gx\| + \|gy\|) |
| `img-denoise median\|bilateral` | `spu_denoise.c` | 3x3, 5x5, 7x7 median; bilateral filter, round window to radius 9, each channel on its own |
| `img-scale WxH` | `spu_scale.c` | RGBA8 scaling up and down: Lanczos3, Lanczos2, bicubic (Catmull-Rom), bilinear |

    make                                # objs/examples/image
    ./img-denoise -i in.ppm -o out.ppm -r 4 -S 30 bilateral
    LOCK=/path/to/lock sh check.sh      # on the machine with the card

Without `-i` a test picture is generated (`-g WxH`, `-c 1|4`). `-n 0` runs
only the CPU code, `-d` names the directory of the SPU programs, the program
without arguments lists the options. Every run compares the card's output
with the CPU code and exits with 1 on a difference.

## How it works

- `img_job.h`: one big-endian job block per SPE; its address goes through the
  inbound mailbox, the sequence number comes back through the interrupting
  one after the pixels and a status block (fenced put). No runtime calls:
  main(speid, argp, envp), mailboxes and MFC only.
- `img_spu.h`: each SPE gets a range of rows and walks it in vertical strips.
  The strip width follows from the window, the pixel size and the local store
  (208 KB shared out at run time). Rows arrive in a ring, 4 ahead of the one
  needed; output goes through 3 buffers. Borders replicate the edge pixel.
- The bilateral filter reads its weight (space x range, 8 bit) from a table by
  `shufb`; 2, 4 or 8 groups of 32 entries depending on the range sigma.
- The scaler gets per-pixel start positions and weights from the host. Filters
  with more rows than fit the ring are summed in groups.
- `image.hpp`: images larger than the card memory given with `-m` (64 MiB) are
  processed in bands.

Limits, all refused with a message: bilateral radius 9 (16-bit weight sum),
median radius 3, blur radius and scale-down ratio by the local store (checked:
blur radius 40, scale-down 1400 to 7 columns and 5000 to 7 rows; refused: blur
radius 400, 5000 to 7 columns). Scaling treats all
channels alike: opaque or premultiplied alpha only.

## Check

`check.sh`: 114 cases passed on the MHX-C1: 1x1 to 20000 pixel wide images, 1
and 4 channels, 1, 2, 3 and 4 SPEs, windows, kernels, bands, PNM files, refusals.

- blur, sobel, median, bilateral: bit exact against scalar definitions in the
  host programs (the median against a sliding histogram, another algorithm).
- scaler: bit exact against integer C; that result against double precision
  arithmetic with unrounded weights: 1 at most in the runs below. The host
  computes the permitted error from the weight rounding and fails above it.

## Measured

MHX-C1 (4 SPEs, 1.5 GHz, PCIe x1), host AMD FX-6100. 1920x1080 test picture,
best of 5 runs (4-channel and radius 9 bilateral: 3), time from the job mailbox writes to the last answer.
CPU: one core, the plain C++ of these programs, g++ 16.1 `-O3 -march=x86-64-v2`
(auto-vectorised SSE), best of 3 runs (bilateral, median histogram: one).
RGBA unless noted; times in ms.

| Operation | CPU | 1 SPE | 2 SPEs | 4 SPEs | 4 SPEs / CPU | Upload | Download |
|---|---|---|---|---|---|---|---|
| Sobel | 5.6 | 21.7 | 11.3 | 6.4 | 0.9 | 65 | 49 |
| Gaussian blur, radius 8 | 39.4 | 78.3 | 39.6 | 20.4 | 1.9 | 65 | 49 |
| Median 3x3 | 18.2 | 33.2 | 17.0 | 9.2 | 2.0 | 65 | 49 |
| Median 5x5 | 101.8 | 151.2 | 76.0 | 38.6 | 2.6 | 61 | 46 |
| Median 7x7 | 323.7 | 658.4 | 329.6 | 165.4 | 2.0 | 60 | 46 |
| Bilateral, radius 5 (81 taps), grey | 378.3 | 169.2 | 85.1 | 43.1 | 8.8 | 16 | 12 |
| Bilateral, radius 5, RGBA | 1490.6 | 666.9 | 333.9 | 167.5 | 8.9 | 66 | 49 |
| Bilateral, radius 9 (253 taps), grey | 1213.0 | 507.4 | 254.2 | 127.6 | 9.5 | 16 | 12 |
| Lanczos3 to 1280x720 | 55.8 | 38.7 | 19.7 | 10.5 | 5.3 | 61 | 21 |
| Lanczos3 to 2560x1440 | 148.8 | 93.7 | 47.4 | 24.3 | 6.1 | 60 | 80 |
| Lanczos3 to 3840x2160 | 322.5 | 188.1 | 94.4 | 47.9 | 6.7 | 60 | 183 |
| Bicubic to 3840x2160 | 262.4 | 163.4 | 82.2 | 41.7 | 6.3 | 60 | 177 |

Transfers run at about 130 MB/s up and 180 MB/s down and are not overlapped
with the computing. Including them the card is faster than one CPU core only
for the bilateral filter, the 7x7 median and Lanczos3 to 3840x2160; the
others need several filters per transfer. The SPEs wait for DMA less than
1 % of the time. The CPU code is no hand-written SIMD. The 5x5 median's CPU
time was between 90 and 102 ms. `-O3 -march=bdver1` changed the two smaller
scaler cases, median and bilateral on the CPU by less than 2 % of the fastest
run seen; `-O2` is slower for the vectorised code. Not tested: the same ELFs on a PS3.

## Other open source code for the Cell

Looked at, nothing copied. "Portable": a judgement from file lists, headers
and parts of the source (CellBuzz: its README only), none of it was built.

| Name | Licence | Content | Portable to the card |
|---|---|---|---|
| CVCell 0.1.0 (2008-10-22), https://sourceforge.net/projects/cvcell/ | Intel OpenCV (BSD style), Fixstars BSD; `cellsdk/` from the IBM SDK, BSD, with two `.a` binaries | OpenCV 1.0 functions on SPEs: 2D filter, morphology, min / max filter, 5x5 Gaussian pyramid, colour conversion, histogram, Haar detection, stereo, optical flow, GEMM | SPU kernels yes (MFC and intrinsics); `cvFilter2D` needs the SDK's `libimage.a`; the PPU side (libspe2, shared memory queues) needs a rewrite |
| spu-medialib r263 (2009), https://sourceforge.net/projects/spu-medialib/ | BSD, `generic/tiles.c` GPL-2+ | YUV to RGB, bilinear YUV / ARGB scaling, fills and blits | kernels yes; job structures for a big-endian host and a frame buffer |
| Mesa Gallium Cell driver (removed 2011), https://gitlab.freedesktop.org/mesa/mesa before ccd4d4367f2 | MIT | tiled rasteriser on SPEs; `spu_texture.c`: bilinear texture sampling with a tile cache | sampling code yes, the driver no |
| CellBuzz, https://github.com/Bader-Research/CellBuzz | per part: BSD, LGPL-2, GPL-2, CPL-1.0 | JPEG 2000 (wavelet transform), MPEG-2, FFT, zlib, RC5 on SPEs; no image filters | per part, licences differ: check first |
| twoscomplement/cell, https://github.com/twoscomplement/cell | MIT | Mandelbrot, Buddhabrot, plasma into a frame buffer | kernels yes |
| CellBE-Compression, https://github.com/razvancojocaru/CellBE-Compression | none given | lossy block compression of grey images, course work | not usable without a licence |
| Cell Architecture Image Classifier, https://github.com/cosminstefanxp/Cell-Arhitecture-Image-Classifier | none given | LDA image classifier on SPEs, course work | not usable without a licence |
| williamblair/CellPS3, https://github.com/williamblair/CellPS3 | see repository (not checked) | DMA, particle and Game of Life tutorials | no image code |

No open SPE code for Lanczos / bicubic scaling, bilateral or median filters was found.

# Surround audio on the SpursEngine's SPEs

`surround` renders any number of moving sources, or the channels of a WAV
file (1 to 8, 5.1 and 7.1 as loudspeakers around the head), to binaural
stereo by partitioned FFT convolution, or pans sources into 5.1. Output is
a 24-bit WAV file; no audio device is used.

| File | Content |
|---|---|
| `surround.cpp`, `surround.h` | host: scenes, filters, jobs, checks, measurements |
| `surround_spu.c`, `spu_fft.h` | SPE: convolution, panner, 1024 point FFT |
| `head.hpp` | generated head related impulse responses |
| `ref.cpp`, `ref.hpp` | the same algorithm in plain C++ for one x86 core |
| `wav.hpp` | WAV reading and writing |

    make                                          # objs/examples/audio
    ./surround surround_spu.elf                   # checks (-m 0) and measurements (-m 1 .. 5)
    ./surround -i film51.wav -o out.wav -t 24000 -r 0.02 surround_spu.elf
    ./surround -o out.wav -n 12 -v 45 -s 5 surround_spu.elf       # moving sources, binaural
    ./surround -o out.wav -5 -n 12 -s 5 surround_spu.elf          # moving sources to 5.1

## How it works

- Blocks and partitions of 512 samples, overlap-save. Two real blocks share
  one complex FFT, both ears one inverse FFT per job and block.
- Filters of any length: spectra `[direction][partition][ear]` and one ring
  of input spectra per source in card memory, streamed through the local
  store. One job renders up to 6 blocks (64 ms), so that a filter partition
  is loaded once for all blocks using it.
- Moving sources: gains are ramps on the input. When the direction changes
  within a block, the output fades from the old to the new filter: all
  sources with their new filters go into one sum, `old - new` of the moving
  ones into another, which is transformed and faded out once.
- The panner mixes with ramps of 6 gains per source: equal power between two
  speakers (0, +-30, +-110 degrees) plus a fixed LFE share. The host low
  passes the LFE channel (120 Hz) of a written file.
- The sources are split over the SPEs, the host adds the stereo (5.1) sums.
- Sums in the frequency domain are rounded to nearest. With the SPU's
  truncation 4 SPEs and 1 SPE differed by -79 dB for 64 sources with 47 partitions.

The head model is a rigid sphere after Brown and Duda 1998 (interaural delay
and a first order head shadow, see `head.hpp`), horizontal plane only, no
pinna, no measured data. `-r` adds a decaying noise tail as a room.

## Local store limit found here

The card's SPE loader runs in the local store: an ELF segment that ends above
0x3c510 overwrites it and the thread stops with code 0 at 0x3c518 before `main`.
From 0x3c050 on the start arguments are lost, which this program does not use. After loading the area is
free (the stack is there). The Makefile refuses a larger image.

## Checks

Against direct time domain convolution (and mixing) in double precision
on the host, limits -100 dB error and 2e-5 of the peak:

| Case | Error |
|---|---|
| 1 to 37 sources, 64 to 24000 taps, 8 to 360 directions, 0 to 2000 degrees/s, 1 to 4 SPEs, jobs of 1 to 6 blocks | -117.3 dB or better, at most 1.7e-6 of the peak |
| 6 and 8 channel input, 3000 taps | -119 dB |
| 5.1 panner, 11 to 44 sources, 1 to 4 SPEs | -107.7 dB, 8.2e-6 of the peak |

2 and 4 SPEs against 1 at the sizes below: -123 dB or better (binaural),
-106 dB (panner, 512 sources: its sums are not rounded to nearest).

## Measurements

48 kHz, about 1 s of audio. "Render" is everything per job: the host's
trajectories, source parameters, mailboxes, readback and adding; "SPE" is
the longest SPE time per job summed up; "transfers" are the source
parameters and the output. The sounds and filters are uploaded before.
"Real time" counts sources for which every single job was faster than
its own length on 4 SPEs (bisection, one run each).

| Case | Sources | SPEs | Render s | Transfers s | SPE s | x real time | Scaling render / SPE |
|---|---|---|---|---|---|---|---|
| 1: 512 taps, 45 degrees/s, 64 ms jobs | 512 | 1 | 0.563 | 0.021 | 0.514 | 1.82 | 1 / 1 |
| | | 2 | 0.316 | 0.024 | 0.260 | 3.24 | 1.78 / 1.98 |
| | | 4 | 0.201 | 0.029 | 0.134 | 5.09 | 2.79 / 3.84 |
| 2: the same, 10.7 ms jobs | 512 | 1 | 1.112 | 0.109 | 0.884 | 0.90 | 1 / 1 |
| | | 2 | 0.705 | 0.111 | 0.450 | 1.42 | 1.58 / 1.96 |
| | | 4 | 0.528 | 0.116 | 0.234 | 1.90 | 2.11 / 3.78 |
| 3: 512 taps, 1 degree grid, 120 degrees/s | 256 | 1 | 0.449 | 0.016 | 0.410 | 2.28 | 1 / 1 |
| | | 2 | 0.257 | 0.019 | 0.212 | 3.99 | 1.75 / 1.93 |
| | | 4 | 0.170 | 0.025 | 0.113 | 6.02 | 2.64 / 3.63 |
| 4: 24000 taps (0.5 s), at rest | 64 | 1 | 0.692 | 0.012 | 0.665 | 1.48 | 1 / 1 |
| | | 2 | 0.371 | 0.014 | 0.336 | 2.76 | 1.87 / 1.98 |
| | | 4 | 0.218 | 0.019 | 0.172 | 4.69 | 3.17 / 3.87 |
| 5: 5.1 panner | 512 | 1 | 0.129 | 0.031 | 0.076 | 7.96 | 1 / 1 |
| | | 2 | 0.118 | 0.043 | 0.039 | 8.71 | 1.09 / 1.95 |
| | | 4 | 0.127 | 0.060 | 0.021 | 8.08 | 1.01 / 3.6 |

| Case | Sources in real time, 4 SPEs | x86, one core (from its run time) |
|---|---|---|
| 1 | 3171 | 1650 |
| 2 | 912 | 1655 |
| 3 | 2107 | 1249 |
| 4 | 318 | 127 |
| 5 | 9084 | 7460 |

- A job costs about 4 ms besides the SPE work with 4 SPEs (commands,
  mailbox polling): the short jobs of case 2 lose to it, and the panner is
  limited by the host and the transfers, not by the SPEs.
- Case 4 is close to the card's memory as well: 217 KB of input spectra per
  source and 28 MB of filters.
- A 5.1 file of 5 s with 24000 taps: 0.36 s rendering, 0.19 s input, 10 x
  real time.

Canopus MHX-C1 (4 SPEs, 1.5 GHz), host AMD FX-6100 (3.3 GHz), `ref.cpp` with
`g++ -O3 -march=bdver1 -ffast-math`, the SPU program with `spu-gcc 16.2.0
-O2`. The x86 panner time includes the trajectories like the card's.

Not tested: PS3, sample rates other than 48 kHz, listening tests, 96 kHz,
WAV files of other programs.

## Existing open source Cell code found

| Name | Licence | What | Portable |
|---|---|---|---|
| ps3soundlib (github.com/wargio/ps3soundlib), `spu_soundmodule` | GPL-3 | SPU mixer, 16 voices, stereo, resampling, for GameOS (PSL1GHT) | mailboxes and DMA, but it writes into the GameOS audio port; GPL-3 does not fit this GPL-2 repository, not used |
| FFTW 3.2.2 `cell/` (fftw.org, removed in 3.3) | GPL-2 or later | complex FFTs on SPEs through libspe2 | licence fits; general FFT with the PPU side in FFTW's planner, larger than needed here |
| CellBuzz `fft` (github.com/Bader-Research/CellBuzz) | BSD | one large FFT over 8 SPEs | not suited to many small FFTs |

Not found: audio convolution, reverb or binaural rendering for the Cell.
Nothing here is copied from them.

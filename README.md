# SpursEngine Linux support

Linux driver and tools for the Toshiba SpursEngine SE1000 PCIe accelerator
(Canopus FireCoder MHX-C1, Leadtek WinFast PxVC1100 / HPVC1111 and others,
PCI `102f:01ba`): four Cell SPEs, a MeP control processor running Toshiba's
SP3 runtime, hardware H.264 / MPEG-2 codecs and XDR memory.

The hardware and protocol documentation is in the separate `spursengine`
repository (`docs/hardware.md`, `boot.md`, `host-protocol.md`, `runtime.md`,
`codecs.md`, `streams.md`).

## Layout

| Path | Content |
|---|---|
| `driver/` | kernel module `spurs.ko` (out of tree) |
| `include/uapi/linux/spurs.h` | user interface: ioctls, command and transfer buffers |
| `lib/` | libspurs: SP3 runtime access, hardware video decoding and encoding (`spurs.h`, `spurs_vdec.h`, `spurs_venc.h`) |
| `spu/` | SPU programs for the card runtime: `vdec/vdec.elf` and `venc/venc.elf`, the decoder and encoder control programs |
| `va/` | VA-API driver `spurs_drv_video.so` (MPEG-2, H.264 decoding and encoding, VC-1 decoding through libspurs) |
| `av1/` | AV1 decoding on the SPEs: the backend of dav1d's SPE code (no codec hardware for AV1) |
| `sim/` | card simulator for testing without hardware (`SPURS_SIM=.../libspurs-sim.so`) |
| `tools/spurs-bringup/` | card bring-up and test tool, with a minimal SPU test program |
| `tools/spurs-vdec-test/` | decodes a stream on the card and compares every picture with libavcodec |
| `tools/spurs-venc-test/` | encodes pictures on the card, decodes the stream with libavcodec, reports PSNR and bit rate |
| `tools/winboot-trace/` | runs the Windows driver's firmware boot code against the real card, logs every register access |
| `tools/ps3-spe-test/` | runs SPU programs built for the PS3 (libspe2) and decoders using them on the card |
| `examples/` | SPE compute examples, the SPU programs use only libspe2 mechanisms |

## Driver

- PCI probe of `102f:01ba`, BAR0 (big-endian registers), legacy shared
  INTx (`msi=1` tries MSI first), 64-bit DMA.
- Firmware boot: `request_firmware("spurs_engine.img")` (Toshiba's image
  with its 64-byte header), the SCP boot requests on mailbox 0, init block
  and reply, boot-complete event, system configuration command.
- Runtime protocol: command / response / event rings, page-list data
  transfers, sessions (one per open file), session events, card console
  (mailbox 3) and trace (mailbox 6) in the kernel log, firmware panic and
  heartbeat watchdog, suspend with `SP3_SC_ENTER_D3` and the D3hot
  handshake.
- Power: an open session keeps the card up; `d3_delay` ms (default
  120000, 0 = never) after the last close the firmware is stopped and the
  card goes to D3hot (runtime PM, like the Windows driver's S0 idle).
  libspurs boots a halted card when it connects (after loading, resume or
  power-down; about 0.7 s); only a forced reboot needs `CAP_SYS_ADMIN`.
  The SPEs run at the full 1.5 GHz (`GET_FREQUENCY` setting 1).
- `/dev/spursN` ioctls (`include/uapi/linux/spurs.h`): `INFO`, `STATE`,
  `BOOT`, `SESSION_ID`, `CMD` (SP3 command, Toshiba's 0x3a8-byte layout),
  `XFER` (data transfer, 0x3b8-byte layout), `WAIT_EVENT`, `SET_EVENT`,
  `RESUME` (wait on for a request a signal interrupted; libspurs does it).
- debugfs `spurs/spursN`: registers, firmware state, negotiated ring sizes.

Build: `make -C driver KDIR=<prepared kernel build directory>`.

Module parameters mirror Toshiba's driver: `firmware`, `boot_timeout`
(ms), `reset_phase`, `clk_mode` / `clk_mode_limit` (SPE clock divisors),
`cg_disable` / `cg_delay`, `wdt_disable`, `pci_inorder`, `gpio_d3hot`,
`xdr_test`, `sp3_info`, `wdt_api_switch`, `msi`, `d3_delay`.

## Bring-up tool

`tools/spurs-bringup` (`make -C tools/spurs-bringup`, `CC=` for a cross
compiler; `SPU=` prefix of the SPU toolchain):

| Command | Does |
|---|---|
| `spurs-bringup info` | driver view (SY_REVISION: SPEs, lanes, MeP, XDR, codec units; firmware state) and the PCI configuration space from sysfs: capabilities (MSI / MSI-X, PCIe link), BAR sizes |
| `spurs-bringup boot [-f]` | boot the firmware (console and trace output go to the kernel log) |
| `spurs-bringup version` | `SESSION_CONNECT` and `VERSION` of the SP3 runtime |
| `spurs-bringup hello [hello.elf]` | load and run an SPU program through the documented SP3 path (memory create / map, transfer, thread create, blocking resume) and read its result back |

`make -C tools/spurs-bringup test` runs `hello.elf` in the SPU interpreter
of the spursengine repository and checks its DMA output.

Order for a first card: `info` (answers MSI and BAR size), `boot`,
`version`, `hello`.

## libspurs

`lib/` (`make -C lib`, needs the SPU toolchain for the embedded `vdec.elf`
and `venc.elf`):

- `spurs.h`: sessions, card memory (transfers of any size and alignment),
  queues, semaphores, wait multiple, SPE threads, system services, SPU
  program loading. Functions return 0, an SP3 result code or `-errno`.
- `spurs_vdec.h`: MPEG-2 / H.264 / VC-1 decoding on the hardware decoders. The
  host feeds access units with a PTS and gets NV12 pictures in display
  order. `vdec.elf` (GPL, no Toshiba code) runs on an SPE of the card: it
  creates the decoder service, feeds its stream ring from a host-written
  input ring (one PES packet per access unit), converts each decoded
  picture from the decoder's tiled frame memory into an NV12 output slot
  and hands it to the host.
- `spurs_venc.h`: MPEG-2 / H.264 encoding on the hardware encoders. The
  host gives I420 or NV12 pictures with a PTS and gets elementary stream
  packets (H.264 Annex B, MPEG-2 video) in coding order with PTS, DTS and
  picture type. The library builds the encoder's init and frame side info
  from the documented parameter block fields; `venc.elf` creates the
  encoder service, converts each picture from a host-written input slot
  into the encoder's macroblock format when the encoder asks for one and
  copies the coded pictures into a host-read output ring.

## VC-1 decoding

`SPURS_VDEC_VC1` decodes the Advanced Profile up to 1920x1080 on the card's
VC-1 service (the VIP unit, shared with the H.264 decoder: the other fails
with -EBUSY). Simple and Main profile are not supported: Toshiba's manual
excludes them (not tried: they have no start codes in the stream).

Measured on an MHX-C1 with `spurs-vdec-test vc1`, every picture
bit-identical to libavcodec (25 runs each): SMPTE 421M conformance streams
from FFmpeg's FATE suite (176x144, 320x240, 704x480, 720x480, skipped and
field pictures, several slices) and the first pictures of samples from
samples.ffmpeg.org (1280x720, 1440x576 with B pictures, 1920x1080 progressive
from HD DVD and interlaced from Blu-ray). FFmpeg has no VC-1 encoder, so
`check` takes streams of your own: `make check VC1="a.vc1 ..."`.

| Size | Decoding | with NV12 readback |
|---|---|---|
| 320x240 .. 720x480 | 136 pictures/s | 136 |
| 1280x720 | 118 | 115 |
| 1920x1080 | 50 .. 57 | 50 .. 52 |

What the decoder wants is in the commit history and the spursengine
repository (`docs/codecs.md`, VC-1 decoder). Visible to a client:

- Its side info has no PTS. libspurs keeps the stamps in display order.
- B pictures in front of their references (open GOP at the start, after a
  flush) are dropped at the input.
- A picture comes out when the third access unit behind it arrives, the last
  reference picture with the next one. `spurs_vdec_push_out` feeds B pictures
  without data instead and drops their output.
- A field pair is one access unit.

Through VA-API (`VAProfileVC1Advanced`, FFmpeg 9.0.2) the same streams are
bit-identical. Clients which keep some pictures in flight (`-hwaccel_output_format
vaapi -extra_hw_frames 8`, `hwdownload` in the filters) reach about 45 pictures/s at
1440x576 and 20 at 1920x1080 including start-up and raw output; FFmpeg's
plain `-hwaccel vaapi` waits for each picture before it feeds the next and
gets 17 and 10. VA-API does not pass POSTPROCFLAG: it is assumed 0 until a picture has a
POSTPROC value, so a stream with the flag whose first pictures have POSTPROC 0
decodes wrong. No stream at hand sets it.

## Hardware encoding

`spurs_venc_open` takes codec, size (320..1920 x 240..1088), picture rate,
CBR / VBR with average and peak rate, GOP length, 0..2 B pictures, IDR
interval, H.264 profile (Baseline, Main, High), level (or the smallest
that fits), CABAC / CAVLC, MPEG-2 closed GOP and DC precision, interlaced
coding (H.264 field pairs, MPEG-2 interlaced frame pictures, either field
order) and the display aspect. Each flush ends a stream; the next
`spurs_venc_encode` starts a new one once the last is out.

Measured on an MHX-C1 (`tools/spurs-venc-test`, decoded with libavcodec):

- Both codecs encode and decode correctly at CIF, 720x576, 720x480,
  1280x720, 1440x1080, 1920x1080 (H.264 also cropped sizes such as
  850x480 and 1912x1080; MPEG-2 widths are multiples of 16), progressive
  and interlaced, I420 and NV12 input, several streams per open.
- Rate control over 20 s of a hard source (mandelbrot zoom with temporal
  noise, 720x576 25p): CBR 2000 / 4000 kbit/s give 2032 / 4023 (H.264) and
  2007 / 4008 (MPEG-2); VBR 4000 / 8000 gives 4234 / 4053.
- Quality on that source: 720x576 at 4 Mbit/s H.264 34.9 dB, MPEG-2 34.2
  dB luma PSNR; 1920x1080 25p H.264 35.1 dB at 8 Mbit/s and 36.1 dB at 15,
  MPEG-2 35.7 dB at 15 Mbit/s and 36.5 dB at 25.
- Throughput (`-D`, no decoding): 1080p 39 (H.264) / 37 (MPEG-2)
  pictures/s, 720x576 180 / 161 pictures/s, about 300000 macroblocks/s.
- The encoders need at least 4 pictures per stream; shorter streams end
  without output. The H.264 encoder writes no 8x8 transform.
- Interlaced limits of the firmware, refused with -EINVAL: H.264 below 10
  macroblock rows per field (288 lines and less: damaged pictures), MPEG-2
  with an odd number of macroblock rows (240, 720 lines: status 0x10, no
  output). H.264 heights are multiples of 4 (cropping unit).
- H.264 bottom field first without B pictures: the firmware's own mode
  drifts from the source until the next I picture (27 instead of 35 dB), so
  it codes top field first and `lib/h264_bff.c` rewrites the picture order
  counts in the slice headers: the bottom field's is one below the top
  field's of its frame, the display order is bottom, top. Same quality as top
  field first. These streams carry no HRD parameters and no buffering period
  SEI, whose output delays would contradict the new order. With B pictures
  the firmware's mode is right and used.

`make -C tools/spurs-venc-test check` runs both codecs at CIF and 720x576,
progressive and interlaced, on the card.

## Several streams

Measured on the MHX-C1: the H.264 or VC-1 decoder, the MPEG-2 decoder and one encoder
(H.264 or MPEG-2: the firmware runs one at a time) work at the same time,
from any mix of processes and also through VA-API. A second stream on a
taken unit fails at open with -EBUSY (VA_STATUS_ERROR_HW_BUSY). Card
memory (116 MiB free) is the other limit: the decoder service is created
for `spurs_vdec_config` max_width / max_height (the VA driver passes its
context size), the encoder service for the coded size.

## VA-API driver

`va/` (`make -C va`, `LIBVA_DRIVER_NAME=spurs LIBVA_DRIVERS_PATH=<repo>/va`):
MPEG-2 Simple / Main and H.264 Constrained Baseline / Main / High (VLD and
EncSlice) and VC-1 Advanced (VLD), up to 1920x1088, for the codec units the card has. The hardware decoders
parse the bitstream themselves, so each VA picture (field) is turned back
into an access unit: H.264 SPS / PPS and MPEG-2 sequence / picture / quant
matrix headers are rebuilt from the VA-API parameters in front of the
slices. Its PTS tags the render target; a thread per context copies the
decoded pictures (display order) into the surfaces their PTS names.
Surfaces are NV12 in host memory (memfd), `vaDeriveImage` maps them,
`vaExportSurfaceHandle` exports them as DMABuf through `/dev/udmabuf`.

The decoder holds pictures back (reordering, the end of a stream): when a
surface is waited for and nothing is submitted or decoded for 200 ms, the
decoder is flushed and later fed the access units since the I picture
before the last again, so the stream continues without losing references
or pictures. The H.264 VUI gives the reorder depth seen so far, renewed
with each new sequence and such a restart.

`make -C va check` decodes MPEG-2 and H.264 streams with FFmpeg through the
driver and the card simulator (Xvfb for the VA display) and compares every
picture with libavcodec.

### Encoding

`VAEntrypointEncSlice` for the same profiles, on the card's encoders
(libspurs `spurs_venc`), 320x240 to 1920x1088, NV12. The
encoders choose the picture types and write SPS / PPS / SEI and sequence /
GOP headers themselves, so the configuration offers: rate control CBR and
VBR (no CQP, clients must give a bit rate), no packed headers, one L0 and
no L1 reference (clients code I and P pictures in display order; FFmpeg
then disables B frames) and one slice.

- The sequence and misc parameters give the `spurs_venc` configuration:
  size (H.264 right / bottom cropping), frame rate (misc FrameRate, else
  the VUI timing or the MPEG-2 frame_rate), CBR rate or VBR peak with the
  target percentage, H.264 profile from the config, level_idc 11..41 (else
  the smallest that fits), CABAC / CAVLC, MPEG-2 level 4 / 6 / 8, aspect.
  The I picture distance is the largest divisor of intra_period the
  encoder takes (H.264 up to 1023, MPEG-2 up to 18: FFmpeg's MPEG-2 default
  `-g 120` gives I pictures every 15), so each I picture of the client is
  one of the stream; H.264 I pictures are all IDR. HRD / VBV sizes are the
  encoder's own for the level.
- Interlaced (`VAConfigAttribEncInterlaced`): H.264 Main / High FIELD,
  MPEG-2 FRAME. H.264 with frame_mbs_only_flag 0 is coded as field pairs: a
  frame picture puts both fields into its coded buffer; with a picture per
  field (same input surface, TOP_FIELD / BOTTOM_FIELD in CurrPic) the first
  one has the whole frame encoded and each gets its own field. MBAFF is
  refused. MPEG-2 with progressive_sequence 0 gives interlaced frame
  pictures, the order from top_field_first. H.264 bottom field first
  (CurrPic: BottomFieldOrderCnt below TopFieldOrderCnt, or the first field
  picture a bottom one) is coded top field first as above: the coded buffers
  of a picture per field are in coding order, the first holds the top field,
  so they belong into the stream in submission order. FFmpeg's VA-API
  encoders are progressive only; `va/test/va-enc-test` is a client for it.
- One hardware stream per context, reopened when these parameters change.
  `vaEndPicture` copies the input surface to the card with a tag as PTS; a
  thread per context puts each coded picture into the coded buffer its tag
  names (one segment, the first of a stream with the headers). An I / IDR
  picture where the encoder would code a P picture ends the stream; the
  next one starts with it.
- The encoder outputs a picture only when the fourth after it has arrived.
  A coded buffer waited for (`vaSyncBuffer`, `vaMapBuffer`) that can not
  come out otherwise ends the stream after 20 ms without a new picture:
  a stream shorter than the encoders' 4 pictures is padded with grey
  pictures whose output is dropped, the next picture starts a new stream
  with an IDR picture. FFmpeg needs `-async_depth 8` (or more) to keep
  enough pictures in flight, then only the end of the input pays this. Its
  default of 2 ends a stream every 2 pictures: correct output, but an IDR
  picture every 2 pictures and much lower speed (measured below).
- VA-API passes no colour description: the encoders write libspurs' DVD /
  HD DVD rule (BT.709 above 576 lines, BT.601 below), the input should be
  converted with that matrix. MPEG-2 streams say Main profile, H.264
  Constrained Baseline streams say Baseline (profile_idc 66 without
  constraint_set1_flag).
- FFmpeg writes H.264 extradata only from packed headers, and its Matroska
  muxer needs it for the header: write Annex B (`-f h264`) and remux
  (`-c copy`). MPEG-2 goes into Matroska directly.

`va/test/il-check.sh` (on the card, with `make -C va test/va-enc-test`)
encodes progressive and interlaced, per frame and per field, decodes with
libavcodec and checks PSNR, field order, the parity of each coded field and
that the unsupported cases are refused.
`va/test/enc-check.sh` (on the card, with an FFmpeg with VA-API, lavfi and
the psnr filter) encodes testsrc2 with temporal noise in both codecs, CBR
and VBR, at CIF, 720x576 and 1920x1080 (250 pictures) and 1..3 picture
clips, decodes with libavcodec and compares with the source. Measured on
an MHX-C1 with FFmpeg 9.0.2, `-async_depth 8`:

| Codec | Size | Rate control, kbit/s | Bit rate | Luma PSNR | Pictures/s |
|---|---|---|---|---|---|
| H.264 | 352x288 | CBR 1000 / VBR 1000 (peak 2000) | 1008 / 1044 | 36.9 dB | 300 |
| MPEG-2 | 352x288 | CBR 2000 / VBR 2000 (4000) | 1987 / 1987 | 36.6 dB | 340 |
| H.264 | 720x576 | CBR 4000 / VBR 4000 (8000) | 4031 / 4042 | 37.2 dB | 148 |
| MPEG-2 | 720x576 | CBR 6000 / VBR 6000 (12000) | 5994 / 5994 | 37.0 dB | 145 |
| H.264 | 1920x1080 | CBR 8000 / VBR 8000 (16000) | 8042 / 8440 | 36.7 dB | 37 |
| MPEG-2 | 1920x1080 | CBR 15000 / VBR 15000 (30000) | 14997 / 15000 | 36.7 dB | 36 |

Speed by `-async_depth` (testsrc2 without noise, null output, AMD FX-6100
host), H.264 / MPEG-2 pictures/s:

| Size | 2 (FFmpeg default) | 5 | 8 | 16 |
|---|---|---|---|---|
| 720x576 | 29 / 32 | 72 / 77 | 169 / 160 | 167 / 145 |
| 1920x1080 | 9.0 / 9.8 | 18 / 19 | 33 / 36 | 35 / 38 |

With 5 the oldest picture can come out, but the encoder idles while the
client waits for it; 8 keeps it busy (the libspurs limit is 180 / 161 and
39 / 37 pictures/s). H.264 from Annex B remuxes into Matroska with
`-c copy`.

Clips of 1, 2 and 3 pictures come out complete. Every FFmpeg I / IDR
picture is a key picture of the stream (`-g 30`, `-g 120`). Also checked:
H.264 1912x1080 and 850x480 (cropped), 720x480 at 29.97 fps, Constrained
Baseline, Main with CAVLC, 1280x720 at 50 fps, 320x240; MPEG-2 704x480 at
29.97 fps, 1280x720 at 59.94 fps, 1440x1080 High-1440. MPEG-2 widths that
are no multiple of 16 and sizes below 320x240 are refused.

Open until the card is tested: whether the hardware decoder finishes a
picture only when the next start code arrives (the simulator's decoder
model does). Then a client that waits for a picture right after
submitting it (FFmpeg's MPEG-2 B pictures, single-threaded low-delay
H.264) costs the 200 ms stall and a flush per picture, and the driver
needs an end-of-picture marker instead.

## AV1 on the SPEs

`av1/` decodes AV1 (8 bit 4:2:0) on the four SPEs with the PS3's SPU programs
and a dav1d 1.5.5 carrying `patches/dav1d-spe.patch` of the ps3/rsx
repository, meson `-Dspe=card`. `make -C av1` builds the SPU programs with
polled job rings and packed coefficients, the backend (`card-av1.cpp`) and the dav1d tool; on the box:

    ./dav1d --threads 1 --spe 4 -i stream.ivf -o out.y4m
    ./check.sh ./dav1d stream.ivf...    # against dav1d's C code, and the speed

The host decodes the entropy; motion compensation, intra prediction, inverse
transforms, deblocking, CDEF and loop restoration run on the SPEs (two of
the four filter). References stay in card memory; every superblock row is one
upload, finished stripes are downloaded while the next rows are decoded. Frames
the SPEs can not do completely (scaled references, super resolution, intra
block copy, neither CDEF nor loop restoration) are decoded on the host, the
references move as needed.

Identical to dav1d's C on eight streams (322x242 to 1920x1080, 64 and 128
superblocks, 1 and 2 tile columns) with every block on the SPEs, also with 2
and 3 SPEs. Decoding speed in frames per second, MHX-C1 in an FX-6100 box, one
x86 thread of dav1d without assembly (298 frames, null muxer):

| Stream | 4 SPEs | x86 core, C |
|---|---|---|
| svt_720p | 66.2 | 40.1 |
| aom_720p (128x128) | 48.8 | 36.2 |
| svt_1080p | 36.1 | 18.5 |
| aom_1080p (128x128) | 34.3 | 19.3 |

Three frames are in flight (`--framedelay`, 1: 48.0, 33.0, 27.9 and 26.0 fps):
the host is in the next frame's entropy while the SPEs finish the ones before.
With damaged streams this reports and decodes errors like dav1d's frame
threads, not like its single threaded mode. svt_720p needs about 17 ms of
CDEF and restoration, 4 ms of deblocking, 15 ms of inter and 4 ms of intra
reconstruction per frame, summed over the SPEs, which are 55 to 85 % busy;
aom_1080p is limited by its reconstruction SPEs (92 % busy), svt_1080p by
the hand-over of rows and its filter SPEs (85 %). The SPEs write the jobs'
results into one ring (one read shows all done jobs, each reported at once);
op 0x91 commands with the atomic flush slow the SPEs down and are kept few.

The coefficients go up as bitmaps and nonzero quadwords, the deblocking's
levels and masks packed against the row above (svt_720p 224 instead of
1232 KB per frame). A row costs at most an upload and one ring command,
queued rows go together, one thread polls the results. The planes are
downloaded by a thread each, in bands of at least 256 KB of luma rows. The
card serves about 4000 transfer commands a second one after another, up to
about 250 MB/s; host buffers are 128 byte aligned (no bounce copies).

The build is 8 bit only (`-Dbitdepths=8`). Not tested: recovery after a card
error. Frames forced to the host between the others were last tested before
the byte CDEF (every fifth one, identical).

## PS3 SPU programs

`tools/ps3-spe-test` starts unmodified PS3 SPU ELFs on the card
(`ps3spe.hpp`: arguments, mailboxes, card memory). `make` builds the basic
tests, `make decoders` FFmpeg and dav1d with their SPE jobs sent to the card
(needs the PS3 tree, `PS3=`):

    ./mbox-test spu_offload.elf spu_wave.elf
    ./atomic-test atomic_spu.elf        # lock lines, host coherence
    ./ls-limit args_spu.elf             # largest image the loader starts
    PS3_SPU_DIR=card PS3_SPES=4 ./ffmpeg-check.sh ./ffmpeg-card stream...
    PS3_SPU_DIR=. ./dav1d-check.sh ./dav1d-card stream.ivf...

Results and rules for porting: docs/ps3-spe-code.md of the spursengine
repository. FFmpeg decodes only progressive CABAC H.264 without weighted
prediction on the SPEs (x264: weightp=0:weightb=0:direct=spatial), the check
fails if a picture did not reach the card.

## Testing without a card

`SPURS_SIM=$PWD/sim/libspurs-sim.so` makes libspurs use the simulator:
the driver interface, the SP3 runtime ops (host and SPU side), SPU threads
in the `spuemu` interpreter of the spursengine repository, and a model of
the decoder services (libavcodec decodes the PES stream, pictures go into
the tiled frame memory as documented). It checks everything between an
application and the hardware decoder, but not the hardware itself: the
frame memory positions are the documented ones.

`make -C tools/spurs-vdec-test check` decodes progressive and interlaced
MPEG-2 and H.264 streams (CIF to 1080p) through it and compares every
picture with libavcodec. The simulator has no encoder model.

## Windows boot trace

`tools/winboot-trace` runs the firmware boot of Canopus' Windows driver
(`mhx_c1_krnl.sys` from the MHX-C1 x64 package, read at run time, not part
of this repository) under Unicorn against the real card: EvtDeviceD0Entry,
the boot IOCTL from the reset hold to the reset release, then the ISR,
DPC, boot timer and BAR watchdog until the boot-complete event. BAR0 is
mapped straight into the emulator, so every load and store reaches the card
with the vendor code's own width; DMA buffers are hugepages with their
physical addresses; kernel and KMDF calls are stubs, interrupts are polled
(INTx disabled). Every access goes to `--log`, stdout folds window copies
and idle HOSTAT polls.

    make -C tools/winboot-trace     # static binary, needs libunicorn.a
    # on the test box, next to winboot-trace and mhx_c1_krnl.sys:
    sh winboot-run.sh [--sg 0x10000] [--observe MS]

`winboot-run.sh` takes the card lock, unloads `spurs`, re-enumerates the
card before and after the run. `--sim REQ,...` replays boot requests
without a card.

## License

GPL-2.0, see [COPYING](COPYING).

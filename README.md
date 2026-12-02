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
| `lib/` | libspurs: SP3 runtime access and hardware video decoding (`spurs.h`, `spurs_vdec.h`) |
| `spu/` | SPU programs for the card runtime: `vdec/vdec.elf`, the decoder control program |
| `va/` | VA-API driver `spurs_drv_video.so` (MPEG-2, H.264 decoding through libspurs) |
| `sim/` | card simulator for testing without hardware (`SPURS_SIM=.../libspurs-sim.so`) |
| `tools/spurs-bringup/` | card bring-up and test tool, with a minimal SPU test program |
| `tools/spurs-vdec-test/` | decodes a stream on the card and compares every picture with libavcodec |
| `tools/winboot-trace/` | runs the Windows driver's firmware boot code against the real card, logs every register access |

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
- `/dev/spursN` ioctls (`include/uapi/linux/spurs.h`): `INFO`, `STATE`,
  `BOOT`, `SESSION_ID`, `CMD` (SP3 command, Toshiba's 0x3a8-byte layout),
  `XFER` (data transfer, 0x3b8-byte layout), `WAIT_EVENT`, `SET_EVENT`.
- debugfs `spurs/spursN`: registers, firmware state, negotiated ring sizes.

Build: `make -C driver KDIR=<prepared kernel build directory>`.

Module parameters mirror Toshiba's driver: `firmware`, `boot_timeout`
(ms), `reset_phase`, `clk_mode` / `clk_mode_limit` (SPE clock divisors),
`cg_disable` / `cg_delay`, `wdt_disable`, `pci_inorder`, `gpio_d3hot`,
`xdr_test`, `sp3_info`, `wdt_api_switch`, `msi`.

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

`lib/` (`make -C lib`, needs the SPU toolchain for the embedded `vdec.elf`):

- `spurs.h`: sessions, card memory (transfers of any size and alignment),
  queues, semaphores, wait multiple, SPE threads, system services, SPU
  program loading. Functions return 0, an SP3 result code or `-errno`.
- `spurs_vdec.h`: MPEG-2 / H.264 decoding on the hardware decoders. The
  host feeds access units with a PTS and gets NV12 pictures in display
  order. `vdec.elf` (GPL, no Toshiba code) runs on an SPE of the card: it
  creates the decoder service, feeds its stream ring from a host-written
  input ring (one PES packet per access unit), converts each decoded
  picture from the decoder's tiled frame memory into an NV12 output slot
  and hands it to the host.

## VA-API driver

`va/` (`make -C va`, `LIBVA_DRIVER_NAME=spurs LIBVA_DRIVERS_PATH=<repo>/va`):
MPEG-2 Simple / Main and H.264 Constrained Baseline / Main / High, VLD, up
to 1920x1088, for the decoder units the card has. The hardware decoders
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

Open until the card is tested: whether the hardware decoder finishes a
picture only when the next start code arrives (the simulator's decoder
model does). Then a client that waits for a picture right after
submitting it (FFmpeg's MPEG-2 B pictures, single-threaded low-delay
H.264) costs the 200 ms stall and a flush per picture, and the driver
needs an end-of-picture marker instead.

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
picture with libavcodec.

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

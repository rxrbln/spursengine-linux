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
| `tools/spurs-bringup/` | card bring-up and test tool, with a minimal SPU test program |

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

## License

GPL-2.0, see [COPYING](COPYING).

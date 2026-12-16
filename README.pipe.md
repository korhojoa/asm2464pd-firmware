# PIPE protocol for the ASM2464PD handmade firmware

This branch is the handmade firmware of this repository with the PIPE
protocol. PIPE lets a USB host send work to a GPU behind the ASM2464PD
dock with fewer USB control transfers. Each control transfer takes
approximately 0.5 ms. With PIPE, the dock does more steps for each
transfer.

The USB dock support of NVDriver, an open Linux kernel driver for
NVIDIA GPUs, uses this protocol. The driver asks the firmware for its
features with the F6 request. It uses only the features that the reply
reports.

## Terms

- SRAM: the buffer memory of the dock between USB and PCIe. The
  firmware divides it into 16 KiB slots.
- Fence counter: one byte of dock memory (XDATA address 0xA800) that
  the GPU increments when it has copied data out of the SRAM.
- GPFIFO entry, push buffer: the GPU reads its commands from a ring of
  entries (the GPFIFO). Each entry points to a block of commands (a
  push buffer).
- GP_PUT, doorbell: two GPU registers. GP_PUT tells the GPU the end of
  the new entries. A write to the doorbell tells the GPU to start.
- Release word: a value that the GPU writes to memory when it has
  completed a command group.

## What the firmware adds

The upstream vendor requests do not change. E4 and E5 read and write
dock memory. F0 does one PCIe transfer. F2 moves data between USB and
the SRAM. F3 controls the power of the PCIe slot.

PIPE adds four vendor requests. Each one is a control IN transfer:

- F4 (streamed upload). The host sends data in bulk OUT packets to two
  halves of the SRAM. The GPU copies each half and increments the
  fence counter. When the counter shows the copy, the dock makes that
  half ready for new data. One F4 request starts 3 to 32 chunks.
- F5 (dispatch). The host sends a GPU command group in bulk OUT
  packets. The dock writes the GPFIFO entry, the push buffer data,
  GP_PUT and the doorbell to the GPU in this order. Then the dock reads
  the release word until the GPU writes the expected value. Versions 3
  to 5 of the command also send a 16-byte bulk IN reply, and version 5
  can carry an F7 list that the dock does after the release.
- F6 (status and features). The dock sends 40 bytes: the protocol
  version, the features, the slot settings, the state, the first fault
  and poll counters. F6 changes nothing.
- F7 (ordered writes). The host sends a list of up to 16 PCIe memory
  writes in one bulk OUT packet. The dock checks the full list. Then it
  does the writes in the list order. With index 0x5353, the dock then
  reads a 16-byte sample of GPU memory twice and sends it in a bulk IN
  reply.

A count of 0 reads the state of the operation. A count of 255 cancels
it. If an operation does not move for approximately 250 ms, the dock
stops it and keeps the first fault for F6. The exact request formats
are in handmade/src/sram_stream.h, sram_dispatch.h and sram_list.h.

## Features in the F6 reply

Send F6 as a vendor control IN request with value 0, index 0x5352 and
length 40. Byte 0 is 0x53 and byte 1 is the protocol version, 3.

Byte 2 has the features of the first PIPE version: F4 (1), F5 (2),
sampling of the wait states (4), the watchdog (8), the slot layout in
the request index (16) and F7 (32). This firmware sets all six.

Byte 18 has the request forms that came later. This firmware sets
these five:

| Bit | Value | Feature |
| --- | --- | --- |
| 0 | 1 | F5 command groups |
| 1 | 2 | F5 version 3: one upload of variable length |
| 2 | 4 | F5 version 4: bulk IN reply |
| 3 | 8 | F7 sample at index 0x5353 |
| 4 | 16 | F5 version 5: F7 list after the release |

Firmware without PIPE does not answer F6. The request then stops at the
host timeout, and the dock continues to operate.

## Build

Install SDCC 4.5.0 (the Small Device C Compiler, sdcc.sourceforge.net),
GNU Make and Python 3. Use a git clone of this repository, because the
build reads the git revision. Run this command from the handmade folder:

```sh
make wrapped
```

The result is build/firmware_wrapped.bin: the firmware image with the
header that the flash tools expect. As for upstream builds, the dock
shows the USB product string `custom <revision>-CLEAN`, where
<revision> is the git revision of the build.

## Flash

Flash build/firmware_wrapped.bin as an upstream image. The flash tools
use the tinygrad Python package and the libusb library.

- `make uflash` writes the image over USB with e4_flash.py.
- `make flash` writes the image with the debug adapter. This also
  uses the pyftdi Python package.

To go back, flash an upstream image.

## Differences from upstream

- crt0.s starts the stack after the data area of the linker, because
  the PIPE state uses more internal RAM.
- main.c puts the SRAM DMA start and reset steps into functions, and
  splits the timer start from sleep. The main loop runs the PIPE state
  machine with interrupts off.
- When the PIPE state is not idle, the dock sends an empty reply to
  other vendor requests. This includes a completed or failed operation
  that the host has not read yet.
- A USB reset, SET_CONFIGURATION, SET_INTERFACE or CLEAR_FEATURE
  records fault 8 and cancels the PIPE operation. If a PCIe read is
  pending, the cancellation waits until the read completes.

## Licence

The upstream repository has no licence file.
Copyright (C) 2026 korhojoa for the downstream additions.

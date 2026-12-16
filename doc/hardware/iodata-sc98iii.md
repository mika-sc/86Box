# I-O DATA SC-98III SCSI: experimental SMIT-98C model

## Scope and status

The SC-98III is a separate PC-98 C-Bus option, registered as **I-O DATA SC-98III SCSI** (`iodata_sc98iii`). Selecting it does not modify or replace the SC-98II board or its WD33C93B model. The implementation is in [`src/scsi/scsi_iodata_sc98iii.c`](../../src/scsi/scsi_iodata_sc98iii.c).

This is an **experimental functional model**. The original vendor BIOS images can be mapped and executed, but the PnP bootstrap used by those images is not yet supported. On the PC-9821 AP2 test machine, recovered BIOS 1.04 reaches its early probe and then waits in its host-interface bootstrap; BIOS 1.02 also stops before SCSI initialization. A boot attempt with a copy of the genuine vendor 1.14 distribution floppy likewise stopped after the memory test before reaching the vendor tools. The model therefore does not claim successful boot-ROM initialization, DOS/Windows driver operation, or disk boot. The native tests use a synthetic SCSI device and a real WD33C93B controller instance. They verify the implemented register, transport, queue and data-path contract, not compatibility with an unmodified vendor driver.

## Implementation

- **SCSI protocol controller.** The board uses the independent `wd33c93b_t` implementation from [`src/include/86box/scsi_wd33c93b.h`](../../src/include/86box/scsi_wd33c93b.h), reached through an indirect address/data pair. Its SCSI protocol subset and limitations are described in the [SC-98II hardware notes](iodata-sc98ii.md#wd33c93b-controller-model).
- **Vendor registers.** Accesses above controller register 1Fh use the vendor register file at `base+0` / `base+2`. The implemented vendor index range is 00h–7Fh with readback. `base+4` is the SMIT status port; it is no longer interpreted as the SC-98II DMA-gate register.
- **Transfer control.** Vendor register 44h holds the transfer control byte. Model bits: bit 0 enables the transport, bit 1 selects direction (0 = device to host, 1 = host to device), and bits 7:5 are retained for readback and software inspection. Values seen in the recovered drivers are 01h/81h for receive, 03h/83h for send, and 41h/43h with bit 6 set. The middle and low SMIT speed/control encodings are stored but do not change a cycle-level transport clock in this model. Clearing bit 0 stops the transport, clears its pending buffer and deasserts the ready/terminate state.
- **Window and buffering.** Vendor register 31h bits 2:0 select a 4 KiB memory page. The model maps it to `D0000h + (selector * 2000h) + 1000h`, i.e. D1000h, D3000h, …, DF000h. Reset selects D3000h. The window accepts byte, word and dword reads in receive direction and writes in send direction. Bytes travel in little-endian order. The staging buffer is a 64 KiB ring distinct from the WD controller's internal 12-byte FIFO. Full send input stalls the core's data request without consuming a SCSI byte. Empty receive output stalls the core until the guest reads more, allowing the SCSI side to complete while buffered data remains to be drained.
- **Status and completion.** A cleanly configured transport reports `READY` (10h) while it can accept/provide data and `TERMINATE` (08h) when the transfer has ended. These are the two handshake bits implemented from the observed software protocol. Interrupts still originate from the WD controller and are recorded through the indirect status register; the SMIT ring is not a second SCSI interrupt controller.
- **ROM mapping.** When an address is selected, the recovered 64 KiB option ROM is mapped as an 8 KiB execution window at that address. Reads select the corresponding bank in the stored image. The BIOS address can be None; then no option ROM is mapped and guest firmware services are unavailable, while the synthetic controller/transport path remains instantiable.

There is no publicly available complete register datasheet for the WorkBit SMIT-98C. The functional split above was inferred from I-O DATA's original BIOS and Win95/WinNT drivers, open-source SMIT support, and independent saved OEM drivers. It does not model transistor-level timing, undocumented vendor register semantics, bus-mastering/arbitration details, or measured throughput. Register readback is not evidence that every retained control bit has its hardware effect.

## Original BIOS images

All three images are genuine I-O DATA 64 KiB ROM payloads, not altered or synthetic ROMs. They are external ROM data and are not embedded in the emulator source patch. Store them at the following paths beneath the ROM directory:

| UI selection | ROM path | Image | SHA-256 |
| --- | --- | --- | --- |
| SC-98III BIOS 1.04 (default) | `roms/scsi/iodata/sc98iii/SC98III_104.BIN` | original 1.14 release | `97b3c0d32f05bef1561b4e0a047bb61f04b215bce2725c1595910e0ee21c7f7f` |
| SC-98III BIOS 1.03 | `roms/scsi/iodata/sc98iii/SC98III_103.BIN` | recovered from I-O DATA's 1.13 updater | `abf943ad48a47b142affdc727cbfbd2dd3d713fb5e9de0d235b261bec0dc03e4` |
| SC-98III BIOS 1.02 | `roms/scsi/iodata/sc98iii/SC98III_102.BIN` | recovered from I-O DATA's 1.12 updater | `295edd9d851dfe0d88cd40d3f3385cabff26184df951e9443cc2b20d08d52c4e` |

The 1.04 image is the `BIOS/SMIT.BIN` member of the vendor Support Software Ver. 1.14 disk. The older images were obtained by running the vendor's archived version-specific `KEY112` / `KEY113` differential generators against the correct legacy WINASPI operand in an isolated DOS environment, then extracting the complete generated archives and verifying their LHA CRCs. All three report their respective SCSI-2 BIOS versions and have the same 65536-byte layout. They are distinct releases; the earlier third-party DIV0 patch is not one of these images.

The adapter appears in the configuration list when at least one of these three supported ROM files is present. A missing selected image is rejected at initialization. Availability of a different SC-98II ROM is not a substitute. The ROM-selection tests in the native suite use synthetic 64 KiB fixtures for selection, mapping and boundary readback; they neither include nor assert successful execution of vendor firmware.

## Configuration

The configuration follows the existing PC-98 option-card conventions.

| Setting | Choices | Default |
| --- | --- | --- |
| BIOS ROM (64 KiB) | SC-98III BIOS 1.04, 1.03, 1.02 | 1.04 |
| BIOS address | None, D000H, D200H, D400H, D600H, D800H, DA00H, DC00H, DE00H, E800H, EA00H, EC00H, EE00H | D000H |
| I/O base | 0CC0H, 0CD0H, 0CE0H, 0CF0H | 0CC0H |
| IRQ | IRQ 3, 5, 6, 9, 12, 13 | IRQ 5 |
| Host SCSI ID | 0–7 | 7 |
| DMA channel | 0, 2, 3 | 0 |

The DMA selection is preserved in the device configuration and shown in the UI, but the functional SMIT path moves bytes through its window into the board ring. Host C-Bus DMA transfers, the PC-98 bus-master behavior of the ASIC, and compatibility with an SMIT-bypassing I/O or DMA driver mode are not implemented. The IRQ line is driven from controller interrupt state.

## Verification and known limits

Build and run the board/adapter native test from the repository root:

```sh
cmake -S tests/scsi/sc98iii -B build/sc98iii-tests -G Ninja -DCMAKE_BUILD_TYPE=Release
cmake --build build/sc98iii-tests
ctest --test-dir build/sc98iii-tests --output-on-failure
```

The suite links the actual standalone controller and generic SCSI device model. It reports `SC-98III: 68363 checks, 0 failures` in both Debug and Release. It covers all three ROM selections (with generated fixtures in the native test), disabled ROM mapping and invalid configuration, indirect WD access and reset, controller-driven SCSI receive and send through the window, byte/word/dword ordering, a full 64 KiB receive queue with byte-accurate backpressure, mixed-width send writes, rejected underflow/overflow accesses, and disable/re-enable behavior.

Observed limits of the current model:

- Original 1.04 may show an early PnP probe on port 5053h/5055h and then spin/time out; the ROM is executed but its SCSI initialization does not complete. BIOS 1.02 also fails to reach a usable disk/driver state. No vendor-driver or real-OS success is claimed.
- Cycle timing, SMIT speed settings, asynchronous SCB/SMIT coherency, FIFO thresholds beyond the functional READY/TERMINATE handshake, optional SCSI BIOS PnP hooks, and fallback I/O/DMA paths are not reconstructed.
- The queue is deliberately a testable functional buffer rather than a hardware-accurate FIFO. Its backpressure makes real WD controller data transfer observable in native tests; it is not a performance benchmark.
- The shared WD33C93B subset retains its documented limitations (single-command bus, simplified interrupt queue and command set). This board inherits them.

The settings strings are present in the translation template and catalogues as untranslated entries for Weblate. No machine-generated translations are included.

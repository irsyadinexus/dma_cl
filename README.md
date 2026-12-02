# PCIe Gen4 IP-Agnostic Scatter-Gather DMA Engine

A synthesizable SystemVerilog-2012 PCIe endpoint DMA core. It presents a vendor-neutral
PCIe requester/completion interface on the host side, multi-channel scatter-gather movers
on the device side (AXI4-MM first-class, AXI4-Stream as a mode), and a full Shared Virtual
Memory path: ATS address translation, PASID tagging, a 64-entry device TLB (ATC), and PRI
page-fault suspend/resume.

The register and descriptor ABI follows the HDMA-native model used by the Linux
`dw-edma`/`dw-hdma` driver, with non-standard extensions placed in a separate BAR0 region so
a stock driver ignores them.

## Features

- **Channels**: 4 H2C ("Read" engine, host → device) + 4 C2H ("Write" engine, device → host).
  Register mode and HDMA-style linked-list scatter-gather, including link elements and cyclic
  rings with cycle-bit ownership.
- **Datapath**: build-selectable PCIe application width, 512 bit (default) or 1024 bit
  (`-DDMA_DATA_WIDTH=1024`). One 64 B TLP payload slot per reorder entry; the wide build
  carries two slots per completion beat.
- **Read completion engine**: 64 tags per read channel, 512-slot (32 KB) per-channel reorder
  buffer, out-of-order and RCB-split completion reassembly, in-order device writes.
- **4 KB rule**: every host request is segmented so it never crosses a 4 KB boundary.
- **SVM**: ATS Translation Agent with a 64-entry fully-associative ATC
  (`{PASID_EN, PASID, VPN}` tags, permission checks), PASID datapath per channel,
  software- and host-initiated invalidation, and a PRI engine with 64 fault contexts that
  parks a faulting channel (`ST_SUSPEND`) while sibling channels continue.
- **P2P window**: configurable address window that bypasses ATS (with a per-window
  `no_snoop` policy) for peer-to-peer traffic.
- **ECC**: SECDED-protected ATC, PRI context and reorder memories, single-bit correction with
  scrubbing, double-bit detection, counters and injection hooks.
- **Flow control**: Bandwidth-Delay-Product credit limit on outstanding host reads, and ATC
  hit-under-miss so hits proceed while a miss waits for its translation.
- **Streaming**: per-channel AXI4-Stream master (H2C) and slave (C2H) with `tkeep`/`tlast`
  framing and `tuser` seed.
- **Interrupts**: per-channel done/abort pending bits, W1C clears, MSI address/data outputs
  (the watermark pending bit and MSI address slot exist, but no watermark event source).

## Block Diagram

```
   PCIe host
   host_req (MRd/MWr)      host_cpl (CplD)            s_apb (BAR0)
         ^                       |                        |
         |                       v                        v
   +-----+-----------------------+--+          +-----------------------------+
   |         ats_pri_subsys           |<---------|  csr_block                  |
   |  ATC: 64-entry fully associative |  config  |  BAR0 CSRs, W1C IRQs,       |
   |  ATS agent FSM (skid buffer)     |          |  MSI addr/data, capability  |
   |  PRI engine: 64 fault contexts   |          +-----------------------------+
   |  P2P window, ECC SECDED taps     |
   +----------------+-----------------+
                    ^  req
                    |  cpl
                    v
   +----------------+-----------------+
   |          chan_arbiter            |
   |  credit-based WRR request mux    |
   |  multi-beat burst lock           |
   |  completion demux by tag[9:7]    |
   +----------------+-----------------+
                    ^
          +---------+---------+
          |                   |
   +------+------+     +------+------+
   | rd_ch[0..3] |     | wr_ch[0..3] |
   |     H2C     |     |     C2H     |
   | SG/reg FSM  |     | SG/reg FSM  |
   | tags+reorder|     | AXI read    |
   +------+------+     +------+------+
          |                   |
          v                   v
   dev_mm_m2s (AW/W)     dev_mm_m2s (AR)
   dev_mm_s2m (B)        dev_mm_s2m (R)
   dev_st_o (stream)     dev_st_i (stream, C2H)
```

Requests flow channel → arbiter → ATS/PRI subsystem → host. Completions return
host → subsystem → arbiter → the requesting channel. The device-port arrows show the request
direction; each AXI/stream port also carries its response/backpressure signals. In stream mode
(`CHn_STREAM_CTRL.mode=1`) the device port of that channel is the AXI4-Stream interface
instead of AXI4-MM.

## Architecture

### Clocking and resets

| Domain | Port | Typical use |
|---|---|---|
| Datapath | `core_clk` / `core_rst_n` | Channel engines, arbiter, ATS/PRI, host transaction buses |
| Register access | `csr_clk` / `csr_rst_n` | APB BAR0 slave |
| Device AXI | `axi_clk` / `axi_rst_n` | Reserved for a device-side clock bridge |

The CSR block runs on `csr_clk`; event pulses into and out of it are stretched so a
100 MHz register clock observes events generated in the `core_clk` domain. The current RTL
drives the device-side AXI4-MM and AXI4-Stream ports from the `core_clk` domain; `axi_clk`
is provisioned for a separate device clock, but no CDC FIFO is instantiated yet (see
*Known limitations*).

### Request path

1. A channel builds a PCIe request (`pcie_req_t`: read/write, address, byte length, tag,
   PASID, AT, TC, no-snoop, relaxed ordering, first/last byte enables) and hands it to the
   arbiter.
2. `chan_arbiter` selects a channel with credit-based weighted round robin (per-channel `QOS`
   weight) and holds a multi-beat burst lock so one channel's request beats are not
   interleaved with another's.
3. `ats_pri_subsys` performs the ATC lookup on `{PASID_EN, PASID, VPN}`. A hit checks read or
   write permission and forwards the translated physical address with `AT=10b`. A miss
   issues an ATS Translation Request and parks the request in a skid buffer; the translated
   response fills the ATC and releases the request. Permission failures and hard translation
   failures abort the channel with `ERR_ATS_FAIL`.
4. A `non_present` translation raises a PRI page request. The channel is parked
   (`ST_SUSPEND`) and its arbiter slot is blocked; other channels keep running. A successful
   page-request response retries translation; failure or timeout aborts with
   `ERR_PRI_FAIL` / `ERR_PRI_TIMEOUT`.
5. P2P window hits bypass ATS entirely (translation is physical already) and can force
   `no_snoop`.

### Read (H2C) completion path

Each read channel allocates a 10-bit tag for data (`{channel[2:0], 1'b0, slot[5:0]}`);
descriptor fetches use the reserved sub-tag `7'h7F`. Incoming
completion beats are demultiplexed by `tag[9:7]`, written into the reorder memory, and
tracked per tag with `byte_count`/`lower_addr`/`last`. The commit engine walks tags in
allocation order and issues device-side AXI writes (or stream beats) in order, so
out-of-order and RCB-split completions reassemble without host-visible reordering.

The wide build receives two 64 B TLP payload slots per completion beat and commits two
reorder slots per device beat (paired ECC, one completion accounting update per beat).

### 4 KB segmentation

A host request never crosses a 4 KB boundary. `LEN_W = 13` caps a single request at 4096
bytes, and each channel splits its remaining byte count at page boundaries. This keeps ATS
translations single-page and matches PCIe completer rules.

### Device datapath

- H2C channels write received data to the device with `awsize`/`wstrb` sized to the build
  beat (64 B at 512 bit, 128 B at 1024 bit), or emit AXI4-Stream beats in stream mode.
- C2H channels fetch from the device with AXI reads (`arsize` = build beat) into an 8-entry
  beat FIFO and emit host MWr beats with `wlast` on the final beat of the segment.
- Per-channel AXI and stream ports are separate arrays; a channel uses exactly one of them
  according to its mode bit.

### ECC

`ecc_secded_pkg.sv` provides SECDED encode/decode and width adapters. ECC is checked over the
ATC, PRI fault-context table and reorder memory. Single-bit errors are corrected and the
entry is scrubbed; double-bit errors abort the affected channel with `ERR_ECC_UNCORR`.
`ECC_CTRL` can arm a one-shot single- or double-bit injection on a selected memory.

## Interface

### Top-level ports (`rtl/dma_top.sv`)

| Group | Signals | Description |
|---|---|---|
| Clocks/resets | `core_clk`, `core_rst_n`, `axi_clk`, `axi_rst_n`, `csr_clk`, `csr_rst_n` | See *Clocking and resets* |
| PCIe requests | `host_req`, `host_req_ready` | `pcie_req_bus_t` requester; valid/ready per beat |
| PCIe completions | `host_cpl`, `host_cpl_ready` | `pcie_cpl_bus_t`; metadata plus data slots |
| CSR | `s_apb_*` | 20-bit address, 32-bit data APB slave (BAR0 view ≤ 1 MB) |
| Device AXI-MM | `dev_mm_m2s[NUM_CH]`, `dev_mm_s2m[NUM_CH]` | One master port per channel |
| Device stream | `dev_st_o[NUM_CH]`, `dev_st_o_ready`, `dev_st_i`, `dev_st_i_ready` | Per-channel AXI4-Stream |
| Interrupts | `ch_irq[NUM_CH]`, `ch_msi[NUM_CH]` | Level IRQ per channel; MSI address/data |
| ATS/PRI | `ats_up`, `ats_dn` | Translation/page-request/invalidation exchange with the host IOMMU |

`pcie_req_bus_t`, `pcie_cpl_bus_t`, `axi_mm_*_t`, `axis_data_t`, `ats_pri_up_t` and
`ats_pri_dn_t` are defined in `rtl/dma_pkg.sv` and documented in
`docs/m1_paa_contract.md` and `docs/dma_architecture_spec.md`.

## Configuration

Build-time parameters are in `rtl/dma_pkg.sv`.

| Parameter | Default | Meaning |
|---|---|---|
| `DMA_DATA_WIDTH` | 512 | PCIe application width; 1024 selects the wide build |
| `TLP_BYTES` / `SLOT_W` | 64 / 512 | Bytes per TLP payload slot; slot width |
| `CPL_SLOTS` | `DATA_WIDTH/512` | 1 or 2 completion slots per beat |
| `BEAT_BYTES` | `DATA_WIDTH/8` | Device AXI/stream bytes per beat |
| `NUM_RD_CH` / `NUM_WR_CH` | 4 / 4 | H2C / C2H channels |
| `TAG_W` | 10 | Tag width; `tag[9:7]` selects the channel |
| `TAGS_PER_CH` | 64 | In-flight read requests per channel |
| `MAX_BURST_BEATS` | 8 | TLP slots per 512 B segment |
| `REORDER_BEATS` | 512 | Reorder entries per active read channel (32 KB) |
| `REORDER_BYTES` | 64 KB | Declared reorder window (entry count governs allocation) |
| `BDP_DEFAULT` | `NUM_RD_CH × TAGS_PER_CH` | Default outstanding-read credit depth |
| `ATC_ENTRIES` | 64 | Device TLB entries |
| `PRI_CONTEXTS` | 64 | Page-fault contexts |
| `LEN_W` | 13 | Max request length (4096 B) |

Capability bits are reported in `CAPABILITIES`/`EXT_CAP`: AXIS, ATS, PASID, PRI, P2P, ECC,
channel counts, and the active `DATA_WIDTH`.

## Register Map (BAR0)

```text
0x0000  Common region
0x1000  H2C (RD) channels, 0x200 stride:  base = 0x1000 + n*0x200
0x5000  C2H (WR) channels, 0x200 stride:  base = 0x5000 + n*0x200
0x9000  Vendor extension region
```

### Common region

| Offset | Name | Access | Contents |
|---|---|---|---|
| `0x000` | `ID_VERSION` | RO | `0x444D_0100` ("DM", v1.0) |
| `0x004` | `CAPABILITIES` | RO | bits 0–5: AXIS/ATS/PASID/PRI/P2P/ECC; `[11:8]` RD ch; `[15:12]` WR ch; `[31:16]` DATA_WIDTH |
| `0x008` | `RD_ENGINE_EN` | RW | bit 0 engine enable (stored; `CH_EN` gates the mover) |
| `0x00C` | `WR_ENGINE_EN` | RW | bit 0 engine enable (stored; `CH_EN` gates the mover) |
| `0x010` | `RD_INT_STATUS` | RO | per-channel pending (done/abort/watermark) |
| `0x014` | `RD_INT_CLEAR` | W1C | clear per-channel |
| `0x018` | `WR_INT_STATUS` | RO | as above for C2H |
| `0x01C` | `WR_INT_CLEAR` | W1C | clear per-channel |
| `0x020` | `RD_ERR_STATUS` | RO | per-channel error present |
| `0x024` | `WR_ERR_STATUS` | RO | per-channel error present |
| `0x028` | `SOFT_RESET` | RW | bit 0 self-clearing soft-reset pulse (not yet consumed) |

### Per-channel block (identical layout for both directions)

| Offset | Name | Access | Contents |
|---|---|---|---|
| `0x00` | `CH_EN` | RW | bit 0 channel enable |
| `0x04` | `DOORBELL` | WO | write bit 0 to launch |
| `0x08` | `PREFETCH` | RW | descriptor prefetch depth (stored) |
| `0x0C` | `HANDSHAKE` | RW | hardware handshake mode (stored) |
| `0x10`/`0x14` | `LLP_LO`/`LLP_HI` | RW | linked-list head pointer |
| `0x18` | `CYCLE_SYNC` | RW | initial cycle bit (stored; cyclic phase starts from the element `CB`) |
| `0x1C` | `TRANSFER_SIZE` | RW | register-mode byte count |
| `0x20`–`0x2C` | `SAR_LO`/`SAR_HI`/`DAR_LO`/`DAR_HI` | RW | register-mode source/destination |
| `0x30` | `WATERMARK_EN` | RW | mid-transfer watermark IRQ enable (no event source yet) |
| `0x34` | `CONTROL1` | RW | bit 0 `CB`, bit 1 `TCB`, bit 2 `LLE`, bit 3 `CCS`, bit 4 `LIE`, bit 5 `RIE`, bit 8 `RO`, bit 9 `NS`, bits 12:10 `TC` |
| `0x38` | `FUNC_NUM` | RW | PCIe function number |
| `0x3C` | `QOS` | RW | arbiter weight (4 bits) |
| `0x40` | `CH_STATUS` | RO | `[1:0]` state, `[7:4]` error code |
| `0x44`/`0x48` | `XFERRED_LO`/`XFERRED_HI` | RO | bytes moved |
| `0x50` | `INT_SETUP` | RW | interrupt configuration (stored) |
| `0x54` | `INT_CLEAR` | W1C | bit 0 done, bit 1 abort, bit 2 watermark |
| `0x58` | `INT_STATUS` | RO | same bit positions as `INT_CLEAR` |
| `0x60`–`0x78` | `MSI_*` | RW | MSI addresses for stop/watermark/abort and message data |

Channel states: `0` idle, `1` fetching descriptors, `2` running, `3` suspended on a page
fault, `4` stopped, `5` error.

Error codes (`CH_STATUS.err`, sticky per channel):

| Code | Name | Code | Name |
|---|---|---|---|
| `0x0` | `ERR_NONE` | `0x7` | `ERR_ECC_UNCORR` |
| `0x1` | `ERR_LL_FETCH` | `0x8` | `ERR_ATS_FAIL` |
| `0x2` | `ERR_LL_FORMAT` | `0x9` | `ERR_PRI_FAIL` |
| `0x3` | `ERR_CPL_TIMEOUT` | `0xA` | `ERR_PRI_TIMEOUT` |
| `0x4` | `ERR_CPL_UR` | `0xB` | `ERR_4KB_VIOL` |
| `0x5` | `ERR_CPL_CA` | `0xC` | `ERR_ST_FRAME` |
| `0x6` | `ERR_POISONED` | | |

### Vendor extension region

| Offset | Name | Access | Contents |
|---|---|---|---|
| `0x000` | `EXT_ID` | RO | `0x4558_5401` ("EXT", v1) |
| `0x004` | `EXT_CAP` | RO | same capability word as `CAPABILITIES` |
| `0x010` + n·4 | `RD_CHn_STREAM_CTRL` | RW | bit 0 mode (0 = MM, 1 = stream), `[31:16]` TUSER seed |
| `0x090` + n·4 | `WR_CHn_STREAM_CTRL` | RW | same for C2H |
| `0x110` + n·8 | `RD_CHn_PASID` | RW | `[19:0]` PASID, bit 20 enable, bit 21 privileged |
| `0x210` + n·8 | `WR_CHn_PASID` | RW | same for C2H |
| `0x300` | `ATS_CTRL` | RW | bit 0 ATS enable |
| `0x304` | `ATC_INVAL` | RW | bit 0 trigger, bit 1 global, bit 2 PASID-all, `[19:4]` PASID, `[31:20]` VPN (= address[23:12]) |
| `0x308` | `ATC_STATUS` | RO | `[31:16]` misses, `[15:0]` hits |
| `0x310` | `PRI_CTRL` | RW | bit 0 enable, bit 1 timeout enable, `[15:8]` timeout cycles |
| `0x314` | `PRI_STATUS` | RO | `[31:16]` page requests issued, `[15:8]` last PRG code, `[7:0]` active contexts |
| `0x320` | `P2P_CTRL` | RW | bit 0 window enable, bit 1 bypass ATS, bit 2 force no-snoop |
| `0x324`/`0x328` | `P2P_BASE_LO`/`HI` | RW | window base address |
| `0x32C`/`0x330` | `P2P_LIMIT_LO`/`HI` | RW | window limit (exclusive) |
| `0x334` | `P2P_STATUS` | RO | `[16]` enable, `[15:0]` window hit count |
| `0x338` | `ECC_CTRL` | RW | bit 0 check enable, bit 1 inject arm, bit 2 severity (0 single, 1 double), `[4:3]` target (0 ATC, 1 PRI context, 2 reorder) |
| `0x33C` | `ECC_STATUS` | RO/W1C | `[31:16]` corrected count, bit 1 corrected sticky, bit 0 uncorrected sticky |
| `0x340` | `BDP_CTRL` | RW | bit 16 credit limit enable, `[15:0]` depth (0 = unlimited) |
| `0x344` | `BDP_STATUS` | RO | `[31:16]` peak outstanding reads, `[15:0]` stall cycles |
| `0x348` | `SVM_CTRL` | RW | bit 0 ATC hit-under-miss enable |
| `0x34C` | `SVM_STATUS` | RO | `[31:16]` hits served during a miss, `[15:0]` head-of-line stall cycles |

Register offsets and bit positions are HDMA-compatible by design; the `⚑RECONCILE` notes in
`docs/m1_register_map.md` list the fields to lock against the DWC PCIe databook and the target
kernel's `dw-hdma-v0-regs.h` before silicon integration.

## Descriptor ABI

Linked-list elements are 24 bytes (6 little-endian DWORDs), defined by `hdma_elem_t`:

| DWORD | Offset | Field |
|---|---|---|
| 0 | `0x00` | `control` |
| 1 | `0x04` | `size` (bytes) |
| 2/3 | `0x08`/`0x0C` | `sar_lo`/`sar_hi` |
| 4/5 | `0x10`/`0x14` | `dar_lo`/`dar_hi` |

H2C: `SAR` = host/IOVA source, `DAR` = device destination. C2H: `SAR` = device source,
`DAR` = host/IOVA destination. In stream mode the device-side address is ignored.

`control` bits: 0 `CB` (cycle bit), 1 `TCB` (toggle cycle bit), 2 `LLP` (this element is a
link element; `SAR_LO`/`SAR_HI` hold the next chunk pointer), 3 `LIE` (done IRQ after this
element), 4 `RIE` (remote interrupt). Software writes an element and flips `CB` last; the
engine consumes elements whose `CB` matches its expected phase. Cyclic mode reuses a ring and
toggles the phase on `TCB`.

See `docs/m1_descriptor_abi.md` for the complete layout and driver mapping.

## Programming Model

### Integration checklist

1. Connect `host_req`/`host_cpl` to the PCIe application adapter (or `dwc_paa` when the DWC
   shim is implemented); connect `ats_up`/`ats_dn` to the controller's ATS/PRI ports. If SVM
   is unused, tie off `ats_dn` and leave `ATS_CTRL[0] = 0`.
2. Map the APB slave into BAR0 and decode the regions listed above (common, RD channels,
   WR channels, vendor extension).
3. Connect each `dev_mm_m2s[n]`/`dev_mm_s2m[n]` pair to the device interconnect, or the
   `dev_st_*` ports when that channel is put in stream mode.
4. Connect `ch_irq[n]`/`ch_msi[n]` to the MSI-X/interrupt controller.
5. Drive `core_clk`, `csr_clk` and `axi_clk` with their resets. `axi_clk` is currently
   reserved (see *Known limitations*); the AXI and stream ports are `core_clk`-synchronous.

### Initialisation

1. Release the resets (asynchronous, active-low). Defaults: ATS/PRI/P2P off, ECC checking on,
   BDP credit limit on at its default depth, ATC hit-under-miss on.
2. Optional global configuration:
   - `ATS_CTRL` (`0x9300`) bit 0 = 1 to enable address translation.
   - `PRI_CTRL` (`0x9310`) bit 0 = 1 to enable page-fault handling; bit 1 enables the
     timeout, `[15:8]` sets its length in core cycles.
   - `P2P_CTRL` (`0x9320`) plus base/limit for peer windows.
   - `ECC_CTRL` (`0x9338`) bit 0 enables SECDED checking/correction (on by default).
   - `BDP_CTRL` (`0x9340`) bit 16 = 1 with a depth in `[15:0]` to cap outstanding reads.
   - `SVM_CTRL` (`0x9348`) bit 0 = 1 (default) for ATC hit-under-miss.
3. Per channel, program the direction-specific address and PASID registers:
   - `RD_CHn_PASID` (`0x9110 + n*8`) or `WR_CHn_PASID` (`0x9210 + n*8`): `[19:0]` PASID,
     bit 20 enable, bit 21 privileged.
   - `RD_CHn_STREAM_CTRL` (`0x9010 + n*4`) / `WR_CHn_STREAM_CTRL` (`0x9090 + n*4`):
     bit 0 = 1 selects the AXI4-Stream device port instead of AXI4-MM; `[31:16]` is the
     `TUSER` seed for H2C stream beats.
4. Leave `RD_ENGINE_EN`/`WR_ENGINE_EN` at any value; they are currently storage-only. A
   channel moves data when its own `CH_EN` is 1 and it receives a doorbell.

### Register-mode transfer

The fastest path: write addresses and length, enable the channel, ring the doorbell.
`CH_EN = 0` first to clear any previous state or sticky error.

H2C (host → device):

```c
/* RD channel n: base = 0x1000 + n * 0x200 */
wr(RD_CH(n) + 0x00, 0);          /* CH_EN = 0: reset channel state */
wr(RD_CH(n) + 0x20, sar_lo);     /* SAR: host address (IOVA/VA when ATS is on) */
wr(RD_CH(n) + 0x24, sar_hi);
wr(RD_CH(n) + 0x28, dar_lo);     /* DAR: device address */
wr(RD_CH(n) + 0x2C, dar_hi);
wr(RD_CH(n) + 0x34, ctrl1);      /* CONTROL1: LLE=0, optional RO/NS/TC */
wr(RD_CH(n) + 0x1C, length);     /* TRANSFER_SIZE in bytes */
wr(RD_CH(n) + 0x00, 1);          /* CH_EN = 1 */
wr(RD_CH(n) + 0x04, 1);          /* DOORBELL: start pulse */
```

C2H (device → host) uses the WR region (`base = 0x5000 + n * 0x200`) and swaps the
address semantics: `SAR` is the device address, `DAR` is the host address.

The channel splits the transfer into requests of at most 512 bytes and never crosses a
4 KB boundary. Each segment becomes one PCIe read/write request; H2C writes the received
data to the device in order.

### Completion and interrupts

- `CH_STATUS` (`base + 0x40`): `[1:0]` state (`0` idle, `2` running, `3` suspended,
  `5` error), `[7:4]` error code.
- `INT_STATUS` (`base + 0x58`): bit 0 done, bit 1 abort, bit 2 watermark. `ch_irq[n]` is the
  OR of these pending bits, and `ch_msi[n]` carries the programmed MSI address/data.
- Clear with `INT_CLEAR` (`base + 0x54`), writing 1 to the bit to acknowledge.
- In register mode a completed transfer always raises done. In linked-list mode done is
  raised only for an element whose `LIE` bit is set.
- `XFERRED_LO/HI` (`base + 0x44`/`0x48`) reports bytes moved.
- An abort reports its cause in `CH_STATUS[7:4]`; clear the sticky error with `CH_EN = 0`.

Polling example:

```c
while ((rd(RD_CH(n) + 0x58) & 1) == 0) { /* wait for done, or use ch_irq */ }
uint32_t st = rd(RD_CH(n) + 0x40);
if (st & 0xF0) abort(st >> 4);       /* ERR_* code */
else            complete(rd(RD_CH(n) + 0x44));
wr(RD_CH(n) + 0x54, 1);              /* W1C done */
```

### Linked-list transfers

1. Build 24-byte elements in host-accessible memory (see *Descriptor ABI*). The first
   element must have `CB = 1`, matching the channel's initial expected phase.
2. Set `CONTROL1.LLE = 1`, write `LLP_LO/HI` to the list base, enable `CH_EN`, then ring the
   doorbell. The engine fetches each element with a read request, consumes data elements in
   order, and advances by 24 bytes after each one.
3. A link element (`control.LLP = 1`) takes its next pointer from `sar_lo`/`sar_hi`; setting
   `TCB` on that element toggles the expected cycle phase, which supports cyclic rings.
4. The engine stops when an element's `CB` does not match the expected phase — that is the
   software-owned end marker. `LIE` on an element raises done after that element completes.
5. Writing `CH_EN = 0` stops the channel and resets its FSM. Requests already issued to the
   host are not drained; re-programme the channel before restarting it.

### Address translation, PASID and page faults

- With `ATS_CTRL[0] = 1`, every host-side address is presented untranslated; the subsystem
  looks up `{PASID_EN, PASID, VPN}` in the 64-entry ATC and issues an ATS Translation
  Request on a miss. Device-side addresses are never translated.
- Set the per-channel PASID register before starting the transfer; clear bit 20 to use a
  global/PASID-less context.
- A translation failure or permission violation aborts the channel with `ERR_ATS_FAIL`.
- With PRI enabled, a not-present translation in a channel raises a page request over
  `ats_up`, parks that channel in `ST_SUSPEND`, and blocks only that channel until the host
  answers. Failure or timeout aborts with `ERR_PRI_FAIL`/`ERR_PRI_TIMEOUT`.
- Invalidate the ATC with `ATC_INVAL` (`0x9304`): write bit 0 to trigger, bit 1 for a global
  flush, bit 2 for all entries of a PASID, `[19:4]` for the PASID, `[31:20]` for the VPN
  (address bits `[23:12]`). `ATC_STATUS` reports hits and misses.

### Stream mode

- Set `CHn_STREAM_CTRL[0] = 1` before the doorbell. The channel's AXI4-MM port stays idle.
- H2C pushes beats out of `dev_st_o`: payload in `tdata`, `tkeep = '1`, `tlast` on the final
  beat of the transfer, `tuser[15:0]` from `STREAM_CTRL[31:16]`.
- C2H consumes `dev_st_i`: interior beats must have full `tkeep` and `tlast = 0`; the final
  transfer beat carries `tlast = 1`. A framing violation aborts with `ERR_ST_FRAME`.
- In the 512-bit build a stream beat is 64 B; in the 1024-bit build it is 128 B.

### Peer-to-peer window

Set `P2P_CTRL[0] = 1`, program `P2P_BASE`/`P2P_LIMIT` (64-bit, limit exclusive), and set
bit 1 to bypass ATS for in-window requests. Bit 2 forces `no_snoop` for those requests.
`P2P_STATUS[15:0]` counts accepted in-window requests; bit 16 mirrors the enable.

## Repository Layout

```
.
├── Makefile                      # Lint, simulation and synthesis-check targets
├── README.md
├── LICENSE
├── docs/
│   ├── dma_architecture_spec.md  # Architecture and requirements
│   ├── m1_ats_pri_microspec.md   # ATS/PRI micro-architecture and FSMs
│   ├── m1_descriptor_abi.md      # Descriptor memory format
│   ├── m1_paa_contract.md        # PCIe application-adapter signal contract
│   ├── m1_register_map.md        # BAR0 register map
│   └── design/
│       ├── specs/                # Dated design specifications
│       └── plans/                # Dated implementation plans
├── rtl/
│   ├── dma_pkg.sv                # Parameters, enums, structs, bus types
│   ├── dma_top.sv                # Top-level integration
│   ├── blocks/
│   │   ├── dma_channel.sv        # H2C/C2H movers, descriptor FSM, reorder, stream mode
│   │   ├── chan_arbiter.sv       # WRR request arbiter and completion demux
│   │   ├── ats_pri_subsys.sv     # ATC, ATS agent, PRI engine, P2P window, ECC taps
│   │   ├── csr_block.sv          # BAR0 APB register file
│   │   ├── ecc_secded_pkg.sv     # SECDED codec and width adapters
│   │   └── dwc_paa.sv            # DWC application-adapter shim (structural stub)
│   └── if/                       # SystemVerilog interface contracts
│       ├── pcie_req_if.sv
│       ├── ats_pri_if.sv
│       ├── axi4_if.sv
│       ├── axi4s_if.sv
│       └── csr_apb_if.sv
└── sim/
    ├── dma.f                     # Interface/package filelist for lint
    ├── lint_top.sv               # Top module elaborating all interfaces
    ├── axi_ram.sv                # Behavioral parameterized AXI4-MM slave RAM
    ├── tb_csr.sv                 # APB register-file checks
    ├── tb_m2.sv                  # Register mode, segmentation, full duplex (7 tests)
    ├── tb_m3.sv                  # Linked list, cyclic rings, reorder, QoS (7 tests)
    ├── tb_m4.sv                  # ATS/ATC/PASID/invalidation/permissions (7 tests)
    ├── tb_m5.sv                  # PRI suspend/resume and isolation (7 tests)
    ├── tb_m6.sv                  # Stream, P2P, ECC, parked-burst isolation (9 tests)
    ├── tb_m7.sv                  # Wide straddle, BDP, hit-under-miss (5 tests)
    └── tb_m8.sv                  # Wide device datapath and line rate (7 tests)
```

## Requirements

| Tool | Version | Purpose |
|---|---|---|
| Verilator | ≥ 5.020 (developed with 5.054) | Lint and cycle-accurate simulation |
| C++14 compiler (GCC/Clang) | any recent | Compiles Verilator output |
| GNU Make | any | Build targets |
| sv2v + Yosys | optional | `make synth-csr` register-block synthesis check |

No other simulation framework is required. The RTL is plain SystemVerilog-2012 with
`always_ff`/`always_comb`, packed structs and generate loops; it does not depend on
Verilator-specific constructs.

## Build and Run

```bash
# Lint the full RTL hierarchy (512-bit default)
make lint

# Lint the interface contracts
make lint-if

# Lint the 1024-bit wide build
make lint-1024

# Behavioral APB register-file checks
make sim-csr
```

The directed simulation targets build a Verilator model and run it:

```bash
make sim-m2     # register-mode H2C/C2H, 4 KB segmentation, full duplex
make sim-m3     # linked-list, link elements, cyclic rings, reorder, 8-channel QoS
make sim-m4     # ATS translation, ATC, PASID, invalidation, permissions
make sim-m5     # PRI page-fault suspend/resume, isolation, PRG failure/timeout
make sim-m6     # AXI4-Stream, P2P window, ECC single/double-bit handling
make sim-m7     # 1024-bit build: straddle, BDP credits, hit-under-miss
make sim-m8     # 1024-bit build: 128 B device beats, AXI/stream packing, line rate
```

Each target recompiles into the shared `obj_dir/`, so run them sequentially. A single
compilation without Make looks like this:

```bash
verilator --binary -sv --timing -DDMA_DATA_WIDTH=1024 \
  -Wno-UNUSEDSIGNAL -Wno-UNDRIVEN -Wno-UNUSEDPARAM \
  -Wno-WIDTHEXPAND -Wno-WIDTHTRUNC \
  rtl/dma_pkg.sv rtl/blocks/ecc_secded_pkg.sv rtl/blocks/dma_channel.sv \
  rtl/blocks/chan_arbiter.sv rtl/blocks/ats_pri_subsys.sv rtl/blocks/csr_block.sv \
  rtl/dma_top.sv sim/axi_ram.sv sim/tb_m8.sv \
  --top-module tb_m8 -o tb_m8
./obj_dir/tb_m8
```

Omit `-DDMA_DATA_WIDTH=1024` for the 512-bit build. `make clean` removes `obj_dir/`,
`build/` and `*.vvp`.

`make synth-csr` converts `csr_block.sv` with sv2v and runs a Yosys generic synthesis to
prove the register block is synthesizable. Full-top synthesis is not part of the Makefile;
`make lint` runs Verilator in synthesis-oriented `-Wall` mode.

## Verification

Every directed testbench is self-checking and prints a final `ALL TESTS PASSED` or
`FAILED: N error(s)` summary (`[FAIL]` lines name the checks). The Make targets do not gate on
the process exit status, so read the summary. Coverage by suite:

| Target | Build | Tests | Focus |
|---|---|---|---|
| `sim-csr` | 512 | directed | Register reset values, read/write, W1C, channel decode |
| `sim-m2` | 512 | 7 | CSR sanity, single/multi-beat H2C and C2H, 4 KB split, full duplex |
| `sim-m3` | 512 | 7 | Contiguous and linked lists, cyclic ring, RCB-split out-of-order reassembly, 8 channels, WRR weights |
| `sim-m4` | 512 | 7 | ATS disabled passthrough, miss/fill, hit streaming, translated writes with PASID, PASID isolation, invalidation, permission abort |
| `sim-m5` | 512 | 7 | PRI fallback, suspend/resume, sibling isolation, concurrent contexts, PRG failure, timeout, status counters |
| `sim-m6` | 512 | 9 | C2H parked mid-burst, stream out/in, backpressure, framing violation, P2P bypass, ECC correction/double-bit aborts |
| `sim-m7` | 1024 | 5 | Wide RX straddle, wide TX beats, BDP credit stall, hit-under-miss, link-window throughput |
| `sim-m8` | 1024 | 7 | Wide RX/TX packing, BDP, hit-under-miss, 128 B stream beats, end-to-end rate |

Measured throughput in the 1024-bit build at the 500 MHz model (`tb_m8`):

- Link window (completion beats accepted): 8 KB in 64 core cycles = **64 GB/s**.
- Doorbell → done IRQ for an 8 KB ATC-hit H2C transfer: 142 core cycles =
  **28.8 GB/s**, 91.6 % of the 31.5 GB/s Gen4 x16 payload rate.
- Stream out: 4 beats of 128 B per 512 B segment with full `tkeep` and one `tlast`.

## Known Limitations

- **Device clock bridging**: `axi_clk`/`axi_rst_n` are top-level ports, but the device-side
  AXI4-MM and stream logic currently runs in the `core_clk` domain; no asynchronous FIFO is
  instantiated between the two. Treat the AXI ports as `core_clk`-synchronous until a bridge
  is added.
- **DWC adapter**: `rtl/blocks/dwc_paa.sv` is a structural stub and is not instantiated in
  `dma_top`. Integration with a DWC PCIe controller happens through the
  `pcie_req_bus_t`/`pcie_cpl_bus_t` contract; the TLP framing, credit and MSI-X logic in that
  block are not implemented.
- **Register reconciliation**: offsets and bit positions follow the HDMA model used by the
  Linux driver, but several fields are still marked `⚑RECONCILE`. Lock them against the
  target databook and driver headers before tape-out.
- **Unconsumed registers**: `RD_ENGINE_EN`, `WR_ENGINE_EN`, `PREFETCH`, `HANDSHAKE`,
  `CYCLE_SYNC` and `INT_SETUP` are read/write storage, and `SOFT_RESET` emits a one-cycle
  pulse; none is consumed by the movers yet. IRQs are driven by the done/abort pending bits,
  and the watermark event source is tied low (`stat.watermark_irq = 0`), so the watermark
  pending bit never sets.
- **Synthesis**: only the register block has an automated synthesis check. The full core is
  lint-clean in Verilator but has not been synthesized in this repository.
- **Simulation model**: `sim/axi_ram.sv` is a behavioral AXI4-MM slave for testbenches, not
  a synthesizable memory subsystem.

## Documentation

- `docs/dma_architecture_spec.md` — requirements, datapath sizing and design decisions.
- `docs/m1_register_map.md` — full BAR0 map and reconciliation checklist.
- `docs/m1_descriptor_abi.md` — descriptor format and driver mapping.
- `docs/m1_paa_contract.md` — host PCIe application-adapter signal contract.
- `docs/m1_ats_pri_microspec.md` — ATS, ATC and PRI state machines.
- `docs/design/specs/`, `docs/design/plans/` — dated design specifications and
  implementation plans for individual features.

## License

MIT License — see [`LICENSE`](LICENSE). Copyright (c) 2026 inexus.

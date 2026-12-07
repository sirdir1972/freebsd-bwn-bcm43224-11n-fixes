# FreeBSD bwn: BCM43224 802.11n / 5 GHz fixes

Patches for the FreeBSD `bwn(4)` driver (Broadcom BCM43xx, with the GPL N-PHY
code, `BWN_GPL_PHY`) that make a **BCM43224** (N-PHY rev 6, radio 2056,
D11 core rev 23) usable with 802.11n on 2.4 GHz and **5 GHz**.

Tested on a MacBook Air (2011) with FreeBSD **15.1-RELEASE** and the
`bwn-firmware-kmod` firmware (ucode 666). Other N-PHY cards
(BCM4322x/4313/43225/43227 …) may benefit as well, but are untested.

If your BCM43224 connects but only gets 1–3 Mbit/s, keeps resetting
("HW reset: PHY TX errors"), panics in `bwn_tx_isfull`, or doesn't do 5 GHz,
this is for you.

## Results

TCP throughput, iperf3, one stream, same laptop and AP:

| | stock bwn (`-ht`) | patched |
|---|---|---|
| 5 GHz (ch 40, HT20) download | not usable (stuck at 6 Mbit/s rate) | **26–32 Mbit/s** |
| 5 GHz upload | ~2 Mbit/s | **13–14 Mbit/s** |
| 2.4 GHz download | 2–3 Mbit/s | 11–13 Mbit/s |

The 5 GHz channel in these tests was busy with other clients. On a
quiet channel the numbers should be higher.

## What was wrong (and fixed)

All of these are bugs in the FreeBSD driver. The Linux `brcmsmac` driver was
used as the reference.

1. **Block-ACK template had no transmitter address** (RX A-MPDU broken).
   The microcode answers received A-MPDUs with a Block-ACK built from a
   template in template RAM (offset 0x38). bwn never wrote its own MAC address
   into it (brcmsmac: `brcms_c_ampdu_macaddr_upd`). APs ignored every BA and
   retransmitted each MPDU many times. Fix in `bwn_mac_write_bssid()`.
   Effect: 5 GHz download ~6 → 13–20 Mbit/s.
2. **Slot time never set on N-PHY.** `bwn_set_slot_time()` only handled
   G-PHY. On 5 GHz the IFS slot register stayed at 20 µs (long slot)
   instead of 9 µs. Now set from `bwn_set_channel()` (5 GHz always 9 µs).
   Effect: 5 GHz upload and download roughly doubled.
3. **Rate control.** With AMRR the station stayed at MCS0/6 Mbit/s, because
   there is a 15–25 % retry floor at every rate on a busy channel. Added a
   simple throughput-based rate control (`hw.bwn.rc`, default on). Per-rate
   statistics: `sysctl dev.bwn.0.rc`.
4. **Two RX streams.** The card has two RX chains. Advertising 2 spatial
   streams (`hw.bwn.rxstreams=2`) lets the AP send MCS8–15 (+10–35 %).
5. **Kernel panic** in `bwn_tx_isfull()` / `bwn_dma_select()` when an mbuf
   carried an invalid access category (NULL ring). It is now clamped to BE and
   counted (`dev.bwn.0.tx_bad_ac`).
6. **CCK rates on 5 GHz** are now refused (`dev.bwn.0.tx_cck_on_5g`).
7. **N-PHY (GPL part, `if_bwn_phy_n_core.c`)**:
   - PHY table 30 selection matches brcmsmac (GPLL_WAR / GPLL_WAR2).
   - RX IQ calibration ported for rev 6 / radio 2056 (`hw.bwn.nphy_rxiqcal`,
     default on).
   - Hardware TX power control is **off** by default
     (`hw.bwn.nphy_txpwrctrl=0`). With it on, throughput collapsed after
     about 100 s.
   - Diagnostic printouts at attach (board flags, PA type, TX power control).

## Work in progress: TX A-MPDU (off by default)

`hw.bwn.ampdutx=1` enables experimental transmit aggregation. It is ported
from brcmsmac `ampdu.c` and uses the same design as the (unmerged) b43 patches
in OpenWrt PR #25922. Status:

- The ADDBA session works. Aggregates are built (FIRST/MIDDLE/LAST in the TX
  header, A-MPDU PLCP, software sequence numbers). The Block-ACK bitmap is
  parsed from the second TX status word. There are software retries and BAR.
- `hw.bwn.fifofix=1` (needed with ampdutx): the firmware's init values give
  the BE TX FIFO only 3.5 KB, so every aggregate underflowed. This ports
  brcmsmac's FIFO resize for core rev 17/20/22/23.
- MCS fallback rate must be an HT rate for aggregates (fixed).
- **Still not useful:** most aggregates get no Block-ACK from the AP, and
  upload does not improve. Possibly a limitation of firmware 666 (the
  OpenWrt PR reports the same with 666 and fewer missing BAs with 784).

Help welcome.

## Build and install

Requirements: FreeBSD 15.1 source in `/usr/src`, and
`pkg install bwn-firmware-kmod`.

```sh
cd src
make SRCTOP=/usr/src
sudo install -m 555 if_bwn.ko /boot/modules/if_bwn.ko
```

`/boot/loader.conf`:

```
if_bwn_load="YES"
if_bwn_name="/boot/modules/if_bwn.ko"
bwn_v4_n_ucode_load="YES"
```

`/etc/rc.conf`:

```
wlans_bwn0="wlan0"
create_args_wlan0="country DE"     # your country, needed for 5 GHz channels
ifconfig_wlan0="WPA DHCP ht ampdurx"
```

Alternatively, apply the patches in `patches/` to `/usr/src` (paths are
relative to the source root: `cd /usr/src && patch -p1 < …`).

To reload the module without rebooting (e.g. after changing a tunable with
`kenv`), see `tools/reload.sh`. Note that `kldload if_bwn` without a path
loads the stock module from `/boot/kernel`, which has no N-PHY support.

### 5 GHz gotcha

If wlan0's media is fixed to an 11g mode (e.g. `media OFDM/36Mbps mode 11g`),
5 GHz networks are never joined. Use:

```sh
ifconfig wlan0 media autoselect mode auto
```

## Tunables (loader `hw.bwn.*`)

| tunable | default | |
|---|---|---|
| `rc` | 1 | driver rate control instead of AMRR |
| `slotfix` | 1 | set slot time on N-PHY |
| `rxstreams` | 2 | advertised RX spatial streams |
| `nphy_txpwrctrl` | 0 | hardware TX power control |
| `nphy_rxiqcal` | 1 | RX IQ calibration (rev 6 / 2056) |
| `nphy_rxchain` | 3 | RX core mask (experiment) |
| `cwfix` | 0 | write 2^n−1 CW values (tested worse with ucode 666) |
| `ampdutx` | 0 | experimental TX A-MPDU |
| `fifofix` | 0 | brcmsmac TX FIFO sizes (needed for `ampdutx`) |
| `rxfer` | 0 | pass bad-FCS frames to count per-rate frame error rate |

Debug sysctls: `dev.bwn.0.ifs` (IFS/slot), `dev.bwn.0.macstat` (raw ucode
MAC statistics, same layout as brcmsmac `struct macstat`), `dev.bwn.0.txfifo`,
`dev.bwn.0.rc`, `dev.bwn.0.tx_ampdu_*`.
`tools/w80211stats.c` dumps the net80211 statistics.

## License

- `if_bwn.c`, `dev/bwn/*`: BSD-2-Clause, as in FreeBSD.
- `if_bwn_phy_n_core.c` and the other `sys/gnu/dev/bwn/phy_n` files:
  GPL-2.0, as in FreeBSD (derived from Linux b43). Building with them
  (`BWN_GPL_PHY`) produces a GPL-encumbered module.

Each file keeps its original license header.

## Credits

Based on the FreeBSD bwn driver and its N-PHY port. Linux brcmsmac and b43
were used as reference. The analysis and patches were done with the help of
AI coding assistants (Claude, Codex).

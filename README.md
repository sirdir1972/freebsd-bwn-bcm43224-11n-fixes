# FreeBSD bwn: BCM43224 802.11n / 5 GHz fixes

Patches for the FreeBSD `bwn(4)` driver (Broadcom BCM43xx, with the GPL N-PHY
code, `BWN_GPL_PHY`) that make a **BCM43224** (N-PHY rev 6, radio 2056,
D11 core rev 23) usable with 802.11n on 2.4 GHz and **5 GHz**.

Tested on a MacBook Air (11", mid 2011, MacBookAir4,1) with FreeBSD
**15.1-RELEASE**: BCM43224 rev 23, SPROM rev 8, N-PHY (analog 8, type 4)
rev 6, radio 2056 rev 11. Firmware: the `bwn-firmware-kmod` ucode 666 for
the measurements before 7 Dec 2026; since then the laptop runs ucode 784
(broadcom-wl-6.30.163.46, cut with b43-fwcutter, see Known limitations),
so the later items (TX FIFO fixes, review fixes) were tested with 784. Unless noted, throughput numbers are
single-stream iperf3 runs of 10–60 s against a Linux host behind the same
AP, on the channel and width given. Other N-PHY cards
(BCM4322x/4313/43225/43227 …) may benefit as well, but are untested.

If your BCM43224 connects but only gets 1–3 Mbit/s, keeps resetting
("HW reset: PHY TX errors"), panics in `bwn_tx_isfull`, or doesn't do 5 GHz,
this is for you.

## Results

TCP throughput, iperf3, one stream, same laptop and AP:

| | stock bwn (`-ht`) | patched |
|---|---|---|
| 5 GHz (ch 40, HT40, 2x2) download | not usable (stuck at 6 Mbit/s rate) | **35–46 Mbit/s** |
| 5 GHz (ch 40, HT40, 2x2) upload | ~2 Mbit/s | **54–68 Mbit/s** |
| 5 GHz (ch 40, HT20) download / upload | – | 29 / 38 Mbit/s |
| 2.4 GHz (ch 11, HT20) download / upload | 2–3 / ~3 Mbit/s | 14–19 / 10–14 Mbit/s; **16–22 / 11–17** with the antenna fix (17) |
| 5 GHz (ch 128, HT40, second AP) download / upload | – | **62–90 / 71–84 Mbit/s**; upload **88–94** with the TX power search (16) |

The 5 GHz channel in these tests was busy with other clients. On a
quiet channel the numbers should be higher.

Later measurement (ch 40, HT40, same AP, 13 Dec 2026, 10 s runs): download
~70–83 Mbit/s already before item 19 (the channel was quieter than in the
table above), upload ~51 → **~78 Mbit/s** with the TX FIFO preload (19).

Second card (Dec 2026): a different BCM43224 (same model, other board
revision) was tested against the original one with the same scripts. It
was not better (5 GHz ~55–79 up / ~44–68 down, original ~68–75 / ~63–73);
the original card is not defective.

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
     about 100 s. Cause found later: a broken TSSI power table (27). With
     that fixed it stays stable, but is not faster than the fixed gain.
   - Diagnostic printouts at attach (board flags, PA type, TX power control).

8. **40 MHz channels (HT40).** The microcode only transmits on a 40 MHz
   channel if every frame has `TXC_BW_40` in MacTxControlLow (brcmsmac does
   this). Without it nothing was sent (association timed out). Also added
   40 MHz MCS transmit (HT-SIG CBW, L-SIG length, PHY control) and short
   guard interval for RX and TX (`hw.bwn.ht40`, `ht40tx`, `sgi`, `sgitx`).
   Note: FreeBSD's `regdomain.xml` has no HT40 bands for ETSI2 (e.g.
   `country ES`); with `country BE`/`DE` (ETSI) HT40 is available.
9. **TX A-MPDU (transmit aggregation)**, ported from brcmsmac `ampdu.c`
   (same design as the unmerged b43 patches in OpenWrt PR #25922).
   Upload on HT40 ~18 → ~46 Mbit/s. Bugs that had to be fixed on the way:
   - the firmware's init values give the BE TX FIFO only 3.5 KB → underflow;
     brcmsmac's FIFO resize for core rev 17–23 is now applied automatically;
   - the fallback rate must be an HT rate, else no Block-ACK at all;
   - the first subframe's fallback PLCP must carry the MPDU length, not the
     A-MPDU length (the microcode reads the MPDU length from there);
   - frames before the BA start sequence must be retried, not counted as
     acked;
   - TX-complete interrupts got lost (interrupt filter overwrote the reason
     word) → the TX status FIFO is now drained on every interrupt task;
   - after a hardware reset, frames still in the TX ring are completed as
     failed (otherwise TX could stall forever).
10. **Two TX spatial streams** (MCS8–15, SDM over both cores,
    `hw.bwn.txstreams=2`). 5 GHz HT40 upload ~40 → ~70 Mbit/s.
11. **kldunload panic** (`bwn_dma_ringfree` from `bwn_detach` with node
    references of an already freed vap) fixed.
12. **RSSI / signal reporting.** net80211 expects the SNR in 0.5 dB units;
    bwn passed dB, so every signal was shown (and used for roaming
    decisions) at half its real SNR, e.g. −76 instead of −55 dBm
    (`hw.bwn.rssi2x`, default on). Radiotap gets absolute dBm.
13. **Channel-dependent N-PHY settings as in brcmsmac** (`hw.bwn.chanfix`,
    bitmask, default 7; inherited from b43):
    - spur avoidance (PLL / TSF clock fraction) must use the *centre*
      channel for HT40 and is needed on all chips except 4716 (bwn used the
      control channel and only enabled it for 4716) — bit 1;
    - `crsminu` gain-control value for 5 GHz 40 MHz was swapped with the
      20 MHz one, and the static table was modified in place (sticky) —
      bit 2;
    - `BSELU20` (upper 20 MHz sideband select) was inverted — bit 4.
    No throughput change measured on the test channel.
14. **N-PHY TX IQ/LO calibration bugs** (inherited from b43, where this
    path is dead code): busy-wait condition inverted, best coefficients
    copied the wrong way, TX radio registers saved without core prefix and
    never restored. Root cause of the noisy result (found Dec 2026):
    `txcal_bbmult` was never set, so every step of the calibration tone
    ladder had amplitude 0 and the calibration measured noise. It is now
    read from N-PHY table 15 entry 87 like brcmsmac does. Levels of
    `hw.bwn.nphy_txcal_fixes` (default **0**, read at calibration time, so
    `kenv` works without a reload):
    1 = the three bugs above; 2 = plus the baseband multiplier (the
    coefficients are now repeatable); 3 = plus a port of brcmsmac's
    pre-calibration TX gain setting (`cal_txgainctrl`, 12 dBm on 2.4 GHz,
    14 dBm on 5 GHz for PHY rev 6 with internal PA), which needs the TSSI
    fixes in item 27. Trigger a calibration with `dev.bwn.0.percal_now=1`;
    `hw.bwn.txcal_debug=1` logs the result. Measured on two cards, 3
    alternating rounds each: no throughput difference between levels 2 and
    3, and none against no calibration, so the default stays 0. Periodic
    recalibration (`hw.bwn.percal`) stays off as well.
15. **20/40 MHz switch without a full core re-init.** Changing the PHY
    bandwidth (e.g. at the start and end of every scan while on an HT40
    channel) reloaded the microcode and re-initialised the whole core
    (~150 ms each). Now it is done like brcmsmac `brcms_b_bw_set()`: PHY
    reset with the new PHY clock, PHY init, microcode/DMA/keys untouched
    (`hw.bwn.fastbw`, default on; counters `hw.bwn.fastbw_cnt`/`fullbw_cnt`).
    Channel switching time of a scan 680 → 355 ms.
16. **TX power too high for 64-QAM; core 1 much worse than core 0.**
    With hardware TX power control off (it does not work, see limitations),
    N-PHY rev 3–6 transmits at a hard-coded gain index of 40 on both cores
    (as b43 does; not from the SPROM). That drives the PA into compression:
    close to the AP every 64-QAM rate (MCS5–7, MCS13–15) failed. A per-core
    sweep (`dev.bwn.0.txpi=N/M`, fixed MCS via `hw.bwn.rc_fix`) showed the
    problem is mostly **core 1**: its best index is ~25 steps higher (very
    roughly 10 dB less power) than core 0's. At 40/40 MCS7 gets 0–2 % of
    the MPDUs through and MCS13 0 %; at 40/70 MCS7 gets 92–94 % and MCS13
    ~80 %. Core 1's antenna receives 4 dB *stronger* than core 0's, so this
    is not path loss.
    Fix: a TX power search in the rate control (`hw.bwn.pwsearch`, default
    on). It works on a 3×4 grid of offsets: 0/10/20 steps on both cores, plus
    0–30 steps extra on core 1. It keeps rate statistics per level and probes
    neighbouring levels while traffic flows. On 5 GHz it starts at core 1 +30
    (`hw.bwn.pwc1start`), because MCS12 already succeeds at ~98 % on every
    level and so the throughput metric hardly separates them. Upload on
    ch 128: ~76 → 88–94 Mbit/s.
17. **Antenna 0 switched to Bluetooth on 2.4 GHz.** On this board, antenna 0
    is shared with the Bluetooth module (board flags `BT_SHARE_ANT0`,
    `FEM_BT`, `BTC3WIRE`). The switch is driven by **GPIO 7**. The ucode sets
    bit 7 in `psm_gpio_out` (0x49C), but bwn (like b43) only enabled GPIO 0–3
    in `psm_gpio_oe` (0x49E). So GPIO 7 never went high, the switch stayed on
    the Bluetooth side, and core 0 received **~16 dB weaker** on 2.4 GHz only
    (-77 vs -61 dBm; on 5 GHz both cores were equal). With one usable antenna
    there is no RX diversity, and 16/64-QAM fails. That was the "2.4 GHz RX
    cliff at MCS4+" (5 GHz with only core 1 enabled showed the same frame
    error pattern). GPIO 4 is the Bluetooth chip's activity line (an input).
    Fix: on `BT_SHARE_ANT0` boards GPIO 7 is handed to the ucode
    (`hw.bwn.btshare_gpio`, default 1). Core 0 then gets -60 dBm, and the AP
    uses MCS12/13 with ~8 % frame errors instead of 90–100 %. 5 GHz is
    unchanged. Bluetooth itself was not tested with a paired device yet.
    brcmsmac does not handle this either.
18. **"HW reset: PHY TX errors" every few minutes under load.** The PHY TX
    error interrupt is a TX FIFO underflow: the counter matches the ucode's
    `txfunfl` statistics 1:1 (`dev.bwn.0.macstat`). bwn (like b43) restarts
    the whole MAC after 1000 errors; the counter is reset every 15 s, so a
    restart means more than ~67 underflows per second. That is what TX
    aggregation caused (below). Fixes:
    - `hw.bwn.txerr_window` (10 s) was meant to restart only on a burst.
      *Correction (22 Dec):* this assumed the count never resets; with the
      existing 15 s reset it changes practically nothing. It is not part of
      the upstream submission. The two fixes below (and the FIFO preload in
      19) are what removed the resets.
    - During downloads the TX side sends aggregates of tiny TCP ACKs. At
      high MCS each MPDU takes only a few µs on air, and its DMA transfer
      doesn't keep up: ~60–90 underflows/s. A-MPDUs of small MPDUs (average
      < 400 bytes) are now limited to 4 (`hw.bwn.ampdu_maxsmall`); this is the
      same idea as brcmsmac's per-MCS `mcs2ampdu_table`. Result: 0 underflows
      during download, download equal or slightly faster.
    - Short GI at MCS14/15 causes underflows too (and those rates fail
      anyway). Short GI is now used up to MCS13 only (`hw.bwn.sgimax`).
    10-minute soak test: ~2200 → ~50 PHY TX errors per minute, 0 resets.

19. **TX FIFO preload for A-MPDUs.** The remaining PHY TX errors (~850 per
    10 s during upload) were TX FIFO underflows *inside* large aggregates:
    the ucode starts sending before enough of the aggregate is in the FIFO.
    brcmsmac tells it how many bytes to preload (`PreloadSize` in the TX
    header of the first subframe); bwn left that field 0. Now set from
    `hw.bwn.ampdu_preload` (default 16000 bytes; 14000 is the smallest value
    without errors here, 12000 still gives ~34 per 10 s). Upload on 5 GHz
    HT40 ~51 → ~78 Mbit/s, PHY TX errors 0. `ampdu_hold=0` was also tried
    and makes download much slower (~45 Mbit/s): the hold is needed.

20. **Partial A-MPDU after a DMA error.** If one subframe failed in
    `bwn_dma_tx_start()` (DMA mapping failure), the subframes queued so far
    were handed to the hardware without the LAST mark. The first subframe
    already carries the length and count of the whole aggregate, and the TX
    status handler walks the ring until the LAST mark, so it could take
    frames of the next aggregate. Such an aggregate is now taken back
    completely and its frames completed as failed
    (`dev.bwn.0.tx_ampdu_unwind`). Found in a code review; tested with
    temporary fault injection at the first, middle and last subframe.

21. **Queued TX frames left in the ring on interface down / unload.** The
    ring was only drained when it was set up again after a HW reset. After
    `ifconfig down` or before `kldunload` the frames stayed until detach,
    when their nodes (and the vap) may already be freed (upstream part 1,
    patch 3). They are now completed right after the TX engine stops.
    Tested by unloading the module during an iperf3 upload, three times.
22. **RX frames longer than the buffer.** The length check used 2350 bytes
    (`IEEE80211_MAX_LEN` + frame offset), but the RX buffers are 2048-byte
    clusters (2024 bytes programmed into the descriptor). A frame in between
    passed the check, was handed up with `m_len` past the end of the cluster,
    and the slot with its tail was parsed as a frame of its own. The drop path
    for longer frames also skipped one ring slot. Reported by FreeBSD's
    post-commit LLM review; the same fix was sent upstream. Tested with 1024-byte
    test buffers (82 split frames dropped cleanly, small frames unaffected).
23. **Review fixes (TX power state and sysctl).** The runtime TX gain index
    overrides and the power search offsets were module globals, shared by all
    cards; they are now per radio (`struct bwn_phy_n`, kept across core
    re-inits). The power search stores a level as applied only after it was
    programmed: a failed apply is retried and its samples are not counted,
    and `hw.bwn.pwstep` is limited so the highest level stays within the
    0–64 range. `dev.bwn.0.txpi` re-checks the MAC after re-taking the lock
    and rejects malformed input (`/5`, `5x`).
    On detach the BAR, power search, HW reset and TX power tasks are now
    drained before the DMA rings and the PHY state are freed (the power
    search task used the N-PHY state that `bwn_phy_detach()` frees), and the
    BAR and power search tasks are not queued again once the device is going
    away. Tested by unloading the module five times during an iperf3 upload.
24. **Follow-up review fixes.** `bwn_raw_xmit()` freed a frame that
    `bwn_tx_isfull()` had already put back on the send queue (a full ring
    while sending a BAR or management frame left a freed mbuf queued; also
    in stock FreeBSD). Frames held back on the software queue and queued
    BARs are now dropped (node references freed) on stop and on vap
    delete. On RX, when no new buffer can be allocated, the continuation
    slots of a split frame are skipped as well. Builds without
    `BWN_GPL_PHY` (the N-PHY knobs then report `EOPNOTSUPP`). Power search:
    offsets that are only stored (core not initialized) or have no effect
    (HW power control, PHY rev < 3) are not counted as applied, the gain
    table is checked before any core is programmed, samples from intervals
    with a pending or failed change are dropped, and `dev.bwn.0.rc` shows
    requested and applied offsets, pending and failures. Failed A-MPDU
    subframes are counted once. Tested: five unloads during iperf3.
25. **Bluetooth coexistence (debug).** `dev.bwn.0.btcoex` shows the board
    flags and whether the firmware's coexistence flag is set, and switches it
    at run time (0 off, 1 on, 2 alternate GPIO). On this MacBook Air the
    SPROM has BTCOEX; the driver sets the flag on 2.4 GHz only (as b43).
    With an A2DP link to a speaker open on 2.4 GHz (audio stream running,
    but the player had stopped, so possibly silence), the iperf3 download
    measured 14.3 Mbit/s with the flag and about 1 Mbit/s without it
    (45 s each). With music playing and the flag on, Bluetooth audio on
    2.4 GHz was unusable; on 5 GHz it was fine. Use 5 GHz for WLAN when
    using Bluetooth audio.
26. **Failed core init (band switch, HW reset).** After a failed
    `bwn_core_init()` the driver set `sc_curmac` to NULL, but stop, init,
    detach and the RF switch callout still use it (NULL dereference).
    `sc_curmac` now stays set, the device is marked not running, the
    callouts that read registers are stopped, and `bwn_set_channel()` /
    `bwn_newstate()` do not touch the registers while the core is in reset:
    a register access then hangs the whole machine (seen while testing:
    hard freeze, no panic). `ifconfig wlan0 down up` brings it back.
    The software send queue is now flushed like `ieee80211_drain_ifq()`
    (no TX callbacks under the driver lock; with them, `ifconfig down`
    could deadlock). Test knob: `hw.bwn.fail_init=N` lets the next N core
    inits fail. Tested: failed init on a 5 → 2.4 GHz switch, then
    down/up; failed init, then unload/reload; down/up three times during
    iperf3.
27. **TSSI power table was constant (two porting bugs).** The table that
    converts the TSSI reading into output power (N-PHY tables 26/27,
    entries 0–63) was -8 everywhere:
    - `bwn_nphy_get_core_power_info()` read only the idle TSSI targets for
      SPROM revisions 4–10. The per-core PA coefficients
      (`pa{2g,5gl,5g,5gh}w{0,1,2}a<core>`) and the 5 GHz maximum power
      (`maxp5g{l,,h}a<core>`) stayed 0. Now read like b43/ssb does.
    - `bwn_nphy_tx_power_ctl_setup()` computes each entry as
      `max(pwr, -8)`. FreeBSD's `max()` is unsigned, unlike the Linux macro
      b43 was written for, so -8 always won. Now `imax()`; the same misuse
      of `min()` with signed RSSI values in the rev 2 RSSI calibration is
      now `imin()`.

    With both, the table goes from ~19.5 dBm down to 0 dBm, the TX gain
    calibration (14, level 3) converges, and hardware TX power control no
    longer drives the PA into saturation. These two are upstream
    candidates: `tools/nphy-pwrctl/` (against -head, not sent yet).
28. **PAPD (PA predistortion) port, experimental, off.** brcmsmac runs a
    PAPD calibration for internal-PA chips after the TX IQ/LO
    calibration; b43/bwn never had it. The PHY rev 3–6 part is ported
    (`hw.bwn.nphy_papd`: 0 = untouched, default; 1 = calibrate on the next
    `percal_now`; 2 = switch the predistorter off). It runs without
    timeouts but makes 64-QAM clearly worse (MCS13–15 success drops from
    ~70–85 % to ~10–25 %), so it is not used. Side note: the chip comes up
    with the predistorter bit set (`0x297`/`0x29b` = `0x0005`) and
    uncalibrated tables; switching it off made no clear difference.

## Roaming between access points (wpa_supplicant)

With two APs of the same network, switching AP failed every time: after a
10 s authentication timeout wpa_supplicant gave up. This is not a bwn bug:
when net80211 joins a new BSS while associated (RUN state) it behaves as if
it had been deauthenticated (RUN → AUTH) and only sends the authentication
request if the vap's roaming mode is `AUTO`. wpa_supplicant always sets
`MANUAL`, so no AUTH frame was ever sent. In addition net80211 reports
leaving the old BSS after the new join was requested, which made
wpa_supplicant abort the roam.

`tools/wpa_supplicant/driver_bsd-roaming.patch` (against
`/usr/src/contrib/wpa`) works around both in wpa_supplicant's BSD driver:
roaming is switched to `AUTO` only for the join and back to `MANUAL` once
the old BSS is left (plus 100 ms, see below), and that one leave
notification is ignored. The
notification carries no address, so only the first one after the roam
request, before the new association and within 2 s, is ignored; a
disconnect after the new association is always reported.
It also adds a scan timeout (15 s): net80211 does not send the scan-complete
event for a scan that was interrupted by traffic, and wpa_supplicant then
refused every further scan with `FAIL-BUSY` (so no more roaming).
With it a roam takes about 1 s (driven by the test script), and an automatic
roam after a scan completed in about 25 ms.

The switch back to `MANUAL` used to happen as soon as the link went down. But
net80211 changes its state before the new-state handler reads the roaming
mode, so the switch often came too early and still no AUTH frame went out
(in a radiotap capture of a failed roam there was no AUTH to the target). The
patch now waits another 100 ms. Tested on 16.0-CURRENT with the unpatched
kernel: 4 of 6 roams with 90 s pauses; the capture of one of the two
failures shows the next problem, which userland cannot work around.

A second net80211 problem: one of our APs sends its association response with
sequence number 0 right after an authentication response with 1485. When the
first copy is lost, net80211's duplicate filter drops the retransmit (Retry set,
"lower" sequence number), and the association times out although the AP
accepted it (`wlanstat`: "rx discard 'cuz dup").

### Proposed net80211 fixes (`tools/net80211/`)

Three patches against FreeBSD main (16.0-CURRENT), proposed upstream, not
committed in FreeBSD yet:

- `0001` sends the AUTH/REASSOC request for a join that the application
  requested while in RUN with `MANUAL` roaming. This is the actual fix for the
  first problem; with it the `AUTO` switch in the wpa patch is not needed.
- `0002` (RFC) accepts a retransmitted (re)association response with a lower
  sequence number while associating. Open question for upstream: management
  and non-QoS data share the duplicate history.
- `0003` (RFC) does not report a disassociation for such a join (only the link
  goes down), so an *unmodified* wpa_supplicant no longer aborts the roam.
  Open question: on a failed join userland then only notices via its own
  timeout.

Tested on 16.0-CURRENT (main-n292976-50c93d387503 plus the patches, one kernel
per boot), directed roams 5 GHz → 2.4 GHz with the base wpa_supplicant 2.12,
counting only attempts where the join request reached the kernel: all three
patches 6/6 in each of four boots (earlier revisions of 0002 in the first
three, the current one in the last), 0001+0002 only 3/6 (the disassociation
race). None of these roams needed the 0002 exception; that case was checked in
an isolated test.
Unpatched kernel with a wpa_supplicant without the `AUTO` switch: 0/8, no AUTH
in the capture. Build: apply to `/usr/src`, then `make buildkernel
installkernel` as usual.

`tools/wpa_supplicant/driver_bsd-mediaopt.patch` (apply after the roaming
patch) fixes the band getting stuck: while associated, net80211 reports the
active media as the current one (`ieee80211_media_status()`:
`ifm_current = ifm_active`, e.g. `MCS mode 11ng`), and wpa_supplicant's
`bsd_set_mediaopt()` writes that word back on every association. The PHY mode
of the current band then becomes the desired mode and net80211 scans only that
band: once on 2.4 GHz the station never went back to 5 GHz, once on 5 GHz it
never fell back to 2.4 GHz. The patch skips the write when the operation mode
does not change. Tested: desired mode stays `auto` across reassociations, and
the station moved 5 → 2.4 → 5 GHz by itself. Build:

```sh
cd /usr/src && patch -p1 < .../tools/wpa_supplicant/driver_bsd-roaming.patch
patch -p1 < .../tools/wpa_supplicant/driver_bsd-mediaopt.patch
cd usr.sbin/wpa && make && sudo install -m 555 \
  /usr/obj/usr/src/amd64.amd64/usr.sbin/wpa/wpa_supplicant/wpa_supplicant \
  /usr/local/sbin/wpa_supplicant
sudo sysrc wpa_supplicant_program=/usr/local/sbin/wpa_supplicant
```

Installing to `/usr/local/sbin` keeps the patched binary when
`freebsd-update` or a pkgbase upgrade (`FreeBSD-wpa`) replaces
`/usr/sbin/wpa_supplicant`.

FreeBSD's wpa_supplicant is built without `bgscan`, so it never scans while
connected and never looks for a better AP. `tools/roam/bwn_roamd` (with
the rc.d script `bwn_roamd.rc`) triggers a scan every 60 s, or every 20 s
when the signal is below −67 dBm; wpa_supplicant then moves to a better AP
on its own. net80211 answers scan requests from its cache for 60 s after a
scan, so shorten that: `scanvalid 15` in `ifconfig_wlan0`
(e.g. `ifconfig_wlan0="WPA DHCP ht ampdurx scanvalid 15"`).

## Known limitations

- MCS13–15: with the per-core power fix MCS13 reaches ~80 %, which is still
  slower than MCS12 at ~98 %. MCS14 stays at ~10 % and MCS15 at 0 %, at any
  power and with or without short GI. The AP's own rate control also stops at
  MCS12 in the other direction (MCS12: 8880 frames received, MCS13: 22). So
  most likely this is the 2x2 channel at the test spot, not a header bug: the
  HT-SIG, L-SIG length and phyctl values were checked against brcmsmac.
  With short GI, MCS14/15 also cause PHY TX errors (18).
- PHY TX errors (TX FIFO underflows): ~50 per minute remained in the
  10-minute soak test after (18); with the FIFO preload (19) the upload runs
  had 0 (10 s runs). They are harmless either way since (18). TX IQ/LO
  calibration now works (14) but gives no measurable gain.
- ~9 % of aggregates get no Block-ACK (15–25 % before the TX FIFO fixes in
  18). Firmware 784 (broadcom-wl-6.30.163.46, cut with b43-fwcutter) works
  as a drop-in replacement but made no measurable difference.
- RX IQ calibration runs on 2.4 GHz / 20 MHz only; on 5 GHz the RX IQ
  compensation stays 0. A port of brcmsmac's 5 GHz / 40 MHz variant was
  tested (not included): it gives small, repeatable coefficients but no
  measurable change in receive FER or download throughput.
- Bluetooth audio (A2DP to a speaker) with the antenna fix (17): fine
  while WLAN is on 5 GHz; with WLAN on 2.4 GHz the audio was unusable and
  WLAN slowed down a lot, with or without the coexistence flag (25). Keep
  WLAN on 5 GHz when using Bluetooth audio.
- No noise floor measurement on N-PHY (fixed value).
- Hardware TX power control (`hw.bwn.nphy_txpwrctrl=1`): stable since (27),
  but MCS14/15 do worse than with the fixed gain. The per-rate power
  offsets are never filled in (in b43 either), so it aims at ~17 dBm for
  every rate.
- 2.4 GHz under upload: the access point here sometimes disassociates the
  client with reason 34 ("too many frames need to be acknowledged"); the
  client reconnects at once (or roams to the same SSID on 5 GHz, which is
  the expected behaviour). Seen with both cards.
- Many tunables and debug sysctls left in from the analysis; needs cleanup
  before upstreaming.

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

Alternatively, apply the patches in `patches/` to an unmodified
FreeBSD 15.1-RELEASE source tree (made against `releng/15.1` at `3eb35a58c`;
paths are relative to the source root: `cd /usr/src && patch -p1 < …`).
They change six files: `sys/dev/bwn/if_bwn.c`, `if_bwnreg.h`, `if_bwnvar.h`,
`if_bwn_cordic.h` and `sys/gnu/dev/bwn/phy_n/if_bwn_phy_n_core.{c,h}`.
`tools/check-patches.sh <clean source root>` applies them to a copy and
checks that the result is byte for byte the same as `src/` (in `src/` the
headers sit in `dev/bwn/` and `gnu/dev/bwn/phy_n/`, so the build picks them
up before the ones in `/usr/src`).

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
| `ht40` | 1 | advertise / use 40 MHz channels |
| `ht40tx` | 1 | transmit MCS at 40 MHz |
| `sgi` / `sgitx` | 1 / 1 | short guard interval RX caps / TX |
| `txstreams` | 2 | TX spatial streams (MCS8–15) |
| `txcdd` | 0 | single-stream CDD (no gain measured) |
| `ampdutx` | 1 | TX A-MPDU (implies `fifofix`) |
| `ampdu_hold` / `ampdu_retries` | 8 / 16 | A-MPDU batching / software retries |
| `fifofix` | 0 | brcmsmac TX FIFO sizes (automatic with `ampdutx`) |
| `rxfer` | 0 | pass bad-FCS frames to count per-rate frame error rate |
| `rssi2x` | 1 | report SNR in 0.5 dB units as net80211 expects |
| `chanfix` | 7 | brcmsmac channel settings (1 spuravoid, 2 crsminu, 4 BSELU20) |
| `nphy_txcal_fixes` | 0 | TX IQ/LO calibration fixes 1–3 (14); read at calibration time |
| `txcal_debug` | 0 | log calibration results (`txcal:`, `txgainctrl:`, `pwrctl:`, `papd:`) |
| `nphy_papd` | 0 | PAPD calibration (28): 1 = calibrate, 2 = predistorter off |
| `percal` / `percal_int` | 0 / 300 | periodic N-PHY recalibration (experimental) |
| `fastbw` | 1 | 20/40 MHz switch by PHY reset + PHY init (also a sysctl) |
| `pwsearch` / `pwstep` | 1 / 10 | TX power search (16); gain index steps per level (~0.5 dB each) |
| `sgimax` | 13 | highest MCS sent with short GI (18) |
| `ampdu_maxsmall` | 4 | max MPDUs per A-MPDU when they average < 400 bytes (18) |
| `ampdu_preload` | 16000 | bytes the ucode preloads into the TX FIFO before an A-MPDU; 0 = off (19); also a sysctl |
| `txerr_window` | 10 | restart only after 1000 PHY TX errors within this many seconds; 0 = b43 behaviour; practically no effect next to the 15 s reset (18) |
| `btshare_gpio` | 1 | drive GPIO 7 (antenna 0 BT/WLAN switch) on `BT_SHARE_ANT0` boards (17) |
| `pwc1start` | 3 | 5 GHz start level of the extra core-1 offset (× `pwstep`) |
| `rc_fix` | −1 | fixed MCS for tests (−1 = rate control) |
| `verbose` | 0 | print diagnostics (board, SPROM, PLL, calibration, FIFO) on every PHY init; also a sysctl |

Debug sysctls: `dev.bwn.0.ifs` (IFS/slot), `dev.bwn.0.macstat` (raw ucode
MAC statistics, same layout as brcmsmac `struct macstat`), `dev.bwn.0.txfifo`,
`dev.bwn.0.rc`, `dev.bwn.0.tx_ampdu_*`, `dev.bwn.0.txring`,
`dev.bwn.0.phy_txerr`, `dev.bwn.0.tx_ht40`, `dev.bwn.0.rx_fer` (RX frames per
rate, MCS0–15), `dev.bwn.0.txpi` (TX gain index per core; write `N` or
`N/M`, `-1` = default), `hw.bwn.rxfer_me` (count `rx_fer` only for frames
addressed to us), `dev.bwn.0.rxiq` (N-PHY RX IQ compensation, writable), `dev.bwn.0.gpio` / `dev.bwn.0.gpio_oe` (GPIO pins, PSM GPIO
registers; `gpio_oe` is writable), `dev.bwn.0.percal_now` (write 1: run
an N-PHY calibration now).
`tools/w80211stats.c` dumps the net80211 statistics.

## Upstream

Submitted in two stages. Part 1, the pure bug fixes of the existing
driver (9 small patches against main, no new features or tunables), is
FreeBSD PR 301822 (currently v3 of the series: patch 3 also clears the
ring slot when the DMA mapping fails, found in an additional review).
Part 1 has landed in FreeBSD -head (December 2026). Sent separately: the
RX frame length check (22). Prepared, not sent yet: the raw TX fix from
item 24 and the two TSSI fixes from item 27 (`tools/nphy-pwrctl/`).
Part 2, the improvements above, comes next: rebased on -head and
split into small patches for review on reviews.freebsd.org, with the
goal of working 11n on N-PHY before stable/16 is branched.

Many defaults here (TX power search, A-MPDU preload and hold, short GI
limit, antenna GPIO, fast bandwidth switch) were tuned and verified on this
one card only. For upstream they should stay off, or be limited to the
BCM43224 / N-PHY rev 6, until other boards have been tested.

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

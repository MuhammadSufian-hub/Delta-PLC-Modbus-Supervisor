# PLC Ladder Logic — Phase 1 Walkthrough

Source: `Ladder Logic pdf.pdf` (exported from `Filling_Backup.dvp` via WPLSoft).
Cross-referenced against the C++ supervisor in `FillingLine/`.

This is a Delta DVP ladder program written in a mix of **classic ladder + STL (Step Ladder / SFC)**. It runs autonomously: the Pi does not drive the cycle step-by-step — the PLC does. The Pi is meant to push a **start command** and read **status**.

---

## 1. High-level architecture seen in the ladder

```
          Pi (C++ supervisor)
               │   Modbus RTU slave (COM1)
               ▼
        ┌──────────────────┐
        │   Delta DVP PLC  │ ── runs STL state machine S0 → S10..S16 → S0
        │   (master also)  │
        └────┬─────────────┘
             │   Modbus RTU master (COM2)
             ▼
        VFD on conveyor motor (slave 1, register H2001 ← D504)
```

Key roles inside the PLC:
- **STL state machine** in S0..S16 implements the bottle-fill cycle.
- **Modbus master loop** (rungs 32–78) round-robins one MODWR command to a VFD/inverter.
- **A scheduler block** (rungs 495–654) compares the real-time clock to three slots (D460..D482) and fires M201/M202/M203. Looks like a recipe-time/start-time scheduler. Not part of the cycle proper.

---

## 2. Initialisation (rungs 0–32)

```
M1002 (first scan) ──► MOV HA6 → D1036
X1 NC              ──► MOV H88 → D1120
M204               ──► MOV K100 → D1129
                       SET M1120, SET M1138
                       ZRST M0..M99
                       ZRST S1..S99
                       SET M1028
                       SET S0
```

What this does:
- `D1036 = HA6` and `D1120 = H88` are Delta **special registers for COM port format** (baud / parity / stop / RTU-vs-ASCII).
- `D1129 = 100` is the COM2 timeout (ms).
- `M1120, M1138, M1028` are special M-flags that **lock the COM settings** so they survive PLC restarts and put COM2 into RTU master mode.
- `ZRST M0..M99` clears the auxiliary relays (operator buttons, internal flags).
- `ZRST S1..S99` clears all STL states.
- `SET S0` enters the idle state.

So on power-up, the PLC reinitialises comms, clears flags, and lands in S0 (idle).

---

## 3. Modbus master loop — conveyor speed (rungs 32–78)

```
C0 = K0 ──► (M100)              ; M100 = "command index 0 selected"
C0 = K1 ──► RST C0              ; ring-buffer wraps after one slot
M100 (rising) ──► SET M1122     ; arm COM2 send
M100 ──► MODWR K1 H2001 D504    ; write D504 → slave 1 register 0x2001
M1127 ──► RST M1127             ; clear "send complete"
M1129 ──► RST M1129             ; clear "timeout"
M1140 ──► RST M1140             ; clear "receive error"
M1141 ──► RST M1141             ; clear "param error"
                CNT C0 K9       ; advance C0 each cycle (ring up to 9)
```

This is a **single-command Modbus master loop**. Every cycle it writes the value in **D504** to **slave 1, register 0x2001**.

That target — **slave 1, register 0x2001** — is the standard Delta VFD address for **frequency command / speed setpoint**. So the conveyor speed is set continuously by writing D504 over RS-485 to a Delta VFD.

> Important: the VFD lives on **COM2 (RS-485)**, the Pi lives on **COM1 (RS-232)**. Both happen to use Modbus slave-id 1, but they are physically separate buses. No conflict.

> Implication for the supervisor: D504 is the conveyor speed setpoint register. The C++ code does not write D504 today.

---

## 4. STL state machine — the fill cycle

The states used are **S0** (idle) and **S10..S17**. Rung 109 ties M12 to "any S10..S17 active":

```
S10 ─┐
S11 ─┤
S12 ─┤
S13 ─┼──► (M12)        ; M12 = "cycle running"
S14 ─┤
S15 ─┤
S16 ─┤
S17 ─┘
```

Counters (rungs 84, 90, 103, 118, 135–145):
- `CNT C10 D6` driven by `S10 X2` — counts bottles passing X2 while in S10. Preset = D6.
- `CNT C11 D502` driven by rising edge of S12/S13/S14 — counts fill iterations per bottle. Preset = D502.
- `CNT C12 D6` driven by `S16 X3` — counts post-fill events at X3. Preset = D6.
- `DADD D506 + D6 → D506` on `S16 + C12` rising — accumulates total bottles into double-word D506.
- `M101 ──► DMOV K0 → D506` — operator reset of total.
- In S0: `RST M11`, `ZRST C10..C12`.

So:
- **D6** = bottles per cycle (effectively how many to feed at S10 and how many to discharge at S16).
- **C10** = feed counter (waits for D6 bottles to arrive at X2 before stopping the conveyor).
- **C11** = fill-attempts counter (top-off iterations, preset D502).
- **C12** = discharge counter (waits for D6 bottles to leave at X3 before deciding to loop or end).
- **D500** = batch limit. **D506** = batch progress (32-bit). The cycle keeps re-looping S10..S16 until `D506 ≥ D500`.

### 4.1 Where D6 comes from (rungs 155–224)

```
M520 ON  ──► MOV K1 → D0   ; M520 OFF ──► MOV K0 → D0
M521 ON  ──► MOV K1 → D1   ; M521 OFF ──► MOV K0 → D1
M522 ON  ──► MOV K1 → D2   ; M522 OFF ──► MOV K0 → D2
M523 ON  ──► MOV K1 → D3   ; M523 OFF ──► MOV K0 → D3

M1000 (always on) ──► ADD D0 D1 → D4
                     ADD D4 D2 → D5
                     ADD D5 D3 → D6
```

So **D6 = M520 + M521 + M522 + M523** (each contributes 0 or 1). M520..M523 look like four selector bits set from the HMI. Probably "head 1 enabled / head 2 enabled / head 3 enabled / head 4 enabled", or "feed quantity selector 1..4". Whatever they are, **the ladder reads M520..M523 directly from the HMI/operator** and the count of enabled bits drives the cycle's bottle quantity per pass.

### 4.2 S0 — Idle and start-of-cycle gate (rung 230)

```
While in S0:
  M0 + (X1 OFF) ──► (Y1)     \
  M1 + (X1 OFF) ──► (Y2)     | manual jog: M0..M5 directly drive Y1..Y6
  M2 + (X1 OFF) ──► (Y3)     | only when X1 (auto/manual key) is OFF
  M3            ──► (Y4)     |
  M4            ──► (Y5)     |
  M5            ──► (Y6)     /

  (M10 OR X0 rising) AND ¬M11 AND X1 AND (D506 < D500)
                        ──► SET S10     ; start cycle
```

So in idle:
- **X1 is the auto/manual key switch**. With X1 OFF, M0..M5 manually drive outputs Y1..Y6 (jogging).
- **X0 is the hardware start button** (rising edge starts cycle).
- **M10 is the soft-start command** (HMI / Modbus).
- **M11 is a stop/abort flag** — must be OFF.
- **D506 < D500** — there must still be batch quota left.

If all met → `SET S10`.

### 4.3 S10 — feed bottles into station (rung 274)

```
S10:
  (Y0)                       ; output Y0 ON (probably conveyor enable / lamp)
  (Y1)                       ; output Y1 ON (maybe infeed gate)
  RST C12
  C10 ──► TMR T70, preset D510      ; once C10 reaches D6 bottles
  T70 ──► TMR T71, preset D511      ; then run T70, then T71
  T71 ──► SET S11
```

So S10 runs the conveyor, lets D6 bottles pass X2, then dwells on T70+T71 (settling time), then advances.

### 4.4 S11 — pre-fill positioning (rung 292)

```
S11:
  M524 ──► (Y0)              ; Y0 only while M524 is asserted
  S11  ──► RST C10
           TMR T72, preset D517
  T72  ──► (Y3)              ; turn on Y3 (probably arm-down or fill-prep)
           TMR T73, preset D512
  T73  ──► SET S12
```

S11 stops the conveyor (Y0 driven only when M524 ON, which is presumably an enable flag), runs T72 (delay), turns on Y3 (likely **fill arm down**), runs T73, then advances.

### 4.5 S12, S13, S14 — fill phase with two heads (rungs 311–434)

These three states are nearly identical structurally. Each runs T74/T76 then activates head 1 (Y5) and/or head 2 (Y6) gated by selector bits M520/M521 and head-done sensors X4/X5:

```
S12:
  M524 ──► (Y0)
  (Y3), (Y4)
  TMR T74, preset D513
  (T74 rising) AND M520 AND ¬X4 ──► (Y5), seal-in via Y5
  (T74 rising) AND M521 AND ¬X5 ──► (Y6), seal-in via Y6
  X4 ──► (M20), seal-in
  X5 ──► (M21), seal-in
  M20 AND M21 AND ¬C11 ──► SET S13       ; both heads done, more iterations to do
  ¬M520 AND ¬M521 AND C11 ──► SET S15    ; nothing to fill, jump to end
```

Reading this:
- **Y5 = head-1 fill valve, Y6 = head-2 fill valve** (two fill nozzles).
- **X4 = head-1 fill-complete sensor (level switch?), X5 = head-2 fill-complete sensor**.
- **M520 / M521 = head-1 / head-2 enable** (set by HMI).
- **M20 / M21 = "head 1 done" / "head 2 done" latches** for this iteration.
- **C11 = top-off iteration counter** (preset D502). When it reaches the limit and no heads are enabled → done.

S13 and S14 repeat the same pattern (with timer T76 and the same transition logic). So the fill is performed in **up to three top-off passes** (S12, S13, S14) before bailing out to S15.

> Note: this is a **dual-head viscous fill machine** at the controller level. Whether physically two nozzles are present or one is unused is a wiring question. Worth confirming on site.

### 4.6 S15 — post-fill dwell / arm up (rung 438)

```
S15:
  RST C11                    ; clear top-off counter for next bottle
  M524 ──► (Y0)
  (Y3)
  ¬T75 ──► (Y4)              ; Y4 stays on until T75 done
  TMR T75, preset D514
  T75 ──► TMR T77, preset D516
  T77 ──► SET S16
```

S15 cancels Y4 after T75 (probably **arm raising**), waits T77 (drip/clearance), then advances.

### 4.7 S16 — discharge and loop decision (rung 461)

```
S16:
  (Y0), (Y2)                 ; conveyor + outfeed gate
  C12 AND ¬M11 AND (D506 < D500) ──► SET S10  ; loop to next batch slot
  C12 AND ¬M11 AND (D506 ≥ D500) ──► SET S0   ; batch done
  M11                          ──► SET S0     ; stopped
  RET                                          ; end STL block
```

Combined with rung 103 (`S16 X3 → CNT C12 D6`) and rung 118 (`S16 + C12 → DADD D506 + D6 → D506`):

S16 runs the conveyor and opens the outfeed gate. Bottles leave past X3, incrementing C12. When C12 hits D6, the cycle either loops back to S10 (if more bottles needed) or returns to S0 (batch complete or stop pressed).

---

## 5. Output / I/O map deduced from the ladder

> These are inferred from the way the ladder uses each address. Field labels on the panel will be the source of truth — confirm during commissioning.

### Inputs (X)

| Addr | Inferred role | Why |
|------|---------------|-----|
| X0   | Hardware Start button | Rising-edge in S0 starts cycle |
| X1   | Auto/Manual key switch | NC in jog rungs, NO in start rung |
| X2   | Bottle-passing sensor at infeed | Drives `CNT C10` in S10 |
| X3   | Bottle-passing sensor at outfeed (or fill complete) | Drives `CNT C12` in S16 |
| X4   | Head-1 fill complete (level/limit switch) | Latches M20, gates Y5 |
| X5   | Head-2 fill complete | Latches M21, gates Y6 |
| X6   | Some safety/permit (drives Y7 alarm/buzzer?) | Used in rung 225 |
| X7   | Some safety/inhibit (NC in rung 225) | Disables Y7 latch |

### Outputs (Y)

| Addr | Inferred role |
|------|---------------|
| Y0   | Conveyor enable / running lamp (driven in S10..S16; gated by M524 in S11..S15) |
| Y1   | Infeed gate / station stop pawl |
| Y2   | Outfeed gate (only S16) |
| Y3   | Fill arm DOWN (turns on at S11/T72 onward) |
| Y4   | Fill arm intermediate (drops off after T75 in S15 — likely "arm rising" or pump-prime) |
| Y5   | Head-1 fill valve / pump |
| Y6   | Head-2 fill valve / pump |
| Y7   | Alarm/buzzer/lamp (X6 + ¬X7 + M13, sealed in) |

### Auxiliary M-coils (used by ladder)

| Addr | Role |
|------|------|
| M0..M5 | Manual jog buttons for Y1..Y6 (active only when X1 OFF) |
| M10 | Soft Auto-Start (HMI / external command) |
| M11 | Stop / abort flag (NC in start; SET → return to S0) |
| M12 | "Cycle running" flag (any S10..S17 active) |
| M13 | Used in Y7 alarm latch |
| M20, M21 | Head-1 done / Head-2 done latches inside fill state |
| M100 | Modbus master command-index 0 selected |
| M101 | "Reset batch total" (DMOV 0 → D506) |
| M204 | "Any scheduled event active" (M201∨M202∨M203) |
| M205 | "No events" |
| M520, M521, M522, M523 | Selector bits driving D0..D3 → D6 (heads enabled / qty per cycle) |
| M524 | Conveyor enable in S11..S15 (probably "fill-mode conveyor allow") |
| M540, M541, M542 | Per-event one-shot latches in scheduler block |

### Data registers (used by ladder)

| Addr | Role |
|------|------|
| D0..D3 | Per-bit shadows of M520..M523 |
| D4, D5, D6 | Sum stages → D6 = enabled-bit count (heads/qty) |
| D100 | Scheduler counter compared to D466/D476/D486 |
| D460..D462, D470..D472, D480..D482 | RTC time-slot setpoints (yr/mon/day-style, vs D1316..D1319) |
| D466, D476, D486 | Scheduler tick targets |
| D500 | Batch limit (target total bottles for this run) |
| D502 | C11 preset (max top-off iterations) |
| D504 | Conveyor speed setpoint sent to VFD (slave 1, reg 0x2001) |
| D506 | 32-bit running total of bottles produced |
| D510, D511, D512..D517 | Timer presets (T70..T77) — exact dwell times configurable |
| D1036, D1120 | Special: COM port format |
| D1129 | Special: COM2 timeout |
| D1316..D1319 | Special: real-time clock fields |

### Timers

| Addr | Preset | Role (inferred) |
|------|--------|-----------------|
| T70  | D510 | Settling delay after feed (S10) |
| T71  | D511 | Second settling delay (S10 → S11) |
| T72  | D517 | Pre-fill dwell (S11) |
| T73  | D512 | Post-arm-down delay (S11 → S12) |
| T74  | D513 | Pre-valve delay in fill state (S12) |
| T75  | D514 | Arm-up / valve-close delay (S15) |
| T76  | D515 | Pre-valve delay in S13/S14 |
| T77  | D516 | Post-arm-up clearance (S15 → S16) |

Operator can retune all dwell times from the HMI by writing D510..D517.

---

## 6. Scheduler block (rungs 493–654)

Three independent date/time triggers:

```
For each slot N ∈ {201, 202, 203}:
  if (RTC > setpointN) OR (RTC == setpointN AND deeper subfields match)
        AND M54N is OFF
     → (M20N) ON
  if M20N AND D100 == D4N6 → SET M54N, DMOV 0 → D100

M201 ∨ M202 ∨ M203 → (M204)
¬M204 → (M205)
M1002 → SET M1016         ; first scan flag for the scheduler
```

This is a **time-of-day scheduler** with three slots and a per-slot one-shot latch. Reads as: "fire alarm/event N at the configured RTC time, only once per match (M540/M541/M542 latch prevents re-fire)". D100 looks like a tick counter compared to a per-slot match value (D466/D476/D486).

It is **not part of the fill cycle**. It looks like an unused (or HMI-driven) facility — possibly intended for "scheduled production start" or "maintenance reminders". Worth confirming with the supplier or in the HMI screens what M201..M205 are bound to.

---

## 7. Fill cycle in plain English

1. **Idle (S0)**. Operator selects head(s) (M520/M521), batch limit (D500), per-cycle qty (via selectors that compute D6), and timer presets. Optionally jog outputs in manual mode (X1 OFF).
2. **Start**: hardware button X0 rises *or* HMI/Pi sets M10. Stop flag M11 must be off, X1 (auto key) on, batch not yet complete (D506 < D500).
3. **S10 — Feed**. Conveyor runs (Y0/Y1). Wait until D6 bottles pass X2 (C10). Dwell T70 + T71. Advance.
4. **S11 — Position**. Stop conveyor, dwell T72, drop the fill arm (Y3), dwell T73. Advance.
5. **S12 — Fill pass 1**. Open enabled head valves (Y5 if M520, Y6 if M521) until level switches X4/X5 latch. If both heads done and C11 not maxed → S13 to do another top-off. If no heads enabled → skip to S15.
6. **S13 — Fill pass 2**. Same pattern, timer T76. → S14 or S15.
7. **S14 — Fill pass 3**. Same pattern, timer T76. → S13 (loop) or S15.
8. **S15 — Withdraw**. Arm raises (Y4 drops, T75), final dwell T77. Advance.
9. **S16 — Discharge**. Conveyor runs (Y0), outfeed gate opens (Y2). Wait for D6 bottles past X3 (C12). DADD D6 → D506. If batch limit hit or M11 → S0. Otherwise → S10 again.
10. Repeat until D506 ≥ D500, then idle.

---

## 8. Cross-reference vs the C++ supervisor — preliminary flags

I'll do this properly in Phase 2, but several issues are visible from this walkthrough alone. Flagging the most important ones now so we can decide direction:

### 8.1 The Modbus address map in the C++ headers does not match Delta's standard mapping

The C++ uses raw Modbus addresses 0..8 (coils), 0..2 / 100..102 (registers), 0..5 (discrete inputs). In Delta DVP's Modbus map, those addresses translate to:

| C++ thinks | Real Delta device |
|------------|-------------------|
| Coil 0 (ConveyorRun) | **S0** (the idle-state bit) |
| Coil 1..7 | S1..S7 |
| Coil 8 (Heartbeat) | S8 |
| Discrete input 0..5 (Bottle/Arm/...) | **X0..X5** |
| Holding reg 0..2, 100..102 | **D0..D2, D100..D102** |

Discrete inputs map cleanly: X0..X5 → input 0..5. That part is fine, and the inferred meanings even line up:
- X0 = start button (the C++ never reads this)
- X1 = auto key (C++ never reads it either)
- X2 = bottle present at infeed (C++ calls this `BottlePresent`) — **plausible match**
- X3 = bottle at outfeed/fill complete (C++ calls this `FillComplete`) — **plausible match**
- X4/X5 = head-1/head-2 done (C++ calls these `FaultActive` and `EmergencyStop`) — **probable mismatch**

Coils are the bigger problem. The C++ writes addresses 0..8, which in standard Delta mapping land on **S0..S8** (STL state bits), not on the M-coils that the ladder actually reacts to (M10 for start, M11 for stop, M520/521 for heads, M101 for reset). Writing S0..S8 directly will at best do nothing useful; at worst it will corrupt the STL state machine.

There are three possibilities:
1. The previous engineer was using a Delta PLC firmware variant or a Modbus address-translation feature that maps coil 0 → M0 directly. This is unusual but not impossible.
2. The C++ code never actually drove a real machine end-to-end and the previous engineer left mid-development.
3. There is a HMI middleware layer or a custom address map I haven't seen yet.

This needs to be resolved before we touch anything. The fix is straightforward — change the addresses in `Coil.h` / `Register.h` / `Input.h` to the proper Delta Modbus addresses (M-coils at 0x0800+, D-registers at 0x1000+) — but I want to confirm with you first which interpretation is right.

### 8.2 Holding-register map is wrong

The ladder uses **D500/D502/D504/D506** for batch limit, top-off limit, conveyor speed, and running total. **D510..D517** for timer presets. **D466/D476/D486** for scheduler. The C++ assumes:
- D0 = TargetVolumeMl
- D1 = FillRate
- D100 = MachineState
- D101 = ActualVolumeMl
- D102 = FaultCode

The ladder uses D0..D3 as **per-bit shadows of M520..M523** (literally 0 or 1). It does not use D0 as a volume register. There is no fill-volume register in this ladder at all — the fill is **time-driven** (T74/T76) and **level-driven** (X4/X5), not volume-driven.

So the whole "set target volume in ml" abstraction in the C++ doesn't exist on the PLC side. The closest equivalents are:
- "Batch size" = D500
- "Top-off iterations" = D502
- "Fill dwell time per pass" = D513 (T74) and D515 (T76)
- "Conveyor speed" = D504 (sent to VFD)

### 8.3 Heartbeat coil is unused on both sides

C++ defines `Coil::Heartbeat = 8` but never writes it. The ladder has no rung that reads any coil-8-mapped device as a heartbeat. So **comm-loss safety today is zero**: if the Pi crashes or the cable is unplugged mid-cycle, nothing on the PLC notices. The PLC will keep running its STL cycle to completion regardless.

### 8.4 The C++ `armUp` / `armDown` / `setInfeedGate` / `setOutfeedGate` writes do not match the ladder

The ladder drives Y3/Y4 (arm), Y1 (infeed), Y2 (outfeed) **internally from STL state** — they are not externally settable. The Pi cannot independently toggle them mid-cycle. Manual jog of these is gated by M0..M5 + X1 OFF (key switch).

So `plc.armDown()` from the Pi will not move the arm during auto cycle. The arm moves when the STL machine says it's time. Forcing it from the Pi is wrong both architecturally and physically (would create races with the timers).

### 8.5 The C++ runs the cycle itself

`main.cpp` has a 13-step bottle cycle in C++. But the PLC has its own STL state machine that does the exact same job — feed, position, fill, withdraw, discharge — autonomously. **Both running at once is wrong.** The Pi should issue M10 (Start), then read M12 (Cycle running) and S0 (Idle) and D506 (count) for status, and not micromanage the steps.

The previous engineer was likely treating the PLC as a dumb I/O block and writing his own sequencer in C++ to replace the ladder's STL. That's what the diagnostic doc calls the "wrong path" — and rightly so. The ladder is doing the heavy lifting; the C++ should ride on top, not parallel to it.

---

## 9. Top 5 things I learned, plus questions for you

### Top 5
1. **The PLC is the master sequencer**, not the I/O block. It has a complete STL cycle (S0 → S10..S16 → S0), with timers, counters, dual-head fill, top-off iterations, batch loops, and discharge. The Pi's job is **start/stop/monitor**, not step-by-step orchestration.
2. **The machine has two fill heads** (Y5/Y6) selectable via M520/M521. Whether both are physically populated needs site verification.
3. **The fill is time-and-level driven, not volume-driven**. Timers T74/T76 plus level switches X4/X5 control fill. There is no millilitre register.
4. **The conveyor speed is set over Modbus to a separate VFD** at slave-id 1, register 0x2001, sourced from D504. The PLC does this on COM2 (RS-485). The Pi sits on COM1 (RS-232).
5. **The C++ supervisor's address map is almost certainly wrong** for standard Delta mapping. Coils 0..8 land on S0..S8, not M0..M8. The whole register file (volumes, machine state, fault code) doesn't correspond to anything the ladder actually uses.

### Questions for you before Phase 2
1. **Has the C++ code ever driven the real machine?** If yes, by whom and when, and was the cycle ever observed working end-to-end? This decides whether the address map is "wrong but worked anyway" (unlikely) or "wrong and never tested" (more likely).
2. **Confirm the Delta PLC model** (e.g. DVP-14SS2, DVP-12SE, DVP-ES2…). Some sub-families have non-standard Modbus address tables — I want to verify before I rewrite the address map.
3. **Confirm whether the machine has one or two fill heads physically.** The ladder is built for two. If only one is wired, M520 or M521 will simply be the active one.
4. **Is there an HMI project file (`.dpa` / `.dop`)** anywhere? It would tell us exactly which D-registers and M-coils the operator interacts with. The diagnostic doc mentions DOPSoft but I don't see an HMI file in the workspace.
5. **What's your end goal — keep the PLC and add a Pi as a supervisor (per the diagnostic doc), or replace the PLC with the Pi (per the previous engineer's C++ direction)?** These need very different roadmaps. The ladder I just walked through strongly supports option 1; the existing C++ structure leans to option 2.

Stopping here. Awaiting your review before Phase 2.

---

# Appendix A — Rung-by-rung ladder analysis (what it does and what it supports)

This appendix walks every rung in the PDF in order, using the rung-number gutter from the export. For each rung I record the trigger, the action, and what feature it supports.

## A.1 Initialisation block (rungs 0–32)

### Rung 0 — Power-on initialisation
Trigger: `M1002` is the Delta first-scan-only pulse. Parallel branches with `X1 NC` (key off) and `M204` (any scheduler event active) fan out the same MOV-and-SET block.

Actions:
- `MOV HA6 → D1036` — load 0xA6 into the COM2 communication-format special register. In Delta DVP that bit pattern selects baud / parity / stop / RTU. 0xA6 is a Modbus RTU master pattern.
- `MOV H88 → D1120` — load 0x88 into the COM1 communication-format special register. This is the slave-side format for the Pi link.
- `MOV K100 → D1129` — COM2 master timeout = 100 ms.
- `SET M1120` — retain COM1 settings across stops.
- `SET M1138` — retain COM2 settings across stops.
- `ZRST M0..M99` — clear all auxiliary relays in the operator/internal range.
- `ZRST S1..S99` — clear all STL states.
- `SET M1028` — enable a Delta special function (commonly enables high-speed COM or a peripheral mode).
- `SET S0` — enter the idle STL step.

Supports: cold-start safety, comms configuration, and entering idle deterministically every power cycle.

## A.2 Modbus master command pump (rungs 32–78)

### Rung 32 — Command index gate
`C0 = K0  →  (M100)`
M100 is energised whenever the round-robin counter C0 equals zero. With only one MODWR command in the program, M100 is effectively the "do the conveyor write" enable. Supports: command sequencing infrastructure (only one slot used today, but extensible).

### Rung 38 — Command index wrap
`C0 = K1  →  RST C0`
Resets C0 back to zero after the single command runs. Supports: ring-buffer reset for the master loop.

### Rung 46 — Send arm
`M100 (rising edge)  →  SET M1122`
M1122 is the COM2 send-request flag. Setting it on the rising edge of M100 triggers the actual Modbus master transmission. Supports: making the MODWR fire exactly once per round.

### Rung 50 — The actual write
`M100  →  MODWR K1 H2001 D504`
While M100 is on, write the value in D504 to register 0x2001 of slave 1 over COM2 (RS-485). 0x2001 on a Delta VFD is the speed/frequency command register. Supports: live conveyor speed control from the PLC ladder by writing the operator-set speed (D504).

### Rung 58 — Master housekeeping
Each of these is its own short rung:
- `M1127  →  RST M1127` (clear send-complete flag so the next round can detect a new completion)
- `M1129  →  RST M1129` (clear timeout flag)
- `M1140  →  RST M1140` (clear receive error flag)
- `M1141  →  RST M1141` (clear parameter error flag)
- `CNT C0 K9` (increment C0 with upper bound K9 — the K9 is a safety upper limit; in practice the rung-38 reset wins at K1)

Supports: keep the master loop healthy and able to retry after errors, while sequencing the command index.

### Rung 78 — Idle-only operator-flag clear
`S0 NC  →  ZRST M0..M9`
While the cycle is NOT in S0, clear the operator/jog flags M0..M9. Reading this carefully: the NC means "when S0 is off". So as soon as the cycle leaves idle, manual jog flags are wiped to prevent operator buttons from leaking into the auto sequence.

Supports: prevent jog buttons from interfering with the automatic cycle.

## A.3 Counters and totaliser (rungs 84–145)

### Rung 84 — Infeed bottle counter
`S10 + X2  →  CNT C10  preset D6`
While in step S10, every rising edge on X2 (bottle-passing sensor at infeed) increments C10. C10 fires when it reaches D6 (per-cycle bottle quantity).
Supports: counting bottles into the station so the conveyor can stop after exactly D6 bottles.

### Rung 90 — Top-off iteration counter
Three rising-edge inputs OR'd: `(S12↑) ∨ (S13↑) ∨ (S14↑)  →  CNT C11  preset D502`
Each entry into a fill state increments C11. Supports: limiting how many fill/top-off passes a single bottle group gets (preset D502 — operator-tunable).

### Rung 103 — Outfeed bottle counter
`S16 + X3  →  CNT C12  preset D6`
While in S16 (discharge), every rising edge on X3 (outfeed sensor) increments C12. Fires when C12 reaches D6. Supports: discharge confirmation — the cycle won't loop back until D6 bottles have actually left.

### Rung 109 — "Cycle running" aggregate flag
`S10 ∨ S11 ∨ S12 ∨ S13 ∨ S14 ∨ S15 ∨ S16 ∨ S17  →  (M12)`
M12 is true whenever any cycle step is active. Supports: a single status bit the HMI / Pi can poll to say "machine is running".

### Rung 118 — Batch totaliser
`S16 + (C12 rising)  →  DADD D506 + D6 → D506`
On the rising edge of C12 (i.e. when the discharge count completes), add D6 to the 32-bit double-word D506. Supports: maintaining the running production count across loops, for the batch-limit comparison and for HMI display.

### Rung 135 — Idle stop-flag clear
`S0  →  RST M11`
While idle, force the stop flag off. Supports: auto-clear of a previous stop request when the cycle returns to idle, so the next start works.

### Rung 139 — Idle counter clear
`S0  →  ZRST C10..C12`
While idle, clear all three cycle counters. Supports: clean slate for the next cycle.

### Rung 145 — Operator total-reset
`M101  →  DMOV K0 → D506`
When M101 is asserted (HMI button), zero the running production total. Supports: "reset batch count" button.

## A.4 Selector-bit-to-quantity adder (rungs 155–224)

### Rungs 155, 167, 179, 191 — Mirror selector bits to D-words
For each pair (M520..M523) → (D0..D3):
- If Mxxx is ON → MOV K1 → Dx
- If Mxxx is OFF → MOV K0 → Dx

This converts four boolean selectors into four 0/1 integer words so they can be summed.

### Rung 203 — Sum the bits
Driven by `M1000` (Delta "always on" relay):
- `ADD D0 D1 → D4`
- `ADD D4 D2 → D5`
- `ADD D5 D3 → D6`

Result: `D6 = count of selectors enabled (0 to 4)`.

Supports: the operator picks which heads/positions are enabled from the HMI; the ladder converts that into the integer D6 which then preset-drives C10 (infeed count) and C12 (outfeed count) and the totaliser increment. So enabling more heads makes the cycle handle more bottles per pass.

## A.5 Alarm/permit latch (rung 225)

`X6 + X7 NC + M13  →  (Y7)`, with `Y7` parallel as a seal-in.

Y7 latches on when X6 is on, X7 is off, and M13 is on. It stays latched (sealed by its own contact) until X7 goes on (which breaks the rung) or the latch is otherwise interrupted. Supports: a sticky alarm/buzzer/lamp output triggered by an event (X6) and cleared by an acknowledge or fault-clear (X7).

## A.6 STL block — main fill cycle (rungs 230–492)

### Rung 230 — STL S0 (idle and start gate)

Idle outputs:
- `M0 + X1 NC  →  (Y1)` — manual jog of Y1 from button M0, only when X1 (auto key) is OFF.
- `M1 + X1 NC  →  (Y2)` — manual jog of Y2.
- `M2 + X1 NC  →  (Y3)` — manual jog of Y3.
- `M3  →  (Y4)`, `M4  →  (Y5)`, `M5  →  (Y6)` — direct jog of Y4..Y6 (no key-switch gate).

Start-of-cycle:
`(M10 ∨ X0 rising) + M11 NC + X1 + (D506 < D500)  →  SET S10`
Cycle starts when the soft-start coil M10 OR the hardware start input X0 is asserted, the stop flag M11 is off, the auto key X1 is on, and the produced count is still under the batch target.

Supports: manual jogging in setup, auto-cycle entry with a soft-or-hard start, stop interlock, key-switch interlock, and batch-quota interlock.

### Rung 274 — STL S10 (feed bottles into station)
- `(Y0)`, `(Y1)` — conveyor and infeed gate energised.
- `RST C12` — clear the discharge counter ahead of time.
- `C10  →  TMR T70 preset D510` — once C10 has counted D6 bottles, start T70 (settle).
- `T70  →  TMR T71 preset D511` — chain into T71 (further dwell).
- `T71  →  SET S11` — advance.

Supports: feeding the right number of bottles in, then a two-stage settling delay before fill positioning.

### Rung 292 — STL S11 (pre-fill positioning)
- `M524  →  (Y0)` — Y0 (conveyor) only stays on while M524 is held; this is how the cycle stops the conveyor for fill.
- `RST C10` — reset infeed counter for next pass.
- `TMR T72 preset D517` — pre-arm dwell.
- `T72  →  (Y3)`, `TMR T73 preset D512` — Y3 (arm-down) energises and post-arm dwell starts.
- `T73  →  SET S12` — advance to fill.

Supports: stopping the conveyor cleanly, lowering the fill arm, and waiting for it to settle before opening valves.

### Rung 311 — STL S12 (fill pass 1)
- `M524  →  (Y0)`, `(Y3)`, `(Y4)` — conveyor inhibited via M524, arm down, arm-mid output Y4 on.
- `TMR T74 preset D513` — pre-valve delay.
- `T74↑ + M520 + X4 NC  →  (Y5)`, with `Y5` seal-in — open head-1 valve if head-1 enabled and head-1 not already at level. Stays on until X4 (head-1 done) breaks the seal-in path.
- `T74↑ + M521 + X5 NC  →  (Y6)`, with `Y6` seal-in — same for head-2.
- `X4  →  (M20)` with seal-in — latch "head-1 finished this pass".
- `X5  →  (M21)` with seal-in — latch "head-2 finished this pass".
- `M20 + M21 + C11 NC  →  SET S13` — both heads done and we still have iterations left → next top-off pass.
- `M520 NC + M521 NC + C11  →  SET S15` — no heads enabled and the iteration counter has fired → skip straight to withdrawal.

Supports: dual-head fill with per-head enable and per-head level-switch end-of-fill, plus a fall-through to skip filling entirely when both heads are disabled.

### Rung 352 — STL S13 (fill pass 2)
Identical structure to S12 but uses timer T76 (preset D515), and on completion `SET S14` instead of S13. Same skip-to-S15 fallthrough.

Supports: a second top-off attempt for viscous liquids that need more than one valve-open to reach level.

### Rung 395 — STL S14 (fill pass 3)
Identical structure to S13. Transitions to SET S13 (loop back) on success, with the same fallthrough to SET S15.

Reading S13 and S14 together: the cycle bounces S13 ↔ S14 until either both heads latch done or C11 hits its preset. Supports: bounded retry loop on top-off iterations.

### Rung 438 — STL S15 (withdraw / arm up)
- `RST C11` — clear top-off counter for the next bottle group.
- `M524  →  (Y0)` — conveyor still inhibited.
- `(Y3)` — arm still down at entry.
- `T75 NC  →  (Y4)` — Y4 stays on until T75 finishes; when T75 expires, Y4 drops (this is the arm-up edge).
- `TMR T75 preset D514` — arm-up timer.
- `T75  →  TMR T77 preset D516` — chain into post-arm dwell.
- `T77  →  SET S16` — advance to discharge.

Supports: timed arm-raise with drip/clearance dwell before reopening the discharge path.

### Rung 461 — STL S16 (discharge and loop decision)
- `(Y0)`, `(Y2)` — conveyor on, outfeed gate open.
- `C12 + M11 NC + (D506 < D500)  →  SET S10` — enough bottles discharged, no stop pressed, batch not yet complete → next pass.
- `C12 + M11 NC + (D506 ≥ D500)  →  SET S0` — batch quota reached → idle.
- `M11  →  SET S0` — stop pressed → idle immediately.
- `RET` — end of STL block (returns to non-STL ladder).

Supports: discharge confirmation by counting bottles past X3, batch-limit comparison, stop handling, and choosing between "loop again" and "go to idle".

## A.7 Scheduler block (rungs 493–654)

### Rung 493 — Scheduler arm
`M1002  →  SET M1016`
On first scan, set M1016 (Delta special "no battery / RTC valid" flag). Supports: enabling the RTC-driven scheduler without a low-battery suppression.

### Rung 495 — Manual permit
`X0 + X1 NC  →  (M200)`
M200 energised when start button is pressed AND auto key is off — i.e. someone hit start in manual mode. Supports: an HMI/diagnostic flag for "start pressed in wrong mode".

### Rungs 498, 528, 558 — Three RTC slot comparators
Each slot N drives M201, M202, or M203 via a structure like:
- `(D1319 > D460)  →  with M540 NC contact in series  →  (M201)` — fire if real-time-clock high field exceeds the setpoint and the latch hasn't been set.
- `(D1319 = D460)` plus deeper subfield comparisons (`D1317 > D461`, then `D461 = D1317` plus `D1316 ≥ D462`) — equality-then-finer-grained comparison so the trigger fires as the clock crosses the setpoint.

D1316..D1319 are the Delta RTC fields (typically: second / minute / hour / day or month / day / hour or similar — exact mapping depends on PLC family). The setpoint slots use D460..D462, D470..D472, D480..D482.

Supports: three independent time-of-day "alarm" slots that fire flags (M201/M202/M203) when the clock crosses preset times.

### Rung 588 — Any-event aggregator
`M201 ∨ M202 ∨ M203  →  (M204)`
M204 is the OR of all three slots. Supports: a single bit the rest of the program can use to know any scheduled event is active.

### Rung 592 — No-event flag
`M204 NC  →  (M205)`
M205 is the inverse of M204. Supports: HMI lamp for "no scheduled event pending".

### Rungs 594, 614, 634 — Per-slot one-shot latch
For each slot N:
- `M20N + (D100 = D4N6)  →  SET M54N, DMOV K0 → D100`

When the event is firing AND tick counter D100 equals the per-slot match value (D466/D476/D486), latch M54N and clear D100. The latch M54N is wired into the comparator rung (498/528/558) on the NC side, which means once latched the event won't re-fire until M54N is cleared elsewhere.

Supports: edge-triggered, fire-once-per-match behaviour for each scheduler slot. D100 must be ticked by some other source not visible in this listing — possibly an HMI macro or another rung not included in the export.

### Rung 654 — End of program
`END`

## A.8 What the program supports overall

Pulling all of the above together, the ladder supports the following capabilities. This is the feature surface that the Pi supervisor needs to talk to:

**Cycle control and modes**
- Auto/Manual via a hardware key switch on X1.
- Manual jogging of six outputs (Y1..Y6) from buttons M0..M5 (or hardware buttons routed through them) when in manual.
- Hardware start (X0) and soft-start (M10).
- Hardware/soft stop via M11.
- Idle and running visibility via S0 / M12.

**Bottle handling**
- Configurable per-cycle quantity D6 derived from four selectors M520..M523.
- Infeed counting against bottle-pass sensor X2.
- Discharge counting against bottle-pass sensor X3.
- Batch limit D500 with running totaliser D506 (32-bit) and operator-resettable via M101.

**Filling**
- Two independent fill heads (Y5, Y6) with independent enables (M520, M521) and independent level-switch end-of-fill (X4, X5).
- Up to three top-off iterations (S12, S13, S14 with iteration cap C11 preset D502).
- Eight tunable timer presets covering settle, pre-arm, arm-down, pre-valve, fill-window, arm-up, and clearance dwells (T70..T77 sourced from D510..D517).

**Conveyor**
- Conveyor enable through Y0, gated during fill states by M524.
- Speed control via cyclic Modbus master write of D504 to a VFD (slave 1, register 0x2001) on RS-485.

**Alarms / permits**
- Sticky alarm latch on Y7 driven by X6 / X7 / M13.

**Scheduling**
- Three real-time-clock event slots (M201/M202/M203) with per-slot one-shot latches (M540/M541/M542) and an aggregate (M204) and no-event flag (M205). Currently it isn't wired into the cycle; it looks like infrastructure that the HMI or a future feature will use for time-of-day production starts or maintenance reminders.

**What the program does NOT support**
- No volumetric fill (no ml setpoint or volume feedback register).
- No flowmeter input — fill end is purely level-switch + timer driven.
- No comms-loss / heartbeat watchdog from the supervisor side.
- No fault code register, no machine-state enum register, no recipe selection register. These will need to be added to the ladder if the Pi is to display structured status.
- No HMI ↔ recipe storage layer in the ladder itself (recipes, if any, live in the HMI project).

# What the Pi should do, and what the current C++ would do if plugged in

## Part 1 — What the Pi should do, in simple words

The Pi is the **operator's screen and brain trust**, not the machine's brain.

Think of it as a tablet bolted to the side of the machine. It does four things:

1. **Lets the operator pick a recipe and a batch size.** Big buttons: "Product A — 500 ml", "Product B — 1000 ml", batch quantity 100 / 500 / 1000, conveyor speed slider. The Pi takes those choices and writes them into the PLC's settings registers.
2. **Starts and stops the machine.** Green Start button on screen → Pi sets M10 on the PLC. Red Stop button → Pi sets M11. That's all. The PLC does the actual sequencing.
3. **Shows what the machine is doing.** "Running / Idle", "523 of 1000 bottles done", "Head 1 active", "Stopped — batch complete". Pi reads M12, D506, X-sensors and paints the screen.
4. **Logs and reports.** Saves every batch to a file or database. "Ran Product A, 1000 units, 47 minutes". Optionally publishes to a dashboard or sends a daily email. **The PLC has no memory of yesterday — only the Pi can keep history.**

### Does the Pi replace the HMI?

**Yes, in practice.** The Delta HMI is dark and we don't have the project file or the password. Even if we got it working, it would be a basic Delta DOP touchscreen with whatever the Chinese supplier put on it. The Pi can do everything that HMI does and more — recipes, history, remote access, nicer UI — for less effort than reverse-engineering the HMI.

So the cleanest answer is: **the Pi takes over the operator-interface job.** The Delta HMI either stays dark and unused, or gets physically removed later. Both run on the same Modbus link to the PLC, so they could coexist, but there is no reason to fix the HMI if the Pi is doing the job.

The PLC keeps doing its job: running the autonomous fill cycle, talking to the VFD, reading sensors, driving valves. None of that changes.

### One picture

```
┌──────────────────────────┐
│  Pi + touchscreen        │  ← operator picks recipe, presses start, watches progress
│  (replaces dark HMI)     │
└────────────┬─────────────┘
             │ Modbus RTU over USB-RS232
             ▼
┌──────────────────────────┐
│  Delta DVP PLC           │  ← runs the fill cycle by itself, scan after scan
│  (the brain — unchanged) │
└────────┬─────────┬───────┘
         │         │ RS-485
         │         ▼
         │   ┌──────────┐
         │   │   VFD    │  ← conveyor speed
         │   └────┬─────┘
         │        │
         ▼        ▼
   sensors, valves, conveyor motor
```

---

## Part 2 — What happens if the *current* C++ code is plugged in as-is

Assume cables are right, libmodbus connects, and the PLC is in RUN. Walking through what `main.cpp` does, line by line, against the real PLC.

### Connection phase

`DeltaPLC plc("/dev/ttyUSB0", 9600, 'N', 8, 1, 1)`. The PLC's COM1 is configured for D1120 = 0x88 — that decodes to **9600 baud, 8-N-1, ASCII**, not RTU. (HA6 in D1036 is the RTU-mode setting, but that's COM2 to the VFD.)

So the very first thing that happens: **the libmodbus RTU client cannot talk to the PLC at all.** Every call returns a timeout. The C++ logs "Could not connect to PLC" and exits with code 1.

If the PLC were re-flagged for RTU on COM1 (a small change to D1120 — write 0xA6 instead of 0x88), then the run continues as below.

### Init in `main()`

```cpp
plc.conveyor(false);          // writes coil 0 = false → S0 bit (PLC overwrites every scan, no effect)
plc.setInfeedGate(false);     // writes coil 1 = false → S1 bit (no effect, S1 unused)
plc.setOutfeedGate(false);    // writes coil 2 = false → S2 bit (no effect)
plc.armUp();                  // writes coil 3 = false, coil 4 = true → S3, S4 bits (no effect)
plc.stopFill();               // pulses coil 6 → S6 bit (no effect)
```

**Visible behaviour:** none. The conveyor does not stop, no gates move, no arm moves. The C++ logs "[OK] Connected to PLC" and "[INIT] Resetting machine outputs", but on the panel side, nothing happens.

### `runOneBottleCycle()` — first iteration

```cpp
checkSafety(plc);             
//   reads input 4 (FaultActive in code, X4 = head 1 done in reality) → likely false → "no fault"
//   reads input 5 (EmergencyStop in code, X5 = head 2 done in reality) → likely false → "no estop"
//   passes the check (with WRONG semantics — it's not actually checking E-stop or fault)
```

**Hidden danger:** the C++ believes it has confirmed E-stop is released. It has not — it has read head-2's level switch. **Real E-stop is not on X5 in this ladder.** The C++ would happily start a "cycle" with the E-stop pressed, because it is checking the wrong wire.

```cpp
plc.setInfeedGate(false);     // coil 1 = S1 → no effect
plc.setOutfeedGate(false);    // coil 2 = S2 → no effect
plc.setTargetVolumeMl(1000);  // writes register 0 = D0 = 1000
```

Side effect: **D0 gets clobbered to 1000.** The ladder's selector-adder block (rung 155) immediately overwrites D0 back to 0 or 1 on the next scan based on M520. So D0 fights between the C++ writing 1000 and the ladder writing 0/1. D6 (bottles-per-cycle) is wildly wrong for one or two scans, then the ladder wins.

```cpp
plc.conveyor(true);           // coil 0 = S0 = true
```

Writing S0 = true while the PLC is in S0 is harmless, but if the PLC has just transitioned to S10 and the C++ writes S0 back to true, **STL behaviour can be corrupted** — Delta DVP STL "active" is supposed to be set by SET S0 or by transitions, not by direct Modbus writes. In practice the PLC will overwrite this on its scan, but there's a real risk of double-active-step warnings or the machine landing in idle when it shouldn't. **No conveyor movement happens.**

```cpp
plc.setInfeedGate(true);       // coil 1 = S1 = true → S1 gets set
std::this_thread::sleep_for(800ms);
plc.setInfeedGate(false);      // coil 1 = S1 = false
```

Side effect: **S1 just got accidentally activated.** S1 has no rung body in this ladder, so nothing physical happens, but the STL state machine now has two active steps (S0 and S1). On a Delta DVP this can either be silently tolerated or it can latch a step-conflict alarm depending on firmware. Worst case: the PLC throws a programming error and goes to STOP mode. Best case: nothing visible. **No gate moves.**

```cpp
waitForBottle(plc, 10s);       // polls input 0 = X0 = hardware start button
```

The C++ is reading **X0**, the hardware **start button**, expecting it to mean "bottle present at filling station". X0 is normally not pressed, so the read returns false. After 10 seconds of polling: **timeout, cycle aborts, C++ exits with "[ERROR] Timeout waiting for bottle".**

If by coincidence somebody pushes the green start button on the panel within those 10 seconds, the C++ thinks a bottle has arrived and proceeds — it has not.

### What the operator sees

- HMI screen: still dark.
- Conveyor belt: not moving.
- Pneumatic gates: not moving.
- Fill arm: stays where it was.
- LEDs on PLC: input LEDs flicker as the C++ polls, COM LED blinks during Modbus traffic.
- Pi terminal: a stream of `[STEP X]` lines, then `[ERROR] Timeout waiting for bottle`, then `[FAULT] Cycle failed`, then exit.
- The PLC has had its D0 register touched a few times, possibly had S0..S6 written to (which are state bits the PLC owns), and possibly tripped a step conflict.

### What actually does run

1. **The PLC's own ladder.** It sits in S0 idle waiting for a real start trigger (M10 pulse from the C++, which never comes; or X0 hardware button, which somebody would have to push). The Modbus master to the VFD keeps running, but D504 is zero, so the conveyor frequency setpoint is zero — belt idle even if the VFD enable is high.
2. **The Pi reads sensors.** Inputs 0–5 do read correctly, but mislabelled. So the C++ gets real-but-wrong-meaning sensor data.
3. **The Pi's writes.** Land in the wrong neighbourhood, do nothing useful, occasionally poke STL state bits which is at best ignored and at worst harmful.

### What does NOT run

- The fill cycle does not start, ever. The C++ never writes M10. The hardware start button can start it, but then the Pi has no idea that's what happened and will keep timing out trying to "wait for a bottle" on the wrong input.
- No bottles get fed, filled, or discharged.
- No gate, no arm, no valve actuates from Pi commands.
- No conveyor movement (D504 = 0 unless something writes it).
- No HMI display.
- No fault recovery (the "FaultActive" input is wrong, the "ResetFault" coil writes go to S7 which doesn't exist).
- No batch counter, no recipe, no logging.

### The one-line summary

**Plug the current C++ in and the machine sits there silent while the Pi terminal scrolls timeout errors. Nothing physical moves. Risk: one or two STL state bits get poked and the PLC may flag a programming error.**

To make it work we need:
1. PLC COM1 set to RTU mode (write 0xA6 to D1120 instead of 0x88).
2. The address rewrite in `Coil.h` / `Input.h` / `Register.h` so writes land on M-coils and D-registers the ladder actually reacts to.
3. `main.cpp` rewritten as a supervisor that pushes a recipe, pulses M10, and watches M12 + D506 — instead of micromanaging gates and arm.

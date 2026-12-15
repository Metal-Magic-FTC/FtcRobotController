# Axon turret: encoder setup and tuning

Everything here is for the Axon servo turret (`AryanAxonTurret`), used by the comp TeleOps and the DCI2 / Comp 2 autos.
Angles are degrees from the robot FRONT, + = left (counter-clockwise from above).

Do these in order. Part 1 must be right before tuning means anything.

---

## Part 1: encoder positions (does the angle read correctly?)

**OpMode:** `Aryan Axon Turret Encoder Setup` (BioBuzz Tests). It's a wizard: the screen tells you each step.

Drive the turret with **gamepad1 LEFT STICK X**. Hold **RIGHT TRIGGER** for slow / fine moves. It moves slowly and
ignores the code's limits, so you can reach the real stops. Go gently into them. **BACK** starts over.

| Step | Do this | Press |
|---|---|---|
| 1 | Point the turret **straight out the robot front** (line it up with a square / tile edge) | **A** |
| 2 | Turn it **exactly 180°** so it points straight out the back | **A** if you went RIGHT, **B** if you went LEFT |
| 3 | Turn it **all the way RIGHT**, gently against the hard stop | **A** |
| 4 | Turn it **all the way LEFT**, gently against the hard stop | **A** |

Step 2 sets how many degrees one volt of encoder is (the "ticks to degrees" number). Steps 3 and 4 find the stops.
It measures everything from scratch, so wrong numbers already in the code don't matter.

**At the end** the screen shows what to paste (also in the robot log as `TURRET ENCODER SETUP`):

```
AxonEncoder.java:      TURRET_REVS_PER_SERVO_REV = 1.1636;
AryanAxonTurret.java:  MAX_DEG = 90.0;  MIN_DEG = -270.0;
```

**Then check it:** the angle on the DONE screen uses the NEW numbers. Point the turret front (should read 0), 90° left
(+90) and 90° right (-90). If any is off by more than ~2°, press BACK and redo (usually step 1 or 2 wasn't lined up).

Also on the DONE screen:
- **Encoder direction:** should say "OK". If it says "OPPOSITE", the encoder counts the other way from what the code expects. Don't paste; get it fixed in code first.
- **Stick direction:** stick LEFT must turn the turret LEFT. If it's backwards, `SERVO_REVERSED` is flipped.
- **Readings jumping around:** check the encoder (4th) wire and the analog port.

**Turret position on the robot:** `TurretConstants.TURRET_FORWARD_IN` = how far the turret pivot is in front of the
robot center, inches (negative = behind; currently -4.0). Measure it with a tape: wrong here = aim error that grows as
the robot turns.

---

## Part 2: tuning the turret

### Easiest: the auto tuner

**OpMode:** `Aryan Axon Turret AUTO Tuner` (BioBuzz Tests)

1. Turret pointing out the **front**, robot on the floor and **still**, nothing near the turret (it swings almost all the way round).
2. INIT, START, **hands off** for about a minute. **gamepad1 B** aborts.
3. It finds, in order:
   1. **KS_LEFT / KS_RIGHT**: smallest power that moves the turret each way.
   2. **KV**: spins it at a few steady powers and measures the speed.
   3. **KP**: 30° steps, raising KP until it overshoots, then keeps 60% of the last clean one.
   4. **KD**: same steps, tries more damping, keeps the fastest settle with under 1° overshoot.
4. At the end the screen shows a line like
   `KP = 0.00210; KD = 0.000060; KV = 0.000340; KS_LEFT = 0.0730, KS_RIGHT = 0.0750;`
   Copy those into `AxonTurretController` (same names) and push. They're also in the robot log under `TURRET AUTO TUNE`.
5. After it finishes it holds -90°. Push the turret by hand: it should come straight back without wobbling.

It leaves `MAX_POWER`, `SLEW_PER_SEC` and `TOLERANCE_DEG` alone.

### By hand (to fine-tune after the auto tuner)

**OpMode:** `Aryan Axon Turret Tuner` (BioBuzz Tests). gamepad1: **dpad L/R** pick a gain, **dpad U/D** change it,
**RB** change step size (1/5/10/25%), **LB** turn the selected term on/off.

Think of each gain like this:

| Gain | What it is | Too low | Too high |
|---|---|---|---|
| **KS_LEFT / KS_RIGHT** | The "unstick" push. The Axon ignores small powers. | Small corrections do nothing, turret stops a few degrees short | Turret twitches / buzzes when it should be still |
| **KP** | How hard it pulls toward the target | Slow, lazy, stops short | Overshoots and swings back and forth |
| **KD** | The brake as it gets close | Overshoots | Sluggish, jittery |
| **KV** | Pre-turning while the robot spins, so it doesn't fall behind | Lags behind when the robot turns | Runs ahead |

**Order:**

1. **START = deadband finder.** Sets KS_LEFT / KS_RIGHT for you.
2. **KP:** press **A** (step test). Turn off D with LB. Raise KP until it gets there fast; if it swings back and forth, back off ~30%.
3. **KD:** turn D back on. Press **Y** for bigger steps (45°, 120°). Raise KD until there's no overshoot. Stop when it starts getting sluggish.
4. **KV:** press **X** (track test). Watch "lag": positive = raise KV, negative = lower it. Aim for ~0.
5. **MAX_POWER / SLEW_PER_SEC:** only if big swings are too violent (lower) or too slow (raise).
6. Copy the **PASTE** line into `AxonTurretController`.

**Reading the STEPS lines:** `+15° | rise 0.32s | settle 0.47s | over 0.0° | rings 0`

- **rise**: time to get most of the way there (lower = snappier)
- **settle**: time until it stays within 1° (lower = better)
- **over**: how far past the target it went (want under ~1°)
- **rings**: how many times it swung back and forth (want 0)

Good tune: over under 1°, rings 0, settle under ~0.5 s on 15–45° steps.

---

## Where the numbers live

| What | File |
|---|---|
| KP, KD, KV, KS_LEFT, KS_RIGHT, TOLERANCE_DEG, MAX_POWER, SLEW_PER_SEC | `AxonTurretController.java` |
| Gear ratio (`TURRET_REVS_PER_SERVO_REV`) | `AxonEncoder.java` |
| Stops (`MAX_DEG`, `MIN_DEG`) | `AryanAxonTurret.java` |
| Turret position on the robot (`TURRET_FORWARD_IN`) | `TurretConstants.java` |

The regular comp TeleOps also apply TeleOp-only tweaks (tolerance 1°, a rest zone, softer KD: `TELEOP_TURRET_*` in
`AryansTeleOpRed`). The ODO ONLY TeleOps skip them and run exactly the `AxonTurretController` values.

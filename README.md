# FanGuard: Vibration-Based Fan/Motor Health Monitor (Predictive Maintenance)

**Tier: A (hardware)** · ESP32 · MPU6050 accelerometer (I2C) · LEDs · buzzer

Machines usually **shake more before they break** (unbalanced blade, loose mount, worn bearing).
FanGuard sticks an accelerometer on a fan, **learns what "healthy" vibration looks like**, and then shows:

| LED | Meaning |
|---|---|
| Yellow blinking | Learning "normal" (first 10 s) |
| Green | NORMAL: vibration less than 1.8x normal |
| Yellow | WARNING: 1.8x - 3x normal, check soon |
| Red + beeping | FAULT: 3x normal or more, stop the machine |

Factories call this **predictive maintenance**: fix machines *before* they fail, instead of after.

```
 Fan ── MPU6050 (taped on the fan body) ──I2C──► ESP32 ──► 3 LEDs + buzzer
                                                   └────► Serial Plotter graph (USB)
```

## Parts (approx. ₹)
| Part | Qty | ₹ |
|---|---|---|
| ESP32 DevKit V1 | 1 | 350 |
| MPU6050 module (GY-521) | 1 | 120 |
| LEDs green / yellow / red + 220 Ω resistors | 3 | 15 |
| Active buzzer, push button | 1 each | 30 |
| A small fan: USB desk fan or 12 V PC fan (+ 12 V adapter) | 1 | 0-200 |
| Double-sided tape, a coin + cello tape (to create a fault) | - | 0 |

## Wiring
| MPU6050 | ESP32 |
|---|---|
| VCC | 3V3 |
| GND | GND |
| SDA | GPIO 21 |
| SCL | GPIO 22 |

| Output | ESP32 pin |
|---|---|
| Green LED (+ 220 Ω) | GPIO 25 |
| Yellow LED (+ 220 Ω) | GPIO 26 |
| Red LED (+ 220 Ω) | GPIO 27 |
| Buzzer + | GPIO 33 |
| Button (other leg to GND) | GPIO 14 |

Stick the MPU6050 firmly on the fan's **body/frame** (not the blades) with double-sided tape.

## How it works (short)
1. Read acceleration X, Y, Z **200 times per second** (timestamps, no `delay()`).
2. Take the **length** of the vector `sqrt(x²+y²+z²)`, so mounting direction doesn't matter.
3. Every 1 s compute the **RMS vibration**: how much the signal moves around its average (this removes the constant 1 g of gravity).
4. First 10 s: average those values to get the **baseline** ("normal").
5. After that: **ratio = now / baseline**. Under 1.8 is NORMAL, 1.8 to 3 is WARNING, 3 or more is FAULT.
6. A new level must appear **3 seconds in a row** before the state changes, so one knock on the table doesn't cause an alarm.

## Build and run
1. Arduino IDE: board **ESP32 Dev Module**, no extra libraries.
2. Upload `firmware/fanguard/fanguard.ino`, switch the fan ON, and wait 10 s (yellow blinking → green).
3. Open **Tools → Serial Plotter** at 115200 baud to see the live vibration graph.
4. **Create a fault:** stop the fan, tape a coin to one blade, start it again. The vibration jumps: yellow, then red.
5. Remove the coin, hold the button 2 s to re-learn.

**Unit tests (PC, no hardware):**
```
cd tests
g++ -std=c++17 -I../firmware/fanguard test_vibration_logic.cpp -o test && ./test
# 30 checks passed, 0 failed
```

## Files
| File | Purpose |
|---|---|
| `firmware/fanguard/fanguard.ino` | Hardware: MPU6050 over I2C, 200 Hz sampling, LEDs, buzzer, button |
| `firmware/fanguard/vibration_logic.h` | The brain: RMS window, learning, thresholds, debounce |
| `tests/test_vibration_logic.cpp` | 7 tests with a simulated fan (healthy, unbalanced, knock, quiet) |

## Honest limits
- It compares against the fan's **own** normal, so it detects *change*, not the exact cause.
  Finding the cause (bearing vs imbalance) needs frequency analysis (FFT): a good "next step".
- 200 Hz sampling sees vibrations up to 100 Hz (Nyquist). That's fine for fans (about 15-50 Hz), not for very fast machines.

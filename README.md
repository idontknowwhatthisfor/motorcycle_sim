# motorcycle_sim

A Ducati Panigale V4 you can ride round a 5.4 km circuit. The engine, clutch, gearbox, quickshifter,
exhaust and sound are [engine_simulator](../engine_simulator)'s `v4`, used unchanged and stepped at
40 kHz; everything from the rear sprocket back to the rider is here.

![riding](docs/ride.png)

## Run

Put this folder next to `engine_simulator` (or pass `ENGINE_SIM=/path`). Needs a C++20 compiler and SFML 3.

```sh
make run          # ride
make test         # the physics checks, about 25 s
./motorcycle_sim --demo       # watch the demo rider
./motorcycle_sim --tuned      # engine_simulator's race-exhaust V4 with taller gearing
./motorcycle_sim --help
```

Hold **Enter** to start the engine, **E** for first gear, **W** to go. **F1** lists every key.

| Key | Does |
|---|---|
| W / S / Space | throttle, front brake, rear brake |
| A D | lean. Hold Shift for half of any of these |
| E / Q / N, C | gear up / down / neutral, clutch lever |
| T | quickshifter (default) / automatic / manual clutch, which stalls |
| Y | steer by lean (default) / by bar torque: you countersteer |
| 1 2, 3 4, 5, 6 | traction control, wheelie control, ABS, engine brake control |
| V, X, K, L | camera, see through to the V4, racing line, time of day |
| R, Backspace, F | back on track, back to the grid, demo rider |

A gamepad should work (stick, triggers, A / X to shift) but has not been tried on real hardware.

## How it rides

`src/bike.hpp` is a six-degree-of-freedom bike with steering, fork, swingarm and wheel spin, at 2 kHz.
Countersteering, wheelies, stoppies, low-sides and the front tucking are not scripted; they come out of:

- torus tyres with camber thrust, combined slip, relaxation and temperature (`src/tyre.hpp`)
- gyroscopic moments of both wheels and the backwards-turning crank
- load transfer, fork dive, chain squat, brake torque steering the bars when leaned
- cornering ABS, traction and wheelie control acting only on pressure and fuel

The rider (`src/rider.hpp`) steers with torque on the bars, with gains from an LQR designed for this bike
at every speed and lean. The one helping hand: at walking pace the rider's balance and a foot hold it up.

## Against the real bike

| | Simulated | Measured |
|---|---|---|
| 0-100 km/h | 3.3 s | 3.4 s (MOTORRAD 2018) |
| 0-140 km/h | 4.5 s | 4.9 s (MOTORRAD 2018) |
| 0-200 km/h | 6.8 s | 7.1 s (MOTORRAD 2018) |
| top speed | 291 km/h | 299 (Ducati's figure) |

It is a little quicker than the real one. Braking (100-0 in 40 m) has no measured V4 figure to check
against. Wheelbase, rake, trail and weight are published; CG height, inertias, tyre coefficients and
suspension rates are estimates, marked in `src/params.hpp`.

![see through](docs/engine.png)

## Layout

`src/` physics, rider, circuit, sound, tests (no window needed) · `app/` window, renderer, models, HUD.
All models are built in code; the font and the V4's mesh come from engine_simulator (mesh: from
"Inline-4 Engine" by rafaelaraujo55, CC-BY-4.0).

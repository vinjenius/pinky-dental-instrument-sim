# Weak-link study results

## Error budget

| source | max tip error under 0.5 N side load [mm] | tracking RMS (RSS share) [mm] |
|---|---|---|
| Cable stretch (0.3 mm rope) | 1.038 | 0.064 |
| Gearhead backlash (assumed 0.8 deg) | 0.215 | 0.202 |
| Rod bending + guide play @ full reach | 0.043 | 0.000 |
| Push-wire compliance | 0.000 | 0.002 |
| Tremor filter (lag + residual tremor) | 0.136 | 0.388 |
| Actuator speed cap | 0.000 | 0.019 |
| Pinky pressure crosstalk (after comp.) | 0.001 | 0.006 |
| Servo / other residual | 0.055 | 0.055 |

## Fix comparison

| fix | tip err under 0.5 N [mm] | tracking RMS [mm] | joint stiffness [mN·m/°] | neck width [mm] | cost | complexity | sterilisability |
|---|---|---|---|---|---|---|---|
| A  baseline: 0.3 mm cable, r 2.5, 4.5 N lock | 1.514 | 0.432 | 4.6 | 6.0 | 1x | low | ok (cable in sealed head) |
| B  0.45 mm cable | 0.890 | 0.431 | 10.4 | 6.0 | 1x | low | ok; D/d=11 -> fatigue |
| C  0.6 mm cable | 0.684 | 0.430 | 18.5 | 6.5 | 1x | low | ok; D/d=8 -> poor fatigue |
| D  pulley r 3.5 mm (0.3 cable) | 0.958 | 0.431 | 9.1 | 8.0 | 1x | low | ok |
| E  low preload 1.5 N (slack check) | 1.812 | 0.432 | 4.6 | 6.0 | 1x | low | ok |
| F  high preload 9 N | 1.514 | 0.432 | 4.6 | 6.0 | 1x | low | ok; more creep/friction |
| G  joint encoder + closed loop (0.3 cable) | 0.246 | 0.334 | 4.6 | 7.0 | +$15-40 | med (magnet+sensor+wires) | sensor must be sealed / autoclave-rated |
| H  0.45 cable + encoder | 0.234 | 0.334 | 10.4 | 7.0 | +$15-40 | med | sealed sensor |
| I  micro bevel gear 1:2 + torque shaft | 0.725 | 0.452 | 19.2 | 8.0 | +$30-80 | high (gears, concentric shaft thru roll) | poor: lubricated gears in head |
| J  worm 20:1 at joint (self-locking) | 0.351 | 0.391 | 87.3 | 8.5 | +$40-100 | high | poor: lubricated worm; DLC dry-run needed |
| K  rigid push-rod + crank (pinned) | 0.763 | 0.485 | 21.8 | 6.5 | +$10-20 | med (swivel at roll axis) | good: no rope, few crevices |
| L  push-rod + flexure pivots + encoder | 0.240 | 0.334 | 21.8 | 7.0 | +$25-60 | med-high | good + sealed sensor |

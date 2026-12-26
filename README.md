# Quadcopter and hexacopter flight dynamics

[![tests](https://github.com/sewonzion86/multirotor-flight-dynamics/actions/workflows/tests.yml/badge.svg)](https://github.com/sewonzion86/multirotor-flight-dynamics/actions/workflows/tests.yml)
[![simulink](https://github.com/sewonzion86/multirotor-flight-dynamics/actions/workflows/simulink.yml/badge.svg)](https://github.com/sewonzion86/multirotor-flight-dynamics/actions/workflows/simulink.yml)

A multirotor flies by changing nothing but the speed of its motors. I derived the equations of motion, built them in Simulink with a controller and a motor mixer, and then wrote the whole system a second time in Python to check it.

**[Fly the quadcopter in the browser](https://sewonzion86.github.io/#quad)**

![Quadcopter flying to a point 3 m north and 2 m east](images/flight_to_a_point.gif)

*The improved controller flies to a point and stops there. The vehicle is drawn at twice its real size.*

## Built step by step in Simulink

![Simulink model of the quadcopter](images/simulink_model.png)

*The quadcopter. Left: height, roll, pitch, yaw and the two sideways motions. Right: one branch for each motor, which adds up its thrust and turns it into a speed.*

| Model | What it can do |
|---|---|
| `drone_hover_1dof` | Climb to 2 m |
| `roll_drone2dof` | Climb and roll |
| `drone_roll_hover_pitch` | All six degrees of freedom, four motors |
| `hexa_copter_dof6` | The same with six motors. Only the mixer had to change |
| `quadcopter_corrected`, `hexacopter_corrected` | Both vehicles without the errors below |

## What the check found

| | First models | Python check | Corrected models |
|---|---:|---:|---:|
| Motor speed in hover, quadcopter | 621 rad/s | 621 rad/s | 621 rad/s |
| Motor speed in hover, hexacopter | 507 rad/s | 507 rad/s | 507 rad/s |
| Overshoot in height | 24.5% | 24.5% | 24.5% |
| Sideways drift in 9 s at a tilt of 0.1 rad | 18.6 m | 39.7 m | 39.7 m |

The curves for height and attitude looked right, so I nearly stopped there. The drift did not match, and that led to three errors:

1. **The sideways motion left out the mass**, and its sign was reversed.
2. **The yaw term of the quadcopter mixer was upside down**: 0.038 instead of 6.5.
3. **Some wires in both mixers came from the wrong controller.** The roll controller was not connected at all, so the left and right motors followed pitch. The scopes could not show this, because the motor speeds are calculated on the side and do not act on the vehicle. I found it by following every wire with a program.

`correct_models.m` makes these changes and saves the corrected models. `check_models.m` flies all of them and compares the forces of the motors with the forces that the controllers ask for. A GitHub server repeats both after every change. It also flies the first quadcopter again and gets exactly the flight that I saved on 5 September 2026.

![Step response before and after the controller change](images/step_response.png)

The improved controller takes the derivative from the measured turn rate, not from the error. This removes the overshoot and keeps every motor below 1.8 N.

## Run it

In MATLAB (R2024b or newer, with Simulink):

```matlab
addpath matlab
run_maneuver('roll');       % or all, climb, pitch, yaw
animate_quad
```

In Python:

```bash
pip install -r requirements.txt
cd python
python multirotor.py          # mixer matrices, step responses, motor speeds
python -m pytest -q
python make_animation.py      # redraw the animation
```

| Path | Content |
|---|---|
| `simulink/` | The six models |
| `matlab/correct_models.m`, `check_models.m` | The corrections and the test of all models |
| `matlab/run_maneuver.m`, `animate_quad.m` | Fly a manoeuvre and watch it in 3D |
| `matlab/animate_climb.m`, `animate_attitude.m` | My first flights, in plain MATLAB |
| `python/multirotor.py` | Full equations of motion, mixer and controller, for any even number of motors |
| `python/test_*.py` | Tests of the Python model and of the Simulink results |
| `data/` | The flight saved from Simulink, and those of the corrected models |
| `reports/multirotor-flight-dynamics-report.pdf` | The full report |

## Limits

- The air is still, and drag on the body and the rotors is left out.
- The motors follow their commands at once.
- In Simulink the motor speeds do not act back on the vehicle. In Python they do.
- Euler angles are used, so the model fails near a pitch of 90°.

---

Sewon Zion S, B.E. Aeronautical Engineering. More projects: [github.com/sewonzion86](https://github.com/sewonzion86)

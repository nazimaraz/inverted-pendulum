# Inverted Pendulum

A cart-pole simulator with a cascaded PID controller, energy-based swing-up and
swing-down, an extended Kalman filter estimating the state from sensors a real rig
would actually have, and a live tuning UI. C++23, raylib for rendering, Dear ImGui
for the panel.

![The simulator a moment after swing-up, with the pole caught upright and the
cart being walked back to its target. The pale loop behind it is the trail left
by the pole tip while it was pumping.](docs/screenshot.png)

![Swing-down mid-descent: the same energy law aimed at the bottom instead, the
cart braking leftward as the pole comes over.](docs/swing-down.png)

A walkthrough of all of this in plain language, with the physics, the controller
and the filter ported to JavaScript so every figure on the page is a live
simulation rather than an animation, is in [`docs/explainer.html`](docs/explainer.html).
Open it in a browser; nothing to build. Each section carries the mathematics
behind it behind a toggle.

## Build

Dependencies live in `dependencies/` as git submodules, so clone recursively:

```bash
git clone --recursive <url>
```

Already cloned without it? `git submodule update --init --recursive`. The build
stops with that exact instruction rather than failing somewhere inside CMake.

```bash
cmake -S . -B build && cmake --build build -j
```

Nothing to install beforehand, and nothing is fetched at configure time —
raylib, Dear ImGui and rlImGui are all built from the pinned submodule
checkouts.

```bash
./build/bin/inverted_pendulum
```

Pass `-DIP_BUILD_GUI=OFF` to build the control core on its own. That path skips
raylib, Dear ImGui and rlImGui, so it needs no graphics stack — only the EnTT
submodule.

The estimator's checks build either way and run headless:

```bash
./build/bin/estimator_check
```

They compare the filter against the raw sensor it is built on, run the balance
loop on all three feedback paths, and exit non-zero if any of it regresses. The
numbers quoted further down are that program's output.

### Dependency versions

| | pinned at | why |
|---|---|---|
| raylib | `5.5` | |
| Dear ImGui | `v1.92.7` | |
| rlImGui | branch `RL55ImGui19207` | |
| EnTT | `v3.16.0` | core only; the GUI-off build still needs it |

ImGui 1.92 replaced the font atlas API, so the backend and the ImGui version
have to be matched — that rlImGui branch exists specifically for this pair.
Bumping one submodule without the others is how you get a build that fails
inside someone else's header.

## Controls

| | |
|---|---|
| `space` | pause / resume |
| `.` | single step while paused |
| `R` | reset the current scenario |
| `←` `→` | flick the pole |
| `1` `2` `3` `4` | off / balance / swing-up / swing-down |
| `F` | cycle what the controller is fed: true state / raw sensors / EKF |
| click | move the cart's target |

`F` is the interesting one. Press it while the pole is balancing and step through
to raw sensors: it falls over inside a second.

## How the control works

```
x_ref ─→ [position PID] ─→ θ_ref ─→ [angle PID] ─→ force ─→ plant
              ↑                          ↑                    │
              └────────── x ─────────────┴───────── θ ────────┘
```

**Inner loop — angle.** Runs at 200 Hz and does the actual balancing. To hold a
pole leaning right, the cart has to accelerate right and get back underneath it,
so the force follows `+(θ − θ_ref)`. A standard PID computes `setpoint −
measurement`, so the force is the negation of its output; the gains stay
positive and mean the intuitive thing.

**Outer loop — position.** Roughly ten times slower. Holding a lean of `θ`
requires a steady cart acceleration of `g·tan θ`, so to drive the cart right you
command a rightward lean: `θ_ref = +Kp·(x_ref − x)`, clamped to a few degrees.
The cart visibly darts the *wrong* way first — the plant is non-minimum phase
from force to position, and that undershoot is real, not a glitch.

**Swing-up and swing-down are the same law.** Åström–Furuta energy regulation.
Measuring the pole's energy against the upright, differentiating along the
equations of motion gives

```
dE/dt = −c·ω² − m·l·ω·cos θ · ẍ
```

so commanding `ẍ = k·(E − E_target)·sign(ω·cos θ)` drives `E` to the target from
either side — it *pumps* while the pole is short of it and *brakes* once it is
past. Swing-up aims at `E = 0` (the upright); swing-down aims at
`hanging_energy() = −2mgl`, where the error can only ever be positive, so the
same expression only ever removes energy.

What differs is what happens at each end.

*Swing-up* hands over to the PID once the pole is inside the capture cone and
not flying through it — with the integrator reset, because it has been watching
a very different signal until that moment.

*Swing-down* needs three stages, and the middle one is the only one the energy
law can do:

1. **Topple.** From a balanced start the energy law is helpless. Energy leaves
   the pole only through `−m·l·ω·cos θ·ẍ`, which is *identically zero* at ω = 0
   no matter how hard the cart is driven — and the sign term flips the instant
   the pole picks a direction, so the cart shoves it straight back. It gets a
   deliberate shove instead, latched to one direction until the pole is over.
2. **Brake.** Energy regulation down to the hanging energy.
3. **Damp.** Near the bottom the energy error is quadratic in the swing
   amplitude (`E − E_hang ≈ ½I_pω² + ½mgl·φ²`), so braking authority dies as
   amplitude *squared* while the oscillation only decays linearly — on its own
   it leaves the pole rocking gently for ever. A linear rate damper, with its
   gain derived from the plant to hit a chosen damping ratio, actually stops it.

From perfectly balanced, swing-down parks the pole hanging and still in about
**5 s**, using 60% of the track. Left to friction alone the same pole rings for
**over five minutes**.

The PID itself is parallel-form with the three corrections a working
implementation needs: derivative on measurement (no derivative kick), a
low-pass on that derivative, and conditional integration so the integrator does
not wind up against the force limit.

## What the controller is actually allowed to see

Everything above assumes the controller knows `x`, `v`, `theta` and `omega`. A
simulator hands those over for free, which is the single biggest way a working
simulation can still be misleading: on hardware there is no velocity signal at
all, and no clean angle either. There is a quantised encoder on the cart, and an
IMU on the pole giving one noisy angle and one biased rate.

So the plant feeds three different things and `F` switches between them:

| feedback | upright after 30 s | RMS angle | RMS force | cart drift |
|---|---|---|---|---|
| true state | yes | 1.218° | 0.962 N | 0.001 m |
| raw sensors | **fell** | — | 15.0 N (saturated) | −1.199 m |
| EKF estimate | yes | 1.417° | 1.249 N | 0.015 m |

The filter gets within 16% of the RMS angle that perfect state feedback achieves,
on sensors with a 0.5 mm encoder step, 0.8° of accelerometer noise and a gyro
with 2.5°/s of bias that will not sit still.

**The raw path does not fail because of noise.** That was the surprise worth
keeping. Set the gyro bias to zero and it still falls, in the same way, at the
same time — the fatal term is the accelerometer.

An accelerometer does not measure tilt. It measures specific force, and tilt is
inferred from where it thinks "down" is. Accelerate the cart right at `a` and the
inferred angle is wrong by about `a/g` in the *leaning left* direction — up to
50° of apparent tilt under a 15 N actuator.

The failure that follows is not a sign flip, which is what it looks like from the
outside. It is an algebraic loop: the controller's own output is inside its own
measurement. In balance mode the loop reads only `x` and `theta`, so with
`theta_acc ≈ theta − x¨/g` and `x¨ ≈ F/m_eff`,

```
F = Kp·theta_acc = Kp·(theta − F/(m_eff·g))   =>   F = Kp·theta / (1 + Kp/(m_eff·g))
```

and `1 + Kp/(m_eff·g) = 1 + 62/(1.05·9.81) = 7.0`, where `m_eff = det/I_p` is the
1.05 kg the cart actually presents, not the 1.2 kg of total mass. The effective
proportional gain is divided by seven, and seven is enough: feed the loop a clean
angle but scale `Kp` down by that factor and it still drops the pole, at 4.0 s.

What takes it from 4.0 s to 0.46 s is the derivative term, which differentiates
the same contaminated signal. Feed `Kd` the true angle and leave everything else
corrupted, and the fall moves back out to 6.9 s.

Isolating the raw path one sensor at a time, each run 30 s from the same nudge:

| what is made perfect | result |
|---|---|
| nothing — raw throughout | fell at 0.46 s |
| the accelerometer's tilt corruption only | **stayed up**, 1.68° RMS |
| cart velocity only | fell at 0.47 s |
| gyro only | fell at 0.46 s |
| encoder only | fell at 0.46 s |

One row carries it. The others change nothing, which is the cleanest statement of
where the problem is.

**And raising the gain does not rescue it.** The divider is itself proportional
to `Kp`, so the effective gain saturates:

```
lim(Kp -> inf)  Kp / (1 + Kp/(m_eff·g))  =  m_eff·g  =  10.30 N/rad
```

`Kp = 10000` yields 10.29. That is a hard ceiling on what the loop can ever see
through this sensor. Feed it a clean angle and the plant needs about 14 N/rad to
stay upright at all; at the ceiling itself, 10.30, it falls at 3.8 s. **The
requirement sits above the ceiling**, so no value of `Kp` closes the gap. The
problem is not that the gain is mistuned — it is that the sensor is inside the
loop rather than outside it.

### The filter

An extended Kalman filter over `[x, v, theta, omega, gyro bias]`. Three choices
worth defending:

**Prediction runs the plant's own RK4 step**, not a linearisation about the
upright, so the filter stays valid through a full swing-up rather than only near
the top. The Jacobian comes from central-differencing that same step — eight
extra integrations per cycle, which is nothing at 200 Hz — so the filter cannot
quietly drift out of sync with the model the way a hand-derived linearisation
does the first time someone changes the plant.

**Corrections are applied one scalar sensor at a time.** The innovation
covariance is then a scalar, so there is no matrix inverse anywhere in the
filter, and sensors arriving at different rates need no special case: you correct
with the ones you have. There is no linear-algebra dependency in the project as a
result — the whole filter is a 5×5 array and three loops.

**The gyro bias is a state, not a calibration constant.** The accelerometer and
the encoder are absolute references; the gyro is not. Estimating the offset
alongside the rate is what makes the pair separable. Deleting that one state,
changing nothing else, takes the angle error from **0.191° to 4.674° RMS** — a
factor of 25 — because the offset then has nowhere to go and the gyro spends
every cycle arguing with the accelerometer instead of being believed. Bias walk
is why calibrating once at boot and subtracting the number for ever is not the
same thing: the filter starts believing the bias is zero against a rig that has
2.5°/s, and is within **0.35°/s** of the truth twenty seconds later.

Through a full swing-up and catch, against the raw accelerometer it is built on:

| | RMS | peak |
|---|---|---|
| raw accelerometer tilt error | 14.174° | 90.801° |
| EKF angle error | 0.184° | 1.174° |

The wind slider is deliberately outside the filter's model. Use it to watch the
innovations lean off zero — that is what an unmodelled disturbance looks like
from inside a Kalman filter, and it is the signal you would actually have on
hardware when something is wrong and you cannot see the truth.

## Five things that are easy to get wrong

**`F = (M+m)·a` does not give the cart an acceleration of `a`.** The energy law
commands a cart acceleration, and the obvious conversion to force ignores the
pole's centrifugal and gravity reactions on the cart. The pumping term keeps the
right sign but gets the wrong magnitude, and the swing settles into a limit
cycle tens of degrees short of the top — it looks like a tuning problem and is
not one. `Controller::swing_up_force` inverts the cart equation exactly instead.

**Centering fights the final approach.** The pumping term is proportional to the
*remaining* energy error, so it shrinks to nothing exactly when the swing matters
most. A constant cart-centering term then wins that last stretch and the pole
stalls a few degrees short, swing after swing. It is faded out as the pole nears
the top.

**A cart loop near the pole's own frequency drives it instead of settling it.**
Hanging, the pole is a lightly damped oscillator at about 4.3 rad/s. The first
swing-down that worked put the cart return at 2 rad/s — only a factor of two
away — and the pair locked into a limit cycle that never settled, with the cart
swinging ±0.9 m for ever. The cart return is written as an explicit bandwidth in
rad/s precisely so that separation is a number you can see rather than a pair of
magic coefficients.

**Accelerometer tilt is not an angle measurement.** Covered above, and the only
one on this list that no amount of controller tuning fixes. A balance loop fed
inferred tilt is being lied to in proportion to its own control effort, so the
sensor sits inside the loop rather than outside it and divides the loop gain by
seven. Raising `Kp` to compensate does not work either, since the divider is
itself proportional to `Kp`. It needs an estimator that knows what the cart was
commanded to do.

**A soft end-stop barrier has to damp, not just push.** Energy braking does not
care where the cart is, so swing-down needs something to keep it on the rail. A
pure position barrier is a spring, and a spring with nothing to dissipate into
bounces the cart off the end of the track for ever. The barrier resists motion
*toward* the stop as well, and only in that direction, so it never fights the
return.

## Layout

Three targets. `ip::core` is the plant, the controller and the estimator;
`ip::simulator` is the window around them; `estimator_check` is the headless
check. Each owns a `source/` root, so includes are folder-qualified from it —
`#include "control/controller.hpp"`.

```
source/
├── core/                       ip::core      -> libpendulum_core.a
│   └── source/
│       ├── physics/            pendulum.{hpp,cpp}    cart-pole dynamics, RK4
│       │                       sensors.{hpp,cpp}     the accelerometer tilt model
│       ├── control/            pid.hpp               the PID controller
│       │                       controller.{hpp,cpp}  cascade, swing-up/down, handoffs
│       │                       estimator.{hpp,cpp}   the EKF
│       ├── simulation/         simulation.{hpp,cpp}  fixed-step loop, feedback routing
│       │                       sensor_suite.{hpp,cpp} noise, quantisation, bias walk
│       │                       scope.hpp             ring buffers for the plots
│       └── entity/             world.hpp/.cpp        registry owner, entity creation
│                               components.hpp        Name, Transform
├── validate/                   estimator_check -> bin/estimator_check
│   └── source/main.cpp         the headless checks
└── simulator/                  ip::simulator -> bin/inverted_pendulum
    └── source/
        ├── main.cpp
        └── application/        application.{hpp,cpp} raylib rendering, the ImGui panel

cmake/
├── options.cmake               shared compile options, ip::options
├── submodules.cmake            ip_require_submodule() guard
└── dependencies/*.cmake        one file per third-party target

dependencies/                   the submodules themselves
```

`sensors.hpp` is deliberately in `physics` rather than next to the noise model:
the truth-side sensor simulation and the filter's measurement model are the same
function, so the two can never drift apart on what the sensor means. The one
place a sensor model is allowed to be wrong is about noise, not about physics.

`core` has no windowing dependency, so the control loop cannot quietly start
depending on frame timing — `-DIP_BUILD_GUI=OFF` builds it alone, needing only
the EnTT submodule and no graphics stack. The controller and the filter are both
in there, neither allocates, and between them they pull in only `<array>`,
`<algorithm>`, `<cmath>` and `<numbers>` — which is roughly the shape they would
need to be in to go to a microcontroller.

## Defaults, and retuning

The shipped gains are tuned for the default plant: a 1 kg cart, a 0.2 kg / 0.8 m
uniform rod, a 15 N actuator, and a 200 Hz control loop. That puts the inner loop
at roughly 8 rad/s with ζ ≈ 0.8, and the outer loop about eight times slower.

Changing the plant sliders invalidates that tuning, which is the honest
behaviour rather than a bug — a longer pole falls more slowly and wants less
gain, a heavier cart wants more. "Restore default gains" puts them back.

The sensor defaults are chosen the same way, but downward: a 0.5 mm encoder step,
0.8° of accelerometer noise, and a gyro with 2°/s of noise over 2.5°/s of
wandering bias. Those are cheap parts, not good ones, because a filter that only
works on good parts has not been tested. The filter's own sigmas are separate
sliders on purpose — telling it the wrong thing about its sensors is one of the
more instructive ways to break it.

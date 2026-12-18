# Enginio2D

A four-stroke engine simulator: crank-angle thermodynamics, rigid-body crank
dynamics, and an exhaust note synthesised from the simulated port flows — with
a full editor, so the engine is something you specify rather than something
that ships fixed. SFML 3.1.0 for graphics and audio.

## Build

CLion: just open the folder — `SFML_DIR` defaults to `deps/SFML/lib/cmake/SFML`.
The SFML DLLs are copied next to the executable after each build.

Otherwise run `build.bat`, which loads the MSVC environment and uses the CMake
and Ninja that ship with Visual Studio, then launches the app. `build.bat norun`
builds only. (Its `VS` variable is a hard-coded install path; edit it if Visual
Studio lives somewhere else on your machine.)

By hand, with CMake and Ninja on `PATH`:

```
cmake -S . -B build -G Ninja -DCMAKE_BUILD_TYPE=RelWithDebInfo && cmake --build build
```

(Windows PowerShell 5.1 has no `&&` — separate the commands with `;` or run them
one at a time.)

### macOS and Linux

On macOS (Apple Silicon) SFML 3.1 is vendored in `deps/SFML-macos` as arm64
dylibs, and CMake finds it there by default, so CLion only needs the folder
opened. The executable links them through its rpath; nothing is copied. An
Intel Mac or Linux needs its own SFML 3.1 build: install it into
`deps/SFML-macos`, or pass `-DSFML_DIR=<prefix>/lib/cmake/SFML`.

```
cmake -S . -B build -G Ninja -DCMAKE_BUILD_TYPE=RelWithDebInfo && cmake --build build
```

The physics runs at the audio sample rate, so Debug builds are optimised too
(`/O2` with MSVC, `-O2` with clang and gcc): an unoptimised build will not keep
up with the audio thread. CLion's default `cmake-build-debug` is a Debug build,
so this matters there. At `-O0` the regression harness alone takes about five
times as long.

## Controls

| Key | Action |
| --- | --- |
| `Tab` | open / close the engine editor |
| `W` / `Up` | throttle (ramps like a pedal, not a switch) |
| `Down` / `B` | brake |
| `C` / `Ctrl` | clutch |
| `S` | starter motor |
| `Q` / `E` | shift down / up |
| `0`-`8`, `N` | select gear directly (0 or N is neutral) |
| `-` | reverse (or `Q` from neutral) - only at a standstill |
| `I` | ignition on/off |
| `L` | hold for slow motion (crank and exhaust note both slow down together) |
| `R` | start / stop recording the sound to `recordings/*.wav` |
| `F11` | fullscreen |
| `Esc` | quit |

Hold `S` for a moment, and it fires and settles to idle.

**The clutch is yours.** Nothing feeds it in for you, so pulling away is the
job it actually is: hold `C`, select first, come off `C` while opening the
throttle. Let it home at idle against a stationary car and the engine stalls,
which is the correct answer. Drop it at 6000 rpm and the tyres go instead.
The gearbox will not accept a gear until the pedal is far enough down to free
the gearset — the **GRIND** lamp says that is what just happened.

Or shift **without the clutch**, the way a racer or a motorcyclist does. The
lever can be preloaded at any time; the gear comes out the moment the torque
through it passes zero (lift off, or hit the limiter), and the new one drops in
once the engine is within about 250 rpm of the speed it will ask for. Upshifts
look after themselves as the revs fall; a downshift needs a blip of throttle to
bring them up. Miss, and it grinds - audibly - and leaves you in neutral.

### Controllers

Pads, wheels and pedal boxes are read through SFML's joystick interface and
work alongside the keyboard: whichever is asking for more of a pedal wins, so
neither has to be switched off. Throttle, brake and clutch are analog, which is
most of the point — a clutch is very hard to feather with a key.

Bindings are guessed from what the device reports when nothing is being
touched, which is enough to tell an Xbox pad (both triggers sharing one axis,
pulling opposite ways) from a DualShock (a trigger each, resting at the bottom
of their travel) from a wheel. Anything the guess gets wrong is fixed in the
**Controls** tab of the editor: press **Rebind**, move the control you want,
and it takes the direction you moved it as "fully pressed". The same tab shows
every axis and button the device is reporting live, which is the fastest way to
find out whether a control is being seen at all.

**Save bindings** writes `controls.json` beside `presets/`, and it is read at
startup. It is a per-person file, not part of an engine design.

## The editor

`Tab` opens it over the running engine, which keeps idling behind the panel.
Drag a slider, or roll the wheel over any control; hold `Shift` for fine steps.
With **live apply** on, the engine is rebuilt about a fifth of a second after
you stop moving a control, so you hear what you changed. Turn it off and
changes wait for **Apply**.

Ten tabs, grouped the way an engine is actually specified:

- **Layout** — inline, V, flat/boxer or W; 1 to 16 cylinders; bank angle; and
  the crank: even-fire, crossplane, or odd-fire on shared pins. A chart shows
  when each cylinder fires over the 720 degree cycle, coloured by bank.
- **Bottom end** — bore, stroke, rod ratio, compression, reciprocating mass,
  flywheel inertia, with displacement, bore/stroke ratio and mean piston speed
  at the limiter reported back.
- **Head & valves** — OHV, SOHC, DOHC, desmodromic or pneumatic; one to three
  intake and exhaust valves; valve material; head diameters and lift ratio;
  cam duration and centreline for each; profile aggressiveness; port work; and
  a cam phaser, with where it locks at idle. It reports LSA, overlap,
  IVO/IVC/EVO/EVC and the speed at which the valves stop following the cam.
- **Fuel & spark** — twelve fuels, spark maps, burn duration, ignition delay,
  lambda at light and full load, knock control, redline and idle speed.
- **Fuel & spark** also carries the **fuelling system**: a carburettor meters on
  airflow and richens as that rises, with no correction and a lean spot the
  instant the throttle opens; injection holds the lambda it is given; direct
  injection holds it and evaporates the whole charge in the bore.
- **Cooling, oil & friction** — liquid, air or oil cooling; grade, running and
  start temperature, friction scale, accessory drag. Air cooling runs the
  chamber walls far hotter, which costs charge density and power per litre.
- **Induction** — throttle bore, plenum volume, runner length and diameter,
  and a turbo, roots blower or centrifugal blower with boost, spool, lag and
  intercooler effectiveness. It reports how long the runner's wave takes to
  return, in milliseconds and in crank degrees at the redline.
- **Exhaust** — header style, primary length and diameter, collector volume,
  and muffler. Both flow and sound follow.
- **Drivetrain** — up to eight ratios, final drive, and the car: mass, drag
  area, wheel radius, brakes, tyre grip, how much of the weight sits over the
  driven wheels, which end is driven, CG height over wheelbase, wheel inertia
  and transmission efficiency. Torque beyond what the contact patch can hold
  spins the tyre instead of accelerating anything. The clutch has its capacity
  and its bite band: where in the pedal travel it is fully home and where it
  lets go, which is what a launch is feathered on. Top speed per gear is listed.
- **Controls** — what each pedal and button on a connected device is bound to,
  with a live reading beside every one, a dead zone, a clutch travel curve, and
  the raw axes and buttons the device is reporting. Not part of an engine
  design: it saves separately to `controls.json`.
- **Appearance** — theme, accent hue, block and cam-cover colour, and which
  views to show. These apply instantly and never rebuild the engine.

Twenty-two **presets** ship with it. Twelve are generic engines: a stock 2.0
four, a crossplane V8, a 600cc superbike, a blown methanol drag motor, a turbo
diesel, a 45-degree V-twin, a hydrogen six and so on. The other ten are real
machines tuned against published figures: the Ducati Monster 900, S4R and
S4RS, a Fiat Cinquecento Sporting and Panda 100HP, the Ferrari F40 and Enzo,
a 997 Porsche 911 Carrera, a 2022 Yamaha MT-10 and a 2018 Ducati Panigale V4.

They are **files, not code**: `presets/*.json`, read at startup in filename
order, which is why they are numbered. Edit one in a text editor, drop a new one
in the folder, or send one to somebody - no rebuild involved. The compiled-in
table is kept only as a fallback for a build that cannot find the directory, and
the editor says which it is using. Regenerate the files from that table with

```
build\enginio_validate.exe --export-presets presets
```

**Assignments** opens `exercises/*.json`: a starting preset, a set of fields
that may not be touched, and targets the dyno or the design summary has to
meet. Seven ship, roughly in order of difficulty: more low-end torque, fix the
cruiser's valve float, move the 2.0's power peak up, cut the flat-plane V8's
overlap without losing its power, 80 kW from the Panda without a turbo, more
torque from the diesel at the same boost, and 60 kW a litre from the
Cinquecento. Each one is checked to fail from its start and to have at least
one solution. The metrics an objective can name are the dyno peaks,
`specificOutput` (kW per litre) and everything in the design summary, such as
`overlap`, `lsa` or `valveFloatRpm`.

A design is one flat JSON object, one field per line, so it reads, diffs and
hand-edits cleanly and anything else can generate one:

```json
{
  "format": "enginio2d-design",
  "version": 1,
  "name": "Ducati Monster 900 (1993)",
  "bore": 92,
  "stroke": 68,
  ...
  "gears": [2.466, 1.765, 1.35, 1.091, 0.958, 0.857, 0.8, 0.75]
}
```

There is no preset dropdown any more - it was a second way of opening the same
files, kept in its own order and needing its own list. The editor header shows
the engine's title instead, and **PRESETS** and **DESIGNS** open the browser in
either folder. In the listing each file shows the title the engine gives itself
alongside its filename, so the list reads as engines rather than as paths.

**FILES** opens a browser over the editor: it walks directories, shows sizes and
dates, and opens, saves, deletes and makes folders. Designs go in `designs/` by
default and presets live next door in `presets/`, but both are just paths and
you can keep engines wherever you like. Older key-per-line `.eng` files still
load.

### The dynamometer and the part-load map

**Dyno pull** sweeps a private copy of the engine on a worker thread, holding
each speed with an ideal brake at wide-open throttle, waiting for the manifold,
the pipes and the turbo to settle, and averaging the torque the brake absorbs.
The curve draws itself as the sweep runs.

**Part load** sweeps speed against throttle opening instead, and records what
the engine burns in each cell. Wide-open throttle is not where anything is
driven; this is the map an engine is actually judged on - where the efficient
island sits and how big it is.

This is the honest answer to "how much power does it make": power is not a
number you set, it is what the geometry, the cam, the fuel and the boost add up
to. What the presets produce:

| Preset | Peak power | Peak torque |
| --- | --- | --- |
| Stock 2.0 inline-4 | 92 kW at 5800 | 200 N m at 3100 |
| Turbo 2.0 inline-4 | 198 kW at 5800 | 419 N m at 3000 |
| Crossplane 5.0 V8 | 238 kW at 5900 | 505 N m at 3300 |
| Flat-plane 4.5 V8 | 314 kW at 8000 | 445 N m at 3000 |
| Race 6.0 V12 | 423 kW at 7800 | 568 N m at 3000 |
| Blown methanol 7.0 V8 | 616 kW at 5100 | 1497 N m at 2000 |
| 3.0 inline-6 turbo diesel | 191 kW at 4600 | 466 N m at 1400 |
| 600cc inline-4 superbike | 76 kW at 13600 | 61 N m at 9700 |
| 45 degree V-twin cruiser | 40 kW at 3000 | 158 N m at 1400 |
| Ducati Monster 900 (1993) | 52 kW at 7100 | 77 N m at 5400 |
| Hydrogen 3.0 inline-6 | 238 kW at 6100 | 528 N m at 2800 |

The real machines, against what their makers publish:

| Preset | Simulated | Published |
| --- | --- | --- |
| Ducati Monster S4R (2004) | 78 kW at 8900, 98 N m at 6000 | 83 kW at 8750, 96 N m at 7000 |
| Ducati Monster S4RS (2006) | 92 kW at 10500*, 102 N m at 6900 | 96 kW at 9500, 104 N m at 7500 |
| Fiat Cinquecento Sporting (1997) | 41 kW at 5000, 93 N m at 2700 | 40 kW at 5000, 88 N m at 2750 |
| Ferrari F40 (F120 A) | 372 kW at 7750, 575 N m at 4600 | 352 kW at 7000, 577 N m at 4000 |
| Ferrari Enzo (F140 B) | 475 kW at 8200*, 632 N m at 6000 | 485 kW at 7800, 657 N m at 5500 |
| Yamaha MT-10 (2022) | 120 kW at 12200*, 109 N m at 8600 | 122 kW at 11500, 112 N m at 9000 |
| Fiat Panda 100HP (2006) | 75 kW at 6500*, 127 N m at 4300 | 74 kW at 6000, 131 N m at 4500 |
| Porsche 911 Carrera (997, 2005) | 235 kW at 6900, 380 N m at 5100 | 239 kW at 6800, 370 N m at 4250 |
| Ducati Panigale V4 (2018) | 146 kW at 14000*, 115 N m at 9700 | 157 kW at 13000, 124 N m at 10000 |

\* The curve is flat across the top: within 2% of the peak from the published
peak speed to the limiter, so the dyno's coarse grid lands on the last point.

Getting there meant longer cam durations on the Cinquecento (204 degrees made
it run out of breath by 4000 rpm), longer intake tracts on the Ducatis and the
MT-10 (airbox, stack and throttle body together, not just the runner), longer
primaries on the Enzo and MT-10 to move their torque peaks up to where the real
engines have them, and the same combustion efficiency as the other presets
(the Ducatis and the Fiat had been set lower). The F40's clutch was rated below
its own engine's torque and slipped in gear at full boost; it now holds.

The three newest use published bore, stroke, compression and gear ratios (the
Panda's final drive, 14/57, comes from owners rather than Fiat). The Panigale
is the one that falls short: 7% under on both power and torque, however wide
the intake and exhaust are made, which is the high-rpm breathing limit
described under known gaps. Its crank is modelled as the generic odd-fire V4
(90-270-90-270); the real Twin Pulse fires 90-200-90-340. The 997's VarioCam
phaser locks at mid travel at idle, which gives the steadiest idle of the
three settings.
The Enzo's phaser locks **retarded** at idle. Locked advanced, which is what
every phaser did before the lock was a setting (and what older designs still
get), an intake phaser idles at maximum overlap and follows every swing of the
idle speed; on the Enzo's long cams that made it hunt between 500 and 1700
rpm. Locked retarded it holds 1100-1400.
The Ducati is the one preset built against a workshop manual rather than from
general knowledge, and it is the one worth checking. The manual gives 55 kW
(73.7 CV) at 7000 rpm; the preset makes 52 kW and peaks at 7100. Torque comes
out at 77 N m against a published 76, peaking at 5400 where the real engine
peaks at 6000.

The geometry is the manual's exactly: 92 x 68 mm, 9.2:1, 43 and 38 mm valves,
11.76 and 10.56 mm of lift, a 109.5 degree lobe separation, two 38 mm Mikuni
BDST carburettors, air cooled. What is not the manual's is the cam *duration*,
and the reason is worth recording. The book quotes timing twice, measured with
0.20 mm and with 1 mm of valve clearance - 308 and 260 degrees for the same
cam. A desmo profile spends a long time barely off its seat flowing almost
nothing, while the smooth hump this simulation uses carries real area
everywhere it is open. Feed it the seat-to-seat numbers and the overlap
breathes far too well; feed it the 1 mm numbers and the top end suffocates. The
effective duration is between the two, and 285 degrees is the value in that
bracket that puts peak power where the manual puts it.

The drivetrain tab also reports the **drag-limited top speed**, so the per-gear
speeds at the limiter can be read for what they are. A top gear taller than the
drag limit is an overdrive, not more speed.

## How it works

### Thermodynamics — `src/sim/Engine.cpp`

Each cylinder is a single zone of a two-component gas (unburned charge and
combustion products), integrated in crank angle:

- **Volume** from the exact slider-crank relation; torque comes from
  `tau = p dV/dtheta`, so the gas loads fall out of the same geometry.
- **Gas properties** vary with temperature and composition. Specific heat is
  linear in T for each component, which inverts to a temperature in closed
  form; effective gamma therefore falls from ~1.40 cold to ~1.22 at flame
  temperature, as it does in a real cylinder.
- **Valve flow** through a compressible orifice, area = min(valve curtain,
  port throat) times a lift-dependent discharge coefficient shaped like
  flow-bench data, choked below the critical pressure ratio. Both directions
  are modelled, so reversion and overlap backflow happen on their own. Cam
  profiles are baked into a 0.1 degree lift table when the engine is built.
- **Runners** are inertances *and* waves. The lumped column - momentum plus a
  small volume - carries the mass and gets steady flow right, but it has no
  length in time, so nothing it does can depend on when a pulse arrives back.
  A delay line alongside it carries exactly that: the port launches
  `p+ = c mdot / A`, the far end returns it inverted a round trip `2L/c` later,
  and what comes back is added to the runner pressure the valves see. That is
  the whole of exhaust scavenging and most of intake ram, and it is why pipe
  *length* moves the torque peak instead of merely changing a volume. Only the
  transient part of the port flow is propagated - the lumped column already
  holds the quasi-steady part, and propagating both counts it twice.
- **Combustion** as a Wiebe function (a = 5, m = 2) burning only the *fresh*
  part of the charge, with an ignition delay and a burn duration that
  lengthens with speed, with dilution, and with distance from the mixture that
  burns fastest. Residual gas therefore slows the flame, cuts efficiency, and
  past `misfireLimit` puts it out entirely.
- **Heat loss** through the Woschni correlation including its combustion
  velocity term, referenced to the state trapped at intake valve closing.
- **Intake plenum** behind the throttle plate, and an **exhaust collector**
  that every runner feeds and which vents to atmosphere, so back pressure and
  residual gas are simulated rather than assumed.
- **Control**: spark advance and lambda follow small maps against speed and
  load, retarded by boost and by the knock sensor. Idle is held by two loops the
  way a real ECU holds it: the air valve carries the steady state, and a spark
  trim carries the fast correction, because torque follows timing within one
  firing where it takes several cycles to follow the manifold. Running both
  hard makes them fight and the engine hunts; the trim also stands down below
  half idle speed, since advancing the spark at cranking speed makes an engine
  fight itself and never catch.
- A long-overlap cam **cannot idle slowly** - so much of what it draws in goes
  straight out of the exhaust that what is left will barely burn - so the
  minimum idle speed a design will accept moves with the overlap its cam
  actually has. A 280 degree race cam idles near 1900 rpm and lopes even there.

Crank dynamics are `I dw/dt = tau_gas + tau_recip - tau_friction - tau_load`.
Reciprocating piston inertia gives the crank its within-cycle speed ripple, and
friction uses a Chen-Flynn FMEP (rising with peak pressure and with the square
of piston speed) plus accessory drag and any supercharger.

### Fuel

A fuel is five numbers that matter: energy per kilogram, the air a kilogram
needs, the latent heat it takes out of the charge as it evaporates, how fast
its flame moves, and how hard it is to detonate. Those drive everything:

- **Charge cooling** is applied in the runner, where a port injector actually
  evaporates. On petrol it is worth a few degrees. On methanol it is worth over
  a hundred, and that density gain is most of why alcohol makes power.
- **Heat release is limited by oxygen, not by fuel.** Below stoichiometric
  there is not enough air to burn everything injected, and the excess leaves as
  carbon monoxide. Releasing it anyway is a classic way to make a rich full-load
  mixture produce more heat than the air could ever supply - too much peak
  pressure, knock everywhere, and exhaust temperatures hundreds of degrees above
  anything real.
- **Knock** uses the Douaud-Eyzat induction time integrated Livengood-Wu style
  over the unburned gas, whose temperature is tracked by isentropic compression
  from the state at intake valve closing. The integral stops once the flame has
  crossed most of the chamber, because past that there is no end gas left to
  detonate. When it reaches one first, the end gas lights on its own: the
  remaining charge goes off in one step, the pressure spikes, heat loss to the
  walls jumps, and you hear it. The calibration is set so a stock 10.5:1 engine
  on 95 RON is knock-limited around 30 degrees of advance, which is where a real
  one is - so knock is a consequence of what you build, not a constant. Knock resistance is a bowl in lambda, worst just lean of
  stoichiometric — enrichment and genuine lean-burn both move away from it.
  With knock control on, the ECU pulls timing fast and gives it back slowly.
- **Compression ignition** is a different engine, not a switch: no throttle
  plate, no spark, the pedal meters fuel against a smoke limit, ignition delay
  falls as the charge gets hotter (which is why a cold one rattles), and the
  diffusion burn is longer than a premixed flame.

### Exhaust temperature

The pipes are radiators, and each has a wall temperature of its own: heated by
the gas going past, cooled to the air by convection and - once it glows - mostly
by radiation, which is the term that pins a manifold near 800 C at full load
however hard you drive it. Steel this thin carries about half a minute of
thermal lag, so a cold pipe at light load reads properly cool and comes up as
you use it. Without the wall the gas arrives at the collector still at port
temperature, which is hundreds of degrees above anything a real probe sees.

### Forced induction

Everything upstream of the throttle plate: ambient on a naturally aspirated
engine, compressor discharge on a blown one. Isentropic compression plus
compressor inefficiency sets the charge temperature, and the intercooler gives
back what it can. A **turbo** follows the mass flow the engine is already
moving through a first-order lag, so it cannot make boost before it is making
power, and it pays in exhaust backpressure. A **roots blower** makes boost off
idle and takes its drive power off the crank the whole time; a **centrifugal**
one rises with the square of impeller speed.

### Valvetrain

Above its float speed the spring can no longer hold the follower on the cam and
lift collapses, which is the wall a pushrod engine hits and a pneumatic-valve
one does not. Float speed tracks mean piston speed — which is why a
short-stroke 600 four revs to 15000 and a long-stroke pushrod twin does not get
near it — scaled by valvetrain type, valve material and cam grind. The
valvetrain also caps how far the cam profile can be pushed: a flat tappet
cannot follow what a roller or a desmodromic mechanism can.

### Oil

Viscosity is interpolated between the grade's 40 °C and 100 °C points and
extrapolated past them, against an oil temperature that warms towards a
load-dependent target. Cold oil costs power in the hydrodynamic friction term
and pegs the pump on its relief valve; hot thin oil gives the power back and
runs the pressure down. Start an engine cold and watch the friction fall.

### Cold start

The block - coolant and head, or fins on an air-cooled engine - has a
temperature of its own that warms with the heat the engine rejects until the
thermostat holds it, slowly at idle and quickly under load. A cold block is a
cold chamber wall, so more of each charge's heat goes into the metal. The ECU
reads it: it enriches the mixture (up to 20% on injection) because part of the
fuel condenses on cold walls instead of burning, and it raises the idle by up
to a quarter. A carburettor has a choke instead, cruder and richer (up to 30%),
and the **CHOKE** lamp says it is on. Diesels need neither.

### Sound — `src/audio/EngineSound.cpp`

The note is not sampled and not oscillator-based. The sim advances one step per
audio sample, and:

- **Every cylinder gets its own primary pipe**, driven by that cylinder's own
  simulated exhaust runner pressure. Pipe length comes from the header you
  specified, and the spread between cylinders comes from the header style: a
  log manifold smears the pulses where equal-length tubes stack them.
- **The pipes are summed per bank** before their collectors. This is what makes
  layout audible: a crossplane V8 fires evenly overall but 90-180-270-180
  within each bank, and it is the bank that shares a collector.
- Each pipe is a **digital waveguide** (delay lines out and back) with a
  low-passed open-end reflection standing in for radiation impedance *and* a
  wall-loss filter on the return traverse. Those wall losses are most of the
  difference between something that sounds like a pipe and something that
  sounds like a comb filter.
- **Radiation is the derivative** of the outgoing wave rather than the wave
  itself, which is where the crack in the note comes from.
- The **muffler** you chose sets both the damping and the loudness.
- A **mechanical layer** on top: valves seating (triggered when the simulated
  lift reaches zero, so the clatter follows the cam), the crack of each
  combustion event pitched off the bore, detonation as a much brighter ring,
  and broadband chain whirr.
- Asymmetric saturation, because a real exhaust steepens the front of a pulse
  far more than its back, plus stereo spread between tailpipe and intake.

Only *fluctuation* radiates, so every source — each runner, and the intake — is
DC-blocked first. Feeding the manifold's standing 80 kPa of vacuum in as signal
made the engine get louder when you lifted off, which is exactly the sort of
thing that reads as synthetic.

Output level is set feed-forward from a slow estimate of how hard the pipes are
being driven, tapered by a quarter power. Pulses really are ~50x stronger at
full load than at idle: left alone that is unlistenable, and compensating by
driving a saturator harder turns it into a constant buzz. About 26 dB survives.

### Drivetrain — `src/sim/Drivetrain.cpp`

Up to eight ratios plus neutral, a final drive, and a car with aerodynamic drag
and rolling resistance.

The clutch is a **slipping friction coupling driven by the pedal**, not by the
simulation. Clamp force follows pedal travel through a bite band — fully home
below one position, free above another — and the torque it passes is Coulomb
friction regularised over about ten rpm of slip, so a clutch that is home
behaves as a shaft rather than as a spring. The friction impulse is limited to
what the reduced inertia of the two sides can absorb in one step, which is what
keeps a 1500 N m clutch on a light flywheel stable at any step size and only
ever binds within a few rpm of lock-up.

Nothing engages it for you, and that is the point: an engine can be stalled,
a launch has to be fed, and a gear will not go in until the pedal has freed the
gearset. Engine braking on a closed throttle falls out for free.

The **driven wheels carry their own rotational speed** rather than being pinned
to road speed, and the tyre between them and the road is a simplified Pacejka
curve on slip ratio: force rises steeply, peaks around a fifth of slip, then
falls away to the sliding coefficient. The slip ratio is referred to whichever
of the two surfaces is moving faster, not to road speed alone — referring it to
road speed makes a car pulling away from rest read as fully sliding the instant
the wheel turns at all.

That is what makes wheelspin cost something. Without a wheel state, a spinning
tyre loads the engine exactly as a gripping one does, so dropping the clutch in
first produces a shove instead of noise; with it, the surplus torque goes into
spinning the wheel, the engine revs, and the car does not. Normal load on the
driven axle includes longitudinal **weight transfer**, which is why a
rear-drive car hooks up harder the more it accelerates and a front-drive one
runs out of grip doing the same thing.

### Wheelies

A rear-driven vehicle pitches about its rear contact patch. While the drive
force times the height of the centre of mass is less than the weight times its
distance ahead of the axle, the front stays down and that difference is just
weight transfer. Once the drive force wins, the front lifts, the whole weight
goes on the rear tyre and the front brake stops working; as it rises the centre
of mass swings back over the axle until, at the balance point, nothing holds it
down. Past that it goes over backwards: the vehicle stops dead, in neutral,
and the **LOOPED** lamp says why. Close the throttle - and pull the clutch, since
a slipping clutch passes its full capacity regardless - when **WHEELIE** lights.

The motorcycle presets carry about half their weight on the rear with a rider
aboard and a centre of mass half a wheelbase high, which puts the wheelie at
about 1 g: reachable in first on anything sporty, as it is on the road. The
2022 MT-10 has **wheelie control**, a design option that cuts the ignition
while the front is up past eight degrees and lets it back in below four.

### Threading

The physics runs on the audio thread, which owns the engine. The editor never
touches it: it hands over a finished `EngineParams` through a double-buffered
slot with a generation counter and an acknowledgement, and the audio thread
rebuilds the engine at a chunk boundary. Crank speed, oil temperature and the
driver's inputs survive the rebuild, so an edit does not feel like a restart.
Rendering reads a double-buffered snapshot, so the render thread never blocks
the audio thread. The dyno runs on a third thread against its own copy.

Sub-stepping is bounded by two constraints, the looser winning: about 8 µs of
wall time for the explicit gas-exchange integration, and 0.25 degrees of crank
angle to resolve a valve event. Insisting on the angle at every speed made a
V12 at 10000 rpm cost three times what it needed to.

## Layout

```
src/sim/Engine.{h,cpp}          thermodynamics, gas exchange, knock, boost, crank dynamics
src/sim/EngineDesign.{h,cpp}    the editable specification, and what it derives
src/sim/Dyno.{h,cpp}            steady-state power sweep on a worker thread
src/sim/Drivetrain.{h,cpp}      clutch, gearbox, tyres, vehicle
src/audio/EngineSound.{h,cpp}   pipe acoustics and mechanical noise; audio-rate driver
src/input/Gamepad.{h,cpp}       joystick bindings, auto-detection and persistence
src/ui/Widgets.{h,cpp}          immediate-mode controls, palette, clipping and scrolling
src/ui/Editor.{h,cpp}           the editor panel, firing chart and dyno chart
src/app/main.cpp                SFML window and all views
```

`EngineDesign` is what a person edits — millimetres, litres, bar, degrees
Celsius — and `paramsFromDesign()` turns it into the SI quantities the solver
wants, filling in the consequences: firing order from the layout, valve size
from the bore, float speed from the stroke, idle bypass area from the
displacement. `clampDesign()` runs after every edit, so a design can never
describe something that cannot exist.

The views are: a section through cylinder 1 (crank, rod, piston, valves, charge
tinted by temperature, flaring white when it detonates), the **whole engine
from above** — one column per bank, every cylinder with its valve heads opening,
the curtain gap drawn to scale, and a halo as each one fires, so the firing
order is something you watch rather than read — the tachometer, gear indicator,
twenty-two instruments and a row of warning lamps, a **valve lift diagram**
over the 720 degree cycle with the overlap shaded, the phaser position applied
and a cursor at the current angle, the cylinder pressure trace, and the exhaust
waveform.

## Checking it still works

`enginio_validate` dynos every preset, leaves each one idling on its own, and
compares the result against `tools/baselines.txt`. It needs no window and no
audio device.

It then **drives** each one: a scripted driver selects first, feeds the clutch
out over a second at part throttle, and runs up through the gears, reporting
top speed, 0-100 km/h, peak slip and how much of the run the tyres spent past
the grip peak. Those have no baselines - a launch is a closed loop around a
simulated driver, so the useful assertion is not that the number matches
yesterday but that the thing works at all. Four things are asserted outright:
the car gets moving without stalling, dropping the clutch at idle either stalls
the engine or moves the car, holding the pedal down isolates the engine from
the car entirely, and the gearbox refuses a gear with the pedal up. Each is a
way the clutch could be quietly not connected to anything while every gauge
still read correctly.

A second run, **launched**, is the one to compare with a published 0-100: revs
held at half the redline, the clutch out in half a second, the throttle eased
when the tyres let go and given back when they hook up, off the throttle across
each change. The part-throttle run says the car drives; this one says how fast.
A launch from idle at part throttle is especially unkind to a laggy turbo -
the F40 takes 7.8 s that way and 5.4 s launched.

```
build\enginio_validate.exe            check, and return non-zero if anything moved
build\enginio_validate.exe --update   record current behaviour as the baseline
```

It is also registered with CTest, so `ctest` in the build directory runs it.

Idle *bands* move by a few rpm between compilers (MSVC against clang, say), so
only the idle mean is checked. When adding presets, append their lines rather
than regenerating the whole file, or the diff fills with that noise.

This exists because almost everything here is a coupled feedback loop and a
local-looking change is not: adding the runner wave model turned every engine
into a supercharger at every speed, and nothing in the diff said so. Regenerate
the baselines when a change is an improvement and put the diff in the commit -
it is the clearest statement of what the change actually did.

## Known gaps

- **Torque peaks too low, and runner length will not fix it.** Most presets
  peak torque between 2800 and 3400 rpm where the real engines they name peak
  nearer 4000-5000. Sweeping intake runner length from 110 to 400 mm moves the
  torque peak not at all - the stock four peaks at 3440 rpm at every length -
  while it does move the *power* peak substantially (5520 rpm at 300 mm, 6213
  at 110 mm) and trades peak torque against it. So the peak is pinned by cam
  timing and how volumetric efficiency falls with speed, not by the runners.
  Fitting short runners to every preset would flatter the numbers at the cost
  of describing engines that do not exist, so the presets keep realistic
  lengths and this stays on the list.

  Where it comes from, measured on the stock 2.0 at full throttle: volumetric
  efficiency is already 0.99 at 1500 rpm, peaks at 1.05 around 3300 and falls
  to 0.70 at the 7600 limiter, where a real engine of that spec runs roughly
  0.85, 0.97 at 4000-4500 and 0.85. Not the culprits: valve float (well above
  the redline), valve flow (30% more discharge coefficient lifts the top end
  only slightly), throttle and plenum, cam timing (no IVC between 40 and 58
  degrees ABDC moves the peak off 3200-3500). The runner is: opening it from
  37 to 60 mm takes the 7600 rpm figure from 0.70 to 0.81. Its loss terms are
  large - the linear "viscous" term alone is about 9 kPa at peak flow where
  Darcy friction for 300 x 37 mm is about 0.5 kPa - but cutting them to
  physical size mostly strengthens the ram (VE 1.14 at 3500, too much for a
  road engine) and moves the peak only to about 3800. What pins it is the
  lumped column and its single delayed echo; the fix is a 1D method-of-
  characteristics solver in the runners, after which every preset needs
  re-tuning against its published curve.
- The runner waves are a single reflection on a delay line, not a 1D gas
  dynamics solver: they place the first echo correctly and get its sign right,
  but they do not carry the higher harmonics, the entropy waves, or the
  reflection off a second area change. The wave amplitude carries a calibration
  factor for the same reason.
- No blowby and no crevice volumes; Woschni carries a calibration multiplier to
  stand in for what those would remove, as does the knock induction time.
- No dissociation at peak temperature, so the model slightly over-values a
  stoichiometric mixture against a rich one.
- The tyre model is longitudinal only, on one driven axle, with no relaxation
  length: there is no cornering, no individual wheels, and no differential.
- Weight transfer uses a single CG-height-over-wheelbase number, and the
  wheelbase is a guess from the mass (1.45 m under 600 kg, 2.6 m above). It
  lifts the front but never the rear: no stoppies, and no nose-dive.
- Synchros are not modelled as such: with the clutch down any forward gear
  goes in. Reverse, having none, needs the car stopped.
- Only cylinder 1 is drawn in section; the others appear in the top view.
- Applying an edit re-seeds the gas states at ambient, so the engine stumbles
  for a cycle or two before it settles.

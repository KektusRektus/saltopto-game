# Design

## Pitch
You throw a 60-gram pogo robot through a crack in a bunker wall, sit down at a terminal and find out what is
inside — one hop, one point cloud, one grainy photo at a time. Something in there moves only when nothing is
looking at it.

Open source (GPLv3), free, made for friends first and for anyone who wants it.

## Pillars
1. **You only know what it measured.** The world is rendered for the player only through sensors: dToF point
   cloud, camera stills, laser scans, telemetry, sound from the robot. Uncertainty is real, not faked.
2. **Physics is the difficulty.** Hopping, falling, batteries, radio range, darkness and sensor noise come from
   simulation, not from scripted rules. If something is hard, it is hard for a real reason.
3. **Slow is scary.** Scanning takes time; standing still to scan is a decision. Tension comes from waiting.
4. **Fight back, but it costs.** The player is not powerless. Tools and weapons exist, but they weigh grams,
   draw watts, have recoil and must be carried by a robot that can barely carry itself.
5. **The ground is uncertain.** *Your perception of it is shaped by your sensors. But how well can you really
   trust them?* The map is a belief built from measurements, never the truth: the robot's pose drifts, the map
   inherits that drift, and every sensor is fooled by something (water and black rubber return nothing, grass looks
   like a wall, radio interference cuts the link). Uncertainty is shown, not hidden: points and surfaces fade or blur
   with the confidence in the pose that placed them. Re-anchoring is a deliberate move (stop, spin and scan, return
   to a known wall) that costs time, battery and attention while something may be closing in. The moment the map
   disagrees with the world (landing "under the floor", a wall 30 cm off) is horror in itself. Better sensors and
   base-station software in the tech tree are upgrades of trust in what you see.
6. **Doors stay open.** One robot now, a squad later; one locomotion now, a parts editor later. Keep seams where
   variation is known to come, nowhere else.

## Fiction and framing
- The player character is an **operator**. The game opens in first person, outside, at night: the operator
  drops a robot into a hole in a bunker, walks to a field terminal, sits down — the camera moves onto the
  screen and the terminal becomes the full screen. From then on, the game *is* the terminal.
- Reality is shown only from the operator's point of view: the intro, possibly short moments when the operator
  looks up from the screen (events, sounds outside), and the after-mission review.
- **After-mission review:** what the robot measured next to what was really there. The reveal is the reward
  (and the thing people will share).

## Core loop (VS1)
Deploy → explore (hop, scan, photograph) → find the objective → get back to the entry or get the data out →
review. Failure states: robot destroyed or stuck, battery empty, signal lost for good, operator gives up.
Data that already reached the terminal counts even if the robot does not come back.

## Systems
- **Robot (VS1: "hopper")** — monopod spring leg with ratchet and winch, four small props for attitude and
  braking, 1S battery. Real physics from the reference simulation.
- **Sensors** — 8×8 dToF (VL53L5CX / L8CX), ESP32-CAM stills (PS1-like low resolution is the art style),
  laser line scanner (slow, millimetre accurate), IMU. Later: microphone, thermal.
- **Link** — ESP-NOW-like radio, range and wall attenuation, packet loss, store and forward, relays dropped by
  the robot. Losing signal is normal; the robot's firmware carries on and comes back.
- **Firmware assists** — in-fiction autonomy levels: point-and-click hops, adaptive hop angle, return on signal
  loss, autonomous exploration. Turning assists off is the hardcore mode.
- **Terminal UI** — point-cloud map, photo strip, telemetry, robot status, command line flavour. Diegetic:
  everything is something a real field terminal could show.
- **The Thing** — moves only when no sensor has seen it for a while, follows the robot through the level,
  attacks at close range (knocks the robot over, jams radio). Seen = frozen. Later variants react to light,
  sound, vibration.
- **Tools and weapons (after VS1, one in VS1)** — modelled as payload components with mass, power, recoil and
  effects. VS1: **strobe** (camera LED overdriven: everything in the beam counts as seen for a moment, costs
  battery and heats the LED). Later: directional charge on a hopper ("pogo claymore"), recoil-limited small
  launcher, flashbang, sonic emitter, decoy beacon. A weapon that knocks your own robot over is a feature.
- **Squad (after VS1)** — up to 4 robots, shared base-station map, relays, assigning roles.
- **Parts editor (much later)** — KSP-style assembly of bodies, legs, wheels, props, sensors, payloads with a
  general multibody physics layer. Requires the component architecture to be respected from day one.

## Long-term variety (goal: not repetitive after two minutes)
Not for VS1, but every VS1 system must leave room for it:
- **Several enemy types**, each with its own rule (seen = frozen, reacts to light, to sound, to vibration, hunts the
  radio signal...). Enemies are data plus a behaviour component, not special cases in the world code.
- **Several weapons and tools** (see Systems), all as payload components.
- **Several objective types** (retrieve data, photograph something, place a relay or charge, find a person,
  map a sector...), defined as data and combinable per mission.
- **Bunker layers**: several floors connected by shafts and stairs, deeper = darker and more dangerous. The terrain
  must not assume a single floor (today: one heightfield plus primitives; extra floors become primitives).
- **Animations that hold up in first person**: the operator's view (intro, review, looking up from the screen) shows
  real models, so creatures and robots need animation that survives a close look, not only sensor-level detail.

## Progression: tech tree
The robot starts poor and gets better between missions, unlocked in a tech tree. Every upgrade is a trade-off
in grams, watts and money, never a pure win.
- **Radio:** weak transmitter (short range, high packet loss) -> stronger TX power, better antenna, relays you drop
  behind you.
- **Power:** small battery -> bigger cells (heavier: shorter hops), better ESC/motor efficiency.
- **Propulsion:** weak props (barely enough to steer in flight) -> stronger motors and props.
- **Sensors:** 4x4 or 8x8 L5 dToF -> L8, camera resolution, line laser. Later a varied, mixed suite fused at the
  base station (ultrasonic, line laser scanner, long-range single-point or spinning lidar, mm-wave radar, acoustic
  echolocation, optical flow, ...): each sees differently, costs grams, watts and money, and is fooled by different
  things.
- **Base station / display:** raw points -> filtered points -> surface mesh -> classification (vegetation, hazards),
  hop preview, scan matching and loop closure as purchasable software.

Consequences now: every part is a parameter record (`HopperParams`, `TofParams`, `LinkParams`, ...), so an upgrade
is data, not code. Base-station features are switchable options of the mapper (the reference has them as flags).
The tree itself comes after VS1.

## Realistic sound
Sound is physical, like everything else. The simulation emits **acoustic events** (time, position, energy,
spectrum class: impact, motor, explosion, voice of the Thing...). The game layer propagates them to each listener:
the robot's microphone, and the operator outside. Example: a charge detonated deep inside reaches the operator at the
entrance **late** (distance / 343 m/s, along the corridors rather than through rock), **muffled**, with **echo and
reverb** shaped by the rooms it passed. Microphone and operator hear the same event differently.

## Look and sound
- PS1 style: low internal resolution, vertex snapping, affine texture wobble, ordered dithering, limited
  colour, fog. Camera stills look exactly like the in-sim ESP32-CAM output.
- Point cloud is the main visual: it must look good on its own (colour by height, class, photo, confidence).
- Sound carries a lot of the horror: terminal hum, keyboard, radio static that grows with packet loss, the
  robot's clicks and prop whine as received telemetry sounds. Later: the robot's own microphone.

## VS1 — definition of done
- One bunker level (procedural, fixed seed, can be re-rolled).
- One hopper with the reference physics and sensors (dToF, camera, laser, IMU), battery and radio.
- Operator intro (throw, walk, sit, screen goes fullscreen).
- Terminal UI with map, photos, telemetry; manual and assisted control.
- The Thing, the strobe, one objective, return or data extraction, failure states, after-mission review.
- Runs at 60 fps on Patrik's PC with one robot; headless tests pass in CI.

## Non-goals (for now)
Monetisation, multiplayer, story campaign, realistic human characters, a large asset pipeline.

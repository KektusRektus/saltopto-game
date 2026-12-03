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
5. **Doors stay open.** One robot now, a squad later; one locomotion now, a parts editor later. Keep seams where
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

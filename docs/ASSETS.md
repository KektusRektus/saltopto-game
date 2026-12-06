# Assets

How models, textures and sounds get into the game. Assets are licensed **CC BY-SA 4.0** unless `CREDITS.md`
says otherwise.

## Where things go
```
assets-src/                 source files: .blend, Audacity projects, raw recordings (Godot never sees these)
game/assets/models/robots/      exported .glb: robot bodies and modules
game/assets/models/creatures/   exported .glb: enemies
game/assets/models/props/       exported .glb: obstacles, furniture, level pieces
game/assets/textures/           .png textures (small, see style)
game/assets/audio/robot/        robot sounds (motor, ratchet, landing, props)
game/assets/audio/terminal/     operator side: terminal hum, keys, radio static
game/assets/audio/world/        world events: impacts, explosions, the creatures
```
`.blend` files stay outside `game/`: Godot would try to import them, which needs Blender installed and breaks CI.

## Models (Blender -> glTF)
- Export: File -> Export -> glTF 2.0, format **glTF Binary (.glb)**. Default options are fine (+Y up is converted).
- **Scale: 1 Blender unit = 1 m.** The simulation is in SI; a 9 cm robot is 0.09 units wide.
- **Origin:** props at bottom centre on the floor; robot modules at their mounting point; creatures between the feet.
- **Name the parts** that move (`leg`, `ratchet`, `prop_fl`, `prop_fr`, `prop_rl`, `prop_rr`, `jaw`...). Mechanical
  parts are separate objects with their pivot at the joint, not rigged: code moves them from the simulation state.
- **Style (PS1):** low poly (hundreds of triangles), textures 64-256 px or vertex colours only, flat or simple shading.
  Wobble, dithering and low resolution come from the game's shaders; do not bake them in.
- **Visual only.** The simulation never sees the model. Every object also needs data for the simulation: collision
  shape built from boxes/cylinders, mass, material (dToF reflectance) and, for robot modules, power draw and mount
  pose. These live in a data file next to the model (format decided when the first asset arrives).
- Organic creatures may use an armature (Blender: parent mesh to armature "With Automatic Weights"). Animations
  must hold up in the operator's first-person view. Do not use Mixamo: its licence conflicts with redistributing
  assets in this open repository.

## Sounds
- Short effects: **.wav**, mono, 44.1 or 48 kHz, 16 or 24 bit. Long loops and ambience: **.ogg**.
- Trim leading silence, normalise peaks to about -1 dBFS, make loops seamless.
- Record **dry** (as little room reverb as possible): delay, echo and reverb are added by the game from the level's
  geometry, so the same explosion sounds different at the robot's microphone and at the operator outside.
- Several variants for repeated sounds: `land_concrete_01.wav`, `land_concrete_02.wav`, ...
- File names: `<what>_<detail>_<nn>`; lowercase, underscores.
- Real recordings of real parts (N20 gearmotor, ratchet click, small props) are ideal; a contact microphone helps.

### Sound cues the game already calls
Drop a file with this name (`.wav`, `.ogg` or `.mp3`) into any of `game/assets/audio/robot|terminal|world|ui/` and
it plays; numbered variants (`hop_land_01.wav`, `hop_land_02.wav`...) are picked at random. Missing files are
skipped silently. Loops: tick **Loop** in Godot's Import dock. The list lives in `SoundBank.Cues`
(`game/src/Audio/SoundBank.cs`); the bus is the volume group in Godot's Audio panel.

| Cue | Bus | When |
|---|---|---|
| `ui_move` | Ui | menu: an option changes (short relay click) |
| `ui_confirm` | Ui | menu: Deploy pressed (heavier switch) |
| `rain_loop` | Ambience | intro: steady rain outside the APC (loop; muffled while the hatch is shut) |
| `wind_loop` | Ambience | intro: low wind over the field (loop) |
| `engine_idle_loop` | Ambience | intro: the APC's diesel idling (loop) |
| `hatch_open` | Sfx | intro: the roof hatch is pushed open |
| `hatch_close` | Sfx | intro: the hatch slams shut |
| `hop_land` | Sfx | intro: the robot lands a hop (3D, at the robot) |
| `door_creak` | Sfx | intro: the wrecked bunker door as the robot passes |
| `screen_on` | Sfx | intro: the operator's screen hums up |

### Music and long ambiences (`game/assets/audio/music/`, `MusicDirector`)
The current tracks are placeholders taken from YouTube: they stay on Patrik's machine (`*.mp3` in this folder is
in .gitignore) and must be replaced by licensed music before anything is published.

| File | Plays |
|---|---|
| `main_menu.mp3` | main menu (loop); also one of the in-game ambiences, never the first |
| `intro_sounds.mp3` | with the intro cutscene (fades out when the terminal fills the window) |
| `ambience_1.mp3` … `ambience_4.mp3` | in the game, random one after another; the first of a run is always one of these |
| `ambience_5.mp3` | the editor (when it exists); also one of the in-game ambiences, never the first |
| `stalker.mp3` | loop while a Thing stalks the unit (fades in over the ambience, which ducks) |
| `attack_sting.mp3` | when a Thing commits to an attack, 20 s (`Thing.StrikeLead`) before the planned hit; its hit should sit 20 s into the file. Faded out if the attack is called off (strobe, lost sight) |

The ambience starts when the terminal fills the window. The pause menu pauses the stalker loop and the sting.

## Licences of third-party material
Only CC0, or CC BY / CC BY-SA with an entry in `CREDITS.md` (file, author, source URL, licence). Nothing with
"no redistribution" or "personal use only" terms.

## Handing assets over
Put the files in the right folder and describe them in one line each (what it is, which parts move and along which
axis, which event a sound belongs to). The integration (import settings, scripts, playing sounds on simulation
events) is done in code.

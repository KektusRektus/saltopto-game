# Tweaking the intro and models: a crash course

For changing the look and timing of the game yourself, in the Godot editor, without touching C#.
Open `game/project.godot` in Godot (.NET edition). Build once (the hammer icon, top right) so the C# scripts load.

## 1. The scenes and what is where
| What | File | Notes |
|---|---|---|
| Game flow (menu → intro → terminal) | `scenes/Main.tscn` + `src/Main.cs` | code only, nothing to tweak in the editor |
| Intro cutscene | `scenes/Intro.tscn` | everything below |
| Robot model in the intro | `models/hopper.tscn` (you create it) | used instead of the grey placeholder |
| Thing model on the truth map | `models/thing.tscn` (you create it) | used instead of the black capsule |
| Dead tree model | `models/dead_tree.tscn` (you create it) | used instead of the generated trunks |

Run only the intro: open `Intro.tscn` and press **F6** (Run Current Scene). It plays silently (sounds come from
Main). The whole game is **F5**. From a terminal: `godot --path game -- --intro` starts at the intro, `-- --play`
skips straight to the terminal.

## 2. Moving things around (the Scene dock and the 3D view)
- Left: the **Scene** dock is the tree of nodes. Click a node to select it.
- Right: the **Inspector** shows its properties. Everything is editable there: position, rotation, size, colour.
- In the 3D view: **W** move, **E** rotate, **R** scale (gizmo arrows). Hold right mouse + WASD to fly around.
  **F** focuses the selected node.
- Ctrl+S saves the scene. Ctrl+Z undoes.

Useful nodes in `Intro.tscn`:
- `APC/Body`: the vehicle, a **CSG** shape (Constructive Solid Geometry: boxes and cylinders added and cut out).
  `Inside` and `Hatch` have Operation = Subtraction, so they cut the hull hollow and the hole in the roof. Change
  their size or position and the hole follows.
- `APC/HatchHinge/Lid`: the hatch lid; the hinge node is the pivot it turns around.
- `APC/Screen` and its `ScreenText`: the operator's screen; edit the text in the Inspector.
- `Bunker`: concrete block with the doorway cut out (CSG again); `DoorLeft`, `DoorRight`: the wrecked doors.
- `DeadTrees`: the trees are generated. In the Inspector change **Count**, **Seed** (another arrangement),
  **Inner/Outer Radius**, **Clear Strip** (no trees in the view to the bunker) and **Bark** colour; they rebuild at once.
- `Rain`: a GPUParticles3D. **Amount** = drops, **Process Material → Initial Velocity** = how fast they fall,
  **Draw Pass 1 → Material → Albedo** = colour and transparency (alpha), **Direction** x = wind slant.
- `WorldEnvironment → Environment`: **Fog density** (how fast the distance disappears), **Fog light colour**,
  **Background colour** (the sky), **Ambient light**, **Adjustments → Saturation** (lower = greyer).
- `Overcast`: the dim daylight; rotate it to change where the light comes from, **Energy** for brightness.
- `RobotPath`: the line the robot hops along. Select it and drag its points in the 3D view (the toolbar above the
  view has the add/move/delete point buttons).
- `Robot`: **Hops** (how many hops along the path), **Hop Height** [m], **Air Share** (part of each hop in the air;
  the rest it stands), **Vanish At** (when it is swallowed by the dark door, 0-1).

## 3. Animation: changing the timing
Select `AnimationPlayer`; the **Animation** panel opens at the bottom. Pick `intro` in its drop-down.
- Each row is a **track**: one property of one node over time (`Camera:position`, `Camera:rotation`,
  `APC/HatchHinge:rotation`, `Robot:Progress`, `Overlay/Fade:color`) plus a **method track** on `.` that calls
  `Cue("hatch_open")` and friends for sounds.
- Diamonds are **keys**. Drag a key left/right to change *when*. Click a key and the Inspector shows its value
  (change *what*). Right-click → Delete removes it.
- To add a key: move the time cursor (click in the ruler), set the property in the Inspector, then click the
  **key icon** next to that property. Or with the node selected, press the key icon in the 3D toolbar for position.
- **Scrub** (drag the time cursor) to preview. The camera preview: select `Camera` and tick **Preview** at the top
  of the 3D view, then scrub.
- **Easing**: a key's **Easing** value in the Inspector (1 = linear, <1 starts fast, >1 starts slow). The track's
  interpolation (the curve icon at the right end of the track) is Linear or Cubic (smooth).
- The total length is the number next to the clock icon at the top right of the panel (16 s now). When the
  animation ends, the game moves on to the terminal; the last second is the fade into the screen.
- Moving the camera to a new shot: select `Camera`, move/rotate it where you want it, then press the key icon next
  to **Position** and **Rotation** in the Inspector at the right time.

Robot timing is just `Robot:Progress` going 0 → 1: move its two keys to start later or hop faster.

## 4. Your own models
1. Model in Blender (1 unit = 1 m, see docs/ASSETS.md), export **glTF Binary (.glb)** into
   `game/assets/models/robots/` (or `creatures/`, `props/`).
2. In Godot's FileSystem dock, double-click the .glb → **Import** settings (scale, materials) → Reimport.
3. Right-click the .glb → **New Inherited Scene**, then Save As `models/hopper.tscn` (or `thing.tscn`,
   `dead_tree.tscn`). The game picks that file up instead of its placeholder; nothing to code.
   - Hopper: origin at the foot, facing **-Z** (Godot's forward). Thing: origin between the feet, facing -Z.
   - Dead tree: origin at the foot of the trunk; it is randomly turned and scaled 0.7-1.3.
4. To replace the APC cube: put your APC .glb as a child of `APC` in `Intro.tscn` and hide (eye icon) or delete
   `APC/Body`. Keep the hatch where the camera rises (x 0, z 0.6), or move the camera keys with it.

## 5. Sounds
See docs/ASSETS.md → Sounds: drop `hatch_open.wav` (etc.) into `game/assets/audio/world/` and it plays; the
list of cue names the game already calls is in the table there. Volumes per group: **Audio** panel at the bottom
of the editor (buses Music, Ambience, Sfx, Ui).

Music (menu, intro, ambiences, stalker, attack sting) is in `game/assets/audio/music/`: replace a file with
another of the same name. Which track plays when is listed in docs/ASSETS.md; the duck levels (how much quieter
the ambience gets while stalked) are `DuckStalkDb` / `DuckStingDb` in `src/Audio/MusicDirector.cs`.

## 6. When something breaks
- Red errors in the **Output** / **Debugger** panel at the bottom: read the first line, it names the node.
- A scene will not open after an edit: `git checkout game/scenes/Intro.tscn` brings back the last committed one
  (git keeps every committed version).
- Commit what you like: `git add -A`, `git commit -m "Intro: slower hatch"`, `git push`.

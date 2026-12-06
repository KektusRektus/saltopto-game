# Terminal UI

The operator's field terminal follows Patrik's **Cassette Terminal** design system (a claude.ai design-system
artifact, "Cassette Terminal"; first built for Anten-O-Matic 3.1). The UI is in English. Screenshot:
`docs/terminal-m6.png`.

## Rules taken from the system
- **One colour.** Every UI tone is mixed from one accent on near-black. Theme: Amber (`TerminalStyle`: `Bg`,
  `Panel`, `Field`, `Line`, `Line2`, `Muted`, `MutedStrong`, `Ink`, `Acc`, `Bad`, `AccentInk`).
- **The workspace stays neutral.** The 3D map and the photos keep the blueprint palette (`ws-*`): the point cloud is
  drawn in hard height bands floor `ws-axis`, below 0.4 m `ws-sel`, below 1 m `ws-dim`, below 1.8 m `ws-ink`, above
  `ws-muted`; the unit as the base station places it `ws-edit`; a spin scan in progress `ws-hover`; go-to target
  `ws-sel` (going), `ws-edit` (arrived), `bad` (gave up).
- **Flat and sharp.** No radius, no drop shadows, no gradients; the only shadow is the 6 px glow (title, KPI values,
  live dot, hovered primary button).
- **Terminal type.** One monospaced family (Cascadia Mono, Consolas, DejaVu Sans Mono). Labels, legends, keys
  uppercase with tracking; values and sentences in sentence case. Type scale in `TerminalStyle.Type`.
- **Instrument details.** Accent corner tick on panels, `▌` before legends, `>` before status messages, blinking
  block cursor after the wordmark, dashed progress fill (`DashBar`), scanline overlay on the chrome panels (F3).
- **Solid fills mean "on".** In the settings ribbon a solid key is what runs on the robot now; a staged key (not
  yet uploaded) is an accent outline with a 16 % fill.
- **Voice.** Terse, present tense, no exclamation marks: "Still 0012 received: apex, gain 0.25", "Upload failed: no
  ack from the unit (link too weak). Retry".

## Components (game/src/Terminal)
| System | Here |
| --- | --- |
| ct-brand, ct-title, ct-cur, ct-kpi, ct-dot | `TerminalView.BuildBrand`, `StatusDot` |
| ct-panel (legend, corner tick), ct-scan | `TerminalPanel` |
| ct-view, ct-fpanel | map and camera panels (`workspace: true`), map legend |
| ct-bar | `DashBar` |
| ct-ribbon, ct-rg, ct-rb | `ModuleBay`, `RibbonKey` |
| ct-main | `MainButton` (UPLOAD SETTINGS) |
| ct-status, ct-msg, ct-kbd | `TerminalView.BuildStatusBar`, `TerminalStyle.Kbd` |

Not used yet: ct-tape (moving-scale indicator; a candidate for altitude or RSSI), tabs, menus, console log.

## Settings (gamified)
The robot's settings are staged on the ribbon and sent with UPLOAD SETTINGS over the radio
(`RadioLink.SendCommand`, `Hopper.Configure`): without a link nothing changes, and a robot reset forgets them (they
are staged again). Each group shows what its choice costs (power, radio rate); the uplink group shows the expected
power with the time left on the battery and the share of the radio channel the sensors will use.

## Debug panel (F12)
`DebugPanel` floats over the map with a warning-tone (`Bad`) frame and legend, and a "DEBUG · …" line over the map
lists every switch that is on, so a screenshot never passes for the real game. Switches: true level, ideal radio
(`RadioLink.Ideal`: −40 dBm and no packet loss everywhere, for long trips without relays), infinite battery
(`Battery.Infinite`), pause and sim speed ×0.1–×4, reset unit, previous/next bunker seed. It also shows the truth:
the unit's real position and how far the base station's estimate is from it. The switches survive a unit reset.
`--debug` on the command line opens it (for screenshots).

## Main menu (game/src/Menu/MainMenu.cs)
Same system as the terminal: Title brand with the cursor glow, one `TerminalPanel` "Play · new operation" with
three independent ribbon-key rows (Difficulty, Debris, Bunker size; solid fill = chosen), the site seed (◀ ▶
random), a summary line, then `MainButton` DEPLOY ▸, a disabled EDITOR · LATER key and QUIT. Keys: Enter deploy,
←/→ seed, Esc quit. In the terminal, Esc opens the pause menu (`PauseMenu`: RESUME ▸, ABANDON · MAIN MENU,
QUIT; Esc again resumes); the level stops processing while it is open.

Display group: **Pts max** 25k / 50k / 100k / all caps the points drawn per cloud (map, laser); over it the points
far from the unit are thinned first (`CloudThinning`), the maps themselves keep everything.

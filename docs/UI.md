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

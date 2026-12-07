using System;
using System.Collections.Generic;
using Godot;
using Saltopto.Game.Audio;
using Saltopto.Game.Terminal;
using Saltopto.Sim.Play;

namespace Saltopto.Game.Menu;

/// <summary>
/// The main menu in the Cassette Terminal look. For now only Play: three independent settings (difficulty, debris,
/// bunker size) plus the bunker seed, then DEPLOY. The editor is announced but not built yet.
/// Keys: Enter deploys, ←/→ change the seed, Esc quits.
/// </summary>
public partial class MainMenu : Control
{
    private readonly SoundBank? _sounds;
    private PlaySetup _setup;
    private readonly List<Action> _refresh = new();
    private Label _seed = null!, _summary = null!;

    /// <summary>The operator chose a run.</summary>
    public event Action<PlaySetup>? Deploy;

    public MainMenu() : this(PlaySetup.Default(), null) { }

    public MainMenu(PlaySetup setup, SoundBank? sounds)
    {
        _setup = setup;
        _sounds = sounds;
    }

    public override void _Ready()
    {
        SetAnchorsAndOffsetsPreset(LayoutPreset.FullRect); // the parent is a plain Node: fill the window
        System.Globalization.CultureInfo.CurrentCulture = System.Globalization.CultureInfo.InvariantCulture;
        var ground = new Panel { MouseFilter = MouseFilterEnum.Ignore };
        ground.SetAnchorsPreset(LayoutPreset.FullRect);
        ground.AddThemeStyleboxOverride("panel", TerminalStyle.Box(TerminalStyle.Bg));
        AddChild(ground);

        var center = new CenterContainer();
        center.SetAnchorsPreset(LayoutPreset.FullRect);
        AddChild(center);
        var column = new VBoxContainer { CustomMinimumSize = new Vector2(720, 0) };
        column.AddThemeConstantOverride("separation", 14);
        center.AddChild(column);

        var title = new HBoxContainer();
        title.AddChild(TerminalStyle.Text("SALTOPTO ", TerminalStyle.Type.Title, TerminalStyle.Ink, glow: true));
        title.AddChild(TerminalStyle.Text("FT-2", TerminalStyle.Type.Title, TerminalStyle.Acc, glow: true));
        column.AddChild(title);
        column.AddChild(TerminalStyle.Text("FIELD TERMINAL · OPERATOR CONSOLE · SELECT OPERATION", TerminalStyle.Type.Micro, TerminalStyle.Muted));

        var play = new TerminalPanel("Play · new operation");
        column.AddChild(play);
        var rows = new VBoxContainer();
        rows.AddThemeConstantOverride("separation", 10);
        play.Content.AddChild(rows);

        Choice(rows, "Unit", UnitKind.All, u => u.Name, () => _setup.Unit, u => _setup = _setup with { Unit = u });
        Choice(rows, "Difficulty", Difficulty.All, d => d.Name, () => _setup.Difficulty, d => _setup = _setup with { Difficulty = d });
        Choice(rows, "Debris", DebrisLevel.All, d => d.Name, () => _setup.Debris, d => _setup = _setup with { Debris = d });
        Choice(rows, "Rebar pits", PitLevel.All, p => p.Name, () => _setup.Pits, p => _setup = _setup with { Pits = p });
        Choice(rows, "Bunker size", BunkerSize.All, s => s.Name, () => _setup.Size, s => _setup = _setup with { Size = s });

        rows.AddChild(TerminalStyle.Text("SITE SEED", TerminalStyle.Type.Micro, TerminalStyle.Muted));
        var seedRow = new HBoxContainer();
        seedRow.AddThemeConstantOverride("separation", 4);
        RibbonKey prev = new("◀"), next = new("▶"), random = new("random");
        prev.Pressed += () => Seed(_setup.Seed - 1);
        next.Pressed += () => Seed(_setup.Seed + 1);
        random.Pressed += () => Seed((int)(GD.Randi() % 100000));
        seedRow.AddChild(prev);
        seedRow.AddChild(next);
        seedRow.AddChild(random);
        _seed = TerminalStyle.Text("", TerminalStyle.Type.Control, TerminalStyle.Ink);
        _seed.SizeFlagsVertical = SizeFlags.ShrinkCenter;
        seedRow.AddChild(_seed);
        rows.AddChild(seedRow);

        _summary = TerminalStyle.Text("", TerminalStyle.Type.Body, TerminalStyle.MutedStrong);
        rows.AddChild(_summary);

        var actions = new HBoxContainer();
        actions.AddThemeConstantOverride("separation", 10);
        var deploy = new MainButton("Deploy ▸");
        deploy.Pressed += DoDeploy;
        actions.AddChild(deploy);
        var editor = new RibbonKey("editor · later") { Disabled = true, TooltipText = "The level editor is not built yet." };
        editor.SizeFlagsVertical = SizeFlags.ShrinkCenter;
        actions.AddChild(editor);
        actions.AddChild(new Control { SizeFlagsHorizontal = SizeFlags.ExpandFill });
        var quit = new RibbonKey("quit");
        quit.SizeFlagsVertical = SizeFlags.ShrinkCenter;
        quit.Pressed += () => GetTree().Quit();
        actions.AddChild(quit);
        column.AddChild(actions);

        column.AddChild(TerminalStyle.Text("> Enter deploy · ←/→ seed · Esc quit", TerminalStyle.Type.Control, TerminalStyle.Muted));
        Refresh();
    }

    /// <summary>One setting: a label and a ribbon key per option, the chosen one lit.</summary>
    private void Choice<T>(VBoxContainer rows, string name, T[] options, Func<T, string> label, Func<T> get, Action<T> set) where T : class
    {
        rows.AddChild(TerminalStyle.Text(name.ToUpperInvariant(), TerminalStyle.Type.Micro, TerminalStyle.Muted));
        var row = new HBoxContainer();
        row.AddThemeConstantOverride("separation", 4);
        rows.AddChild(row);
        foreach (T o in options)
        {
            var key = new RibbonKey(label(o)) { CustomMinimumSize = new Vector2(96, 0) };
            key.Pressed += () =>
            {
                set(o);
                _sounds?.Play("ui_move");
                Refresh();
            };
            _refresh.Add(() => key.Shown = ReferenceEquals(get(), o) ? RibbonKey.State.On : RibbonKey.State.Off);
            row.AddChild(key);
        }
    }

    private void Seed(int seed)
    {
        _setup = _setup with { Seed = Math.Max(0, seed) };
        _sounds?.Play("ui_move");
        Refresh();
    }

    private void Refresh()
    {
        foreach (Action a in _refresh) a();
        _seed.Text = $"  {_setup.Seed:D5}";
        Difficulty d = _setup.Difficulty;
        double side = _setup.Bunker.Size;
        _summary.Text = $"{d.Things} thing{(d.Things > 1 ? "s" : "")} · speed x{d.Thing.Speed:0.##} · back after x{d.Thing.Cooldown:0.##}" +
                        $"   |   {_setup.Size.Rooms}×{_setup.Size.Rooms} rooms, {side:0} m site   |   debris x{_setup.Debris.Factor:0.##}, {_setup.Pits.Count} pit{(_setup.Pits.Count == 1 ? "" : "s")}";
    }

    private void DoDeploy()
    {
        _sounds?.Play("ui_confirm");
        Deploy?.Invoke(_setup);
    }

    public override void _UnhandledInput(InputEvent e)
    {
        if (e is not InputEventKey { Pressed: true } key) return;
        switch (key.Keycode)
        {
            case Key.Enter or Key.KpEnter when !key.Echo: DoDeploy(); break;
            case Key.Left: Seed(_setup.Seed - 1); break;
            case Key.Right: Seed(_setup.Seed + 1); break;
            case Key.Escape when !key.Echo: GetTree().Quit(); break;
            default: return;
        }
        GetViewport().SetInputAsHandled();
    }
}

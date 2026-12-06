using System.Collections.Generic;
using Godot;
using Saltopto.Game.Debug;
using Saltopto.Sim.Robots;

namespace Saltopto.Game.Terminal;

/// <summary>
/// Developer switches over the map (F12): things no operator could do (see the true level, a perfect radio, a battery
/// that never drains, sim speed, another bunker) and the truth an operator never sees (how far the base station's
/// estimate is from where the robot really is). A floating panel with a ▌ legend in the warning tone, so a screenshot
/// never passes for the real game. The switches outlive a robot reset: they are applied to every new session.
/// </summary>
public partial class DebugPanel : PanelContainer
{
    private static readonly double[] Speeds = { 0.1, 0.5, 1, 2, 4 };

    private LevelDebugView _level = null!;
    private RibbonKey _truth = null!, _radioSim = null!, _radioIdeal = null!, _battDrain = null!, _battInf = null!, _pause = null!;
    private readonly List<(double Speed, RibbonKey Key)> _speeds = new();
    private Label _seed = null!, _error = null!, _truePos = null!, _thing = null!;
    private string? _report;

    /// <summary>Debug: a perfect radio channel everywhere (no relays needed).</summary>
    public bool IdealRadio { get; private set; }
    /// <summary>Debug: the battery's charge never drops.</summary>
    public bool InfiniteBattery { get; private set; }

    public DebugPanel() { }

    public DebugPanel(LevelDebugView level)
    {
        _level = level;
        Visible = false;
        MouseFilter = MouseFilterEnum.Stop;
        AddThemeStyleboxOverride("panel", TerminalStyle.Box(TerminalStyle.Panel with { A = 0.96f }, TerminalStyle.Bad, 1, 10, 8));
        var v = new VBoxContainer();
        v.AddThemeConstantOverride("separation", 6);
        AddChild(v);
        v.AddChild(TerminalStyle.Text("▌ DEBUG · F12", TerminalStyle.Type.Legend, TerminalStyle.Bad));
        v.AddChild(TerminalStyle.Text("NOT PART OF THE GAME", TerminalStyle.Type.Micro, TerminalStyle.Muted));

        _truth = Key("show");
        _truth.Pressed += () => SetTruth(!_level.TruthShown);
        Group(v, "True level", _truth);

        _radioSim = Key("simulated");
        _radioIdeal = Key("ideal");
        _radioSim.Pressed += () => SetRadio(false);
        _radioIdeal.Pressed += () => SetRadio(true);
        Group(v, "Radio", _radioSim, _radioIdeal);

        _battDrain = Key("drains");
        _battInf = Key("infinite");
        _battDrain.Pressed += () => SetBattery(false);
        _battInf.Pressed += () => SetBattery(true);
        Group(v, "Battery", _battDrain, _battInf);

        _pause = Key("pause");
        _pause.Pressed += () => { if (_level.Hopper is { } h) h.Paused = !h.Paused; };
        var speedKeys = new List<RibbonKey> { _pause };
        foreach (double s in Speeds)
        {
            RibbonKey k = Key($"x{s:0.#}");
            k.CustomMinimumSize = new Vector2(38, 0);
            k.Pressed += () => SetSpeed(s);
            _speeds.Add((s, k));
            speedKeys.Add(k);
        }
        Group(v, "Sim speed", speedKeys.ToArray());

        RibbonKey reset = Key("reset unit"), prev = Key("◀"), next = Key("▶");
        reset.Pressed += () => { _level.Hopper?.Reset(); _report = "Debug: unit reset at the start"; };
        prev.Pressed += () => NewLevel(-1);
        next.Pressed += () => NewLevel(+1);
        _seed = TerminalStyle.Text("", TerminalStyle.Type.Control, TerminalStyle.Ink);
        _seed.SizeFlagsVertical = SizeFlags.ShrinkCenter;
        Group(v, "Unit · level", reset, prev, next);
        ((HBoxContainer)v.GetChild(v.GetChildCount() - 1)).AddChild(_seed);

        v.AddChild(TerminalStyle.Text("TRUTH", TerminalStyle.Type.Micro, TerminalStyle.Muted));
        _truePos = TerminalStyle.Text("", TerminalStyle.Type.Control, TerminalStyle.Ink);
        _error = TerminalStyle.Text("", TerminalStyle.Type.Control, TerminalStyle.Ink);
        v.AddChild(_truePos);
        v.AddChild(_error);
        _thing = TerminalStyle.Text("", TerminalStyle.Type.Control, TerminalStyle.Ink);
        v.AddChild(_thing);
    }

    private static RibbonKey Key(string text) => new(text);

    private static void Group(VBoxContainer v, string name, params RibbonKey[] keys)
    {
        v.AddChild(TerminalStyle.Text(name.ToUpperInvariant(), TerminalStyle.Type.Micro, TerminalStyle.Muted));
        var row = new HBoxContainer();
        row.AddThemeConstantOverride("separation", 4);
        foreach (RibbonKey k in keys) row.AddChild(k);
        v.AddChild(row);
    }

    public void SetTruth(bool shown)
    {
        _level.SetTruth(shown);
        _report = shown ? "Debug: true level shown" : "Operator view: base station map only";
    }

    private void SetRadio(bool ideal)
    {
        IdealRadio = ideal;
        _report = ideal ? "Debug: ideal radio, the signal reaches everywhere" : "Radio simulated again";
    }

    private void SetBattery(bool infinite)
    {
        InfiniteBattery = infinite;
        _report = infinite ? "Debug: battery never drains" : "Battery drains again";
    }

    private void SetSpeed(double s)
    {
        if (_level.Hopper is not { } h) return;
        h.TimeScale = s;
        h.Paused = false;
        _report = $"Debug: sim speed x{s:0.#}";
    }

    private void NewLevel(int step)
    {
        _level.NextSeed(step);
        _report = $"Debug: bunker seed {_level.Seed}";
    }

    /// <summary>The latest thing the panel did, for the status bar (once).</summary>
    public string? TakeReport()
    {
        string? r = _report;
        _report = null;
        return r;
    }

    /// <summary>Short list of the switches that are on, for the warning over the map (empty = none).</summary>
    public string ActiveSummary(HopperDebugView? h)
    {
        var on = new List<string>();
        if (_level.TruthShown) on.Add("TRUE LEVEL");
        if (IdealRadio) on.Add("IDEAL RADIO");
        if (InfiniteBattery) on.Add("INFINITE BATTERY");
        if (h is { TimeScale: not 1.0 }) on.Add($"SPEED x{h.TimeScale:0.#}");
        return string.Join(" · ", on);
    }

    /// <summary>Applies the switches to the current session (a reset makes a new radio and battery) and refreshes
    /// the panel.</summary>
    public void Apply(HopperDebugView h)
    {
        h.Link.Ideal = IdealRadio;
        h.Robot.Battery.Infinite = InfiniteBattery;
        if (!Visible) return;

        _truth.Shown = _level.TruthShown ? RibbonKey.State.On : RibbonKey.State.Off;
        _radioSim.Shown = IdealRadio ? RibbonKey.State.Off : RibbonKey.State.On;
        _radioIdeal.Shown = IdealRadio ? RibbonKey.State.On : RibbonKey.State.Off;
        _battDrain.Shown = InfiniteBattery ? RibbonKey.State.Off : RibbonKey.State.On;
        _battInf.Shown = InfiniteBattery ? RibbonKey.State.On : RibbonKey.State.Off;
        _pause.Shown = h.Paused ? RibbonKey.State.On : RibbonKey.State.Off;
        foreach (var (s, k) in _speeds) k.Shown = !h.Paused && h.TimeScale == s ? RibbonKey.State.On : RibbonKey.State.Off;
        _seed.Text = $" seed {_level.Seed}";

        Hopper r = h.Robot;
        _truePos.Text = $"unit  {r.Position.X:F2} {r.Position.Y:F2} {r.Position.Z:F2} m";
        if (h.Station.LastFrame is { } f)
        {
            double dx = f.Position.X - r.Position.X, dy = f.Position.Y - r.Position.Y;
            double e = System.Math.Sqrt(dx * dx + dy * dy);
            _error.Text = $"base estimate off by {e * 100:F0} cm";
            _error.AddThemeColorOverride("font_color", e > 0.3 ? TerminalStyle.Bad : TerminalStyle.Ink);
        }
        else _error.Text = "base estimate: no frame yet";
        if (h.Thing is { } th)
            _thing.Text = $"thing 1/{h.Things.Count} {th.State.ToString().ToLowerInvariant()}{(th.Peeking ? " (peeking)" : "")}  {Sim.Numerics.MathUtil.Hypot(th.Position.X - r.Position.X, th.Position.Y - r.Position.Y):F1} m  seen {th.SeenCount}  hits {th.Attacks}";
        else _thing.Text = "thing: none in this level";
    }
}

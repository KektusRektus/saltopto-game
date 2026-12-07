using System;
using System.Collections.Generic;
using Godot;
using Saltopto.Game.Debug;
using Saltopto.Sim.Robots;
using Saltopto.Sim.Sensors;

namespace Saltopto.Game.Terminal;

/// <summary>
/// The settings ribbon (ct-ribbon): the robot's settings as groups of keys, each group with what its choice costs
/// (power, radio). A solid key is what runs on the robot now; an outlined accent key is staged: it goes to the robot
/// only with UPLOAD SETTINGS, over the radio, so without a link nothing changes, and a robot reset forgets it (staged
/// again). Display keys act at once. Reference: the settings panel (reference/index.html, wire()).
/// </summary>
public partial class ModuleBay : PanelContainer
{
    private HopperDebugView? _session;
    private Hopper? _robot;
    private RobotConfig _staged = new();
    private readonly List<(Func<RobotConfig, int> Get, RibbonKey[] Keys)> _rows = new();
    private readonly List<(RibbonKey[] Keys, Func<int> Get)> _localRows = new();
    private Label _tofCost = null!, _camCost = null!, _hopCost = null!, _power = null!, _air = null!, _state = null!;
    private MainButton _upload = null!;
    private StatusDot _stagedDot = null!;
    private HBoxContainer _groups = null!;
    private double _smoothPower = -1;
    private string? _report;

    public override void _Ready()
    {
        AddThemeStyleboxOverride("panel", TerminalStyle.Box(TerminalStyle.Panel, TerminalStyle.Line2, 1));
        _groups = new HBoxContainer();
        _groups.AddThemeConstantOverride("separation", 0);
        AddChild(_groups);

        VBoxContainer hop = Group("Hop · gait", out _hopCost);
        Row(hop, "Gait", new[] { "Chain", "Stop" }, c => c.Gait == Gait.Stop ? 1 : 0,
            (c, i) => c with { Gait = i == 1 ? Gait.Stop : Gait.Chain },
            new[] { "Chain hops without a pause: fast", "Settle after every hop: slow, steady" });
        Row(hop, "Spin/hop", new[] { "0°", "360°", "720°" }, c => c.ScanSpin > 3 * Math.PI ? 2 : c.ScanSpin > 0 ? 1 : 0,
            (c, i) => c with { ScanSpin = i * 2 * Math.PI },
            new[] { "No spin in flight", "One turn per hop: the dToF sweeps the room, hops get rougher", "Two turns per hop: more sweep, much rougher" });
        Row(hop, "Face tgt", new[] { "On", "Off" }, c => c.AssistFacesTarget ? 0 : 1,
            (c, i) => c with { AssistFacesTarget = i == 0 },
            new[] { "Go-to turns the unit towards the target: the sensor looks where it hops", "Go-to hops with the heading it has" });

        VBoxContainer tof = Group("dToF · VL53", out _tofCost);
        Row(tof, "Grid", new[] { "8×8", "4×4" }, c => c.Tof.Zones == 4 ? 1 : 0,
            (c, i) => c with { Tof = c.Tof with { Zones = i == 1 ? 4 : 8 } },
            new[] { "64 zones at 15 Hz: detail", "16 zones at 60 Hz: speed, coarse" });
        Row(tof, "Chip", new[] { "L5", "L8" }, c => c.Tof.Model == TofModel.L8 ? 1 : 0,
            (c, i) => c with { Tof = c.Tof with { Model = i == 1 ? TofModel.L8 : TofModel.L5 } },
            new[] { "VL53L5CX", "VL53L8CX: about 1.7x range in ambient light, less noise, lower power" });
        Row(tof, "Mode", new[] { "Auto", "Cont" }, c => c.Tof.Mode == TofRangingMode.Continuous ? 1 : 0,
            (c, i) => c with { Tof = c.Tof with { Mode = i == 1 ? TofRangingMode.Continuous : TofRangingMode.Autonomous } },
            new[] { "Autonomous: 20 ms integration", "Continuous: integrates the whole frame: more range, less noise, smears while turning" });

        VBoxContainer cam = Group("Camera · OV2640", out _camCost);
        Row(cam, "Res", new[] { "160", "320" }, c => c.Camera.Resolution == CameraResolution.Qvga ? 1 : 0,
            (c, i) => c with { Camera = c.Camera with { Resolution = i == 1 ? CameraResolution.Qvga : CameraResolution.Qqvga } },
            new[] { "QQVGA 160x120: fast", "QVGA 320x240: slower on the ESP32 (the thumbnail sent is 80x60 either way)" });
        Row(cam, "LED", new[] { "Auto", "On", "Off" }, c => (int)c.Camera.Led,
            (c, i) => c with { Camera = c.Camera with { Led = (CameraLed)i } },
            new[] { "LED when it is dark", "LED always", "No LED: in the bunker the stills are black" });
        Row(cam, "Shoot", new[] { "Both", "Apex", "Stand" }, c => (int)c.Camera.When,
            (c, i) => c with { Camera = c.Camera with { When = (CameraWhen)i } },
            new[] { "Top of the hop while hopping, else standing", "Only at the top of a hop (about 1 m up, looking down)", "Only while standing" });
        Row(cam, "Every", new[] { "0.5 s", "1 s", "2 s" }, c => c.Camera.Period < 0.75 ? 0 : c.Camera.Period < 1.5 ? 1 : 2,
            (c, i) => c with { Camera = c.Camera with { Period = i == 0 ? 0.5 : i == 1 ? 1 : 2 } },
            new[] { "Two stills a second: more radio and power", "One still a second", "One still every two seconds" });

        VBoxContainer laser = Group("Laser · line", out Label laserNote);
        laserNote.Text = "Z: SWEEP";
        Row(laser, "Res", new[] { "CIF", "SVGA", "UXGA" }, c => (int)c.Laser.Mode,
            (c, i) => c with { Laser = c.Laser with { Mode = (LaserMode)i } },
            new[] { "400x300 at 12 fps: quick sweep, coarser line", "800x600 at 5 fps", "1600x1200 at 1.5 fps: slow, finest line" });
        Row(laser, "Sweep", new[] { "90°", "180°", "360°" }, c => c.Laser.Sector < 2 ? 0 : c.Laser.Sector < 4 ? 1 : 2,
            (c, i) => c with { Laser = c.Laser with { Sector = (i == 0 ? 90 : i == 1 ? 180 : 360) * Math.PI / 180 } },
            new[] { "A quarter turn centred on where it looks", "Half a turn", "All round" });

        VBoxContainer disp = Group("Display", out Label dispNote);
        dispNote.Text = "LOCAL";
        LocalRow(disp, "Map", new[] { "Pts", "Surf", "Both", "Off" },
            () => (int)(_session?.MapView?.Shown ?? BaseMapView.Mode.Points), i => _session?.MapView?.SetMode((BaseMapView.Mode)i));
        LocalRow(disp, "Pts max", new[] { "25k", "50k", "100k", "All" },
            () => System.Array.IndexOf(LaserBudgets, _laserBudget), i => _laserBudget = LaserBudgets[i]);

        VBoxContainer up = Group("Uplink", out _state, last: true);
        ((Control)up.GetParent()).SizeFlagsHorizontal = SizeFlags.ExpandFill;
        _power = TerminalStyle.Text("", TerminalStyle.Type.Control, TerminalStyle.Ink);
        _air = TerminalStyle.Text("", TerminalStyle.Type.Control, TerminalStyle.Ink);
        up.AddChild(_power);
        up.AddChild(_air);
        up.AddChild(new Control { SizeFlagsVertical = SizeFlags.ExpandFill });
        var action = new HBoxContainer();
        action.AddThemeConstantOverride("separation", 10);
        _upload = new MainButton("Upload settings") { TooltipText = "Send the staged settings to the unit over the radio" };
        _upload.Pressed += Upload;
        action.AddChild(_upload);
        _stagedDot = new StatusDot { SizeFlagsVertical = SizeFlags.ShrinkCenter };
        action.AddChild(_stagedDot);
        up.AddChild(action);
    }

    /// <summary>A ribbon group (ct-rg): micro label, a cost note, then the key rows; a quiet rule on the right.</summary>
    private VBoxContainer Group(string title, out Label note, bool last = false)
    {
        var p = new PanelContainer();
        StyleBoxFlat box = TerminalStyle.Box(Colors.Transparent, null, 0, 10, 6);
        if (!last) { box.BorderWidthRight = 1; box.BorderColor = TerminalStyle.Line; }
        p.AddThemeStyleboxOverride("panel", box);
        _groups.AddChild(p);
        var v = new VBoxContainer();
        v.AddThemeConstantOverride("separation", 4);
        p.AddChild(v);
        var head = new HBoxContainer();
        head.AddThemeConstantOverride("separation", 10);
        head.AddChild(TerminalStyle.Text(title.ToUpperInvariant(), TerminalStyle.Type.Micro, TerminalStyle.Muted));
        note = TerminalStyle.Text("", TerminalStyle.Type.Micro, TerminalStyle.MutedStrong);
        note.SizeFlagsHorizontal = SizeFlags.ExpandFill;
        note.HorizontalAlignment = HorizontalAlignment.Right;
        head.AddChild(note);
        v.AddChild(head);
        return v;
    }

    private void Row(VBoxContainer group, string label, string[] options, Func<RobotConfig, int> get,
        Func<RobotConfig, int, RobotConfig> set, string[] tips)
    {
        RibbonKey[] keys = AddRow(group, label, options, tips);
        for (int i = 0; i < keys.Length; i++)
        {
            int k = i;
            keys[i].Pressed += () => { _staged = set(_staged, k); Refresh(); };
        }
        _rows.Add((get, keys));
    }

    private void LocalRow(VBoxContainer group, string label, string[] options, Func<int> get, Action<int> set)
    {
        RibbonKey[] keys = AddRow(group, label, options, null);
        for (int i = 0; i < keys.Length; i++)
        {
            int k = i;
            keys[i].Pressed += () => { set(k); Refresh(); };
        }
        _localRows.Add((keys, get));
    }

    private static RibbonKey[] AddRow(VBoxContainer group, string label, string[] options, string[]? tips)
    {
        var row = new HBoxContainer();
        row.AddThemeConstantOverride("separation", 3);
        Label l = TerminalStyle.Text(label.ToUpperInvariant(), TerminalStyle.Type.Label, TerminalStyle.Muted);
        l.CustomMinimumSize = new Vector2(72, 0);
        l.SizeFlagsVertical = SizeFlags.ShrinkCenter;
        row.AddChild(l);
        var keys = new RibbonKey[options.Length];
        for (int i = 0; i < options.Length; i++)
        {
            keys[i] = new RibbonKey(options[i]) { TooltipText = tips?[i] ?? "" };
            row.AddChild(keys[i]);
        }
        group.AddChild(row);
        return keys;
    }

    /// <summary>Follow the terminal's current session; a new unit starts with its own defaults, so whatever differs
    /// from the console is staged again.</summary>
    /// <summary>Most points drawn per cloud, map and laser (0 = all): far ones are thinned first. Kept across robot
    /// resets and levels.</summary>
    private static readonly int[] LaserBudgets = { 25_000, 50_000, 100_000, 0 };
    private int _laserBudget = 50_000;

    public void Attach(HopperDebugView session)
    {
        _session = session;
        if (session.LaserView.Budget != _laserBudget) session.LaserView.Budget = _laserBudget;
        if (session.MapView is { } mv) mv.PointBudget = _laserBudget;
        // the settings are the hopper's (the walker has none to change yet)
        Visible = session.Robot is not null;
        if (session.Robot is null) { _robot = null; return; }
        if (ReferenceEquals(session.Robot, _robot)) return;
        bool first = _robot is null;
        _robot = session.Robot;
        if (first) _staged = _robot.Config;
        else if (_staged != _robot.Config) _report = "Unit restarted with its defaults: settings staged again";
        _smoothPower = -1;
        Refresh();
    }

    /// <summary>The latest report for the status bar, once.</summary>
    public string? TakeReport()
    {
        string? r = _report;
        _report = null;
        return r;
    }

    private void Upload()
    {
        if (_session is null || _robot is null) return;
        int n = Changes(_robot.Config);
        if (n == 0) { _report = "Settings in sync: nothing to send"; return; }
        if (_session.Link.SendCommand())
        {
            _robot.Configure(_staged);
            _report = $"Settings uploaded: {n} change{(n == 1 ? "" : "s")} acknowledged";
        }
        else _report = "Upload failed: no ack from the unit (link too weak). Retry";
        Refresh();
    }

    private int Changes(RobotConfig applied)
    {
        int n = 0;
        foreach (var (get, _) in _rows) if (get(_staged) != get(applied)) n++;
        return n;
    }

    public override void _Process(double delta)
    {
        if (_robot is null || _session is null) return;
        _smoothPower = _smoothPower < 0 ? _robot.Power.Total : _smoothPower + (_robot.Power.Total - _smoothPower) * Math.Min(1, delta / 3);
        Refresh();
    }

    private void Refresh()
    {
        if (_robot is null) return;
        RobotConfig applied = _robot.Config;
        foreach (var (get, keys) in _rows)
        {
            int want = get(_staged), now = get(applied);
            for (int i = 0; i < keys.Length; i++)
                keys[i].Shown = i == now ? RibbonKey.State.On : i == want ? RibbonKey.State.Staged : RibbonKey.State.Off;
        }
        foreach (var (keys, get) in _localRows)
        {
            int sel = get();
            for (int i = 0; i < keys.Length; i++) keys[i].Shown = i == sel ? RibbonKey.State.On : RibbonKey.State.Off;
        }
        int changes = Changes(applied);
        _stagedDot.Shown = changes > 0 ? StatusDot.State.Live : StatusDot.State.Off;
        _state.Text = changes == 0 ? "IN SYNC" : $"{changes} STAGED";

        // what the staged settings cost
        double tofW = TofOptics.Power(_staged.Tof);
        _tofCost.Text = $"{tofW:F2} W · {TofKbit(_staged.Tof):F0} KBIT/S";
        var (camW, camKbit) = CameraCost(_staged.Camera, _robot.Params);
        _camCost.Text = $"{camW:F2} W · {camKbit:F0} KBIT/S";
        _hopCost.Text = _staged.ScanSpin > 0 ? "MAP + · HOPS −" : "";
        double delta = tofW - TofOptics.Power(applied.Tof) + camW - CameraCost(applied.Camera, _robot.Params).W;
        double power = Math.Max(0.1, _smoothPower + delta);
        double whLeft = _robot.Battery.Soc * _robot.Params.CapacityAh * 3.7;
        _power.Text = $"POWER  {power:F2} W · {whLeft / power * 60:F0} min left";
        var link = _session!.Link;
        double air = (Airtime(TofBytes(_staged.Tof), 1 / TofOptics.From(_staged.Tof).Period)
                      + Airtime(16 + 20 * 15 * 2 + 2500, 1 / _staged.Camera.Period)) / Math.Max(0.05, 1 - link.PacketErrorRate);
        _air.Text = $"AIR    {air * 100:F1} % of the channel";
        _air.AddThemeColorOverride("font_color", air > 0.6 ? TerminalStyle.Bad : TerminalStyle.Ink);
    }

    /// <summary>dToF frame on the air: header, a status byte per zone, about 1.2 targets of 5 bytes per zone.</summary>
    private static double TofBytes(TofParams p) => 36 + p.Zones * p.Zones * 7;

    private static double TofKbit(TofParams p) => TofBytes(p) * 8 / TofOptics.From(p).Period / 1000;

    /// <summary>Airtime per second of a packet stream (0.4 ms per packet plus 1 Mbit/s; see RadioLink).</summary>
    private static double Airtime(double bytes, double perSecond) => perSecond * (0.0004 + bytes * 8 / 1e6);

    /// <summary>Average camera power (idle plus the busy time and LED of one still per period) and its radio rate.</summary>
    private static (double W, double Kbit) CameraCost(CameraParams c, HopperParams p)
    {
        bool led = c.Led == CameraLed.On || (c.Led == CameraLed.Auto && c.Ambient < 0.3);
        int w = c.Width, h = c.Height;
        double tGrab = (w > 200 ? 0.05 : 0.03) * (led ? 2 : 1.3) + 0.002;
        double tTot = tGrab + w * h * c.CyclesPerPixel / 240e6 + w * h * 2 / 40e6 + 0.003;
        double watt = p.PowerCameraIdle + (p.PowerCameraActive * tTot + (led ? p.PowerCameraLed * tGrab : 0)) / c.Period;
        int gy = (int)Math.Round(c.TilesX * 0.75);
        return (watt, (16 + c.TilesX * gy * 2 + 2500) * 8 / c.Period / 1000);
    }
}

/// <summary>A ribbon key (ct-rb): outline, ink text; hover: accent outline and a 16 % accent fill; on: solid accent
/// with accent-ink text; staged: accent outline and text, 16 % fill.</summary>
public partial class RibbonKey : Button
{
    public enum State { Off, On, Staged }

    private State _state = (State)(-1);

    public RibbonKey(string text)
    {
        Text = text.ToUpperInvariant();
        FocusMode = FocusModeEnum.None;
        CustomMinimumSize = new Vector2(46, 0);
        TerminalStyle.Typed(this, TerminalStyle.Type.Control, TerminalStyle.Ink);
        Shown = State.Off;
    }

    public RibbonKey() : this("") { }

    public State Shown
    {
        get => _state;
        set
        {
            if (value == _state) return;
            _state = value;
            Color acc = TerminalStyle.Acc, fill16 = acc with { A = 0.16f };
            (Color bg, Color border, Color text) = value switch
            {
                State.On => (acc, acc, TerminalStyle.AccentInk),
                State.Staged => (fill16, acc, acc),
                _ => (Colors.Transparent, TerminalStyle.Line2, TerminalStyle.Ink),
            };
            AddThemeStyleboxOverride("normal", TerminalStyle.Box(bg, border, 1, 7, 3));
            AddThemeStyleboxOverride("pressed", TerminalStyle.Box(bg, border, 1, 7, 3));
            AddThemeStyleboxOverride("hover", TerminalStyle.Box(value == State.On ? acc : fill16, acc, 1, 7, 3));
            AddThemeStyleboxOverride("hover_pressed", TerminalStyle.Box(value == State.On ? acc : fill16, acc, 1, 7, 3));
            foreach (string c in new[] { "font_color", "font_pressed_color", "font_hover_color", "font_hover_pressed_color" })
                AddThemeColorOverride(c, text);
        }
    }
}

/// <summary>The primary button (ct-main): accent outline and text, bold with wide tracking, a double frame (a gap in
/// the ground, then line2); on hover it fills with the accent and glows.</summary>
public partial class MainButton : Button
{
    public MainButton(string text)
    {
        Text = text.ToUpperInvariant();
        FocusMode = FocusModeEnum.None;
        TerminalStyle.Typed(this, TerminalStyle.Type.Button, TerminalStyle.Acc);
        StyleBoxFlat normal = TerminalStyle.Box(Colors.Transparent, TerminalStyle.Acc, 1, 14, 9);
        StyleBoxFlat hover = TerminalStyle.Box(TerminalStyle.Acc, TerminalStyle.Acc, 1, 14, 9);
        hover.ShadowColor = TerminalStyle.Glow;
        hover.ShadowSize = 6;
        AddThemeStyleboxOverride("normal", normal);
        AddThemeStyleboxOverride("hover", hover);
        AddThemeStyleboxOverride("pressed", hover);
        AddThemeStyleboxOverride("hover_pressed", hover);
        AddThemeColorOverride("font_hover_color", TerminalStyle.AccentInk);
        AddThemeColorOverride("font_pressed_color", TerminalStyle.AccentInk);
        AddThemeColorOverride("font_hover_pressed_color", TerminalStyle.AccentInk);
    }

    public MainButton() : this("") { }

    public override void _Draw()
    {
        if (IsHovered()) return;
        // inset frame: 2 px of ground, then a 1 px line2 rule inside the accent outline
        var r = new Rect2(Vector2.Zero, Size);
        DrawRect(r.Grow(-1.5f), TerminalStyle.Bg, false, 2);
        DrawRect(r.Grow(-3.5f), TerminalStyle.Line2, false, 1);
    }
}

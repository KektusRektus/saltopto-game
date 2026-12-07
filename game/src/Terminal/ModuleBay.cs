using System;
using System.Collections.Generic;
using Godot;
using Saltopto.Game.Debug;
using Saltopto.Sim.Robots;
using Saltopto.Sim.Robots.Walkers;
using Saltopto.Sim.Sensors;

namespace Saltopto.Game.Terminal;

/// <summary>
/// The settings ribbon (ct-ribbon): one group per module the unit carries (hop drive, dToF, camera, LED, laser,
/// lidar), each with what its choice costs (power, radio). Settings belong to the module, not the robot: a solid key
/// is what runs on the module now; an outlined accent key is staged and goes to that module only with its SEND key (or
/// UPLOAD ALL), a command over the radio each, so without a link nothing changes, and a robot reset forgets it (staged
/// again). Display keys act at once. Reference: the settings panel (reference/index.html, wire()).
/// </summary>
public partial class ModuleBay : PanelContainer
{
    private enum Module { Hop, Tof, Camera, Led, Laser, Lidar }

    private HopperDebugView? _session;
    private IRobot? _robot;
    private ModuleSettings _staged = new();
    private string _shape = "";
    private readonly List<(Module Module, Func<ModuleSettings, int> Get, RibbonKey[] Keys)> _rows = new();
    private readonly List<(RibbonKey[] Keys, Func<int> Get)> _localRows = new();
    private readonly List<(Module Module, RibbonKey Send)> _sends = new();
    private readonly List<(Module Module, Label Note)> _costs = new();
    private Label _power = null!, _air = null!, _state = null!;
    private MainButton _upload = null!;
    private StatusDot _stagedDot = null!;
    private HFlowContainer _groups = null!;
    /// <summary>The uplink column, kept at the right edge outside the flow (so it never wraps under the modules).</summary>
    private HBoxContainer _side = null!;
    private double _smoothPower = -1;
    private string? _report;

    public override void _Ready()
    {
        AddThemeStyleboxOverride("panel", TerminalStyle.Box(TerminalStyle.Panel, TerminalStyle.Line2, 1));
        var row = new HBoxContainer();
        row.AddThemeConstantOverride("separation", 0);
        AddChild(row);
        _groups = new HFlowContainer { SizeFlagsHorizontal = SizeFlags.ExpandFill };
        _groups.AddThemeConstantOverride("h_separation", 0);
        row.AddChild(_groups);
        _side = new HBoxContainer();
        row.AddChild(_side);
    }

    /// <summary>(Re)builds the groups for the modules in <paramref name="m"/>.</summary>
    private void Build(ModuleSettings m, bool hopper)
    {
        foreach (Node n in _groups.GetChildren()) n.QueueFree();
        foreach (Node n in _side.GetChildren()) n.QueueFree();
        _rows.Clear();
        _localRows.Clear();
        _sends.Clear();
        _costs.Clear();

        if (m.Hop is not null)
        {
            VBoxContainer hop = ModuleGroup(Module.Hop, "Drive · hop");
            Row(hop, Module.Hop, "Gait", new[] { "Chain", "Stop" }, c => c.Hop!.Gait == Gait.Stop ? 1 : 0,
                (c, i) => c with { Hop = c.Hop! with { Gait = i == 1 ? Gait.Stop : Gait.Chain } },
                new[] { "Chain hops without a pause: fast", "Settle after every hop: slow, steady" });
            Row(hop, Module.Hop, "Spin/hop", new[] { "0°", "360°", "720°" }, c => c.Hop!.ScanSpin > 3 * Math.PI ? 2 : c.Hop!.ScanSpin > 0 ? 1 : 0,
                (c, i) => c with { Hop = c.Hop! with { ScanSpin = i * 2 * Math.PI } },
                new[] { "No spin in flight", "One turn per hop: the dToF sweeps the room, hops get rougher", "Two turns per hop: more sweep, much rougher" });
            Row(hop, Module.Hop, "Face tgt", new[] { "On", "Off" }, c => c.Hop!.AssistFacesTarget ? 0 : 1,
                (c, i) => c with { Hop = c.Hop! with { AssistFacesTarget = i == 0 } },
                new[] { "Go-to turns the unit towards the target: the sensor looks where it hops", "Go-to hops with the heading it has" });
            SendKey(hop, Module.Hop);
        }

        if (m.Tof is not null)
        {
            VBoxContainer tof = ModuleGroup(Module.Tof, "dToF · VL53");
            Row(tof, Module.Tof, "Grid", new[] { "8×8", "4×4" }, c => c.Tof!.Zones == 4 ? 1 : 0,
                (c, i) => c with { Tof = c.Tof! with { Zones = i == 1 ? 4 : 8 } },
                new[] { "64 zones at 15 Hz: detail", "16 zones at 60 Hz: speed, coarse" });
            Row(tof, Module.Tof, "Chip", new[] { "L5", "L8" }, c => c.Tof!.Model == TofModel.L8 ? 1 : 0,
                (c, i) => c with { Tof = c.Tof! with { Model = i == 1 ? TofModel.L8 : TofModel.L5 } },
                new[] { "VL53L5CX", "VL53L8CX: about 1.7x range in ambient light, less noise, lower power" });
            Row(tof, Module.Tof, "Mode", new[] { "Auto", "Cont" }, c => c.Tof!.Mode == TofRangingMode.Continuous ? 1 : 0,
                (c, i) => c with { Tof = c.Tof! with { Mode = i == 1 ? TofRangingMode.Continuous : TofRangingMode.Autonomous } },
                new[] { "Autonomous: 20 ms integration", "Continuous: integrates the whole frame: more range, less noise, smears while turning" });
            SendKey(tof, Module.Tof);
        }

        if (m.Camera is not null)
        {
            VBoxContainer cam = ModuleGroup(Module.Camera, "Camera · OV2640");
            Row(cam, Module.Camera, "Res", new[] { "160", "320" }, c => c.Camera!.Resolution == CameraResolution.Qvga ? 1 : 0,
                (c, i) => c with { Camera = c.Camera! with { Resolution = i == 1 ? CameraResolution.Qvga : CameraResolution.Qqvga } },
                new[] { "QQVGA 160x120: fast", "QVGA 320x240: slower on the ESP32 (the thumbnail sent is 80x60 either way)" });
            Row(cam, Module.Camera, "Every", new[] { "0.5 s", "1 s", "2 s" }, c => c.Camera!.Period < 0.75 ? 0 : c.Camera!.Period < 1.5 ? 1 : 2,
                (c, i) => c with { Camera = c.Camera! with { Period = i == 0 ? 0.5 : i == 1 ? 1 : 2 } },
                new[] { "Two stills a second: more radio and power", "One still a second", "One still every two seconds" });
            Row(cam, Module.Camera, "Max exp", new[] { "15 ms", "30 ms", "60 ms" }, c => c.Camera!.MaxExposure < 0.02 ? 0 : c.Camera!.MaxExposure < 0.045 ? 1 : 2,
                (c, i) => c with { Camera = c.Camera! with { MaxExposure = i == 0 ? 0.015 : i == 1 ? 0.03 : 0.06 } },
                new[] { "Short: sharp while moving, darker and noisier", "Balanced", "Long: brighter and cleaner in the dark, smears if anything moves" });
            Row(cam, Module.Camera, "Max gain", new[] { "4×", "16×", "32×" }, c => c.Camera!.MaxGain < 8 ? 0 : c.Camera!.MaxGain < 24 ? 1 : 2,
                (c, i) => c with { Camera = c.Camera! with { MaxGain = i == 0 ? 4 : i == 1 ? 16 : 32 } },
                new[] { "Low gain: clean but dark", "Balanced", "High gain: sees further into the dark, grainy" });
            if (hopper)
                Row(cam, Module.Camera, "Shoot", new[] { "Both", "Apex", "Stand" }, c => (int)c.Camera!.When,
                    (c, i) => c with { Camera = c.Camera! with { When = (CameraWhen)i } },
                    new[] { "Top of the hop while hopping, else standing", "Only at the top of a hop (about 1 m up, looking down)", "Only while standing" });
            SendKey(cam, Module.Camera);
        }

        if (m.Led is not null)
        {
            VBoxContainer led = ModuleGroup(Module.Led, "LED · white");
            Row(led, Module.Led, "Mode", new[] { "Auto", "On", "Off" }, c => (int)c.Led!.Mode,
                (c, i) => c with { Led = c.Led! with { Mode = (CameraLed)i } },
                new[] { "Lights for a still when it is dark", "Lights for every still", "Never: in the bunker the stills are black, and nothing sees it" });
            Row(led, Module.Led, "Bright", new[] { "Low", "Mid", "High" }, c => c.Led!.Brightness < 0.6 ? 0 : c.Led!.Brightness < 1.4 ? 1 : 2,
                (c, i) => c with { Led = c.Led! with { Brightness = i == 0 ? 0.4 : i == 1 ? LedParams.Default : 2.0 } },
                new[] { "Dim: less power, seen from less far, darker stills", "Standard", "Bright: further and cleaner stills, more power, seen from further away" });
            SendKey(led, Module.Led);
        }

        if (m.Laser is not null)
        {
            VBoxContainer laser = ModuleGroup(Module.Laser, "Laser · line");
            Row(laser, Module.Laser, "Res", new[] { "CIF", "SVGA", "UXGA" }, c => (int)c.Laser!.Mode,
                (c, i) => c with { Laser = c.Laser! with { Mode = (LaserMode)i } },
                new[] { "400x300 at 12 fps: quick sweep, coarser line", "800x600 at 5 fps", "1600x1200 at 1.5 fps: slow, finest line" });
            Row(laser, Module.Laser, "Sweep", new[] { "90°", "180°", "360°" }, c => c.Laser!.Sector < 2 ? 0 : c.Laser!.Sector < 4 ? 1 : 2,
                (c, i) => c with { Laser = c.Laser! with { Sector = (i == 0 ? 90 : i == 1 ? 180 : 360) * Math.PI / 180 } },
                new[] { "A quarter turn centred on where it looks", "Half a turn", "All round" });
            SendKey(laser, Module.Laser);
        }

        if (m.Lidar is not null)
        {
            VBoxContainer lidar = ModuleGroup(Module.Lidar, "Lidar · 2-axis");
            Row(lidar, Module.Lidar, "Power", new[] { "On", "Off" }, c => c.Lidar!.On ? 0 : 1,
                (c, i) => c with { Lidar = c.Lidar! with { On = i == 0 } },
                new[] { "Spinning: 10 m all round", "Stopped: saves 4.5 W" });
            Row(lidar, Module.Lidar, "Send", new[] { "1k", "2k", "5k", "10k" },
                c => c.Lidar!.SendRate < 1500 ? 0 : c.Lidar!.SendRate < 3500 ? 1 : c.Lidar!.SendRate < 7500 ? 2 : 3,
                (c, i) => c with { Lidar = c.Lidar! with { SendRate = i == 0 ? 1000 : i == 1 ? 2000 : i == 2 ? 5000 : 10000 } },
                new[] { "1000 points a second over the radio", "2000 points a second", "5000 points a second: a dense cloud, a busy channel",
                    "10 000 points a second: more than a weak link carries" });
            SendKey(lidar, Module.Lidar);
        }

        VBoxContainer disp = Group("Display", out Label dispNote);
        dispNote.Text = "LOCAL";
        LocalRow(disp, "Map", new[] { "Pts", "Surf", "Both", "Off" },
            () => (int)(_session?.MapView?.Shown ?? BaseMapView.Mode.Points), i => _session?.MapView?.SetMode((BaseMapView.Mode)i));
        LocalRow(disp, "Pts max", new[] { "25k", "50k", "100k", "All" },
            () => System.Array.IndexOf(LaserBudgets, _laserBudget), i => _laserBudget = LaserBudgets[i]);

        VBoxContainer up = Group("Uplink", out _state, last: true);
        var upPanel = (Control)up.GetParent();
        _groups.RemoveChild(upPanel);
        _side.AddChild(upPanel);
        upPanel.SizeFlagsVertical = SizeFlags.ExpandFill;
        _power = TerminalStyle.Text("", TerminalStyle.Type.Control, TerminalStyle.Ink);
        _air = TerminalStyle.Text("", TerminalStyle.Type.Control, TerminalStyle.Ink);
        up.AddChild(_power);
        up.AddChild(_air);
        up.AddChild(new Control { SizeFlagsVertical = SizeFlags.ExpandFill });
        var action = new HBoxContainer();
        action.AddThemeConstantOverride("separation", 10);
        _upload = new MainButton("Upload all") { TooltipText = "Send every staged module's settings to the unit over the radio (a command each)" };
        _upload.Pressed += UploadAll;
        action.AddChild(_upload);
        _stagedDot = new StatusDot { SizeFlagsVertical = SizeFlags.ShrinkCenter };
        action.AddChild(_stagedDot);
        up.AddChild(action);
    }

    /// <summary>A module's group; its cost note is filled in by <see cref="Refresh"/>.</summary>
    private VBoxContainer ModuleGroup(Module m, string title)
    {
        VBoxContainer v = Group(title, out Label note);
        _costs.Add((m, note));
        return v;
    }

    /// <summary>The module's own upload key, under its rows.</summary>
    private void SendKey(VBoxContainer group, Module m)
    {
        var row = new HBoxContainer();
        row.AddThemeConstantOverride("separation", 3);
        row.AddChild(new Control { CustomMinimumSize = new Vector2(58, 0) });
        var send = new RibbonKey("Send") { TooltipText = "Send this module's staged settings over the radio" };
        send.Pressed += () => { Upload(m); Refresh(); };
        row.AddChild(send);
        group.AddChild(row);
        _sends.Add((m, send));
    }

    /// <summary>A ribbon group (ct-rg): micro label, a cost note, then the key rows; a quiet rule on the right.</summary>
    private VBoxContainer Group(string title, out Label note, bool last = false)
    {
        var p = new PanelContainer();
        StyleBoxFlat box = TerminalStyle.Box(Colors.Transparent, null, 0, 7, 6);
        if (!last) { box.BorderWidthRight = 1; box.BorderColor = TerminalStyle.Line; }
        p.AddThemeStyleboxOverride("panel", box);
        _groups.AddChild(p);
        var v = new VBoxContainer();
        v.AddThemeConstantOverride("separation", 4);
        p.AddChild(v);
        // title over its cost note (side by side the notes made the ribbon too wide for one row)
        var head = new VBoxContainer();
        head.AddThemeConstantOverride("separation", 0);
        head.AddChild(TerminalStyle.Text(title.ToUpperInvariant(), TerminalStyle.Type.Micro, TerminalStyle.Muted));
        note = TerminalStyle.Text("", TerminalStyle.Type.Micro, TerminalStyle.MutedStrong);
        head.AddChild(note);
        v.AddChild(head);
        return v;
    }

    private void Row(VBoxContainer group, Module module, string label, string[] options, Func<ModuleSettings, int> get,
        Func<ModuleSettings, int, ModuleSettings> set, string[] tips)
    {
        RibbonKey[] keys = AddRow(group, label, options, tips);
        for (int i = 0; i < keys.Length; i++)
        {
            int k = i;
            keys[i].Pressed += () => { _staged = set(_staged, k); Refresh(); };
        }
        _rows.Add((module, get, keys));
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
        l.CustomMinimumSize = new Vector2(58, 0);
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

    /// <summary>Most points drawn per cloud, map and laser (0 = all): far ones are thinned first. Kept across robot
    /// resets and levels.</summary>
    private static readonly int[] LaserBudgets = { 25_000, 50_000, 100_000, 0 };
    private int _laserBudget = 50_000;

    /// <summary>Which modules a settings record has (the ribbon is rebuilt when it changes).</summary>
    private static string Shape(ModuleSettings m, bool hopper) =>
        $"{hopper}{m.Hop is null}{m.Tof is null}{m.Camera is null}{m.Led is null}{m.Laser is null}{m.Lidar is null}";

    /// <summary>Follow the terminal's current session; a new unit starts with its own defaults, so whatever differs
    /// from the console is staged again.</summary>
    public void Attach(HopperDebugView session)
    {
        _session = session;
        if (session.LaserView.Budget != _laserBudget) session.LaserView.Budget = _laserBudget;
        if (session.MapView is { } mv) mv.PointBudget = _laserBudget;
        IRobot unit = session.Unit;
        if (ReferenceEquals(unit, _robot)) return;
        bool first = _robot is null;
        _robot = unit;
        ModuleSettings now = unit.Modules;
        string shape = Shape(now, session.Robot is not null);
        if (shape != _shape)
        {
            _shape = shape;
            Build(now, session.Robot is not null);
            _staged = now;
        }
        else if (first) _staged = now;
        else if (_staged != now) _report = "Unit restarted with its defaults: settings staged again";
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

    private static string Title(Module m) => m switch
    {
        Module.Hop => "Drive", Module.Tof => "dToF", Module.Camera => "Camera", Module.Led => "LED", Module.Laser => "Laser", _ => "Lidar",
    };

    /// <summary>One module's staged settings go up (a command over the radio); false if nothing was staged or no ack.</summary>
    private bool Upload(Module m)
    {
        if (_session is null || _robot is null) return false;
        ModuleSettings applied = _robot.Modules;
        int n = Changes(applied, m);
        if (n == 0) { _report = $"{Title(m)} in sync: nothing to send"; return false; }
        if (!_session.Link.SendCommand())
        {
            _report = $"{Title(m)} upload failed: no ack from the unit (link too weak). Retry";
            return false;
        }
        _robot.Configure(m switch
        {
            Module.Hop => applied with { Hop = _staged.Hop },
            Module.Tof => applied with { Tof = _staged.Tof },
            Module.Camera => applied with { Camera = _staged.Camera },
            Module.Led => applied with { Led = _staged.Led },
            Module.Laser => applied with { Laser = _staged.Laser },
            _ => applied with { Lidar = _staged.Lidar },
        });
        _report = $"{Title(m)} settings uploaded: {n} change{(n == 1 ? "" : "s")} acknowledged";
        return true;
    }

    private void UploadAll()
    {
        if (_robot is null) return;
        int sent = 0, staged = 0;
        foreach (Module m in Enum.GetValues<Module>())
        {
            if (Changes(_robot.Modules, m) == 0) continue;
            staged++;
            if (Upload(m)) sent++;
        }
        if (staged == 0) _report = "Settings in sync: nothing to send";
        else if (sent < staged) _report = $"Uploaded {sent} of {staged} modules: no ack for the rest (link too weak). Retry";
        else _report = $"Settings uploaded to {sent} module{(sent == 1 ? "" : "s")}";
        Refresh();
    }

    private int Changes(ModuleSettings applied, Module? only = null)
    {
        int n = 0;
        foreach (var (m, get, _) in _rows)
            if ((only is null || m == only) && get(_staged) != get(applied)) n++;
        return n;
    }

    public override void _Process(double delta)
    {
        if (_robot is null || _session is null) return;
        _smoothPower = _smoothPower < 0 ? _robot.Power.Total : _smoothPower + (_robot.Power.Total - _smoothPower) * Math.Min(1, delta / 3);
        Refresh();
    }

    /// <summary>The unit's electronics (camera and LED power figures) and battery size.</summary>
    private (HopperParams Electronics, double CapacityAh) Hardware() => _session switch
    {
        { Robot: { } h } => (h.Params, h.Params.CapacityAh),
        { Walker: { } w } => (w.Params.Electronics, w.Params.CapacityAh),
        _ => (new HopperParams(), 0.3),
    };

    private void Refresh()
    {
        if (_robot is null || _session is null) return;
        ModuleSettings applied = _robot.Modules;
        foreach (var (_, get, keys) in _rows)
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
        foreach (var (m, send) in _sends) send.Shown = Changes(applied, m) > 0 ? RibbonKey.State.Staged : RibbonKey.State.Off;
        int changes = Changes(applied);
        _stagedDot.Shown = changes > 0 ? StatusDot.State.Live : StatusDot.State.Off;
        _state.Text = changes == 0 ? "IN SYNC" : $"{changes} STAGED";

        // what the staged settings cost, and how that differs from what runs now
        var (hw, capacity) = Hardware();
        double delta = 0, air = 0;
        foreach (var (m, note) in _costs)
        {
            double w = 0, kbit = 0, w0 = 0;
            switch (m)
            {
                case Module.Tof when _staged.Tof is { } t:
                    w = TofOptics.Power(t);
                    w0 = TofOptics.Power(applied.Tof!);
                    kbit = TofKbit(t);
                    air += Airtime(TofBytes(t), 1 / TofOptics.From(t).Period);
                    break;
                case Module.Camera when _staged.Camera is { } c:
                    var led = _staged.Led ?? new LedParams();
                    (w, kbit) = CameraCost(c, led, hw);
                    w0 = CameraCost(applied.Camera!, applied.Led ?? led, hw).W;
                    air += Airtime(16 + 20 * 15 * 2 + 2500, 1 / c.Period);
                    break;
                case Module.Led when _staged.Led is { } l:
                    note.Text = l.Mode == CameraLed.Off ? "DARK" : $"{l.Power(hw.PowerCameraLed):F2} W LIT · SEEN {l.SeenRange:F0} M";
                    continue;
                case Module.Lidar when _staged.Lidar is { } d:
                    w = d.On ? d.Power : 0;
                    w0 = applied.Lidar!.On ? applied.Lidar.Power : 0;
                    kbit = d.On ? (64 / d.PacketPeriod + 7 * d.SendRate) * 8 / 1000 : 0;
                    if (d.On) air += Airtime(64 + 7 * d.SendRate * d.PacketPeriod, 1 / d.PacketPeriod);
                    break;
                case Module.Hop:
                    note.Text = _staged.Hop is { ScanSpin: > 0 } ? "MAP + · HOPS −" : "";
                    continue;
                default:
                    continue;
            }
            delta += w - w0;
            note.Text = $"{w:F2} W · {kbit:F0} KBIT/S";
        }
        double power = Math.Max(0.1, _smoothPower + delta);
        double whLeft = _robot.Battery.Soc * capacity * 3.7;
        _power.Text = $"POWER  {power:F2} W · {whLeft / power * 60:F0} min left";
        var link = _session.Link;
        air /= Math.Max(0.05, 1 - link.PacketErrorRate);
        _air.Text = $"AIR    {air * 100:F1} % of the channel";
        _air.AddThemeColorOverride("font_color", air > 0.6 ? TerminalStyle.Bad : TerminalStyle.Ink);
    }

    /// <summary>dToF frame on the air: header, a status byte per zone, about 1.2 targets of 5 bytes per zone.</summary>
    private static double TofBytes(TofParams p) => 36 + p.Zones * p.Zones * 7;

    private static double TofKbit(TofParams p) => TofBytes(p) * 8 / TofOptics.From(p).Period / 1000;

    /// <summary>Airtime per second of a packet stream (0.4 ms per packet plus 1 Mbit/s; see RadioLink).</summary>
    private static double Airtime(double bytes, double perSecond) => perSecond * (0.0004 + bytes * 8 / 1e6);

    /// <summary>Average camera power (idle plus the busy time and LED of one still per period) and its radio rate.</summary>
    private static (double W, double Kbit) CameraCost(CameraParams c, LedParams l, HopperParams p)
    {
        bool led = l.Mode == CameraLed.On || (l.Mode == CameraLed.Auto && c.Ambient < 0.3);
        int w = c.Width, h = c.Height;
        double tGrab = (w > 200 ? 0.05 : 0.03) * (led ? 2 : 1.3) + 0.002;
        double tTot = tGrab + w * h * c.CyclesPerPixel / 240e6 + w * h * 2 / 40e6 + 0.003;
        double watt = p.PowerCameraIdle + (p.PowerCameraActive * tTot + (led ? l.Power(p.PowerCameraLed) * tGrab : 0)) / c.Period;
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

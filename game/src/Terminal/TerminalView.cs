using System.Collections.Generic;
using Godot;
using Saltopto.Base;
using Saltopto.Base.Mapping;
using Saltopto.Game.Debug;
using Saltopto.Sim.Protocol;
using Saltopto.Sim.Radio;
using Saltopto.Sim.Robots;

namespace Saltopto.Game.Terminal;

/// <summary>
/// The operator's field terminal, in the Cassette Terminal design system (docs/UI.md): brand header with live
/// readouts, the base station's map (the point cloud in the neutral workspace palette, rendered at half resolution),
/// the camera's stills, telemetry, the module ribbon with the robot's settings, and a status bar. The robot is driven
/// as in the debug view (WASD, Space, Q/E, right click on the map). F1 shows the true level (debug), F2 cycles the
/// map view, F3 switches the scanlines. Everything on the panels comes from radio packets only.
/// </summary>
public partial class TerminalView : Control
{
    /// <summary>The run chosen in the Play menu (set before the view enters the tree).</summary>
    public Saltopto.Sim.Play.PlaySetup Setup { get; set; } = Saltopto.Sim.Play.PlaySetup.Default(7);
    /// <summary>The operator abandoned the run from the pause menu.</summary>
    public event System.Action? QuitToMenu;
    /// <summary>Music and ambience (set by Main; null = silent).</summary>
    public Saltopto.Game.Audio.MusicDirector? Music { get; set; }
    private Saltopto.Game.Menu.PauseMenu? _pause;
    private int _attacksHeard;
    private bool _stingHit;
    private double _stalkedUntil = -1;

    private LevelDebugView _level = null!;
    private PhotoMonitor _photos = null!;
    private ModuleBay _bay = null!;
    private DebugPanel _debug = null!;
    private MissionPanel _mission = null!;
    private ReviewPanel _review = null!;
    private Label _clock = null!, _kpiBatt = null!, _kpiLink = null!, _kpiCells = null!, _status = null!, _truthWarning = null!;
    private ColorRect _cursor = null!;
    private readonly Dictionary<string, StatusDot> _dots = new();
    private readonly Dictionary<string, (Label Value, DashBar? Bar)> _rows = new();
    private readonly Dictionary<string, Label> _rowNames = new();
    private double _camFlash;
    private double _telemetryDue;
    private bool _openDebug;
    private double _laserAt = -1;
    private double _elapsed;
    private int _photosSeen;
    private string _event = "Terminal up. Waiting for the unit";
    private double _eventAt;

    public override void _Ready()
    {
        SetAnchorsAndOffsetsPreset(LayoutPreset.FullRect); // the parent is a plain Node: fill the window
        // numbers with a decimal point, whatever the PC's language; the UI is in English
        System.Globalization.CultureInfo.CurrentCulture = System.Globalization.CultureInfo.InvariantCulture;
        ReadArgs();

        var ground = new Panel { MouseFilter = MouseFilterEnum.Ignore };
        ground.SetAnchorsPreset(LayoutPreset.FullRect);
        ground.AddThemeStyleboxOverride("panel", TerminalStyle.Box(TerminalStyle.Bg));
        AddChild(ground);

        var margin = new MarginContainer();
        margin.SetAnchorsPreset(LayoutPreset.FullRect);
        margin.AddThemeConstantOverride("margin_left", 16);
        margin.AddThemeConstantOverride("margin_right", 16);
        margin.AddThemeConstantOverride("margin_top", 14);
        margin.AddThemeConstantOverride("margin_bottom", 14);
        AddChild(margin);
        var column = new VBoxContainer();
        column.AddThemeConstantOverride("separation", 10);
        margin.AddChild(column);

        column.AddChild(BuildBrand());

        var body = new HBoxContainer { SizeFlagsVertical = SizeFlags.ExpandFill };
        body.AddThemeConstantOverride("separation", 10);
        column.AddChild(body);

        var map = new TerminalPanel("Map · base station", workspace: true, scanlines: false)
        { SizeFlagsHorizontal = SizeFlags.ExpandFill, SizeFlagsStretchRatio = 2.1f };
        body.AddChild(map);
        var mapArea = new Control { ClipContents = true };
        map.Content.AddChild(mapArea);
        var container = new SubViewportContainer { Stretch = true, StretchShrink = 2, TextureFilter = TextureFilterEnum.Nearest };
        container.SetAnchorsPreset(LayoutPreset.FullRect);
        mapArea.AddChild(container);
        var viewport = new SubViewport { HandleInputLocally = true, Msaa3D = Viewport.Msaa.Disabled };
        container.AddChild(viewport);
        _level = new LevelDebugView { OperatorView = true, Setup = Setup, Seed = Setup.Seed };
        _level.Rebuilt += AttachSession;
        viewport.AddChild(_level);
        _truthWarning = TerminalStyle.Text("", TerminalStyle.Type.Legend, TerminalStyle.Bad);
        _truthWarning.Position = new Vector2(10, 8);
        _truthWarning.Visible = false;
        mapArea.AddChild(_truthWarning);
        mapArea.AddChild(MapLegend());
        var reviewBox = new CenterContainer { MouseFilter = MouseFilterEnum.Ignore };
        reviewBox.SetAnchorsPreset(LayoutPreset.FullRect);
        _review = new ReviewPanel();
        reviewBox.AddChild(_review);
        mapArea.AddChild(reviewBox);
        _debug = new DebugPanel(_level);
        _debug.SetAnchorsPreset(LayoutPreset.TopRight);
        _debug.GrowHorizontal = GrowDirection.Begin;
        _debug.OffsetLeft = _debug.OffsetRight = -10;
        _debug.OffsetTop = 10;
        mapArea.AddChild(_debug);
        _debug.Visible = _openDebug;

        var right = new VBoxContainer { SizeFlagsHorizontal = SizeFlags.ExpandFill };
        right.AddThemeConstantOverride("separation", 10);
        body.AddChild(right);
        var cam = new TerminalPanel("Camera · ESP32-CAM", workspace: true, scanlines: false)
        { SizeFlagsVertical = SizeFlags.ExpandFill, SizeFlagsStretchRatio = 1.2f };
        right.AddChild(cam);
        _photos = new PhotoMonitor();
        _photos.NewPhoto += () => _camFlash = 0.25;
        cam.Content.AddChild(Padded(_photos, 8));
        var mission = new TerminalPanel("Mission");
        right.AddChild(mission);
        _mission = new MissionPanel();
        mission.Content.AddChild(_mission);
        var tele = new TerminalPanel("Telemetry") { SizeFlagsVertical = SizeFlags.ExpandFill };
        right.AddChild(tele);
        tele.Content.AddChild(BuildTelemetry());

        _bay = new ModuleBay();
        column.AddChild(_bay);
        column.AddChild(BuildStatusBar());
        AttachSession();
    }

    private static MarginContainer Padded(Control c, int px)
    {
        var m = new MarginContainer();
        foreach (string side in new[] { "left", "right", "top", "bottom" }) m.AddThemeConstantOverride("margin_" + side, px);
        m.AddChild(c);
        return m;
    }

    /// <summary>Brand header (ct-brand): wordmark with an accent span and the blinking block cursor, a sub line, then
    /// the status dots and live readouts (KPI).</summary>
    private Control BuildBrand()
    {
        var brand = new PanelContainer();
        brand.AddThemeStyleboxOverride("panel", TerminalStyle.Box(TerminalStyle.Panel, TerminalStyle.Line2, 1, 10, 8));
        var row = new HBoxContainer();
        row.AddThemeConstantOverride("separation", 16);
        brand.AddChild(row);

        var mark = new VBoxContainer();
        mark.AddThemeConstantOverride("separation", 3);
        var title = new HBoxContainer();
        title.AddThemeConstantOverride("separation", 0);
        title.AddChild(TerminalStyle.Text("SALTOPTO ", TerminalStyle.Type.Title, TerminalStyle.Ink, glow: true));
        title.AddChild(TerminalStyle.Text("FT-2", TerminalStyle.Type.Title, TerminalStyle.Acc, glow: true));
        title.AddChild(new Control { CustomMinimumSize = new Vector2(4, 0) });
        var cursorBox = new CenterContainer();
        _cursor = new ColorRect { Color = TerminalStyle.Acc, CustomMinimumSize = new Vector2(10, 17) };
        cursorBox.AddChild(_cursor);
        title.AddChild(cursorBox);
        mark.AddChild(title);
        mark.AddChild(TerminalStyle.Text(Setup.Unit.Walker ? "FIELD TERMINAL · UNIT Q-01 · WALKER" : "FIELD TERMINAL · UNIT H-01 · HOPPER", TerminalStyle.Type.Micro, TerminalStyle.Muted));
        row.AddChild(mark);
        row.AddChild(new Control { SizeFlagsHorizontal = SizeFlags.ExpandFill });

        foreach (string d in new[] { "LINK", "DTOF", "CAM", "FALL" })
        {
            var box = new HBoxContainer { SizeFlagsVertical = SizeFlags.ShrinkCenter };
            box.AddThemeConstantOverride("separation", 6);
            var dot = new StatusDot { SizeFlagsVertical = SizeFlags.ShrinkCenter };
            box.AddChild(dot);
            box.AddChild(TerminalStyle.Text(d, TerminalStyle.Type.Micro, TerminalStyle.Muted));
            row.AddChild(box);
            _dots[d] = dot;
        }
        row.AddChild(new Control { CustomMinimumSize = new Vector2(8, 0) });
        _kpiCells = Kpi(row, "Map cells");
        _kpiLink = Kpi(row, "RSSI dBm");
        _kpiBatt = Kpi(row, "Battery");
        _clock = Kpi(row, "Mission");
        return brand;
    }

    /// <summary>A KPI block: micro label over a glowing tabular value, a 2 px rule on the left.</summary>
    private static Label Kpi(HBoxContainer row, string label)
    {
        var p = new PanelContainer { CustomMinimumSize = new Vector2(104, 0) };
        StyleBoxFlat rule = TerminalStyle.Box(Colors.Transparent);
        rule.BorderWidthLeft = 2;
        rule.BorderColor = TerminalStyle.Line2;
        rule.ContentMarginLeft = 8;
        p.AddThemeStyleboxOverride("panel", rule);
        var v = new VBoxContainer();
        v.AddThemeConstantOverride("separation", 0);
        v.AddChild(TerminalStyle.Text(label.ToUpperInvariant(), TerminalStyle.Type.Micro, TerminalStyle.Muted));
        Label value = TerminalStyle.Text("--", TerminalStyle.Type.Kpi, TerminalStyle.Ink, glow: true);
        v.AddChild(value);
        p.AddChild(v);
        row.AddChild(p);
        return value;
    }

    /// <summary>Floating legend for the map's height bands (workspace colours).</summary>
    private static Control MapLegend()
    {
        var p = new PanelContainer();
        p.AddThemeStyleboxOverride("panel", TerminalStyle.Box(TerminalStyle.Panel with { A = 0.94f }, TerminalStyle.Line2, 1, 8, 5));
        p.SetAnchorsPreset(LayoutPreset.BottomLeft);
        p.GrowVertical = GrowDirection.Begin;
        p.OffsetLeft = 10;
        p.OffsetBottom = -10;
        p.OffsetTop = -10;
        var v = new VBoxContainer();
        v.AddThemeConstantOverride("separation", 3);
        v.AddChild(TerminalStyle.Text("HEIGHT ABOVE FLOOR", TerminalStyle.Type.Micro, TerminalStyle.Acc));
        string[] names = { "floor", "< 0.4 m", "< 1.0 m", "< 1.8 m", "above" };
        for (int i = 0; i < names.Length; i++) v.AddChild(Swatch(BaseMapView.WorkspaceBands[i], names[i]));
        v.AddChild(Swatch(BaseMapView.WorkspaceRobot, "unit (base estimate)"));
        v.AddChild(Swatch(HopperDebugView.MovingColour, "moving"));
        v.AddChild(Swatch(LaserCloudView.Colour, "laser"));
        p.AddChild(v);
        return p;
    }

    private static Control Swatch(Color c, string name)
    {
        var r = new HBoxContainer();
        r.AddThemeConstantOverride("separation", 7);
        r.AddChild(new ColorRect { Color = c, CustomMinimumSize = new Vector2(9, 9), SizeFlagsVertical = SizeFlags.ShrinkCenter });
        r.AddChild(TerminalStyle.Text(name, TerminalStyle.Type.Control, TerminalStyle.WsInk));
        return r;
    }

    private Control BuildTelemetry()
    {
        var grid = new GridContainer { Columns = 2 };
        grid.AddThemeConstantOverride("h_separation", 10);
        grid.AddThemeConstantOverride("v_separation", 5);
        void Row(string key, bool bar)
        {
            Label l = TerminalStyle.Text(key, TerminalStyle.Type.Label, TerminalStyle.Muted);
            l.CustomMinimumSize = new Vector2(44, 0);
            l.SizeFlagsVertical = SizeFlags.ShrinkCenter;
            grid.AddChild(l);
            _rowNames[key] = l;
            var cell = new HBoxContainer { SizeFlagsHorizontal = SizeFlags.ExpandFill };
            cell.AddThemeConstantOverride("separation", 10);
            DashBar? b = null;
            if (bar) { b = new DashBar { SizeFlagsVertical = SizeFlags.ShrinkCenter }; cell.AddChild(b); }
            Label v = TerminalStyle.Text("", TerminalStyle.Type.Body, TerminalStyle.Ink);
            cell.AddChild(v);
            grid.AddChild(cell);
            _rows[key] = (v, b);
        }
        foreach (string k in new[] { "BATT", "LINK" }) Row(k, true);
        foreach (string k in new[] { "AIR", "UNIT", "GOTO", "MAP", "CORR", "DTOF", "CAM", "LASR", "STRB" }) Row(k, false);
        return grid;
    }

    /// <summary>Status bar (ct-status): the latest report after a ">" prompt, keyboard hints in kbd frames.</summary>
    private Control BuildStatusBar()
    {
        var bar = new PanelContainer();
        bar.AddThemeStyleboxOverride("panel", TerminalStyle.Box(TerminalStyle.Panel, TerminalStyle.Line2, 1, 16, 7));
        var row = new HBoxContainer();
        row.AddThemeConstantOverride("separation", 6);
        bar.AddChild(row);
        row.AddChild(TerminalStyle.Text(">", TerminalStyle.Type.Body, TerminalStyle.Acc));
        _status = TerminalStyle.Text("", TerminalStyle.Type.Body, TerminalStyle.Ink);
        _status.SizeFlagsHorizontal = SizeFlags.ExpandFill;
        row.AddChild(_status);
        var unitKeys = Setup.Unit.Walker
            ? new[] { ("WASD", "walk"), ("Q/E", "turn"), ("SHIFT", "slow"), ("G", "gait"), ("H", "sit up"), ("SPACE", "rear up"), ("C", "scan spin"), ("X", "relay"), ("L", "strobe"), ("K K", "fire"), ("T", "reset") }
            : new[] { ("WASD", "hop"), ("SPACE", "in place"), ("Q/E", "turn"), ("RMB", "go there"), ("C", "scan spin"), ("X", "relay"), ("L", "strobe"), ("Z", "laser"), ("T", "reset") };
        foreach (var (key, what) in System.Linq.Enumerable.Concat(unitKeys, new[] { ("F1", "truth"), ("F2", "map view"), ("F3", "scanlines"), ("F12", "debug") }))
        {
            row.AddChild(TerminalStyle.Kbd(key));
            row.AddChild(TerminalStyle.Text(what.ToUpperInvariant() + " ", TerminalStyle.Type.Micro, TerminalStyle.Muted));
        }
        return bar;
    }

    /// <summary>A new level or robot reset: follow the new session.</summary>
    private void AttachSession()
    {
        HopperDebugView? h = _level.Hopper;
        if (h is null || _photos is null) return;
        _level.Background = TerminalStyle.View;
        if (h.MapView is { } mv) mv.Colours = BaseMapView.Palette.Workspace;
        _photosSeen = 0;
        Report("Unit up. Find the cabinet, " + h.Mission.Hint);
    }

    private void Report(string text)
    {
        _event = text;
        _eventAt = _elapsed;
    }

    public override void _UnhandledInput(InputEvent e)
    {
        if (e is not InputEventKey { Pressed: true, Echo: false } key) return;
        switch (key.Keycode)
        {
            case Key.F1:
                _debug.SetTruth(!_level.TruthShown);
                break;
            case Key.Enter or Key.KpEnter when _review.Visible:
                _level.NextSeed(1);
                break;
            case Key.F12:
                _debug.Visible = !_debug.Visible;
                break;
            case Key.F2:
                _level.Hopper?.MapView?.NextMode();
                break;
            case Key.F3:
                TerminalPanel.Scanlines = !TerminalPanel.Scanlines;
                break;
            case Key.Escape:
                SetPaused(_pause is null);
                break;
            default:
                return;
        }
        GetViewport().SetInputAsHandled();
    }

    public override void _Process(double delta)
    {
        _elapsed += delta;
        _cursor.Visible = (_elapsed % 1.1) < 0.55;
        HopperDebugView? h = _level.Hopper;
        if (h is null) return;
        if (_pause is null) UpdateTension(h);
        if (h.MapView is { Colours: not BaseMapView.Palette.Workspace } mv) mv.Colours = BaseMapView.Palette.Workspace;
        _photos.Attach(h.Station);
        _bay.Attach(h);
        if (_bay.TakeReport() is { } r) Report(r);
        if (h.CommandReport is { } rr) { Report(rr); h.CommandReport = null; }
        _debug.Apply(h);
        _mission.Show(h.Mission);
        _review.Show(h);
        if (_debug.TakeReport() is { } dr) Report(dr);
        string active = _debug.ActiveSummary(h);
        _truthWarning.Visible = active.Length > 0;
        _truthWarning.Text = "DEBUG · " + active;
        UpdateReports(h);
        _camFlash -= delta;
        _telemetryDue -= delta;
        if (_telemetryDue <= 0)
        {
            _telemetryDue = 0.1;
            UpdateReadouts(h);
        }
        _status.Text = _event;
        if (_laserAt >= 0 && _elapsed >= _laserAt) { _laserAt = -1; h.LaserSweep(); }
    }

    private bool _wasFallen, _wasTrapped, _wasLinked = true;
    private int _hitsSeen;
    private bool _spinAsked;
    private Saltopto.Sim.Firmware.RecoveryState? _recoverySeen;
    private object? _robotSeen;

    /// <summary>Present-tense reports of what just happened (ship's log voice).</summary>
    private void UpdateReports(HopperDebugView h)
    {
        IRobot r = h.Unit;
        if (!ReferenceEquals(r, _robotSeen))
        {
            _robotSeen = r;
            _photosSeen = 0;
            _hitsSeen = 0;
            _recoverySeen = null;
        }
        if (h.Station.Photos.Count > _photosSeen)
        {
            _photosSeen = h.Station.Photos.Count;
            Photo p = h.Station.Photos[^1];
            if (_elapsed - _eventAt > 1.5) Report($"Still {p.Packet.Sequence:D4} received: {(p.Packet.AtApex ? "apex" : "standing")}, gain {p.Packet.Gain:F2}");
        }
        bool linked = h.World.Time - h.Link.LastAckTime < 0.5;
        if (linked != _wasLinked) Report(linked ? "Link restored" : "Link lost: frames are queued on the unit");
        _wasLinked = linked;
        if (r.Fallen && !_wasFallen) Report(h.Walker is not null ? "Unit fell: it tries to get up (T resets it at the start)" : "Unit fell: press T to reset it at the start");
        _wasFallen = r.Fallen;
        if (r.Trapped && !_wasTrapped) Report(h.Walker is not null ? "Unit caught: down a hole among the rebar" : "Unit caught: the leg is snagged in rebar down a hole");
        _wasTrapped = r.Trapped;
        if (h.Station.SpinWanted && !_spinAsked) Report("Known place ahead: a scan spin (C) here re-anchors the unit");
        _spinAsked = h.Station.SpinWanted;
        var rs = h.Robot?.Recovery?.State;
        if (rs != _recoverySeen && _recoverySeen is not null)
            Report(rs switch
            {
                Saltopto.Sim.Firmware.RecoveryState.Retracing => "No link: the unit retraces its steps",
                Saltopto.Sim.Firmware.RecoveryState.Exhausted => "End of the trail and still no link: the unit waits",
                _ => "Link back: the unit holds here",
            });
        _recoverySeen = rs;
        int hits = System.Linq.Enumerable.Sum(h.Things, t => t.Attacks);
        if (hits > _hitsSeen) Report("Unit hit by something. Radio dead");
        _hitsSeen = hits;
        if (h.Paused && h.Mission.Result == Saltopto.Sim.Missions.MissionResult.Running && _event != "Simulation paused (P)") Report("Simulation paused (P)");
    }

    private void UpdateReadouts(HopperDebugView h)
    {
        IRobot r = h.Unit;
        RadioLink l = h.Link;
        BaseStation b = h.Station;
        Matcher m = b.Matcher;
        MapCorrection corr = b.Correction;
        double now = h.World.Time;
        bool linked = now - l.LastAckTime < 0.5;

        _clock.Text = $"T+{now:F1}";
        _kpiBatt.Text = $"{r.Battery.Soc * 100:F0} %";
        _kpiLink.Text = $"{l.Rssi:F0}";
        _kpiCells.Text = $"{b.Map.Count}";

        _dots["LINK"].Shown = linked ? StatusDot.State.Live : StatusDot.State.Dead;
        _dots["DTOF"].Shown = now - b.LastReceiveTime < 0.5 ? StatusDot.State.Steady : StatusDot.State.Off;
        _dots["CAM"].Shown = _camFlash > 0 ? StatusDot.State.Steady : StatusDot.State.Off;
        _dots["FALL"].Shown = r.Fallen || r.Trapped ? StatusDot.State.Dead : StatusDot.State.Off;

        double soc = r.Battery.Soc;
        Set("BATT", $"{soc * 100:F1} %  {r.Battery.Voltage:F2} V  {r.Power.Total:F2} W", soc < 0.15, soc);
        Set("LINK", (linked ? $"{l.Rssi:F0} dBm  loss {l.PacketErrorRate * 100:F0} %" : "no ack") + (l.Via > 0 ? $"  via R{l.Via}" : "") + $"  relays {l.RelaysLeft}", !linked, (l.Rssi + 100) / 60);
        Set("AIR", $"queue {l.Queued}  {l.Throughput:F0} kbit/s  lat {l.Latency * 1000:F0} ms", l.Queued > 200);
        if (h.Walker is { } wk)
        {
            var q = wk.Body;
            Set("UNIT", r.Trapped ? "caught in rebar" : r.Fallen ? "fallen: getting up" : q.Stalled ? "no foothold ahead"
                : $"{q.Gait.ToString().ToLowerInvariant()}  mix {q.GaitMix:F2}  steps {q.Steps}", r.Fallen || r.Trapped || q.Stalled);
            _rowNames["GOTO"].Text = "NAV";
            Set("LASR", wk.Lidar is { } ld
                ? (ld.Params.On ? $"lidar {ld.Params.SendRate / 1000:F0}k pts/s" : "lidar off") + $"  {b.LidarPacketsReceived} pkts  {b.Laser.Count} pts"
                : "none fitted", false);
            Set("GOTO", $"kalman ±{wk.Estimator.PositionSigma * 100:F0} cm ±{Mathf.RadToDeg(wk.Estimator.YawSigma):F1}°", false);
        }
        else if (h.Robot is { } hp)
        {
            _rowNames["GOTO"].Text = "GOTO";
            Set("UNIT", r.Trapped ? "caught in rebar" : r.Fallen ? "fallen" : $"{hp.Phase.ToString().ToLowerInvariant()}  hops {hp.Hops}  apex {hp.LastApex * 100:F0} cm", r.Fallen || r.Trapped);
            string togo = hp.Assist.Target is { } t && b.LastFrame is PlacedFrame f
                ? $"  {System.Math.Sqrt((t.X - f.Position.X) * (t.X - f.Position.X) + (t.Y - f.Position.Y) * (t.Y - f.Position.Y)):F2} m to go" : "";
            Set("GOTO", hp.Assist.State.ToString().ToLowerInvariant() + togo, false);
        }
        Set("MAP", b.SpinWanted ? "KNOWN PLACE: SCAN SPIN (C) TO RE-ANCHOR" : $"{b.Map.Count} cells  matched {m.Accepted}/{m.Runs}  anchors {b.AnchorScans}", b.SpinWanted);
        Set("CORR", $"{corr.Translation.X * 100:F0} {corr.Translation.Y * 100:F0} cm  {Mathf.RadToDeg(corr.Theta):F1}°  applied {r.CorrectionsApplied}", false);
        int z = r.Tof?.Last?.Zones ?? 8;
        Set("DTOF", $"{b.FramesReceived} frames  {r.Tof?.Last?.ValidCount ?? 0}/{z * z} zones", false);
        if (h.Robot?.Laser is { } lz)
            Set("LASR", (lz.Busy ? $"{lz.State.ToString().ToLowerInvariant()} {lz.Progress * 100:F0} %" : "idle") + $"  {b.LaserFramesReceived} lines  {b.Laser.Count} pts", false);
        double charge = r.StrobeReadyAt - now;
        Set("STRB", (charge > 0 ? $"charging {charge:F0} s" : "ready") + $"  flashes {r.StrobeFlashes}" +
                    (h.Walker?.Gun is { } gun ? (gun.Loaded ? $"   gun: {gun.Shells} shell" : "   gun: spent") : ""), false);
        Set("CAM", $"{b.Photos.Count} stills" + (r.Camera?.Last is { } st ? $"  gain {st.Gain:F2}  exp {st.Exposure * 1000:F1} ms" : ""), false);
    }

    private void Set(string key, string value, bool bad, double? bar = null)
    {
        var (label, dash) = _rows[key];
        label.Text = value;
        label.AddThemeColorOverride("font_color", bad ? TerminalStyle.Bad : TerminalStyle.Ink);
        label.AddThemeFontOverride("font", TerminalStyle.FontOf(bad ? TerminalStyle.Type.Button : TerminalStyle.Type.Body));
        if (dash is not null && bar is double k)
        {
            dash.Value = k;
            dash.Colour = bad ? TerminalStyle.Bad : TerminalStyle.Acc;
        }
    }

    /// <summary>Esc: the pause menu over everything; the level (simulation, robot keys) stops while it is open.</summary>
    private void SetPaused(bool paused)
    {
        if (paused == (_pause is not null)) return;
        _level.ProcessMode = paused ? ProcessModeEnum.Disabled : ProcessModeEnum.Inherit;
        Music?.SetPaused(paused);
        if (paused)
        {
            _pause = new Saltopto.Game.Menu.PauseMenu();
            _pause.Resume += () => SetPaused(false);
            _pause.Abandon += () => QuitToMenu?.Invoke();
            AddChild(_pause);
        }
        else
        {
            _pause!.QueueFree();
            _pause = null;
        }
    }

    /// <summary>The stalker loop while a Thing stalks the unit; the attack sting from the moment one commits to an
    /// attack (its hit lands at the Thing's planned contact; a late start skips ahead into the track).</summary>
    private void UpdateTension(HopperDebugView h)
    {
        if (Music is null) return;
        bool stalked = false;
        double? strike = null;
        int attacks = 0;
        foreach (var t in h.Things)
        {
            stalked |= t.State is Saltopto.Sim.Creatures.ThingState.Stalk;
            if (t.StrikeAt is double at && (strike is null || at < strike)) strike = at;
            attacks += t.Attacks;
        }
        double now = h.World.Time;
        // the loop holds a while after the Thing ducks out of the stalk (it is still close; no flicker)
        if (_stalkedUntil - now > 8) _stalkedUntil = -1; // a new session restarted the clock
        if (stalked || strike is not null) _stalkedUntil = now + 8;
        Music.SetStalked(now < _stalkedUntil);
        if (attacks > _attacksHeard) _stingHit = true; // after a hit the sting plays out its tail
        else if (!Music.StingPlaying) _stingHit = false;
        _attacksHeard = attacks;
        if (strike is double s) Music.StartSting(Saltopto.Sim.Creatures.Thing.StrikeLead - (s - now));
        else if (!_stingHit) Music.StopSting(); // called off before the hit
    }

    private void ReadArgs()
    {
        foreach (string a in OS.GetCmdlineUserArgs())
        {
            if (a == "--debug") _openDebug = true;
            else if (a == "--laser") _laserAt = 2; // start a sweep after 2 s (screenshots)
        }
    }
}

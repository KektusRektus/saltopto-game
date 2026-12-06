using System.Text;
using Godot;
using Saltopto.Base;
using Saltopto.Base.Mapping;
using Saltopto.Game.Debug;
using Saltopto.Sim.Protocol;
using Saltopto.Sim.Radio;
using Saltopto.Sim.Robots;

namespace Saltopto.Game.Terminal;

/// <summary>
/// The operator's field terminal (cassette futurism): the base station's map on the big monitor (the point cloud in
/// phosphor bands, rendered at half resolution for crisp pixels), the camera monitor with the latest stills, the
/// telemetry monitor, indicator lamps and the mission clock. The robot is driven as in the debug view (WASD, Space,
/// Q/E, right click on the map). F1 shows the true level (debug), F2 cycles the map (points / surface / both / off).
/// Everything on the monitors comes from radio packets only.
/// </summary>
public partial class TerminalView : Control
{
    private LevelDebugView _level = null!;
    private PhotoMonitor _photos = null!;
    private RichTextLabel _telemetry = null!;
    private Label _clock = null!;
    private Label _truthWarning = null!;
    private readonly System.Collections.Generic.Dictionary<string, Panel> _lamps = new();
    private double _camFlash;
    private double _telemetryDue;
    private double _shotAt = -1;
    private string? _shotPath;
    private double _elapsed;

    public override void _Ready()
    {
        SetAnchorsPreset(LayoutPreset.FullRect);
        // numbers on the monitors with a decimal point, whatever the PC's language
        System.Globalization.CultureInfo.CurrentCulture = System.Globalization.CultureInfo.InvariantCulture;
        ReadShotArgs();

        var housing = new Panel { MouseFilter = MouseFilterEnum.Ignore };
        housing.SetAnchorsPreset(LayoutPreset.FullRect);
        housing.AddThemeStyleboxOverride("panel", TerminalStyle.Flat(TerminalStyle.Housing));
        AddChild(housing);

        var margin = new MarginContainer();
        margin.SetAnchorsPreset(LayoutPreset.FullRect);
        foreach (string side in new[] { "left", "right", "top", "bottom" }) margin.AddThemeConstantOverride("margin_" + side, 14);
        AddChild(margin);
        var column = new VBoxContainer();
        column.AddThemeConstantOverride("separation", 10);
        margin.AddChild(column);

        column.AddChild(BuildTopBar());

        var body = new HBoxContainer { SizeFlagsVertical = SizeFlags.ExpandFill };
        body.AddThemeConstantOverride("separation", 14);
        column.AddChild(body);

        var map = new CrtMonitor("Map · base station") { SizeFlagsHorizontal = SizeFlags.ExpandFill, SizeFlagsStretchRatio = 2.1f };
        body.AddChild(map);
        var container = new SubViewportContainer { Stretch = true, StretchShrink = 2, TextureFilter = TextureFilterEnum.Nearest };
        container.SetAnchorsPreset(LayoutPreset.FullRect);
        map.Screen.AddChild(container);
        var viewport = new SubViewport { HandleInputLocally = true, Msaa3D = Viewport.Msaa.Disabled };
        container.AddChild(viewport);
        _level = new LevelDebugView { OperatorView = true };
        _level.Rebuilt += AttachSession;
        viewport.AddChild(_level);
        _truthWarning = TerminalStyle.Text("DEBUG: TRUE LEVEL SHOWN (F1)", TerminalStyle.Red, 16);
        _truthWarning.Position = new Vector2(10, 8);
        _truthWarning.Visible = false;
        map.Screen.AddChild(_truthWarning);

        var right = new VBoxContainer { SizeFlagsHorizontal = SizeFlags.ExpandFill };
        right.AddThemeConstantOverride("separation", 12);
        body.AddChild(right);
        var cam = new CrtMonitor("Camera · ESP32-CAM") { SizeFlagsVertical = SizeFlags.ExpandFill, SizeFlagsStretchRatio = 1.25f };
        right.AddChild(cam);
        _photos = new PhotoMonitor();
        _photos.NewPhoto += () => _camFlash = 0.18;
        cam.Screen.AddChild(Padded(_photos, 10));
        var tele = new CrtMonitor("Telemetry") { SizeFlagsVertical = SizeFlags.ExpandFill };
        right.AddChild(tele);
        _telemetry = new RichTextLabel { BbcodeEnabled = true, ScrollActive = false, FitContent = false, MouseFilter = MouseFilterEnum.Ignore };
        _telemetry.AddThemeFontOverride("normal_font", TerminalStyle.Mono);
        _telemetry.AddThemeFontSizeOverride("normal_font_size", 15);
        tele.Screen.AddChild(Padded(_telemetry, 12));

        column.AddChild(BuildBottomBar());
        AttachSession();
    }

    private static MarginContainer Padded(Control c, int px)
    {
        var m = new MarginContainer();
        foreach (string side in new[] { "left", "right", "top", "bottom" }) m.AddThemeConstantOverride("margin_" + side, px);
        m.AddChild(c);
        return m;
    }

    private Control BuildTopBar()
    {
        var bar = new HBoxContainer();
        bar.AddThemeConstantOverride("separation", 16);
        var title = new VBoxContainer();
        title.AddThemeConstantOverride("separation", 2);
        Label name = TerminalStyle.Text("SALTOPTO", TerminalStyle.Bezel, 30);
        title.AddChild(name);
        var stripes = new VBoxContainer();
        stripes.AddThemeConstantOverride("separation", 2);
        foreach (Color c in TerminalStyle.Stripes)
            stripes.AddChild(new ColorRect { Color = c, CustomMinimumSize = new Vector2(230, 4) });
        title.AddChild(stripes);
        bar.AddChild(title);
        var tapes = new VBoxContainer { SizeFlagsVertical = SizeFlags.ShrinkCenter };
        tapes.AddChild(TerminalStyle.LabelTape("Field terminal FT-2"));
        tapes.AddChild(TerminalStyle.LabelTape("Unit H-01 · hopper"));
        bar.AddChild(tapes);
        bar.AddChild(new Control { SizeFlagsHorizontal = SizeFlags.ExpandFill });
        foreach (string lamp in new[] { "LINK", "DTOF", "CAM", "BATT", "FALL" }) bar.AddChild(Lamp(lamp));
        var clockBox = new PanelContainer { SizeFlagsVertical = SizeFlags.ShrinkCenter };
        StyleBoxFlat cb = TerminalStyle.Flat(TerminalStyle.Glass, 6, 3, TerminalStyle.Bezel, 6);
        cb.ContentMarginLeft = cb.ContentMarginRight = 12;
        clockBox.AddThemeStyleboxOverride("panel", cb);
        _clock = TerminalStyle.Text("T+   0.0", TerminalStyle.Amber, 26);
        clockBox.AddChild(_clock);
        bar.AddChild(clockBox);
        return bar;
    }

    private Control Lamp(string name)
    {
        var box = new VBoxContainer { SizeFlagsVertical = SizeFlags.ShrinkCenter };
        box.AddThemeConstantOverride("separation", 3);
        var holder = new CenterContainer();
        var lamp = new Panel { CustomMinimumSize = new Vector2(22, 22) };
        lamp.AddThemeStyleboxOverride("panel", TerminalStyle.Flat(TerminalStyle.Dim, 11, 3, TerminalStyle.Bezel));
        holder.AddChild(lamp);
        box.AddChild(holder);
        box.AddChild(TerminalStyle.LabelTape(name, 11));
        _lamps[name] = lamp;
        return box;
    }

    private void SetLamp(string name, Color c)
    {
        var s = (StyleBoxFlat)_lamps[name].GetThemeStylebox("panel");
        s.BgColor = c;
        s.ShadowColor = c with { A = c == TerminalStyle.Dim ? 0 : 0.6f };
        s.ShadowSize = c == TerminalStyle.Dim ? 0 : 6;
    }

    private Control BuildBottomBar()
    {
        var bar = new HBoxContainer();
        bar.AddThemeConstantOverride("separation", 12);
        bar.AddChild(TerminalStyle.LabelTape("Drive"));
        bar.AddChild(TerminalStyle.Text("WASD hop · SPACE in place · Q/E turn · SHIFT gentle · RMB on map: go there · T reset",
            TerminalStyle.Bezel, 14));
        bar.AddChild(new Control { SizeFlagsHorizontal = SizeFlags.ExpandFill });
        bar.AddChild(TerminalStyle.Text("F1 truth (debug) · F2 map view · LMB drag orbit · wheel zoom", TerminalStyle.HousingDark.Darkened(0.4f), 14));
        return bar;
    }

    /// <summary>A new level or robot reset: follow the new session.</summary>
    private void AttachSession()
    {
        HopperDebugView? h = _level.Hopper;
        if (h is null || _photos is null) return;
        _level.Background = new Color(0.005f, 0.01f, 0.01f);
        if (h.MapView is { } mv) mv.Colours = BaseMapView.Palette.Phosphor;
    }

    public override void _UnhandledInput(InputEvent e)
    {
        if (e is not InputEventKey { Pressed: true, Echo: false } key) return;
        switch (key.Keycode)
        {
            case Key.F1:
                _level.SetTruth(!_level.TruthShown);
                _truthWarning.Visible = _level.TruthShown;
                break;
            case Key.F2:
                _level.Hopper?.MapView?.NextMode();
                break;
            default:
                return;
        }
        GetViewport().SetInputAsHandled();
    }

    public override void _Process(double delta)
    {
        _elapsed += delta;
        HopperDebugView? h = _level.Hopper;
        if (h is null) return;
        if (h.MapView is { Colours: not BaseMapView.Palette.Phosphor } mv) mv.Colours = BaseMapView.Palette.Phosphor;
        _photos.Attach(h.Station);
        _clock.Text = $"T+{h.World.Time,6:F1}";
        UpdateLamps(h, delta);
        _telemetryDue -= delta;
        if (_telemetryDue <= 0)
        {
            _telemetryDue = 0.1;
            _telemetry.Text = Telemetry(h);
        }
        if (_shotPath != null && _elapsed >= _shotAt) TakeShot();
    }

    private void UpdateLamps(HopperDebugView h, double delta)
    {
        Hopper r = h.Robot;
        RadioLink l = h.Link;
        double now = h.World.Time;
        bool linked = now - l.LastAckTime < 0.5;
        SetLamp("LINK", !linked ? TerminalStyle.Red : l.PacketErrorRate > 0.3 ? TerminalStyle.Amber : TerminalStyle.Green);
        SetLamp("DTOF", now - h.Station.LastReceiveTime < 0.5 ? TerminalStyle.Cyan : TerminalStyle.Dim);
        _camFlash -= delta;
        SetLamp("CAM", _camFlash > 0 ? TerminalStyle.White : r.Camera is null ? TerminalStyle.Dim : TerminalStyle.Magenta.Darkened(0.55f));
        double soc = r.Battery.Soc;
        SetLamp("BATT", soc > 0.4 ? TerminalStyle.Green : soc > 0.15 ? TerminalStyle.Amber : TerminalStyle.Red);
        bool blink = (int)(_elapsed * 3) % 2 == 0;
        SetLamp("FALL", r.Fallen && blink ? TerminalStyle.Red : TerminalStyle.Dim);
    }

    private static string C(Color c) => c.ToHtml(false);

    private static string Telemetry(HopperDebugView h)
    {
        Hopper r = h.Robot;
        RadioLink l = h.Link;
        BaseStation b = h.Station;
        Matcher m = b.Matcher;
        MapCorrection corr = b.Correction;
        string dim = C(TerminalStyle.Dim.Lightened(0.25f)), amb = C(TerminalStyle.Amber), cy = C(TerminalStyle.Cyan),
            mg = C(TerminalStyle.Magenta), gr = C(TerminalStyle.Green), rd = C(TerminalStyle.Red);
        var s = new StringBuilder();
        void Row(string label, string colour, string value) => s.Append($"[color=#{dim}]{label,-6}[/color] [color=#{colour}]{value}[/color]\n");

        double soc = r.Battery.Soc;
        Row("BATT", soc > 0.4 ? gr : soc > 0.15 ? amb : rd, $"{TerminalStyle.Bar(soc)} {soc * 100,5:F1} %  {r.Battery.Voltage:F2} V  {r.Power.Total,5:F2} W");
        double q = System.Math.Clamp((l.Rssi + 100) / 60, 0, 1);
        bool linked = h.World.Time - l.LastAckTime < 0.5;
        Row("LINK", !linked ? rd : l.PacketErrorRate > 0.3 ? amb : cy, $"{TerminalStyle.Bar(q)} {l.Rssi,5:F0} dBm  loss {l.PacketErrorRate * 100,3:F0} %");
        Row("", cy, $"queue {l.Queued,4}   {l.Throughput,4:F0} kbit/s   lat {l.Latency * 1000,4:F0} ms");
        s.Append('\n');
        string state = r.Fallen ? "FALLEN - T to reset" : $"{r.Phase.ToString().ToUpperInvariant(),-8} hops {r.Hops,4}   apex {r.LastApex * 100,4:F0} cm";
        Row("UNIT", r.Fallen ? rd : amb, state);
        Row("GOTO", amb, r.Assist.State.ToString().ToUpperInvariant());
        s.Append('\n');
        Row("MAP", mg, $"{b.Map.Count,6} cells   matched {m.Accepted}/{m.Runs}");
        Row("CORR", mg, $"{corr.Translation.X * 100,5:F0} {corr.Translation.Y * 100,5:F0} cm  {Mathf.RadToDeg(corr.Theta),5:F1} deg");
        Row("DTOF", cy, $"{b.FramesReceived,6} frames   last {(r.Tof?.Last?.ValidCount ?? 0),2}/64 zones");
        Row("CAM", mg, $"{b.Photos.Count,6} stills" + (r.Camera?.Last is { } st ? $"   gain {st.Gain:F2}  exp {st.Exposure * 1000:F1} ms" : ""));
        if (h.Paused) s.Append($"\n[color=#{rd}]SIM PAUSED (P)[/color]");
        return s.ToString();
    }

    private void ReadShotArgs()
    {
        // `godot -- --shot=path.png --shot-at=8`: save a screenshot after 8 s and quit (docs, checks)
        foreach (string a in OS.GetCmdlineUserArgs())
        {
            if (a.StartsWith("--shot=")) _shotPath = a["--shot=".Length..];
            else if (a.StartsWith("--shot-at=")) _shotAt = double.Parse(a["--shot-at=".Length..], System.Globalization.CultureInfo.InvariantCulture);
        }
        if (_shotPath != null && _shotAt < 0) _shotAt = 6;
    }

    private void TakeShot()
    {
        Image img = GetViewport().GetTexture().GetImage();
        img.SavePng(_shotPath);
        GD.Print("screenshot saved: " + _shotPath);
        _shotPath = null;
        GetTree().Quit();
    }
}

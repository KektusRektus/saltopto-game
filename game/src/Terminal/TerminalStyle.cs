using Godot;

namespace Saltopto.Game.Terminal;

/// <summary>
/// The terminal's look: the "Cassette Terminal" design system (docs/UI.md). One phosphor accent on near-black, every
/// UI tone mixed from it; sharp edges, flat, no shadows but a phosphor glow; one monospaced family, uppercase labels
/// with wide tracking; panels with an accent corner tick and a ▌ legend; solid accent fills mean "on". The workspace
/// (the 3D map, photos) keeps its own neutral blueprint palette. Theme: Amber.
/// </summary>
public static class TerminalStyle
{
    // ---- UI tones (Amber preset of tokens.json)
    public static readonly Color Bg = new("#0c0a06");
    public static readonly Color Panel = new("#13100a");
    public static readonly Color Field = new("#140e03");
    public static readonly Color Line = new("#422e00");
    public static readonly Color Line2 = new("#734f00");
    public static readonly Color Muted = new("#946600");
    public static readonly Color MutedStrong = new("#bd8200");
    public static readonly Color Ink = new("#ffb91f");
    public static readonly Color Acc = new("#ffb000");
    public static readonly Color Bad = new("#ff5823");
    public static readonly Color AccentInk = new("#050505");
    /// <summary>The glow: accent at 45 %.</summary>
    public static readonly Color Glow = Acc with { A = 0.45f };

    // ---- workspace (neutral in every theme): the 3D map and photos
    public static readonly Color View = new("#0b0e12");
    public static readonly Color WsInk = new("#e6edf3");
    public static readonly Color WsMuted = new("#7c8b99");
    public static readonly Color WsAxis = new("#3b5468");
    public static readonly Color WsSel = new("#3fc6ff");
    public static readonly Color WsDim = new("#ffb020");
    public static readonly Color WsHover = new("#9ad8ff");
    public static readonly Color WsEdit = new("#ffd400");

    /// <summary>Dark rows of the scanline overlay (1 px every 3 px).</summary>
    public const float ScanlineOpacity = 0.22f;

    private static Font? _mono, _monoBold;

    /// <summary>The one family: Cascadia Mono, then Consolas, DejaVu Sans Mono.</summary>
    public static Font Mono => _mono ??= new SystemFont
    {
        FontNames = new[] { "Cascadia Mono", "Cascadia Code", "Consolas", "Lucida Console", "DejaVu Sans Mono", "monospace" },
        Antialiasing = TextServer.FontAntialiasing.Gray,
    };

    public static Font MonoBold => _monoBold ??= new SystemFont
    {
        FontNames = new[] { "Cascadia Mono", "Cascadia Code", "Consolas", "Lucida Console", "DejaVu Sans Mono", "monospace" },
        FontWeight = 700,
        Antialiasing = TextServer.FontAntialiasing.Gray,
    };

    /// <summary>Type styles of the system (size px, bold, tracking px ≈ em × size).</summary>
    public enum Type { Title, Kpi, Body, Input, Button, Control, Label, Legend, Micro }

    private static (int Size, bool Bold, int Tracking) Spec(Type t) => t switch
    {
        Type.Title => (17, true, 3),
        Type.Kpi => (16, false, 1),
        Type.Body => (13, false, 0),
        Type.Input => (13, false, 0),
        Type.Button => (13, true, 2),
        Type.Control => (12, false, 1),
        Type.Label => (11, false, 1),
        Type.Legend => (11, true, 2),
        _ => (10, false, 2),
    };

    private static readonly System.Collections.Generic.Dictionary<Type, Font> _fonts = new();

    public static Font FontOf(Type t)
    {
        if (_fonts.TryGetValue(t, out Font? f)) return f;
        var (_, bold, tracking) = Spec(t);
        f = new FontVariation { BaseFont = bold ? MonoBold : Mono, SpacingGlyph = tracking };
        _fonts[t] = f;
        return f;
    }

    public static int SizeOf(Type t) => Spec(t).Size;

    /// <summary>Applies a type style and colour to a label, button or other control.</summary>
    public static T Typed<T>(T c, Type t, Color colour, bool glow = false) where T : Control
    {
        c.AddThemeFontOverride("font", FontOf(t));
        c.AddThemeFontSizeOverride("font_size", SizeOf(t));
        c.AddThemeColorOverride("font_color", colour);
        if (glow)
        {
            c.AddThemeColorOverride("font_shadow_color", colour with { A = 0.35f });
            c.AddThemeConstantOverride("shadow_outline_size", 5);
            c.AddThemeConstantOverride("shadow_offset_x", 0);
            c.AddThemeConstantOverride("shadow_offset_y", 0);
        }
        return c;
    }

    public static Label Text(string text, Type t, Color colour, bool glow = false) => Typed(new Label { Text = text }, t, colour, glow);

    /// <summary>A flat box: background, 1 px border, no radius, no shadow.</summary>
    public static StyleBoxFlat Box(Color bg, Color? border = null, int borderWidth = 1, int padX = 0, int padY = 0)
    {
        var s = new StyleBoxFlat { BgColor = bg, BorderColor = border ?? bg, AntiAliasing = false };
        s.SetBorderWidthAll(border is null ? 0 : borderWidth);
        s.ContentMarginLeft = s.ContentMarginRight = padX;
        s.ContentMarginTop = s.ContentMarginBottom = padY;
        return s;
    }

    /// <summary>A keyboard hint: micro type in a 1 px frame.</summary>
    public static PanelContainer Kbd(string key)
    {
        var p = new PanelContainer { SizeFlagsVertical = Control.SizeFlags.ShrinkCenter };
        p.AddThemeStyleboxOverride("panel", Box(Colors.Transparent, Line, 1, 3, 0));
        p.AddChild(Text(key, Type.Micro, Muted));
        return p;
    }
}

/// <summary>The dashed progress fill: a 1 px frame, 1 px gap, accent dashes 7 px with 2 px gaps.</summary>
public partial class DashBar : Control
{
    private double _value;
    private Color _colour = TerminalStyle.Acc;

    public DashBar() => CustomMinimumSize = new Vector2(120, 12);

    public double Value
    {
        get => _value;
        set { double v = System.Math.Clamp(value, 0, 1); if (v != _value) { _value = v; QueueRedraw(); } }
    }

    public Color Colour
    {
        get => _colour;
        set { if (value != _colour) { _colour = value; QueueRedraw(); } }
    }

    public override void _Draw()
    {
        var r = new Rect2(Vector2.Zero, Size);
        DrawRect(r, TerminalStyle.Line2, false, 1);
        float w = (Size.X - 4) * (float)_value, h = Size.Y - 4;
        for (float x = 0; x < w; x += 9)
            DrawRect(new Rect2(2 + x, 2, Mathf.Min(7, w - x), h), _colour);
    }
}

/// <summary>A square status dot: off (line), live (accent, pulsing, glow) or dead (bad).</summary>
public partial class StatusDot : Control
{
    public enum State { Off, Live, Steady, Dead }

    private State _state;
    private double _t;

    public StatusDot() => CustomMinimumSize = new Vector2(9, 9);

    public State Shown
    {
        get => _state;
        set { if (value != _state) { _state = value; QueueRedraw(); } }
    }

    public override void _Process(double delta)
    {
        if (_state != State.Live) return;
        _t += delta;
        QueueRedraw();
    }

    public override void _Draw()
    {
        var r = new Rect2(Vector2.Zero, new Vector2(9, 9));
        switch (_state)
        {
            case State.Off: DrawRect(r, TerminalStyle.Line); break;
            case State.Dead: DrawRect(r, TerminalStyle.Bad); break;
            case State.Steady: DrawRect(r.Grow(2), TerminalStyle.Glow with { A = 0.25f }); DrawRect(r, TerminalStyle.Acc); break;
            default:
                float a = 0.3f + 0.7f * (0.5f + 0.5f * Mathf.Cos((float)(_t / 1.2 * Mathf.Tau)));
                DrawRect(r.Grow(2), TerminalStyle.Glow with { A = 0.3f * a });
                DrawRect(r, TerminalStyle.Acc with { A = a });
                break;
        }
    }
}

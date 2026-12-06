using Godot;

namespace Saltopto.Game.Terminal;

/// <summary>
/// The field terminal's look: cassette futurism. A chunky off-white plastic housing with a striped accent, black
/// bezels around CRT monitors, embossed label tape, round indicator lamps. On the monitors: black glass and sharp,
/// saturated phosphor colours, one job per colour.
/// </summary>
public static class TerminalStyle
{
    // ---- housing
    public static readonly Color Housing = new(0.78f, 0.75f, 0.67f);
    public static readonly Color HousingDark = new(0.62f, 0.59f, 0.52f);
    public static readonly Color Bezel = new(0.13f, 0.13f, 0.12f);
    public static readonly Color BezelEdge = new(0.05f, 0.05f, 0.05f);
    public static readonly Color Glass = new(0.015f, 0.025f, 0.022f);
    public static readonly Color Tape = new(0.08f, 0.08f, 0.08f);
    public static readonly Color TapeText = new(0.93f, 0.92f, 0.88f);
    /// <summary>The accent stripes across the housing, top to bottom.</summary>
    public static readonly Color[] Stripes = { new(0.95f, 0.72f, 0.05f), new(0.96f, 0.45f, 0.1f), new(0.85f, 0.2f, 0.16f) };

    // ---- phosphors (monitors)
    public static readonly Color Amber = new(1f, 0.69f, 0f);
    public static readonly Color Cyan = new(0.15f, 0.95f, 1f);
    public static readonly Color Magenta = new(1f, 0.17f, 0.84f);
    public static readonly Color Green = new(0.22f, 1f, 0.42f);
    public static readonly Color Red = new(1f, 0.23f, 0.19f);
    public static readonly Color White = new(0.96f, 0.96f, 0.96f);
    public static readonly Color Dim = new(0.35f, 0.3f, 0.18f);

    private static Font? _mono;

    /// <summary>A monospace system font (terminal text, numbers that do not jump around).</summary>
    public static Font Mono => _mono ??= new SystemFont
    {
        FontNames = new[] { "Consolas", "Lucida Console", "DejaVu Sans Mono", "Courier New", "monospace" },
        FontWeight = 600,
        Antialiasing = TextServer.FontAntialiasing.Gray,
    };

    public static StyleBoxFlat Flat(Color bg, int radius = 0, int border = 0, Color? borderColor = null, int margin = 0)
    {
        var s = new StyleBoxFlat
        {
            BgColor = bg,
            BorderColor = borderColor ?? bg,
            CornerDetail = 6,
            AntiAliasing = true,
        };
        s.SetCornerRadiusAll(radius);
        s.SetBorderWidthAll(border);
        s.SetContentMarginAll(margin);
        return s;
    }

    /// <summary>A label in the given phosphor colour and size.</summary>
    public static Label Text(string text, Color colour, int size = 16)
    {
        var l = new Label { Text = text };
        l.AddThemeFontOverride("font", Mono);
        l.AddThemeFontSizeOverride("font_size", size);
        l.AddThemeColorOverride("font_color", colour);
        return l;
    }

    /// <summary>Embossed label tape: white capitals on black, slightly rounded.</summary>
    public static PanelContainer LabelTape(string text, int size = 13)
    {
        var p = new PanelContainer { SizeFlagsHorizontal = Control.SizeFlags.ShrinkBegin };
        var box = Flat(Tape, 3);
        box.ContentMarginLeft = box.ContentMarginRight = 8;
        box.ContentMarginTop = box.ContentMarginBottom = 2;
        box.ShadowColor = new Color(0, 0, 0, 0.35f);
        box.ShadowSize = 2;
        box.ShadowOffset = new Vector2(1, 1);
        p.AddThemeStyleboxOverride("panel", box);
        Label l = Text(text.ToUpperInvariant(), TapeText, size);
        l.AddThemeConstantOverride("outline_size", 0);
        p.AddChild(l);
        return p;
    }

    /// <summary>A bar of block characters, <paramref name="cells"/> wide, filled to <paramref name="k"/> (0..1).</summary>
    public static string Bar(double k, int cells = 12)
    {
        int n = (int)System.Math.Round(System.Math.Clamp(k, 0, 1) * cells);
        return new string('█', n) + new string('░', cells - n);
    }
}

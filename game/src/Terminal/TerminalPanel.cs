using System.Collections.Generic;
using Godot;

namespace Saltopto.Game.Terminal;

/// <summary>
/// A panel (ct-panel): panel ground, a quiet 1 px outline, a 7 px accent corner tick at the top left and a "▌ LEGEND"
/// in the accent. Content goes in <see cref="Content"/>. A workspace panel (map, photos) has the neutral view ground
/// inside. The optional scanline overlay (1 px dark row every 3 px) is switched for all panels at once.
/// </summary>
public partial class TerminalPanel : PanelContainer
{
    private const string ScanShader = @"
shader_type canvas_item;
uniform float opacity = 0.22;
void fragment() {
    COLOR = vec4(0.0, 0.0, 0.0, mod(floor(FRAGCOORD.y), 3.0) < 1.0 ? opacity : 0.0);
}";

    private static Shader? _shader;
    private static readonly List<WeakRef> _overlays = new();
    private static bool _scanlines = true;

    /// <summary>Where the panel's content goes.</summary>
    public Control Content { get; }

    public TerminalPanel(string legend, bool workspace = false, bool scanlines = true)
    {
        AddThemeStyleboxOverride("panel", TerminalStyle.Box(TerminalStyle.Panel, TerminalStyle.Line, 1, 10, 4));
        var column = new VBoxContainer();
        column.AddThemeConstantOverride("separation", 6);
        AddChild(column);
        column.AddChild(TerminalStyle.Text("▌ " + legend.ToUpperInvariant(), TerminalStyle.Type.Legend, TerminalStyle.Acc));
        if (workspace)
        {
            var view = new PanelContainer { SizeFlagsVertical = SizeFlags.ExpandFill, ClipContents = true };
            view.AddThemeStyleboxOverride("panel", TerminalStyle.Box(TerminalStyle.View, TerminalStyle.Line, 1));
            column.AddChild(view);
            Content = view;
        }
        else
        {
            var body = new MarginContainer { SizeFlagsVertical = SizeFlags.ExpandFill };
            body.AddThemeConstantOverride("margin_bottom", 6);
            column.AddChild(body);
            Content = body;
        }
        if (!scanlines) return;
        _shader ??= new Shader { Code = ScanShader };
        var overlay = new ColorRect { MouseFilter = MouseFilterEnum.Ignore, Material = new ShaderMaterial { Shader = _shader }, Visible = _scanlines };
        overlay.SetAnchorsPreset(LayoutPreset.FullRect);
        overlay.TopLevel = false;
        AddChild(overlay);
        _overlays.Add(WeakRef(overlay)!);
    }

    public TerminalPanel() : this("") { }

    /// <summary>Switches the scanline overlay on every panel.</summary>
    public static bool Scanlines
    {
        get => _scanlines;
        set
        {
            _scanlines = value;
            foreach (WeakRef w in _overlays)
                if (w.GetRef().Obj is ColorRect r) r.Visible = value;
        }
    }

    public override void _Draw()
    {
        // corner tick: 2 px accent lines, 7 px long, over the outline's corner
        DrawRect(new Rect2(0, 0, 7, 2), TerminalStyle.Acc);
        DrawRect(new Rect2(0, 0, 2, 7), TerminalStyle.Acc);
    }
}

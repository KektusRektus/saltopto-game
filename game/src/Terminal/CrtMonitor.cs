using Godot;

namespace Saltopto.Game.Terminal;

/// <summary>
/// A CRT monitor set into the housing: a label tape above, a thick black bezel, black glass, the content, and a CRT
/// overlay on top (scanlines, a little bloom from the screen's mipmaps, vignette, a faint glass sheen and flicker).
/// Add content with <see cref="Screen"/>.
/// </summary>
public partial class CrtMonitor : VBoxContainer
{
    private const string CrtShader = @"
shader_type canvas_item;
uniform sampler2D screen_tex : hint_screen_texture, filter_linear_mipmap;
uniform float line_px = 3.0;
uniform float scan = 0.28;
uniform float vignette = 0.6;
uniform float glow = 0.45;
void fragment() {
    vec3 c = texture(screen_tex, SCREEN_UV).rgb;
    vec3 b = textureLod(screen_tex, SCREEN_UV, 3.0).rgb;
    c += b * glow;
    float s = 0.5 + 0.5 * cos(6.2831853 * FRAGCOORD.y / line_px);
    c *= 1.0 - scan * s;
    vec2 q = UV - 0.5;
    c *= clamp(1.0 - dot(q, q) * vignette * 2.0, 0.0, 1.0);
    c += vec3(0.05, 0.06, 0.06) * smoothstep(0.55, 0.0, length((UV - vec2(0.18, 0.08)) * vec2(1.0, 1.6)));
    c *= 0.975 + 0.025 * sin(TIME * 47.0);
    COLOR = vec4(c, 1.0);
}";

    private static Shader? _shader;

    /// <summary>Where the monitor's content goes (black glass, clipped).</summary>
    public Control Screen { get; }

    public CrtMonitor(string title)
    {
        AddThemeConstantOverride("separation", 4);
        AddChild(TerminalStyle.LabelTape(title));
        var bezel = new PanelContainer { SizeFlagsVertical = SizeFlags.ExpandFill, SizeFlagsHorizontal = SizeFlags.ExpandFill };
        StyleBoxFlat box = TerminalStyle.Flat(TerminalStyle.Bezel, 14, 3, TerminalStyle.BezelEdge, 12);
        box.ShadowColor = new Color(0, 0, 0, 0.4f);
        box.ShadowSize = 6;
        box.ShadowOffset = new Vector2(2, 3);
        bezel.AddThemeStyleboxOverride("panel", box);
        AddChild(bezel);
        var glass = new Panel { ClipContents = true, SizeFlagsVertical = SizeFlags.ExpandFill };
        glass.AddThemeStyleboxOverride("panel", TerminalStyle.Flat(TerminalStyle.Glass, 8));
        bezel.AddChild(glass);
        Screen = new MarginContainer { ClipContents = true };
        Screen.SetAnchorsPreset(LayoutPreset.FullRect);
        glass.AddChild(Screen);
        // a fresh copy of the screen for this monitor's overlay (else it would read a copy made before it was drawn)
        glass.AddChild(new BackBufferCopy { CopyMode = BackBufferCopy.CopyModeEnum.Viewport });
        _shader ??= new Shader { Code = CrtShader };
        var overlay = new ColorRect { MouseFilter = MouseFilterEnum.Ignore, Material = new ShaderMaterial { Shader = _shader } };
        overlay.SetAnchorsPreset(LayoutPreset.FullRect);
        glass.AddChild(overlay);
    }

    public CrtMonitor() : this("") { }
}

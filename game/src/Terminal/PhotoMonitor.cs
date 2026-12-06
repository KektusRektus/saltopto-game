using System.Collections.Generic;
using Godot;
using Saltopto.Base;

namespace Saltopto.Game.Terminal;

/// <summary>
/// The camera monitor: the newest still the base station received, as it arrived (80x60, nearest-neighbour, no
/// smoothing: the PS1 look is the real resolution), a caption with how it was taken, and a strip of the last stills.
/// Click a still in the strip to hold it; click the big picture to go back to live.
/// </summary>
public partial class PhotoMonitor : VBoxContainer
{
    private const int StripLength = 6;

    private readonly TextureRect _big;
    private readonly Label _caption;
    private readonly Label _wait;
    private readonly HBoxContainer _strip;
    private readonly List<TextureRect> _stripSlots = new();
    private readonly List<(Photo Photo, ImageTexture Texture)> _shown = new();
    private BaseStation? _station;
    private int _seen;
    private int? _held;

    /// <summary>Raised when a new still arrives (the terminal blinks its lamp).</summary>
    public event System.Action? NewPhoto;

    public PhotoMonitor()
    {
        AddThemeConstantOverride("separation", 6);
        var frame = new Control { SizeFlagsVertical = SizeFlags.ExpandFill, CustomMinimumSize = new Vector2(0, 120) };
        AddChild(frame);
        _big = new TextureRect
        {
            ExpandMode = TextureRect.ExpandModeEnum.IgnoreSize,
            StretchMode = TextureRect.StretchModeEnum.KeepAspectCentered,
            TextureFilter = TextureFilterEnum.Nearest,
            MouseFilter = MouseFilterEnum.Stop,
        };
        _big.SetAnchorsPreset(LayoutPreset.FullRect);
        _big.GuiInput += e => { if (e is InputEventMouseButton { Pressed: true }) { _held = null; Refresh(); } };
        frame.AddChild(_big);
        _wait = TerminalStyle.Text("NO STILLS YET", TerminalStyle.Type.Label, TerminalStyle.WsMuted);
        _wait.SetAnchorsPreset(LayoutPreset.Center);
        _wait.GrowHorizontal = GrowDirection.Both;
        _wait.GrowVertical = GrowDirection.Both;
        frame.AddChild(_wait);
        _caption = TerminalStyle.Text("", TerminalStyle.Type.Control, TerminalStyle.Ink);
        AddChild(_caption);
        _strip = new HBoxContainer { CustomMinimumSize = new Vector2(0, 46) };
        _strip.AddThemeConstantOverride("separation", 4);
        AddChild(_strip);
        for (int i = 0; i < StripLength; i++)
        {
            int slot = i;
            var t = new TextureRect
            {
                ExpandMode = TextureRect.ExpandModeEnum.IgnoreSize,
                StretchMode = TextureRect.StretchModeEnum.KeepAspectCentered,
                TextureFilter = TextureFilterEnum.Nearest,
                SizeFlagsHorizontal = SizeFlags.ExpandFill,
                MouseFilter = MouseFilterEnum.Stop,
            };
            t.GuiInput += e => { if (e is InputEventMouseButton { Pressed: true }) Hold(slot); };
            var frameBox = new PanelContainer { SizeFlagsHorizontal = SizeFlags.ExpandFill };
            frameBox.AddThemeStyleboxOverride("panel", TerminalStyle.Box(TerminalStyle.View, TerminalStyle.Line2, 1, 1, 1));
            frameBox.AddChild(t);
            _strip.AddChild(frameBox);
            _stripSlots.Add(t);
        }
    }

    /// <summary>Follow a (new) base station.</summary>
    public void Attach(BaseStation station)
    {
        if (ReferenceEquals(station, _station)) return;
        _station = station;
        _seen = 0;
        _held = null;
        _shown.Clear();
        Refresh();
    }

    public override void _Process(double delta)
    {
        if (_station is null || _station.Photos.Count == _seen) return;
        for (; _seen < _station.Photos.Count; _seen++)
        {
            Photo p = _station.Photos[_seen];
            var img = Image.CreateFromData(p.Packet.ThumbWidth, p.Packet.ThumbHeight, false, Image.Format.Rgb8, p.Packet.Thumb);
            _shown.Add((p, ImageTexture.CreateFromImage(img)));
            if (_shown.Count <= StripLength) continue;
            _shown.RemoveAt(0);
            if (_held is int h) _held = h - 1 >= 0 ? h - 1 : null; // the held still moved down (or fell out)
        }
        NewPhoto?.Invoke();
        Refresh();
    }

    private void Hold(int slot)
    {
        int i = _shown.Count - 1 - slot;
        if (i < 0) return;
        _held = i;
        Refresh();
    }

    private void Refresh()
    {
        _wait.Visible = _shown.Count == 0;
        for (int s = 0; s < StripLength; s++)
        {
            int i = _shown.Count - 1 - s; // newest first
            _stripSlots[s].Texture = i >= 0 ? _shown[i].Texture : null;
            bool on = i >= 0 && (_held == i || (_held is null && s == 0));
            _stripSlots[s].Modulate = on ? Colors.White : new Color(0.55f, 0.55f, 0.55f);
            var box = (StyleBoxFlat)((PanelContainer)_stripSlots[s].GetParent()).GetThemeStylebox("panel");
            box.BorderColor = on ? TerminalStyle.Acc : TerminalStyle.Line2;
        }
        if (_shown.Count == 0)
        {
            _big.Texture = null;
            _caption.Text = "> Camera idle";
            return;
        }
        var (photo, tex) = _shown[_held ?? _shown.Count - 1];
        _big.Texture = tex;
        var pk = photo.Packet;
        _caption.Text = $"> IMG {pk.Sequence:D4} · T+{pk.Time:F1} · {(pk.AtApex ? "APEX" : "STAND")} · GAIN {pk.Gain:F2}" +
                        (pk.Led ? " · LED" : "") + $" · BLUR {pk.BlurPx:F1} PX · " + (_held is null ? "LIVE" : "HOLD");
    }
}

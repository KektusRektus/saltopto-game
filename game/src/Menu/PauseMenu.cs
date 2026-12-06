using System;
using Godot;
using Saltopto.Game.Terminal;

namespace Saltopto.Game.Menu;

/// <summary>The pause overlay over the terminal (Esc): resume, abandon the run to the main menu, or quit.</summary>
public partial class PauseMenu : Control
{
    public event Action? Resume, Abandon;

    public override void _Ready()
    {
        SetAnchorsAndOffsetsPreset(LayoutPreset.FullRect);
        MouseFilter = MouseFilterEnum.Stop;
        var shade = new ColorRect { Color = TerminalStyle.Bg with { A = 0.82f }, MouseFilter = MouseFilterEnum.Ignore };
        shade.SetAnchorsPreset(LayoutPreset.FullRect);
        AddChild(shade);
        var center = new CenterContainer { MouseFilter = MouseFilterEnum.Ignore };
        center.SetAnchorsPreset(LayoutPreset.FullRect);
        AddChild(center);
        var panel = new TerminalPanel("Paused · link held") { CustomMinimumSize = new Vector2(420, 0) };
        center.AddChild(panel);
        var v = new VBoxContainer();
        v.AddThemeConstantOverride("separation", 12);
        panel.Content.AddChild(v);
        v.AddChild(TerminalStyle.Text("The unit waits where it stands.", TerminalStyle.Type.Body, TerminalStyle.MutedStrong));
        var resume = new MainButton("Resume ▸");
        resume.Pressed += () => Resume?.Invoke();
        v.AddChild(resume);
        var row = new HBoxContainer();
        row.AddThemeConstantOverride("separation", 6);
        var abandon = new RibbonKey("abandon · main menu");
        abandon.Pressed += () => Abandon?.Invoke();
        var quit = new RibbonKey("quit");
        quit.Pressed += () => GetTree().Quit();
        row.AddChild(abandon);
        row.AddChild(quit);
        v.AddChild(row);
        v.AddChild(TerminalStyle.Text("> Esc resume", TerminalStyle.Type.Control, TerminalStyle.Muted));
    }
}

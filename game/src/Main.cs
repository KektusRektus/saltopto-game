using Godot;
using Saltopto.Game.Audio;
using Saltopto.Game.Intro;
using Saltopto.Game.Menu;
using Saltopto.Game.Terminal;
using Saltopto.Sim.Play;

namespace Saltopto.Game;

/// <summary>
/// The game's flow: main menu → intro cutscene → field terminal (Esc goes back to the menu). Owns the sound bank and
/// hands it and the chosen <see cref="PlaySetup"/> to each screen explicitly; one screen exists at a time.
/// Command line (after <c>--</c>): <c>--play</c> skips straight to the terminal, <c>--intro</c> starts at the
/// cutscene, <c>--shot=path.png [--shot-at=6]</c> saves a screenshot and quits (implies --play unless --intro or
/// --menu is given), <c>--debug</c> / <c>--laser</c> are read by the terminal.
/// </summary>
public partial class Main : Node
{
    private const string IntroScene = "res://scenes/Intro.tscn";

    private SoundBank _sounds = null!;
    private MusicDirector _music = null!;
    private PlaySetup _setup = PlaySetup.Default(7);
    private Node? _screen;
    private string? _shotPath;
    private double _shotAt = 6, _clock;

    public override void _Ready()
    {
        GD.Print($"Saltopto boot OK (sim: {typeof(Saltopto.Sim.Numerics.Rng).Assembly.GetName().Name}, " +
                 $"base: {typeof(Saltopto.Base.AssemblyMarker).Assembly.GetName().Name})");
        _sounds = new SoundBank { Name = "Sounds" };
        AddChild(_sounds);
        _music = new MusicDirector { Name = "Music" };
        AddChild(_music);

        string start = "menu";
        bool explicitStart = false;
        foreach (string a in OS.GetCmdlineUserArgs())
        {
            if (a is "--play" or "--intro" or "--menu") { start = a[2..]; explicitStart = true; }
            else if (a.StartsWith("--shot=")) _shotPath = a["--shot=".Length..];
            else if (a == "--walker") _setup = _setup with { Unit = UnitKind.Quadruped }; // straight in with the walker
            else if (a.StartsWith("--shot-at=")) _shotAt = double.Parse(a["--shot-at=".Length..], System.Globalization.CultureInfo.InvariantCulture);
        }
        if (_shotPath != null && !explicitStart) start = "play";
        switch (start)
        {
            case "play": ShowTerminal(); break;
            case "intro": ShowIntro(); break;
            default: ShowMenu(); break;
        }
    }

    private void Show(Node screen)
    {
        if (_screen is not null)
        {
            RemoveChild(_screen);
            _screen.QueueFree();
        }
        _screen = screen;
        AddChild(screen);
    }

    private void ShowMenu()
    {
        _music.Play(MusicDirector.Menu);
        var menu = new MainMenu(_setup, _sounds);
        menu.Deploy += s =>
        {
            _setup = s;
            CallDeferred(MethodName.ShowIntro);
        };
        Show(menu);
    }

    private void ShowIntro()
    {
        if (GD.Load<PackedScene>(IntroScene)?.Instantiate() is not IntroCutscene intro)
        {
            ShowTerminal();
            return;
        }
        intro.Sounds = _sounds;
        _music.Play(MusicDirector.Intro, loop: false, fade: 0.8);
        intro.Finished += () => CallDeferred(MethodName.ShowTerminal);
        Show(intro);
    }

    private void ShowTerminal()
    {
        // the ambience starts as the terminal fills the window (the intro track fades out under it)
        _music.StartAmbience();
        var terminal = new TerminalView { Setup = _setup, Music = _music };
        terminal.QuitToMenu += () =>
        {
            _music.FadeOut(0.8);
            CallDeferred(MethodName.ShowMenu);
        };
        Show(terminal);
    }

    public override void _Process(double delta)
    {
        _clock += delta;
        if (_shotPath is null || _clock < _shotAt) return;
        GetViewport().GetTexture().GetImage().SavePng(_shotPath);
        GD.Print("screenshot saved: " + _shotPath);
        _shotPath = null;
        GetTree().Quit();
    }
}

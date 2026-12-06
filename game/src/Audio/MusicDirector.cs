using System.Collections.Generic;
using Godot;

namespace Saltopto.Game.Audio;

/// <summary>
/// The music and long ambiences (game/assets/audio/music): one track at a time on the main channel with
/// crossfades (menu, intro, the random ambience playlist), plus a tension layer over it (the stalker loop and the
/// attack sting) that ducks the main channel. Made by Main and handed to the screens (no global instance).
/// Missing files are skipped silently.
/// </summary>
public partial class MusicDirector : Node
{
    public const string Folder = "res://assets/audio/music/";
    public const string Menu = "main_menu", Intro = "intro_sounds", Editor = "ambience_5", Stalker = "stalker", Sting = "attack_sting";
    /// <summary>The in-game ambiences: the first one of a run is always one of these.</summary>
    public static readonly string[] FirstAmbiences = { "ambience_1", "ambience_2", "ambience_3", "ambience_4" };
    /// <summary>After the first: these too (never twice in a row).</summary>
    public static readonly string[] LaterAmbiences = { "ambience_1", "ambience_2", "ambience_3", "ambience_4", Menu, Editor };

    /// <summary>Main channel level while something stalks the robot / while the attack sting plays [dB].</summary>
    [Export] public float DuckStalkDb = -10, DuckStingDb = -20;

    private readonly RandomNumberGenerator _rng = new();
    private AudioStreamPlayer _a = null!, _b = null!, _stalker = null!, _sting = null!;
    private AudioStreamPlayer _current = null!;
    private string? _track;
    private bool _playlist, _stalked;
    private float _duck;
    private Tween? _duckTween, _stalkTween, _stingTween;

    public string? Track => _track;
    public bool StingPlaying => _sting.Playing;

    public override void _Ready()
    {
        _rng.Randomize();
        _a = Player("Music");
        _b = Player("Music");
        _current = _a;
        _stalker = Player("Music");
        _sting = Player("Music");
        _a.Finished += () => OnFinished(_a);
        _b.Finished += () => OnFinished(_b);
    }

    private AudioStreamPlayer Player(string bus)
    {
        var p = new AudioStreamPlayer { Bus = bus, VolumeDb = -80 };
        AddChild(p);
        return p;
    }

    private static AudioStream? Load(string name, bool loop)
    {
        string path = Folder + name + ".mp3";
        if (!ResourceLoader.Exists(path)) { GD.Print($"music '{name}' has no file ({path})"); return null; }
        var s = GD.Load<AudioStream>(path);
        if (s is AudioStreamMP3 mp3) mp3.Loop = loop;
        return s;
    }

    /// <summary>Crossfades the main channel to <paramref name="name"/> (no change if it already plays).</summary>
    public void Play(string name, bool loop = true, double fade = 2.0)
    {
        _playlist = false;
        Switch(name, loop, fade);
    }

    /// <summary>The in-game ambience: random tracks one after another, the first from <see cref="FirstAmbiences"/>.</summary>
    public void StartAmbience(double fade = 3.0)
    {
        _playlist = true;
        Switch(Pick(FirstAmbiences), loop: false, fade);
    }

    private string Pick(string[] pool)
    {
        var options = new List<string>();
        foreach (string s in pool) if (s != _track) options.Add(s);
        return options[_rng.RandiRange(0, options.Count - 1)];
    }

    private void Switch(string name, bool loop, double fade)
    {
        if (name == _track && _current.Playing) return;
        if (Load(name, loop) is not { } stream) { _track = name; return; }
        AudioStreamPlayer old = _current, next = _current == _a ? _b : _a;
        next.Stream = stream;
        next.VolumeDb = -60;
        next.Play();
        Fade(next, _duck, fade);
        if (old.Playing) Fade(old, -60, fade).TweenCallback(Callable.From(old.Stop));
        _current = next;
        _track = name;
    }

    private void OnFinished(AudioStreamPlayer p)
    {
        if (p != _current || !_playlist) return;
        Switch(Pick(LaterAmbiences), loop: false, 2.0);
    }

    /// <summary>Fades the main channel out (and the tension layer).</summary>
    public void FadeOut(double fade = 1.5)
    {
        _playlist = false;
        if (_current.Playing) Fade(_current, -60, fade).TweenCallback(Callable.From(_current.Stop));
        _track = null;
        SetStalked(false);
        StopSting(fade);
    }

    /// <summary>Something is stalking the robot: the stalker loop fades in over the ambience (out when it stops).</summary>
    public void SetStalked(bool on)
    {
        if (on == _stalked) return;
        _stalked = on;
        if (on && !_stalker.Playing && Load(Stalker, loop: true) is { } s)
        {
            _stalker.Stream = s;
            _stalker.VolumeDb = -60;
            _stalker.Play();
        }
        _stalkTween?.Kill();
        _stalkTween = Fade(_stalker, on && !_sting.Playing ? 0 : -60, on ? 4 : 3);
        if (!on) _stalkTween.TweenCallback(Callable.From(_stalker.Stop));
        Duck();
    }

    /// <summary>Starts the attack sting <paramref name="offset"/> s into the track (its hit is
    /// <see cref="Sim.Creatures.Thing.StrikeLead"/> s in, so a late start skips ahead to stay in time).</summary>
    public void StartSting(double offset)
    {
        if (_sting.Playing || Load(Sting, loop: false) is not { } s) return;
        _stingTween?.Kill();
        _sting.Stream = s;
        _sting.VolumeDb = 0;
        _sting.Play((float)System.Math.Max(0, offset));
        _stalkTween?.Kill();
        _stalkTween = Fade(_stalker, -60, 1.0);
        Duck();
    }

    /// <summary>The attack was called off (strobe, lost sight): the sting fades away.</summary>
    public void StopSting(double fade = 1.5)
    {
        if (!_sting.Playing) return;
        _stingTween?.Kill();
        _stingTween = Fade(_sting, -60, fade);
        _stingTween.TweenCallback(Callable.From(() => { _sting.Stop(); Duck(); if (_stalked) SetStalkVolume(); }));
    }

    private void SetStalkVolume()
    {
        _stalkTween?.Kill();
        _stalkTween = Fade(_stalker, 0, 2);
    }

    /// <summary>Pauses the tension layer with the game (the ambience goes on).</summary>
    public void SetPaused(bool paused)
    {
        _stalker.StreamPaused = paused;
        _sting.StreamPaused = paused;
    }

    private void Duck()
    {
        _duck = _sting.Playing ? DuckStingDb : _stalked ? DuckStalkDb : 0;
        _duckTween?.Kill();
        if (_current.Playing) _duckTween = Fade(_current, _duck, 2.0);
    }

    private Tween Fade(AudioStreamPlayer p, float db, double seconds)
    {
        Tween t = CreateTween();
        t.TweenProperty(p, "volume_db", db, seconds);
        return t;
    }
}

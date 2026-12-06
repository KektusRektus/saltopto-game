using System.Collections.Generic;
using Godot;

namespace Saltopto.Game.Audio;

/// <summary>
/// Plays named sound cues. A cue <c>hop_land</c> is the file <c>hop_land.wav</c> (or .ogg / .mp3) in one of the
/// folders under <c>res://assets/audio/</c> (robot, terminal, world, ui); numbered variants <c>hop_land_01.wav</c>,
/// <c>hop_land_02.wav</c>... are picked at random. A cue whose file does not exist yet is silently skipped (printed
/// once), so the game can call cues before the sounds are made. Which bus a cue goes to (volume groups: Music, Ambience, Sfx, Ui) is in <see cref="Cues"/>.
/// One bank is made by Main and handed to the scenes that need it (no global instance).
/// See docs/AUDIO.md for the cue list and how to add a sound.
/// </summary>
public partial class SoundBank : Node
{
    /// <summary>Every cue the game calls, with its bus and a short note for whoever makes the sound.</summary>
    public static readonly (string Cue, string Bus, string Note)[] Cues =
    {
        ("ui_move", "Ui", "menu: an option changes (short relay click)"),
        ("ui_confirm", "Ui", "menu: deploy pressed (heavier switch)"),
        ("rain_loop", "Ambience", "intro: steady rain outside the APC (seamless loop)"),
        ("wind_loop", "Ambience", "intro: low wind over the field (seamless loop)"),
        ("engine_idle_loop", "Ambience", "intro: the APC's diesel idling (seamless loop)"),
        ("hatch_open", "Sfx", "intro: the roof hatch is pushed open"),
        ("hatch_close", "Sfx", "intro: the hatch slams shut, rain goes muffled"),
        ("hop_land", "Sfx", "intro: the robot lands a hop (3D, at the robot)"),
        ("door_creak", "Sfx", "intro: the wrecked bunker door moves as the robot passes"),
        ("screen_on", "Sfx", "intro: the operator's screen hums up"),
    };

    private static readonly string[] Extensions = { ".wav", ".ogg", ".mp3" };
    private static readonly string[] Folders = { "robot/", "terminal/", "world/", "ui/", "" };
    private readonly Dictionary<string, List<AudioStream>> _streams = new();
    private readonly RandomNumberGenerator _pick = new() { Seed = 1 };
    private readonly Dictionary<string, Node> _loops = new();

    /// <summary>The audio file of <paramref name="cue"/> (a random variant if there are several), or null if nobody
    /// made it yet.</summary>
    public AudioStream? Stream(string cue)
    {
        if (!_streams.TryGetValue(cue, out List<AudioStream>? found))
        {
            found = new List<AudioStream>();
            if (Find(cue) is { } single) found.Add(single);
            for (int i = 1; i <= 12; i++)
                if (Find($"{cue}_{i:D2}") is { } v) found.Add(v);
            if (found.Count == 0) GD.Print($"sound cue '{cue}' has no file yet (res://assets/audio/<folder>/{cue}.wav)");
            _streams[cue] = found;
        }
        return found.Count == 0 ? null : found[_pick.RandiRange(0, found.Count - 1)];
    }

    private static AudioStream? Find(string name)
    {
        foreach (string folder in Folders)
            foreach (string ext in Extensions)
            {
                string path = "res://assets/audio/" + folder + name + ext;
                if (ResourceLoader.Exists(path)) return GD.Load<AudioStream>(path);
            }
        return null;
    }

    public static string BusOf(string cue)
    {
        foreach (var c in Cues) if (c.Cue == cue) return c.Bus;
        return "Sfx";
    }

    /// <summary>Plays a cue once: flat (UI, inside the head) or at a point in a 3D scene under <paramref name="parent"/>.</summary>
    public void Play(string cue, float volumeDb = 0, Node3D? parent = null, Vector3? at = null)
    {
        if (Stream(cue) is not { } s) return;
        if (parent is not null)
        {
            var p3 = new AudioStreamPlayer3D { Stream = s, Bus = BusOf(cue), VolumeDb = volumeDb, Position = at ?? Vector3.Zero };
            parent.AddChild(p3);
            p3.Finished += p3.QueueFree;
            p3.Play();
            return;
        }
        var p = new AudioStreamPlayer { Stream = s, Bus = BusOf(cue), VolumeDb = volumeDb };
        AddChild(p);
        p.Finished += p.QueueFree;
        p.Play();
    }

    /// <summary>Starts a looping cue (ambience) unless it already runs. Make the file loop on import (Loop on in
    /// the Import dock).</summary>
    public void StartLoop(string cue, float volumeDb = 0)
    {
        if (_loops.ContainsKey(cue) || Stream(cue) is not { } s) return;
        var p = new AudioStreamPlayer { Stream = s, Bus = BusOf(cue), VolumeDb = volumeDb };
        AddChild(p);
        p.Play();
        _loops[cue] = p;
    }

    /// <summary>Changes a running loop's volume over <paramref name="seconds"/> (e.g. rain muffled when the hatch shuts).</summary>
    public void FadeLoop(string cue, float volumeDb, double seconds)
    {
        if (_loops.TryGetValue(cue, out Node? n) && n is AudioStreamPlayer p)
            CreateTween().TweenProperty(p, "volume_db", volumeDb, seconds);
    }

    public void StopLoop(string cue)
    {
        if (!_loops.Remove(cue, out Node? n)) return;
        n.QueueFree();
    }

    public void StopAllLoops()
    {
        foreach (Node n in _loops.Values) n.QueueFree();
        _loops.Clear();
    }
}

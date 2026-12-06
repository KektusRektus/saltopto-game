using Godot;
using Saltopto.Game.Audio;

namespace Saltopto.Game.Intro;

/// <summary>
/// The opening cutscene (scenes/Intro.tscn): the operator looks out of the APC's hatch, the robot hops into the
/// wrecked bunker door, the operator drops back inside and the screen fills the view, which becomes the terminal.
/// Everything that moves is keyed in the AnimationPlayer's "intro" animation, so it can be retimed in the editor;
/// sounds are method-track keys that call <see cref="Cue"/>. Any key skips. See docs/TWEAKING.md.
/// </summary>
public partial class IntroCutscene : Node3D
{
    /// <summary>Volume of the outside ambience while the hatch is open / shut [dB].</summary>
    [Export] public float OutsideDb = -6, MuffledDb = -22;

    /// <summary>Made by Main; null when the scene is run on its own (F6 in the editor): then it is silent.</summary>
    public SoundBank? Sounds { get; set; }
    /// <summary>The cutscene ended or was skipped.</summary>
    public event System.Action? Finished;

    private bool _done;

    public override void _Ready()
    {
        if (Engine.IsEditorHint()) return;
        var player = GetNode<AnimationPlayer>("AnimationPlayer");
        player.AnimationFinished += _ => End();
        if (GetNodeOrNull<IntroHopper>("Robot") is { } robot)
            robot.Landed += at => Sounds?.Play("hop_land", 0, this, at);
        Sounds?.StartLoop("engine_idle_loop", -14);
        Sounds?.StartLoop("rain_loop", MuffledDb);
        Sounds?.StartLoop("wind_loop", MuffledDb);
        player.Play("intro");
    }

    /// <summary>Called from the animation's method track: plays a sound cue (see SoundBank.Cues).</summary>
    public void Cue(string cue) => Sounds?.Play(cue);

    /// <summary>Called from the method track when the hatch opens / closes: the rain gets loud / muffled.</summary>
    public void Outside(bool open)
    {
        Sounds?.FadeLoop("rain_loop", open ? OutsideDb : MuffledDb, 0.6);
        Sounds?.FadeLoop("wind_loop", open ? OutsideDb - 4 : MuffledDb, 0.6);
    }

    public override void _UnhandledInput(InputEvent e)
    {
        if (e is InputEventKey { Pressed: true, Echo: false } or InputEventMouseButton { Pressed: true }) End();
    }

    private void End()
    {
        if (_done) return;
        _done = true;
        Sounds?.StopAllLoops();
        Finished?.Invoke();
    }
}

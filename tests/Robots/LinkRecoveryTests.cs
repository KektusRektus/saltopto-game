using System.Linq;
using Saltopto.Sim;
using Saltopto.Sim.Firmware;
using Saltopto.Sim.Levels;
using Saltopto.Sim.Numerics;
using Saltopto.Sim.Radio;
using Saltopto.Sim.Robots;
using Saltopto.Tests.Localization;
using Xunit;

namespace Saltopto.Tests.Robots;

/// <summary>With the radio quiet the robot hops back along its breadcrumbs until it hears the base again.</summary>
public class LinkRecoveryTests
{
    [Fact]
    public void Out_of_range_it_retraces_its_steps_until_the_link_is_back()
    {
        BunkerLevel level = BunkerGenerator.Generate(7);
        var world = new World(level.Terrain);
        Hopper h = world.AddHopper(new HopperParams { AssistFacesTarget = true, RetraceOnLinkLoss = true }, new Rng(4242), level.Spawn,
            tofRng: new Rng(5150));
        RadioLink link = world.FitRadio(h, new LinkParams { TxPower = -42 }, new Rng(777), level.Base);
        link.Ideal = true; // walk out with a perfect radio, then switch to the real (weak) one
        world.Run(1);
        var legs = LoopClosureBenchmarkTests.Trip(level, 10, 1.2, spins: false).OfType<ScenarioStep.GoTo>().ToList();
        foreach (var g in legs.Take(legs.Count / 2 + 1))
        {
            h.Assist.GoTo(level.Spawn + new Vec2(g.Dx, g.Dy), world.Time);
            double t0 = world.Time;
            while (h.Assist.State == GoToState.Going && world.Time - t0 < 25) world.Run(0.05);
        }
        world.Run(1);
        Assert.False(h.Fallen);
        Assert.True(h.Recovery!.Crumbs > 10, $"{h.Recovery.Crumbs} crumbs");
        Vec2 far = new(h.Position.X, h.Position.Y);
        link.Ideal = false;
        world.Run(1);
        Assert.True(link.Rssi < -92, $"rssi {link.Rssi:F0}: still in range out there");
        // walks back in legs: never more than LegLength (plus the crumb it was heading for) without stopping to listen
        double leg = 0, longest = 0;
        int listens = 0;
        RecoveryState was = h.Recovery.State;
        Vec2 last = new(h.Position.X, h.Position.Y);
        for (int i = 0; i < 1600 && (h.Recovery.State != RecoveryState.Tracking || h.Recovery.Retraces == 0); i++)
        {
            world.Run(0.05);
            Vec2 now = new(h.Position.X, h.Position.Y);
            if (h.Recovery.State == RecoveryState.Retracing) leg += (now - last).Length;
            if (h.Recovery.State == RecoveryState.Listening && was != RecoveryState.Listening) { listens++; longest = System.Math.Max(longest, leg); leg = 0; }
            was = h.Recovery.State;
            last = now;
        }
        longest = System.Math.Max(longest, leg);
        Assert.True(longest < LinkRecovery.LegLength + 1.0, $"walked {longest:F1} m back without listening");
        Assert.Equal(1, h.Recovery.Retraces);
        Assert.Equal(RecoveryState.Tracking, h.Recovery.State);
        world.Run(1);
        Assert.True(world.Time - link.LastAckTime < 0.5, $"link not steady: rssi {link.Rssi:F0} per {link.PacketErrorRate:F2} ack {world.Time - link.LastAckTime:F2} s ago queue {link.Queued} jam {link.JamUntil}");
        Assert.Equal(1, h.Recovery.Retraces);
        Assert.True((new Vec2(h.Position.X, h.Position.Y) - far).Length > 0.5, "did not move back");
        Assert.False(h.Fallen);
    }
}

using System;
using System.Collections.Generic;
using Saltopto.Base.Mapping;
using Saltopto.Sim.Numerics;
using Xunit;

namespace Saltopto.Tests.Localization;

public class PoseGraphTests
{
    private static readonly PoseSigma Odo = new(0.02, 0.02, 0.01);
    private static readonly PoseSigma Fix = new(0.001, 0.001, 0.0005);

    /// <summary>A square loop of 4 m sides walked twice, poses every 0.5 m.</summary>
    private static List<Pose4> Square()
    {
        var truth = new List<Pose4>();
        var p = new Pose4(new Vec3(1, 2, 0.1), 0.3);
        for (int k = 0; k < 64; k++)
        {
            truth.Add(p);
            p = Pose4.Compose(p, new Pose4(new Vec3(0.5, 0, 0.01 * Math.Sin(k)), k % 8 == 7 ? Math.PI / 2 : 0));
        }
        return truth;
    }

    [Fact]
    public void Between_and_Compose_are_inverse()
    {
        var a = new Pose4(new Vec3(1, -2, 0.3), 2.9);
        var b = new Pose4(new Vec3(-0.5, 4, 0.1), -2.8);
        Pose4 c = Pose4.Compose(a, Pose4.Between(a, b));
        Assert.Equal(0, (c.P - b.P).Length, 12);
        Assert.Equal(0, Pose4.Wrap(c.Yaw - b.Yaw), 12);
    }

    [Fact]
    public void Exact_measurements_bring_scrambled_poses_back_to_the_truth()
    {
        List<Pose4> truth = Square();
        var g = new PoseGraph();
        var rng = new Rng(5);
        foreach (Pose4 t in truth)
            g.AddNode(new Pose4(t.P + new Vec3(rng.NextGaussian() * 0.2, rng.NextGaussian() * 0.2, rng.NextGaussian() * 0.05), t.Yaw + rng.NextGaussian() * 0.1));
        for (int i = 1; i < truth.Count; i++) g.AddRelative(i - 1, i, Pose4.Between(truth[i - 1], truth[i]), Odo);
        g.AddRelative(0, 32, Pose4.Between(truth[0], truth[32]), Odo); // the second lap closes on the first
        g.AddPrior(0, truth[0], Fix);
        g.Optimize(10);
        Assert.True(g.Cost() < 1e-8, $"cost {g.Cost()}");
        for (int i = 0; i < truth.Count; i++)
        {
            Assert.True((g[i].P - truth[i].P).Length < 1e-4, $"node {i}: {(g[i].P - truth[i].P).Length}");
            Assert.True(Math.Abs(Pose4.Wrap(g[i].Yaw - truth[i].Yaw)) < 1e-5);
        }
    }

    [Fact]
    public void An_anchor_at_the_end_pulls_the_drifted_path_back_and_spreads_the_error()
    {
        // odometry along a straight 5 m line with a sideways drift of 2 cm per step; the end is anchored to the truth
        var g = new PoseGraph();
        for (int i = 0; i <= 10; i++) g.AddNode(new Pose4(new Vec3(0.5 * i, 0.02 * i, 0), 0));
        for (int i = 1; i <= 10; i++) g.AddRelative(i - 1, i, new Pose4(new Vec3(0.5, 0.02, 0), 0), Odo);
        g.AddPrior(0, new Pose4(Vec3.Zero, 0), Fix);
        g.AddPrior(10, new Pose4(new Vec3(5, 0, 0), 0), Fix);
        g.Optimize(10);
        Assert.InRange(g[10].P.Y, -0.002, 0.002);
        // the middle moved part of the way, and the error now grows and shrinks smoothly instead of piling up at the end
        Assert.InRange(g[5].P.Y, -0.06, 0.06);
        Assert.True(Math.Abs(g[5].P.Y) < 0.1 - 0.04);
        for (int i = 0; i <= 10; i++) Assert.InRange(g[i].P.X, 0.5 * i - 0.03, 0.5 * i + 0.03);
    }

    [Fact]
    public void Optimizing_twice_from_the_same_graph_gives_identical_poses()
    {
        PoseGraph Build()
        {
            var g = new PoseGraph();
            List<Pose4> truth = Square();
            var rng = new Rng(9);
            foreach (Pose4 t in truth) g.AddNode(new Pose4(t.P + new Vec3(rng.NextGaussian() * 0.1, 0, 0), t.Yaw));
            for (int i = 1; i < truth.Count; i++) g.AddRelative(i - 1, i, Pose4.Between(truth[i - 1], truth[i]), Odo);
            g.AddPrior(0, truth[0], Fix);
            g.AddPrior(40, Pose4.Compose(truth[40], new Pose4(new Vec3(0.05, 0, 0), 0.01)), Fix);
            g.Optimize();
            return g;
        }
        PoseGraph a = Build(), b = Build();
        for (int i = 0; i < a.Count; i++) Assert.Equal(a[i], b[i]);
    }
}

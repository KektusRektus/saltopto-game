using System;
using Saltopto.Sim.Numerics;
using Saltopto.Sim.Robots.Walkers;
using Xunit;

namespace Saltopto.Tests.Walkers;

/// <summary>The convex MPC of the walker's body: the forces it plans for simple situations.</summary>
public class BodyMpcTests
{
    private const double M = 1.5;
    private static readonly Vec3 I = new(0.004, 0.012, 0.014);

    private static MpcContact[] Feet(double mu = 0.6, double fmax = 25, int horizon = 10)
    {
        var c = new MpcContact[4];
        for (int i = 0; i < 4; i++)
        {
            var f = new double[horizon];
            Array.Fill(f, fmax);
            c[i] = new MpcContact { Foot = new Vec3(i < 2 ? 0.12 : -0.12, i % 2 == 0 ? 0.11 : -0.11, 0), Normal = Vec3.UnitZ, Mu = mu, FMax = f };
        }
        return c;
    }

    [Fact]
    public void Standing_still_the_four_feet_carry_the_weight_evenly()
    {
        var mpc = new BodyMpc();
        var f = new Vec3[4];
        Vec3 p = new(0, 0, 0.2);
        Assert.True(mpc.Solve(M, I, Mat3.Identity, p, Vec3.Zero, Vec3.Zero, p, Vec3.Zero, Vec3.Zero, Vec3.Zero, Feet(), f));
        Vec3 sum = f[0] + f[1] + f[2] + f[3];
        Assert.Equal(M * 9.81, sum.Z, 1);
        Assert.True(Math.Abs(sum.X) + Math.Abs(sum.Y) < 0.1);
        foreach (Vec3 fi in f) Assert.Equal(M * 9.81 / 4, fi.Z, 0);
    }

    [Fact]
    public void Sagging_below_its_height_it_pushes_up_harder()
    {
        var mpc = new BodyMpc();
        var f = new Vec3[4];
        Assert.True(mpc.Solve(M, I, Mat3.Identity, new Vec3(0, 0, 0.17), Vec3.Zero, Vec3.Zero, new Vec3(0, 0, 0.2), Vec3.Zero, Vec3.Zero, Vec3.Zero, Feet(), f));
        Assert.True((f[0] + f[1] + f[2] + f[3]).Z > M * 9.81 * 1.2);
    }

    [Fact]
    public void Its_feet_stay_inside_their_friction_pyramids()
    {
        var mpc = new BodyMpc();
        var f = new Vec3[4];
        // far from where it should be sideways, on slippery feet
        Assert.True(mpc.Solve(M, I, Mat3.Identity, new Vec3(0, 0, 0.2), Vec3.Zero, Vec3.Zero, new Vec3(0, 0.3, 0.2), Vec3.Zero, Vec3.Zero, Vec3.Zero, Feet(mu: 0.3), f));
        double side = 0;
        foreach (Vec3 fi in f)
        {
            Assert.True(Math.Abs(fi.X) <= 0.3 * fi.Z + 0.05 && Math.Abs(fi.Y) <= 0.3 * fi.Z + 0.05, $"{fi}");
            side += fi.Y;
        }
        Assert.True(side > 1, $"it did not push toward the reference: {side:F3} N, {mpc.Iterations} iterations, f0 {f[0]}");
    }

    [Fact]
    public void A_foot_that_is_lifting_now_gets_no_force_and_the_others_balance()
    {
        var mpc = new BodyMpc();
        var f = new Vec3[4];
        MpcContact[] c = Feet();
        Array.Fill(c[3].FMax, 0.0);
        Vec3 p = new(0, 0, 0.2);
        Assert.True(mpc.Solve(M, I, Mat3.Identity, p, Vec3.Zero, Vec3.Zero, p, Vec3.Zero, Vec3.Zero, Vec3.Zero, c, f));
        Assert.Equal(Vec3.Zero, f[3]);
        // three feet: the one opposite the lifted foot (0) carries more than its quarter... no: with the centre of
        // mass on the line between 0 and 3, foot 0 carries half and 1, 2 a quarter each
        Vec3 sum = f[0] + f[1] + f[2];
        Assert.Equal(M * 9.81, sum.Z, 0);
        Vec3 torque = Vec3.Zero;
        for (int i = 0; i < 3; i++) torque += Vec3.Cross(c[i].Foot - p, f[i]);
        Assert.True(torque.Length < 0.05, $"net torque {torque}");
    }
}

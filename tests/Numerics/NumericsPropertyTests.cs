using System;
using Saltopto.Sim.Numerics;
using Xunit;

namespace Saltopto.Tests.Numerics;

public class NumericsPropertyTests
{
    private const double Eps = 1e-12;

    private static void Near(Vec3 expected, Vec3 actual, double tol = Eps)
    {
        Assert.InRange(actual.X, expected.X - tol, expected.X + tol);
        Assert.InRange(actual.Y, expected.Y - tol, expected.Y + tol);
        Assert.InRange(actual.Z, expected.Z - tol, expected.Z + tol);
    }

    [Fact]
    public void Normalizing_zero_or_NaN_divides_by_one_like_the_reference()
    {
        Assert.Equal(Vec3.Zero, Vec3.Zero.Normalized());
        Quat zero = new(0, 0, 0, 0);
        Assert.Equal(zero, zero.Normalized());
    }

    [Fact]
    public void Cross_product_follows_right_hand_rule()
    {
        Assert.Equal(Vec3.UnitZ, Vec3.Cross(Vec3.UnitX, Vec3.UnitY));
        Assert.Equal(Vec3.UnitX, Vec3.Cross(Vec3.UnitY, Vec3.UnitZ));
    }

    [Fact]
    public void Quarter_turn_about_z_maps_forward_to_left()
    {
        Quat q = Quat.FromAxisAngle(Vec3.UnitZ, Math.PI / 2);
        Near(Vec3.UnitY, Mat3.FromQuat(q) * Vec3.UnitX);
        Assert.InRange(q.Yaw, Math.PI / 2 - Eps, Math.PI / 2 + Eps);
    }

    [Fact]
    public void Rotation_matrices_are_orthonormal_and_transpose_inverts()
    {
        var rng = new Rng(3);
        for (int i = 0; i < 1000; i++)
        {
            var q = new Quat(rng.NextDouble() - 0.5, rng.NextDouble() - 0.5, rng.NextDouble() - 0.5, rng.NextDouble() - 0.5).Normalized();
            var v = new Vec3(rng.NextDouble() * 4 - 2, rng.NextDouble() * 4 - 2, rng.NextDouble() * 4 - 2);
            Mat3 m = Mat3.FromQuat(q);
            Near(v, m.TransposeMultiply(m * v));
            Assert.InRange((m * v).Length - v.Length, -Eps, Eps);
        }
    }

    [Fact]
    public void YawPitchRoll_matrix_agrees_with_quaternion_euler_angles()
    {
        var rng = new Rng(11);
        for (int i = 0; i < 1000; i++)
        {
            var q = new Quat(rng.NextDouble() - 0.5, rng.NextDouble() - 0.5, rng.NextDouble() - 0.5, rng.NextDouble() - 0.5).Normalized();
            var (roll, pitch, yaw) = q.ToEuler();
            if (Math.Abs(pitch) > 1.5) continue; // gimbal lock: angles are ill-conditioned
            Mat3 a = Mat3.FromQuat(q), b = Mat3.FromYawPitchRoll(yaw, pitch, roll);
            for (int k = 0; k < 9; k++) Assert.InRange(a[k] - b[k], -1e-9, 1e-9);
        }
    }

    [Fact]
    public void Integrating_constant_rate_matches_closed_form_and_keeps_unit_norm()
    {
        // Body spins at 2 rad/s about its own x axis for 1 s in 20 kHz steps (the physics tick).
        const double dt = 50e-6;
        var omega = new Vec3(2, 0, 0);
        Quat q = Quat.Identity;
        for (int i = 0; i < 20_000; i++) q = q.Integrate(omega, dt);

        Quat exact = Quat.FromAxisAngle(Vec3.UnitX, 2.0);
        Assert.InRange(Math.Abs(q.W * exact.W + q.X * exact.X + q.Y * exact.Y + q.Z * exact.Z), 1 - 1e-9, 1 + 1e-9);
        double norm = MathUtil.Hypot(q.W, q.X, q.Y, q.Z);
        Assert.InRange(norm, 1 - 1e-12, 1 + 1e-12);
    }

    [Fact]
    public void Tiny_rotation_step_returns_the_same_quaternion()
    {
        Quat q = Quat.FromAxisAngle(new Vec3(1, 2, 3), 0.7);
        Assert.Equal(q, q.Integrate(new Vec3(1e-9, 0, 0), 1e-6)); // |w| dt < 1e-12
    }

    [Fact]
    public void Clamp_lets_NaN_through_like_the_reference()
    {
        Assert.Equal(1.0, MathUtil.Clamp(5, 0, 1));
        Assert.Equal(0.0, MathUtil.Clamp(-5, 0, 1));
        Assert.True(double.IsNaN(MathUtil.Clamp(double.NaN, 0, 1)));
    }

    [Fact]
    public void Hypot_special_values()
    {
        Assert.Equal(double.PositiveInfinity, MathUtil.Hypot(double.NaN, double.NegativeInfinity, 0));
        Assert.True(double.IsNaN(MathUtil.Hypot(double.NaN, 1, 2)));
        Assert.Equal(0.0, MathUtil.Hypot(0, -0.0, 0));
        Assert.Equal(5.0, MathUtil.Hypot(3, 4));
    }
}

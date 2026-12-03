using System;
using Saltopto.Sim.Numerics;
using Saltopto.Tests.Golden;
using Xunit;

namespace Saltopto.Tests.Numerics;

public class RngTests
{
    [Fact]
    public void Matches_reference_mulberry32_bit_for_bit()
    {
        using var doc = GoldenData.Load("rng_mulberry32_12345");
        double[] expected = doc.RootElement.Doubles();
        Assert.Equal(1000, expected.Length);

        var rng = new Rng(12345);
        for (int i = 0; i < expected.Length; i++)
        {
            double actual = rng.NextDouble();
            Assert.True(BitConverter.DoubleToInt64Bits(expected[i]) == BitConverter.DoubleToInt64Bits(actual),
                $"draw {i}: expected {expected[i]:R}, got {actual:R}");
        }
    }

    [Fact]
    public void Same_seed_gives_same_stream_and_different_seeds_differ()
    {
        Rng a = new(7), b = new(7), c = new(8);
        for (int i = 0; i < 100; i++)
        {
            double x = a.NextDouble();
            Assert.Equal(x, b.NextDouble());
            Assert.NotEqual(x, c.NextDouble());
        }
    }

    [Theory]
    [InlineData(0)]
    [InlineData(-1)]
    [InlineData(int.MaxValue)]
    [InlineData(int.MinValue)]
    public void Output_is_in_unit_interval_for_extreme_seeds(int seed)
    {
        var rng = new Rng(seed);
        for (int i = 0; i < 10_000; i++)
        {
            double x = rng.NextDouble();
            Assert.InRange(x, 0.0, 1.0);
            Assert.True(x < 1.0);
        }
    }

    [Fact]
    public void Gaussian_has_zero_mean_and_unit_variance()
    {
        var rng = new Rng(99);
        const int n = 200_000;
        double sum = 0, sumSq = 0;
        for (int i = 0; i < n; i++)
        {
            double g = rng.NextGaussian();
            Assert.True(double.IsFinite(g));
            sum += g;
            sumSq += g * g;
        }
        double mean = sum / n, variance = sumSq / n - mean * mean;
        Assert.InRange(mean, -0.01, 0.01);     // standard error ~0.0022
        Assert.InRange(variance, 0.98, 1.02);  // standard error ~0.0032
    }

    [Fact]
    public void Gaussian_consumes_two_draws_like_the_reference()
    {
        // gauss(rng) in core.js draws u then v; with no zero draws that is exactly two values.
        Rng a = new(5), b = new(5);
        a.NextGaussian();
        b.NextDouble();
        b.NextDouble();
        Assert.Equal(b.NextDouble(), a.NextDouble());
    }
}

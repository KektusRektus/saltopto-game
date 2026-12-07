using System;
using Saltopto.Sim.Numerics;
using Xunit;

namespace Saltopto.Tests.Numerics;

/// <summary>The dense QP solver against problems with known answers and against brute force (every combination of
/// active constraints of a small problem, solved exactly).</summary>
public class QpSolverTests
{
    [Fact]
    public void Unconstrained_it_finds_the_minimum_of_the_quadratic()
    {
        double[] p = { 4, 1, 1, 3 }, q = { -1, -2 }, x = new double[2];
        Assert.Equal(QpStatus.Solved, new QpSolver().Solve(p, q, Array.Empty<double>(), Array.Empty<double>(), Array.Empty<double>(), x));
        // P x = -q: x = (1/11, 7/11)
        Assert.Equal(1.0 / 11, x[0], 4);
        Assert.Equal(7.0 / 11, x[1], 4);
    }

    [Fact]
    public void A_box_clips_the_answer_and_an_equality_holds()
    {
        // min (x0 - 2)² + (x1 + 1)², 0 ≤ x0 ≤ 1, x1 = 0.5
        double[] p = { 2, 0, 0, 2 }, q = { -4, 2 }, a = { 1, 0, 0, 1 }, l = { 0, 0.5 }, u = { 1, 0.5 }, x = new double[2];
        Assert.Equal(QpStatus.Solved, new QpSolver().Solve(p, q, a, l, u, x));
        Assert.Equal(1, x[0], 4);
        Assert.Equal(0.5, x[1], 4);
    }

    [Fact]
    public void It_matches_brute_force_on_random_problems()
    {
        var rng = new Rng(7);
        var solver = new QpSolver();
        for (int trial = 0; trial < 60; trial++)
        {
            int n = 2 + trial % 3, m = 1 + trial % 4;
            // P = MᵀM + 0.1 I (positive definite), widely scaled
            var mm = new double[n * n];
            for (int i = 0; i < mm.Length; i++) mm[i] = rng.NextGaussian() * (1 + 10 * (trial % 2));
            var p = new double[n * n];
            for (int r = 0; r < n; r++)
                for (int c = 0; c < n; c++)
                {
                    double s = r == c ? 0.1 : 0;
                    for (int k = 0; k < n; k++) s += mm[k * n + r] * mm[k * n + c];
                    p[r * n + c] = s;
                }
            var q = new double[n];
            for (int j = 0; j < n; j++) q[j] = rng.NextGaussian() * 5;
            var a = new double[m * n];
            for (int i = 0; i < a.Length; i++) a[i] = rng.NextGaussian();
            // bounds around a point that is surely feasible (x = 0 inside)
            var l = new double[m];
            var u = new double[m];
            for (int i = 0; i < m; i++)
            {
                l[i] = -0.2 - rng.NextDouble();
                u[i] = rng.NextDouble() < 0.3 ? double.PositiveInfinity : 0.2 + rng.NextDouble();
            }
            var x = new double[n];
            QpStatus st = solver.Solve(p, q, a, l, u, x);
            double[] best = BruteForce(p, q, a, l, u, n, m);
            Assert.True(st == QpStatus.Solved, $"trial {trial}: {st} after {solver.Iterations}");
            for (int j = 0; j < n; j++) Assert.True(Math.Abs(x[j] - best[j]) < 1e-3 * (1 + Math.Abs(best[j])), $"trial {trial}: x{j} {x[j]} vs {best[j]}");
        }
    }

    [Fact]
    public void A_warm_start_from_the_answer_converges_at_once()
    {
        double[] p = { 2, 0, 0, 2 }, q = { -4, 2 }, a = { 1, 0, 0, 1 }, l = { 0, -10 }, u = { 1, 10 };
        double[] x = new double[2], y = new double[2];
        var s = new QpSolver();
        s.Solve(p, q, a, l, u, x, y);
        int cold = s.Iterations;
        s.Solve(p, q, a, l, u, x, y);
        Assert.True(s.Iterations <= Math.Max(10, cold / 2), $"warm {s.Iterations} vs cold {cold}");
    }

    /// <summary>The optimum of a small strictly convex QP: every row at its lower bound, upper bound or free; each
    /// equality-constrained problem solved exactly; the feasible one with the lowest cost wins.</summary>
    private static double[] BruteForce(double[] p, double[] q, double[] a, double[] l, double[] u, int n, int m)
    {
        double bestF = double.MaxValue;
        double[] best = new double[n];
        int combos = (int)Math.Pow(3, m);
        for (int c = 0; c < combos; c++)
        {
            var act = new int[m];
            int cc = c, k = 0;
            for (int i = 0; i < m; i++)
            {
                act[i] = cc % 3;
                cc /= 3;
                if (act[i] != 0) k++;
            }
            bool bad = false;
            for (int i = 0; i < m; i++) if (act[i] == 2 && double.IsInfinity(u[i])) bad = true;
            if (bad) continue;
            int s = n + k;
            var h = new double[s, s];
            var b = new double[s];
            for (int r = 0; r < n; r++)
            {
                for (int cl = 0; cl < n; cl++) h[r, cl] = p[r * n + cl];
                b[r] = -q[r];
            }
            int row = n;
            for (int i = 0; i < m; i++)
            {
                if (act[i] == 0) continue;
                for (int j = 0; j < n; j++)
                {
                    h[row, j] = a[i * n + j];
                    h[j, row] = a[i * n + j];
                }
                b[row] = act[i] == 1 ? l[i] : u[i];
                row++;
            }
            double[]? sol = LinearAlgebra.Solve(h, b);
            if (sol is null) continue;
            bool ok = true;
            for (int i = 0; i < m && ok; i++)
            {
                double ax = 0;
                for (int j = 0; j < n; j++) ax += a[i * n + j] * sol[j];
                ok = ax >= l[i] - 1e-9 && ax <= u[i] + 1e-9;
            }
            if (!ok) continue;
            double f = 0;
            for (int r = 0; r < n; r++)
            {
                f += q[r] * sol[r];
                for (int cl = 0; cl < n; cl++) f += 0.5 * sol[r] * p[r * n + cl] * sol[cl];
            }
            if (f < bestF)
            {
                bestF = f;
                Array.Copy(sol, best, n);
            }
        }
        return best;
    }
}

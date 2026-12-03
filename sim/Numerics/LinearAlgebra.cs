using System;

namespace Saltopto.Sim.Numerics;

/// <summary>Small dense linear algebra used by the base station's map (plane fits, scan matching).</summary>
public static class LinearAlgebra
{
    /// <summary>
    /// Eigen decomposition of a symmetric 3x3 matrix (flat, row-major) by cyclic Jacobi rotations (12 sweeps).
    /// Eigenvalues ascending; <c>Vectors[i]</c> belongs to <c>Values[i]</c>. Reference: <c>eig3(A)</c>.
    /// </summary>
    public static (double[] Values, Vec3[] Vectors) Eig3(ReadOnlySpan<double> m)
    {
        Span<double> a = stackalloc double[9];
        m[..9].CopyTo(a);
        Span<double> v = stackalloc double[] { 1, 0, 0, 0, 1, 0, 0, 0, 1 };
        ReadOnlySpan<int> ps = stackalloc int[] { 0, 0, 1 }, qs = stackalloc int[] { 1, 2, 2 };
        for (int sweep = 0; sweep < 12; sweep++)
        {
            for (int r = 0; r < 3; r++)
            {
                int p = ps[r], q = qs[r];
                double apq = a[p * 3 + q];
                if (Math.Abs(apq) < 1e-14) continue;
                double th = (a[q * 3 + q] - a[p * 3 + p]) / (2 * apq);
                double sign = th == 0 || double.IsNaN(th) ? 1 : Math.Sign(th); // Math.sign(th || 1)
                double t = sign / (Math.Abs(th) + Math.Sqrt(th * th + 1)), c = 1 / Math.Sqrt(t * t + 1), sn = t * c;
                for (int k = 0; k < 3; k++) { double akp = a[k * 3 + p], akq = a[k * 3 + q]; a[k * 3 + p] = c * akp - sn * akq; a[k * 3 + q] = sn * akp + c * akq; }
                for (int k = 0; k < 3; k++) { double apk = a[p * 3 + k], aqk = a[q * 3 + k]; a[p * 3 + k] = c * apk - sn * aqk; a[q * 3 + k] = sn * apk + c * aqk; }
                for (int k = 0; k < 3; k++) { double vkp = v[k * 3 + p], vkq = v[k * 3 + q]; v[k * 3 + p] = c * vkp - sn * vkq; v[k * 3 + q] = sn * vkp + c * vkq; }
            }
        }
        // stable ascending sort of the three diagonal entries (V8 sorts short arrays by insertion, stably)
        Span<int> idx = stackalloc int[] { 0, 1, 2 };
        for (int i = 1; i < 3; i++)
            for (int j = i; j > 0 && a[idx[j - 1] * 4] - a[idx[j] * 4] > 0; j--)
                (idx[j - 1], idx[j]) = (idx[j], idx[j - 1]);
        var values = new double[3];
        var vectors = new Vec3[3];
        for (int i = 0; i < 3; i++)
        {
            values[i] = a[idx[i] * 4];
            vectors[i] = new Vec3(v[idx[i]], v[3 + idx[i]], v[6 + idx[i]]);
        }
        return (values, vectors);
    }

    /// <summary>Solves H x = b (n x n) by Gauss-Jordan elimination with partial pivoting; null if singular
    /// (pivot below 1e-12). Reference: <c>solveN(H, b)</c>.</summary>
    public static double[]? Solve(double[,] h, double[] b)
    {
        int n = b.Length;
        var m = new double[n, n + 1];
        for (int i = 0; i < n; i++)
        {
            for (int j = 0; j < n; j++) m[i, j] = h[i, j];
            m[i, n] = b[i];
        }
        for (int c = 0; c < n; c++)
        {
            int piv = c;
            for (int r = c + 1; r < n; r++) if (Math.Abs(m[r, c]) > Math.Abs(m[piv, c])) piv = r;
            if (piv != c)
                for (int k = 0; k <= n; k++) (m[c, k], m[piv, k]) = (m[piv, k], m[c, k]);
            if (Math.Abs(m[c, c]) < 1e-12) return null;
            for (int r = 0; r < n; r++)
            {
                if (r == c) continue;
                double f = m[r, c] / m[c, c];
                for (int k = c; k <= n; k++) m[r, k] -= f * m[c, k];
            }
        }
        var x = new double[n];
        for (int i = 0; i < n; i++) x[i] = m[i, n] / m[i, i];
        return x;
    }
}

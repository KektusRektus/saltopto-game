using System;

namespace Saltopto.Sim.Numerics;

/// <summary>How a <see cref="QpSolver"/> run ended.</summary>
public enum QpStatus { Solved, MaxIterations, Failed }

/// <summary>
/// A small dense convex quadratic program solver: minimise ½ xᵀ P x + qᵀ x subject to l ≤ A x ≤ u, with P symmetric
/// positive semi-definite (n variables, m constraint rows; an equality is a row with l = u, a one-sided bound uses
/// ±infinity). It is the ADMM method of OSQP (Stellato et al. 2020): the variables are split into x and z = A x,
/// each iteration solves one linear system with a matrix that changes only when the step size ρ does, and projects z
/// onto [l, u]. The problem is equilibrated first (modified Ruiz scaling), ρ adapts to the balance of the primal and
/// dual residuals, and a previous solution can be given as a warm start. Deterministic: no randomness, fixed order.
/// Accurate to about 1e-5 relative, which is plenty for control; exact active-set solvers are not needed here.
/// </summary>
public sealed class QpSolver
{
    public int MaxIterations { get; init; } = 400;
    public double EpsAbs { get; init; } = 1e-5;
    public double EpsRel { get; init; } = 1e-5;

    /// <summary>Iterations the last solve took.</summary>
    public int Iterations { get; private set; }

    private const double Sigma = 1e-6, Alpha = 1.6, RhoMin = 1e-6, RhoMax = 1e6, EqScale = 1e3, Inf = 1e20;

    // the scaled problem and the work vectors, kept between solves of the same size
    private int _n, _m;
    private double[] _p = [], _q = [], _a = [], _l = [], _u = [], _d = [], _e = [], _k = [], _rho = [];
    private double[] _x = [], _z = [], _y = [], _xt = [], _zt = [], _rhs = [], _w = [], _w2 = [];
    private double _c = 1;
    // A by rows, nonzeros only (the problems here have a few per row)
    private int[] _rowStart = [], _col = [];
    private double[] _val = [];

    /// <summary>
    /// Solves the problem. <paramref name="p"/> is n×n and <paramref name="a"/> m×n, both row-major; <paramref name="x"/>
    /// (length n) holds the warm start on entry (zeros for none) and the solution on exit; <paramref name="y"/> (length
    /// m, optional) likewise the constraint multipliers (y &gt; 0 where a row presses on its upper bound).
    /// </summary>
    public QpStatus Solve(ReadOnlySpan<double> p, ReadOnlySpan<double> q, ReadOnlySpan<double> a, ReadOnlySpan<double> l,
        ReadOnlySpan<double> u, Span<double> x, Span<double> y = default)
    {
        int n = q.Length, m = l.Length;
        if (p.Length != n * n || a.Length != m * n || u.Length != m || x.Length != n || (y.Length != 0 && y.Length != m))
            throw new ArgumentException("QP dimensions do not match");
        Prepare(n, m);
        p.CopyTo(_p);
        q.CopyTo(_q);
        a.CopyTo(_a);
        for (int i = 0; i < m; i++)
        {
            _l[i] = Math.Max(l[i], -Inf);
            _u[i] = Math.Min(u[i], Inf);
        }
        Scale();
        Compress();
        // warm start, in the scaled variables (x = D x̂, y = E ŷ / c)
        for (int j = 0; j < n; j++) _x[j] = x[j] / _d[j];
        for (int i = 0; i < m; i++) _y[i] = y.Length == m ? y[i] * _c / _e[i] : 0;
        MulA(_x, _z);
        for (int i = 0; i < m; i++) _z[i] = Math.Clamp(_z[i], _l[i], _u[i]);

        double rho = 0.1;
        SetRho(rho);
        if (!Factor()) return QpStatus.Failed;
        QpStatus status = QpStatus.MaxIterations;
        int it;
        for (it = 1; it <= MaxIterations; it++)
        {
            // x̃: (P + σI + Aᵀ diag(ρ) A) x̃ = σ x - q + Aᵀ (ρ z - y)
            for (int i = 0; i < m; i++) _w[i] = _rho[i] * _z[i] - _y[i];
            MulAt(_w, _rhs);
            for (int j = 0; j < n; j++) _rhs[j] += Sigma * _x[j] - _q[j];
            SolveFactored(_rhs, _xt);
            MulA(_xt, _zt);
            for (int j = 0; j < n; j++) _x[j] = Alpha * _xt[j] + (1 - Alpha) * _x[j];
            for (int i = 0; i < m; i++)
            {
                double zr = Alpha * _zt[i] + (1 - Alpha) * _z[i];
                double zn = Math.Clamp(zr + _y[i] / _rho[i], _l[i], _u[i]);
                _y[i] += _rho[i] * (zr - zn);
                _z[i] = zn;
            }
            if (it % 10 != 0 && it != MaxIterations) continue;
            var (rp, rd, np, nd) = Residuals();
            if (rp <= EpsAbs + EpsRel * np && rd <= EpsAbs + EpsRel * nd)
            {
                status = QpStatus.Solved;
                break;
            }
            // ρ follows the ratio of the (relative) residuals; refactor only when it changes a lot
            if (it % 50 == 0)
            {
                double nr = Math.Sqrt((rp / Math.Max(np, 1e-12)) / Math.Max(rd / Math.Max(nd, 1e-12), 1e-12));
                double rhoNew = Math.Clamp(rho * nr, RhoMin, RhoMax);
                if (rhoNew > 5 * rho || rhoNew < 0.2 * rho)
                {
                    rho = rhoNew;
                    SetRho(rho);
                    if (!Factor()) return QpStatus.Failed;
                }
            }
        }
        Iterations = Math.Min(it, MaxIterations);
        for (int j = 0; j < n; j++) x[j] = _d[j] * _x[j];
        if (y.Length == m) for (int i = 0; i < m; i++) y[i] = _e[i] * _y[i] / _c;
        for (int j = 0; j < n; j++) if (!double.IsFinite(x[j])) return QpStatus.Failed;
        return status;
    }

    private void Prepare(int n, int m)
    {
        if (n == _n && m == _m) return;
        _n = n;
        _m = m;
        _p = new double[n * n];
        _k = new double[n * n];
        _a = new double[m * n];
        _q = new double[n];
        _d = new double[n];
        _x = new double[n];
        _xt = new double[n];
        _rhs = new double[n];
        _w2 = new double[n];
        _l = new double[m];
        _u = new double[m];
        _e = new double[m];
        _rho = new double[m];
        _z = new double[m];
        _y = new double[m];
        _zt = new double[m];
        _w = new double[m];
    }

    /// <summary>Modified Ruiz equilibration: scales the variables (D) and rows (E) so the columns of [P Aᵀ; A 0] have
    /// similar norms, and the cost (c) so it is of order one.</summary>
    private void Scale()
    {
        int n = _n, m = _m;
        Array.Fill(_d, 1.0);
        Array.Fill(_e, 1.0);
        _c = 1;
        for (int pass = 0; pass < 10; pass++)
        {
            for (int j = 0; j < n; j++)
            {
                double mx = 0;
                for (int k = 0; k < n; k++) mx = Math.Max(mx, Math.Abs(_p[k * n + j]));
                for (int i = 0; i < m; i++) mx = Math.Max(mx, Math.Abs(_a[i * n + j]));
                _w2[j] = mx < 1e-8 ? 1 : 1 / Math.Sqrt(mx);
            }
            for (int i = 0; i < m; i++)
            {
                double mx = 0;
                for (int j = 0; j < n; j++) mx = Math.Max(mx, Math.Abs(_a[i * n + j]));
                _w[i] = mx < 1e-8 ? 1 : 1 / Math.Sqrt(mx);
            }
            for (int r = 0; r < n; r++)
                for (int k = 0; k < n; k++) _p[r * n + k] *= _w2[r] * _w2[k];
            for (int i = 0; i < m; i++)
                for (int j = 0; j < n; j++) _a[i * n + j] *= _w[i] * _w2[j];
            for (int j = 0; j < n; j++)
            {
                _q[j] *= _w2[j];
                _d[j] *= _w2[j];
            }
            for (int i = 0; i < m; i++) _e[i] *= _w[i];
            // the cost: mean column norm of P and the norm of q
            double pm = 0, qm = 0;
            for (int j = 0; j < n; j++)
            {
                double mx = 0;
                for (int k = 0; k < n; k++) mx = Math.Max(mx, Math.Abs(_p[k * n + j]));
                pm += mx;
                qm = Math.Max(qm, Math.Abs(_q[j]));
            }
            pm /= Math.Max(n, 1);
            double g = 1 / Math.Max(Math.Max(pm, qm), 1e-4);
            g = Math.Min(g, 1e4);
            for (int k = 0; k < n * n; k++) _p[k] *= g;
            for (int j = 0; j < n; j++) _q[j] *= g;
            _c *= g;
        }
        for (int i = 0; i < _m; i++)
        {
            _l[i] = _l[i] <= -Inf ? -Inf : _l[i] * _e[i];
            _u[i] = _u[i] >= Inf ? Inf : _u[i] * _e[i];
        }
    }

    private void SetRho(double rho)
    {
        for (int i = 0; i < _m; i++)
        {
            bool free = _l[i] <= -Inf && _u[i] >= Inf, eq = _u[i] - _l[i] < 1e-9;
            _rho[i] = free ? RhoMin : eq ? EqScale * rho : rho;
        }
    }

    /// <summary>Cholesky factor of P + σI + Aᵀ diag(ρ) A into <see cref="_k"/> (lower triangle).</summary>
    private bool Factor()
    {
        int n = _n, m = _m;
        for (int r = 0; r < n; r++)
            for (int c = 0; c <= r; c++) _k[r * n + c] = _p[r * n + c] + (r == c ? Sigma : 0);
        for (int i = 0; i < m; i++)
            for (int t = _rowStart[i]; t < _rowStart[i + 1]; t++)
                for (int u = _rowStart[i]; u < _rowStart[i + 1]; u++)
                {
                    int r = _col[t], c = _col[u];
                    if (c <= r) _k[r * n + c] += _val[t] * _rho[i] * _val[u];
                }
        for (int j = 0; j < n; j++)
        {
            double s = _k[j * n + j];
            for (int k = 0; k < j; k++) s -= _k[j * n + k] * _k[j * n + k];
            if (!(s > 1e-14)) return false;
            double dj = Math.Sqrt(s);
            _k[j * n + j] = dj;
            for (int r = j + 1; r < n; r++)
            {
                double t = _k[r * n + j];
                for (int k = 0; k < j; k++) t -= _k[r * n + k] * _k[j * n + k];
                _k[r * n + j] = t / dj;
            }
        }
        return true;
    }

    private void SolveFactored(double[] b, double[] x)
    {
        int n = _n;
        for (int r = 0; r < n; r++)
        {
            double s = b[r];
            for (int k = 0; k < r; k++) s -= _k[r * n + k] * x[k];
            x[r] = s / _k[r * n + r];
        }
        for (int r = n - 1; r >= 0; r--)
        {
            double s = x[r];
            for (int k = r + 1; k < n; k++) s -= _k[k * n + r] * x[k];
            x[r] = s / _k[r * n + r];
        }
    }

    /// <summary>A (scaled) by rows, keeping only its nonzeros.</summary>
    private void Compress()
    {
        int n = _n, m = _m, nz = 0;
        for (int k = 0; k < m * n; k++) if (_a[k] != 0) nz++;
        if (_rowStart.Length != m + 1) _rowStart = new int[m + 1];
        if (_col.Length < nz)
        {
            _col = new int[nz];
            _val = new double[nz];
        }
        int t = 0;
        for (int i = 0; i < m; i++)
        {
            _rowStart[i] = t;
            for (int j = 0; j < n; j++)
            {
                double v = _a[i * n + j];
                if (v == 0) continue;
                _col[t] = j;
                _val[t] = v;
                t++;
            }
        }
        _rowStart[m] = t;
    }

    private void MulA(double[] v, double[] o)
    {
        for (int i = 0; i < _m; i++)
        {
            double s = 0;
            for (int t = _rowStart[i]; t < _rowStart[i + 1]; t++) s += _val[t] * v[_col[t]];
            o[i] = s;
        }
    }

    private void MulAt(double[] v, double[] o)
    {
        Array.Clear(o);
        for (int i = 0; i < _m; i++)
        {
            double vi = v[i];
            if (vi == 0) continue;
            for (int t = _rowStart[i]; t < _rowStart[i + 1]; t++) o[_col[t]] += _val[t] * vi;
        }
    }

    /// <summary>Primal and dual residuals (∞-norms, unscaled) and the norms they are compared against.</summary>
    private (double rp, double rd, double np, double nd) Residuals()
    {
        int n = _n, m = _m;
        MulA(_x, _zt);
        double rp = 0, ax = 0, zz = 0;
        for (int i = 0; i < m; i++)
        {
            double ei = 1 / _e[i];
            rp = Math.Max(rp, Math.Abs((_zt[i] - _z[i]) * ei));
            ax = Math.Max(ax, Math.Abs(_zt[i] * ei));
            zz = Math.Max(zz, Math.Abs(_z[i] * ei));
        }
        double rd = 0, px = 0, aty = 0, qq = 0;
        MulAt(_y, _w2);
        for (int j = 0; j < n; j++)
        {
            double s = 0;
            for (int k = 0; k < n; k++) s += _p[j * n + k] * _x[k];
            double dj = 1 / (_d[j] * _c);
            rd = Math.Max(rd, Math.Abs((s + _q[j] + _w2[j]) * dj));
            px = Math.Max(px, Math.Abs(s * dj));
            aty = Math.Max(aty, Math.Abs(_w2[j] * dj));
            qq = Math.Max(qq, Math.Abs(_q[j] * dj));
        }
        return (rp, rd, Math.Max(ax, zz), Math.Max(px, Math.Max(aty, qq)));
    }
}

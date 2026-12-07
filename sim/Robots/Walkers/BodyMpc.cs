using System;
using Saltopto.Sim.Numerics;

namespace Saltopto.Sim.Robots.Walkers;

/// <summary>One foot as the MPC sees it: where it is, the surface it pushes on, its friction, and over the horizon
/// how hard it may push along the normal (0 where it is in the air).</summary>
public struct MpcContact
{
    public Vec3 Foot;
    public Vec3 Normal;
    public double Mu;
    /// <summary>Largest push along the normal at each step of the horizon [N]; 0 = not in contact then.</summary>
    public double[] FMax;
}

/// <summary>
/// Convex model predictive control of a body on its feet (after Di Carlo et al. 2018, "Dynamic Locomotion in the MIT
/// Cheetah 3 Through Convex Model-Predictive Control"). The body is one rigid body; the feet push on it with forces
/// that are the decision variables. Over a short horizon (a few tenths of a second) the dynamics are linearised about
/// the current attitude: the attitude error is a small rotation vector θ with θ̇ = ω, and ω̇ = I⁻¹ Σ rᵢ × fᵢ in the
/// world frame (the gyroscopic term is dropped), so the prediction is linear in the forces and the whole plan is one
/// quadratic program: track the reference pose and velocity, push as little as needed, stay inside each foot's
/// friction pyramid and strength. Only the forces of the first step are used; it is solved again a moment later.
/// </summary>
public sealed class BodyMpc
{
    public int Horizon { get; init; } = 6;
    /// <summary>Length of one step of the horizon [s].</summary>
    public double Step { get; init; } = 0.04;
    /// <summary>Cost weights on the error of attitude (roll, pitch, yaw), position, angular velocity and velocity,
    /// and on the forces (per N²).</summary>
    public Vec3 WeightAttitude { get; init; } = new(60, 60, 400);
    public Vec3 WeightPosition { get; init; } = new(40, 40, 100);
    public Vec3 WeightRate { get; init; } = new(0.3, 0.3, 0.3);
    public Vec3 WeightVelocity { get; init; } = new(3, 3, 3);
    public double WeightForce { get; init; } = 2e-5;

    private const double G = 9.81;
    // the last plan (force per step and foot), to start the next solve from
    private Vec3[,] _plan = new Vec3[0, 0];
    private bool[,] _planned = new bool[0, 0];
    private readonly QpSolver _qp = new() { MaxIterations = 300, EpsAbs = 1e-4, EpsRel = 1e-4 };

    /// <summary>Iterations of the last QP solve (for tests and the debug HUD).</summary>
    public int Iterations => _qp.Iterations;
    /// <summary>How many plans were made and the QP iterations they took in all.</summary>
    public int Solves { get; private set; }

    /// <summary>How the last solve ended.</summary>
    public QpStatus LastStatus { get; private set; }
    public long TotalIterations { get; private set; }

    /// <summary>
    /// Plans the feet's forces. State: position <paramref name="p0"/>, velocity <paramref name="v0"/>, angular
    /// velocity <paramref name="w0"/> (world) and attitude <paramref name="r"/>; the reference: position
    /// <paramref name="pRef"/> moving at <paramref name="vRef"/>, the rotation <paramref name="thetaRef"/> (world,
    /// a rotation vector from the current attitude to the wanted one) and spin <paramref name="wRef"/>. Writes the
    /// force each foot should push on the body with now (world, zero for a foot in the air); false if the QP failed.
    /// </summary>
    public bool Solve(double mass, Vec3 inertia, Mat3 r, Vec3 p0, Vec3 v0, Vec3 w0, Vec3 pRef, Vec3 vRef, Vec3 thetaRef,
        Vec3 wRef, ReadOnlySpan<MpcContact> contacts, Span<Vec3> forces, double sinceLast = double.PositiveInfinity)
    {
        int nStep = Horizon, nc = contacts.Length;
        double dt = Step;
        // the decision variables: a force (3 numbers) per foot per step it is in contact
        var varStep = new int[nStep * nc];
        var varContact = new int[nStep * nc];
        var index = new int[nStep, nc];
        int nv = 0;
        for (int k = 0; k < nStep; k++)
            for (int c = 0; c < nc; c++)
            {
                index[k, c] = -1;
                if (contacts[c].FMax[k] <= 1e-6) continue;
                index[k, c] = nv;
                varStep[nv] = k;
                varContact[nv] = c;
                nv++;
            }
        for (int c = 0; c < nc; c++) forces[c] = Vec3.Zero;
        if (nv == 0) return false;
        int n = 3 * nv;

        // world inertia and its inverse at the current attitude
        Vec3 ii = new(1 / inertia.X, 1 / inertia.Y, 1 / inertia.Z);
        Vec3 InvI(Vec3 t)
        {
            Vec3 b = r.TransposeMultiply(t);
            return r * new Vec3(b.X * ii.X, b.Y * ii.Y, b.Z * ii.Z);
        }

        // A force at step k changes ω and v at once (by Δω, Δv per newton) and θ and p linearly after: at step j > k,
        // θ += (j-k-1) dt Δω and p += (j-k-1) dt Δv. So the predicted states are linear in the forces, and with a
        // diagonal state cost the QP's matrices have a closed form (no big prediction matrix is needed).
        var dw = new Vec3[n];
        var dv = new Vec3[n];
        for (int vi = 0; vi < nv; vi++)
        {
            int k = varStep[vi];
            Vec3 arm = contacts[varContact[vi]].Foot - (p0 + v0 * (k * dt));
            for (int ax = 0; ax < 3; ax++)
            {
                Vec3 e = ax == 0 ? Vec3.UnitX : ax == 1 ? Vec3.UnitY : Vec3.UnitZ;
                dw[3 * vi + ax] = InvI(Vec3.Cross(arm, e)) * dt;
                dv[3 * vi + ax] = e * (dt / mass);
            }
        }
        // (from that, the cost's sums over the predicted steps after both forces of a pair act)
        var s2 = new double[nStep, nStep];
        var s0 = new double[nStep, nStep];
        for (int ka = 0; ka < nStep; ka++)
            for (int kb = 0; kb < nStep; kb++)
                for (int j = Math.Max(ka, kb) + 1; j <= nStep; j++)
                {
                    s2[ka, kb] += (j - ka - 1) * dt * (j - kb - 1) * dt;
                    s0[ka, kb] += 1;
                }
        // the free response (no feet: falling) minus the reference, weighted, summed per step it follows
        var eth = new Vec3[nStep];
        var ep = new Vec3[nStep];
        var ew = new Vec3[nStep];
        var ev = new Vec3[nStep];
        Vec3 g = new(0, 0, -G);
        for (int j = 1; j <= nStep; j++)
        {
            double t = j * dt;
            Vec3 th = Mul(WeightAttitude, w0 * t - thetaRef);
            Vec3 p = Mul(WeightPosition, p0 + v0 * t + g * (dt * dt * j * (j - 1) / 2) - (pRef + vRef * t));
            Vec3 w = Mul(WeightRate, w0 - wRef), v = Mul(WeightVelocity, v0 + g * t - vRef);
            for (int k = 0; k < j; k++)
            {
                double lag = (j - k - 1) * dt;
                eth[k] += th * lag;
                ep[k] += p * lag;
                ew[k] += w;
                ev[k] += v;
            }
        }

        // cost ½ Uᵀ P U + qᵀ U (from Σ |s - s_ref|²_Q + w_f |U|²)
        var pm = new double[n * n];
        var q = new double[n];
        for (int a = 0; a < n; a++)
        {
            int ka = varStep[a / 3];
            Vec3 wa = dw[a], va = dv[a];
            Vec3 waT = Mul(WeightAttitude, wa), vaP = Mul(WeightPosition, va), waR = Mul(WeightRate, wa), vaV = Mul(WeightVelocity, va);
            for (int b = a; b < n; b++)
            {
                int kb = varStep[b / 3];
                double s = s2[ka, kb] * (Vec3.Dot(waT, dw[b]) + Vec3.Dot(vaP, dv[b])) + s0[ka, kb] * (Vec3.Dot(waR, dw[b]) + Vec3.Dot(vaV, dv[b]));
                s = 2 * s + (a == b ? 2 * WeightForce : 0);
                pm[a * n + b] = s;
                pm[b * n + a] = s;
            }
            q[a] = 2 * (Vec3.Dot(wa, eth[ka]) + Vec3.Dot(va, ep[ka]) + Vec3.Dot(wa, ew[ka]) + Vec3.Dot(va, ev[ka]));
        }

        // each force inside its friction pyramid (about the surface normal) and its strength:
        // ±f·t₁ ≤ μ f·n, ±f·t₂ ≤ μ f·n, 0 ≤ f·n ≤ fmax
        int m = 5 * nv;
        var am = new double[m * n];
        var lo = new double[m];
        var hi = new double[m];
        for (int vi = 0; vi < nv; vi++)
        {
            MpcContact ct = contacts[varContact[vi]];
            Vec3 nn = ct.Normal.Normalized();
            Vec3 t1 = Vec3.Cross(nn, Math.Abs(nn.X) < 0.9 ? Vec3.UnitX : Vec3.UnitY).Normalized(), t2 = Vec3.Cross(nn, t1);
            double mu = ct.Mu;
            Vec3[] dirs = { t1 + nn * mu, nn * mu - t1, t2 + nn * mu, nn * mu - t2, nn };
            for (int k = 0; k < 5; k++)
            {
                int row = 5 * vi + k;
                am[row * n + 3 * vi] = dirs[k].X;
                am[row * n + 3 * vi + 1] = dirs[k].Y;
                am[row * n + 3 * vi + 2] = dirs[k].Z;
                lo[row] = 0;
                hi[row] = k < 4 ? double.PositiveInfinity : ct.FMax[varStep[vi]];
            }
        }

        // warm start: the last plan, moved on by the time since it was made; else the weight shared by the feet
        var x = new double[n];
        int shift = (int)Math.Round(sinceLast / dt);
        bool warm = _plan.GetLength(0) == nStep && _plan.GetLength(1) == nc && shift < nStep;
        for (int k = 0; k < nStep; k++)
        {
            int down = 0;
            for (int c = 0; c < nc; c++) if (index[k, c] >= 0) down++;
            for (int c = 0; c < nc; c++)
            {
                int vi = index[k, c];
                if (vi < 0) continue;
                int kp = Math.Min(k + shift, nStep - 1);
                Vec3 f0 = warm && _planned[kp, c] ? _plan[kp, c] : new Vec3(0, 0, mass * G / down);
                x[3 * vi] = f0.X;
                x[3 * vi + 1] = f0.Y;
                x[3 * vi + 2] = f0.Z;
            }
        }
        QpStatus st = _qp.Solve(pm, q, am, lo, hi, x);
        LastStatus = st;
        Solves++;
        TotalIterations += _qp.Iterations;
        if (st == QpStatus.Failed) return false;
        if (_plan.GetLength(0) != nStep || _plan.GetLength(1) != nc)
        {
            _plan = new Vec3[nStep, nc];
            _planned = new bool[nStep, nc];
        }
        for (int k = 0; k < nStep; k++)
            for (int c = 0; c < nc; c++)
            {
                int vi = index[k, c];
                _planned[k, c] = vi >= 0;
                _plan[k, c] = vi >= 0 ? new Vec3(x[3 * vi], x[3 * vi + 1], x[3 * vi + 2]) : Vec3.Zero;
            }
        for (int c = 0; c < nc; c++)
        {
            int vi = index[0, c];
            if (vi >= 0) forces[c] = new Vec3(x[3 * vi], x[3 * vi + 1], x[3 * vi + 2]);
        }
        return true;
    }

    private static Vec3 Mul(Vec3 a, Vec3 b) => new(a.X * b.X, a.Y * b.Y, a.Z * b.Z);
}

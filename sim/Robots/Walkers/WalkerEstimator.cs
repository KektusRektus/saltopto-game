using System;
using Saltopto.Sim.Numerics;
using Saltopto.Sim.Protocol;

namespace Saltopto.Sim.Robots.Walkers;

/// <summary>
/// The walker's navigation filter: one error-state Kalman filter (ESKF) with 15 error states — position, velocity,
/// attitude (small world-frame rotation), gyro bias, accelerometer bias.
/// <list type="bullet">
/// <item>Prediction: the IMU (gyro turns the attitude, accelerometer minus gravity drives the velocity).</item>
/// <item>Leg odometry: a standing foot does not move, so its displacement in the body frame (from the joint encoders)
/// is the body's displacement: a velocity measurement. Through it the accelerometer also fixes roll and pitch.</item>
/// <item>SLAM: the base station's correction (scan matching of the point cloud, pose graph) says where the robot is in
/// the map: a measurement of position and heading, weighed against the filter's own uncertainty instead of a jump.</item>
/// </list>
/// Heading and position are only observable through SLAM; without it they drift like any odometry.
/// </summary>
public sealed class WalkerEstimator
{
    private const int N = 15;
    private const int Ip = 0, Iv = 3, Ith = 6, Ibg = 9, Iba = 12;

    private readonly double[,] _p = new double[N, N];
    private readonly double[,] _f = new double[N, N];
    private readonly double[,] _tmp = new double[N, N];
    private readonly double _g, _gyroNoise, _accNoise, _drift, _yawDrift;

    /// <param name="gravity">[m/s²]</param>
    /// <param name="gyroNoise">Gyro white noise per sample [rad/s].</param>
    /// <param name="accNoise">Accelerometer white noise per sample [m/s²].</param>
    /// <param name="drift">Walking drift the filter allows for (feet slipping, the body not rigid): position
    /// uncertainty after one metre [m/√m]; it grows with the square root of the distance.</param>
    /// <param name="yawDrift">The same for the heading [rad/√m].</param>
    public WalkerEstimator(double gravity, double gyroNoise, double accNoise, double drift = 0.05, double yawDrift = MathUtil.Deg)
    {
        _g = gravity;
        _gyroNoise = gyroNoise;
        _accNoise = accNoise;
        _drift = drift;
        _yawDrift = yawDrift;
    }

    public Vec3 Position { get; private set; }
    public Vec3 Velocity { get; private set; }
    public Quat Attitude { get; private set; } = Quat.Identity;
    public Vec3 GyroBias { get; private set; }
    public Vec3 AccBias { get; private set; }
    /// <summary>Latest bias-corrected body rate [rad/s].</summary>
    public Vec3 Gyro { get; private set; }
    /// <summary>Standard deviation of the position estimate (horizontal) [m] and of the heading [rad].</summary>
    public double PositionSigma => Math.Sqrt(Math.Max(0, _p[0, 0] + _p[1, 1]));
    public double YawSigma => Math.Sqrt(Math.Max(0, _p[Ith + 2, Ith + 2]));
    /// <summary>Measurement updates so far (leg odometry, standstill, SLAM).</summary>
    public int LegUpdates { get; private set; }
    public int StillUpdates { get; private set; }
    public int SlamUpdates { get; private set; }

    /// <summary>Starts at a known pose, standing still (the bench calibration measured the gyro bias).</summary>
    public void Reset(Vec3 position, Quat attitude, Vec3 gyroBias)
    {
        Position = position;
        Velocity = Vec3.Zero;
        Attitude = attitude;
        GyroBias = gyroBias;
        AccBias = Vec3.Zero;
        Gyro = Vec3.Zero;
        Array.Clear(_p);
        for (int i = 0; i < 3; i++)
        {
            _p[Ip + i, Ip + i] = 1e-6;
            _p[Iv + i, Iv + i] = 1e-4;
            _p[Ith + i, Ith + i] = Sq(0.5 * MathUtil.Deg);
            _p[Ibg + i, Ibg + i] = Sq(0.05 * MathUtil.Deg);
            _p[Iba + i, Iba + i] = Sq(0.08);
        }
        LegUpdates = StillUpdates = SlamUpdates = 0;
    }

    /// <summary>One IMU sample: <paramref name="gyro"/> [rad/s] and <paramref name="acc"/> (specific force) [m/s²],
    /// both in the body frame.</summary>
    public void Predict(double dt, Vec3 gyro, Vec3 acc)
    {
        Vec3 w = gyro - GyroBias, a = acc - AccBias;
        Gyro = w;
        Mat3 r = Mat3.FromQuat(Attitude);
        Vec3 fw = r * a; // specific force, world frame
        Vec3 aw = fw + new Vec3(0, 0, -_g);
        Position += Velocity * dt + aw * (0.5 * dt * dt);
        Velocity += aw * dt;
        Attitude = Attitude.Integrate(w, dt);

        // F = I + A dt
        Array.Clear(_f);
        for (int i = 0; i < N; i++) _f[i, i] = 1;
        for (int i = 0; i < 3; i++) _f[Ip + i, Iv + i] = dt;
        // δv' = -[f]x δθ - R δba ;  δθ' = -R δbg
        double[,] fx = { { 0, -fw.Z, fw.Y }, { fw.Z, 0, -fw.X }, { -fw.Y, fw.X, 0 } };
        for (int i = 0; i < 3; i++)
            for (int j = 0; j < 3; j++)
            {
                _f[Iv + i, Ith + j] = -fx[i, j] * dt;
                _f[Iv + i, Iba + j] = -r[3 * i + j] * dt;
                _f[Ith + i, Ibg + j] = -r[3 * i + j] * dt;
            }
        // P = F P F^T + Q
        Mul(_f, _p, _tmp);
        MulTransposed(_tmp, _f, _p);
        double qv = Sq(_accNoise * dt), qth = Sq(_gyroNoise * dt);
        double walked = MathUtil.Hypot(Velocity.X, Velocity.Y) * dt;
        _p[Ith + 2, Ith + 2] += Sq(_yawDrift) * walked;
        for (int i = 0; i < 3; i++)
        {
            // the body is not a point (a little noise even standing), and walking slips
            _p[Ip + i, Ip + i] += Sq(0.002) * dt + (i < 2 ? Sq(_drift) * walked : 0);
            _p[Iv + i, Iv + i] += qv;
            _p[Ith + i, Ith + i] += qth;
            _p[Ibg + i, Ibg + i] += Sq(2e-6);
            _p[Iba + i, Iba + i] += Sq(1e-5) * dt;
        }
    }

    /// <summary>Leg odometry: the body's velocity in the body frame [m/s] (the standing feet's displacement worked out
    /// from the joint encoders). As a body-frame measurement it also depends on the attitude: y = Rᵀv, so the
    /// filter does not mistake a heading error for a velocity error.</summary>
    public void UpdateBodyVelocity(Vec3 vBody, double sigma)
    {
        Mat3 r = Mat3.FromQuat(Attitude);
        Vec3 pred = r.TransposeMultiply(Velocity);
        Span<double> h = stackalloc double[3 * N];
        h.Clear();
        Vec3 v = Velocity;
        // [v]x
        Span<double> vx = stackalloc double[] { 0, -v.Z, v.Y, v.Z, 0, -v.X, -v.Y, v.X, 0 };
        for (int i = 0; i < 3; i++)
            for (int j = 0; j < 3; j++)
            {
                h[i * N + Iv + j] = r[3 * j + i]; // R^T
                double sum = 0;
                for (int k = 0; k < 3; k++) sum += r[3 * k + i] * vx[3 * k + j];
                h[i * N + Ith + j] = sum; // R^T [v]x
            }
        Span<double> res = stackalloc double[] { vBody.X - pred.X, vBody.Y - pred.Y, vBody.Z - pred.Z };
        double q = sigma * sigma;
        Update(h, res, q, q, q);
        LegUpdates++;
    }

    /// <summary>The body is still (lying after a fall, no foot on the ground): zero velocity.</summary>
    public void UpdateStill(double sigma)
    {
        Span<int> idx = stackalloc int[] { Iv, Iv + 1, Iv + 2 };
        Span<double> res = stackalloc double[] { -Velocity.X, -Velocity.Y, -Velocity.Z };
        Update(idx, res, sigma * sigma);
        StillUpdates++;
    }

    /// <summary>
    /// The base station's correction <paramref name="m"/> arrived while the estimate already holds
    /// <paramref name="applied"/>. The base's view of where the robot is (its raw odometry placed with
    /// <paramref name="m"/>) is fused as a position and heading measurement. Returns the correction the estimate holds
    /// afterwards: the rigid move from the same raw odometry pose to the new estimate, so a packet's pose minus it is
    /// still the robot's raw odometry (what the base's matcher expects).
    /// </summary>
    public MapCorrection FuseCorrection(MapCorrection applied, MapCorrection m, double sigmaPosition, double sigmaYaw)
    {
        double yaw0 = Attitude.Yaw;
        Vec3 raw = Unplace(applied, Position);
        double rawYaw = yaw0 - applied.Theta;
        Vec3 z = Place(m.Translation, m.Theta, raw);
        double zYaw = rawYaw + m.Theta;

        Span<int> idx = stackalloc int[] { Ip, Ip + 1, Ip + 2, Ith + 2 };
        Span<double> res = stackalloc double[] { z.X - Position.X, z.Y - Position.Y, z.Z - Position.Z, Wrap(zYaw - yaw0) };
        double rp = sigmaPosition * sigmaPosition;
        Update(idx, res, rp, rp, rp, sigmaYaw * sigmaYaw);
        SlamUpdates++;

        double theta = applied.Theta + Wrap(Attitude.Yaw - yaw0);
        Vec3 rotated = Place(Vec3.Zero, theta, raw);
        return new MapCorrection(Position - rotated, theta);
    }

    /// <summary>Undoes correction <paramref name="c"/> (same arithmetic as the base's matcher).</summary>
    private static Vec3 Unplace(MapCorrection c, Vec3 p)
    {
        double cs = Math.Cos(-c.Theta), sn = Math.Sin(-c.Theta);
        Vec3 d = p - c.Translation;
        return new Vec3(cs * d.X - sn * d.Y, sn * d.X + cs * d.Y, d.Z);
    }

    private static Vec3 Place(Vec3 t, double theta, Vec3 p)
    {
        double cs = Math.Cos(theta), sn = Math.Sin(theta);
        return new Vec3(cs * p.X - sn * p.Y + t.X, sn * p.X + cs * p.Y + t.Y, p.Z + t.Z);
    }

    /// <summary>Kalman update of directly measured error states <paramref name="idx"/> (H has a single 1 per row).</summary>
    private void Update(ReadOnlySpan<int> idx, ReadOnlySpan<double> res, params double[] r)
    {
        Span<double> h = stackalloc double[idx.Length * N];
        h.Clear();
        for (int i = 0; i < idx.Length; i++) h[i * N + idx[i]] = 1;
        Update(h, res, r);
    }

    /// <summary>Kalman update with measurement matrix <paramref name="h"/> (rows of 15), residuals
    /// <paramref name="res"/> and one variance per row <paramref name="r"/> (or one for all).</summary>
    private void Update(ReadOnlySpan<double> h, ReadOnlySpan<double> res, params double[] r)
    {
        int m = res.Length;
        // PHt = P H^T (N x m)
        Span<double> pht = stackalloc double[N * m];
        for (int a = 0; a < N; a++)
            for (int j = 0; j < m; j++)
            {
                double sum = 0;
                for (int b = 0; b < N; b++)
                {
                    double x = h[j * N + b];
                    if (x != 0) sum += _p[a, b] * x;
                }
                pht[a * m + j] = sum;
            }
        // S = H PHt + R
        Span<double> s = stackalloc double[m * m];
        for (int i = 0; i < m; i++)
            for (int j = 0; j < m; j++)
            {
                double sum = 0;
                for (int b = 0; b < N; b++)
                {
                    double x = h[i * N + b];
                    if (x != 0) sum += x * pht[b * m + j];
                }
                s[i * m + j] = sum + (i == j ? r[r.Length == 1 ? 0 : i] : 0);
            }
        if (!Invert(s, m)) return;
        // K = PHt S^-1
        Span<double> k = stackalloc double[N * m];
        for (int a = 0; a < N; a++)
            for (int j = 0; j < m; j++)
            {
                double sum = 0;
                for (int i = 0; i < m; i++) sum += pht[a * m + i] * s[i * m + j];
                k[a * m + j] = sum;
            }
        Span<double> dx = stackalloc double[N];
        for (int a = 0; a < N; a++)
        {
            double sum = 0;
            for (int j = 0; j < m; j++) sum += k[a * m + j] * res[j];
            dx[a] = sum;
        }
        // P = P - K (H P) = P - K PHt^T
        for (int a = 0; a < N; a++)
            for (int b = 0; b < N; b++)
            {
                double sum = 0;
                for (int j = 0; j < m; j++) sum += k[a * m + j] * pht[b * m + j];
                _tmp[a, b] = _p[a, b] - sum;
            }
        for (int a = 0; a < N; a++)
            for (int b = 0; b < N; b++) _p[a, b] = 0.5 * (_tmp[a, b] + _tmp[b, a]);
        Inject(dx);
    }

    private void Inject(ReadOnlySpan<double> dx)
    {
        Position += new Vec3(dx[Ip], dx[Ip + 1], dx[Ip + 2]);
        Velocity += new Vec3(dx[Iv], dx[Iv + 1], dx[Iv + 2]);
        var th = new Vec3(dx[Ith], dx[Ith + 1], dx[Ith + 2]);
        double a = th.Length;
        if (a > 1e-12) Attitude = (Quat.FromAxisAngle(th, a) * Attitude).Normalized(); // world-frame error
        GyroBias += new Vec3(dx[Ibg], dx[Ibg + 1], dx[Ibg + 2]);
        AccBias += new Vec3(dx[Iba], dx[Iba + 1], dx[Iba + 2]);
    }

    private static void Mul(double[,] a, double[,] b, double[,] o)
    {
        for (int i = 0; i < N; i++)
            for (int j = 0; j < N; j++)
            {
                double sum = 0;
                for (int k = 0; k < N; k++)
                {
                    double x = a[i, k];
                    if (x != 0) sum += x * b[k, j];
                }
                o[i, j] = sum;
            }
    }

    /// <summary>o = a * b^T</summary>
    private static void MulTransposed(double[,] a, double[,] b, double[,] o)
    {
        for (int i = 0; i < N; i++)
            for (int j = 0; j < N; j++)
            {
                double sum = 0;
                for (int k = 0; k < N; k++)
                {
                    double x = b[j, k];
                    if (x != 0) sum += a[i, k] * x;
                }
                o[i, j] = sum;
            }
    }

    /// <summary>In-place Gauss-Jordan inverse of a small symmetric positive matrix; false if singular.</summary>
    private static bool Invert(Span<double> s, int m)
    {
        Span<double> inv = stackalloc double[m * m];
        for (int i = 0; i < m; i++) inv[i * m + i] = 1;
        for (int c = 0; c < m; c++)
        {
            int piv = c;
            for (int i = c + 1; i < m; i++) if (Math.Abs(s[i * m + c]) > Math.Abs(s[piv * m + c])) piv = i;
            if (Math.Abs(s[piv * m + c]) < 1e-18) return false;
            if (piv != c)
                for (int j = 0; j < m; j++)
                {
                    (s[c * m + j], s[piv * m + j]) = (s[piv * m + j], s[c * m + j]);
                    (inv[c * m + j], inv[piv * m + j]) = (inv[piv * m + j], inv[c * m + j]);
                }
            double d = s[c * m + c];
            for (int j = 0; j < m; j++) { s[c * m + j] /= d; inv[c * m + j] /= d; }
            for (int i = 0; i < m; i++)
            {
                if (i == c) continue;
                double f = s[i * m + c];
                if (f == 0) continue;
                for (int j = 0; j < m; j++) { s[i * m + j] -= f * s[c * m + j]; inv[i * m + j] -= f * inv[c * m + j]; }
            }
        }
        inv.CopyTo(s);
        return true;
    }

    private static double Sq(double x) => x * x;
    private static double Wrap(double a) => Math.IEEERemainder(a, 2 * Math.PI);
}

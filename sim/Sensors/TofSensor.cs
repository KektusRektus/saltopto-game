using System;
using System.Collections.Generic;
using Saltopto.Sim.Levels;
using Saltopto.Sim.Numerics;

namespace Saltopto.Sim.Sensors;

/// <summary>Where the sensor is and how it moves while it integrates (truth, world frame).</summary>
/// <param name="AngularVelocity">Body angular rate in the body frame [rad/s].</param>
public readonly record struct TofPose(Vec3 Position, Quat Attitude, Vec3 Velocity, Vec3 AngularVelocity);

/// <summary>
/// VL53L5CX / VL53L8CX multizone dToF: each zone is sampled with 3x3 sub-rays, every sub-ray at its own instant of
/// the integration window (motion blur). Returns are grouped into targets ~0.3 m apart, with range noise, sigma,
/// signal and reflectance. Owns its random stream. Reference: <c>class ToF</c>.
/// </summary>
public sealed class TofSensor
{
    private const int Sub = 3;
    private const double MaxRay = 4.2;
    private const int ThingMaterial = 14;

    private TofParams _p;
    private readonly ITerrain _terrain;
    private readonly Rng _rng;
    private readonly List<Return> _returns = new(Sub * Sub);

    private readonly record struct Return(double T, double W, double Refl, bool Leaf);

    public TofSensor(TofParams p, ITerrain terrain, Rng rng)
    {
        _p = p;
        _terrain = terrain;
        _rng = rng;
        Optics = TofOptics.From(p);
    }

    /// <summary>Settings; the operator may change them while it runs (zones, chip, mode, integration time).</summary>
    public TofParams Params
    {
        get => _p;
        set { _p = value; Optics = TofOptics.From(value); }
    }
    public TofOptics Optics { get; private set; }
    /// <summary>Frame period [s]: 15 Hz for 8x8, 60 Hz for 4x4.</summary>
    public double Period => Optics.Period;
    public int Frames { get; private set; }
    public TofFrame? Last { get; private set; }

    /// <summary>Called with the world point of every sub-ray that hits a creature (reference: <c>sim.thingSeen</c>).</summary>
    public Action<Vec3>? CreatureHit { get; set; }

    public TofFrame Capture(double time, TofPose truth, Vec3 estimatedPosition, Quat estimatedAttitude, double gyroRate)
    {
        int n = _p.Zones;
        double fov = _p.FieldOfView, zw = fov / n;
        Mat3 r = Mat3.FromQuat(truth.Attitude);
        double cd = Math.Cos(_p.Depression), sd = Math.Sin(_p.Depression);
        Vec3 o = truth.Position + r * _p.Position;
        Vec3 wWorld = r * truth.AngularVelocity;
        const int mt = TofFrame.MaxTargets;
        var ranges = new float[n * n];
        var valid = new byte[n * n];
        var hits = new float[n * n * 3];
        var mats = new sbyte[n * n];
        Array.Fill(mats, (sbyte)-1);
        var nT = new byte[n * n];
        var tD = new float[n * n * mt];
        var tSig = new float[n * n * mt];
        var tSnr = new float[n * n * mt];
        var tRefl = new float[n * n * mt];
        var tVeg = new byte[n * n * mt];
        int dropDark = 0, nv = 0;
        double mn = 99, mx = 0;
        TofOptics opt = Optics;
        var groupStart = new List<int>(Sub * Sub);

        for (int i = 0; i < n; i++)
            for (int j = 0; j < n; j++)
            {
                double az = (j - (n - 1) / 2.0) * zw, el = ((n - 1) / 2.0 - i) * zw;
                double best = -1;
                Vec3 bestP = Vec3.Zero;
                int bestM = -1;
                bool sawDark = false;
                _returns.Clear();
                int sub = 0;
                for (int si = 0; si < Sub; si++)
                    for (int sj = 0; sj < Sub; sj++)
                    {
                        double a2 = az + ((sj + 0.5) / Sub - 0.5) * zw, e2 = el + ((si + 0.5) / Sub - 0.5) * zw;
                        // motion blur: each sub-ray samples a different instant of the integration window
                        double tb = ((sub++ + 0.5) / (Sub * Sub) - 0.5) * opt.IntegrationTime;
                        Vec3 ds = new Vec3(1, -Math.Tan(a2), Math.Tan(e2)).Normalized();
                        Vec3 d0 = r * new Vec3(ds.X * cd + ds.Z * sd, ds.Y, -ds.X * sd + ds.Z * cd);
                        Vec3 d = (d0 + Vec3.Cross(wWorld, d0) * tb).Normalized();
                        Vec3 os = o + truth.Velocity * tb;
                        if (_terrain.RayAll(os, d, MaxRay, _rng) is not { } hit) continue;
                        double t = hit.T;
                        Vec3 hp = os + d * t;
                        double cosI = Math.Max(0.05, Math.Abs(Vec3.Dot(hit.Normal, d)));
                        double matRefl = Materials.All[hit.Material].Reflectance;
                        double refl = matRefl * (hit.Leaf ? 0.8 : cosI);
                        double rmax = Math.Min(4.0, opt.Range * Math.Sqrt(refl / 0.5));
                        if (t > rmax || t < 0.02)
                        {
                            if (t <= 4.0) sawDark = true;
                            continue;
                        }
                        _returns.Add(new Return(t, refl / (t * t), matRefl, hit.Leaf));
                        if (hit.Material == ThingMaterial) CreatureHit?.Invoke(hp);
                        if (best < 0 || t < best)
                        {
                            best = t;
                            bestP = hp;
                            bestM = hit.Material;
                        }
                    }
                int k = i * n + j;
                if (best > 0)
                {
                    SortStable(_returns);
                    // group the returns into targets the sensor can tell apart (assumed ~0.3 m separation)
                    groupStart.Clear();
                    for (int h = 0; h < _returns.Count; h++)
                        if (h == 0 || _returns[h].T - _returns[h - 1].T >= 0.3) groupStart.Add(h);
                    double noise = (0.004 + 0.012 * best * (opt.Range < 3 ? 1.8 : 1)) * opt.NoiseK;
                    int nt = 0;
                    for (int g = 0; g < groupStart.Count; g++)
                    {
                        if (nt >= mt) break;
                        int from = groupStart[g], to = g + 1 < groupStart.Count ? groupStart[g + 1] : _returns.Count;
                        double wSum = 0, m = 0, rf = 0;
                        int leaves = 0;
                        for (int h = from; h < to; h++)
                        {
                            Return x = _returns[h];
                            wSum += x.W; m += x.W * x.T; rf += x.Refl; leaves += x.Leaf ? 1 : 0;
                        }
                        m /= wSum;
                        double v = 0;
                        for (int h = from; h < to; h++)
                        {
                            double e = _returns[h].T - m;
                            v += _returns[h].W * (e * e);
                        }
                        v /= wSum;
                        double sig = Math.Sqrt(noise * noise + v);
                        // return strength: mean refl/t^2 over the zone (0.5 = white wall filling the zone at 1 m)
                        double snr = wSum / (Sub * Sub);
                        if (nt > 0 && snr < 0.15 * tSnr[k * mt]) continue; // weak echoes behind a strong one are lost
                        int count = to - from;
                        tD[k * mt + nt] = (float)Math.Max(0.02, m + _rng.NextGaussian() * noise);
                        double g1 = _rng.NextGaussian();
                        tSig[k * mt + nt] = (float)(sig * (1 + 0.15 * (g1 * g1)));
                        tSnr[k * mt + nt] = (float)snr;
                        tRefl[k * mt + nt] = (float)MathUtil.Clamp(rf / count * (1 + 0.1 * _rng.NextGaussian()), 0.01, 1);
                        tVeg[k * mt + nt] = (byte)(leaves * 2 > count ? 1 : 0);
                        nt++;
                    }
                    nT[k] = (byte)nt;
                    ranges[k] = tD[k * mt];
                    valid[k] = 1;
                    nv++;
                    mn = Math.Min(mn, ranges[k]);
                    mx = Math.Max(mx, ranges[k]);
                    hits[k * 3] = (float)bestP.X;
                    hits[k * 3 + 1] = (float)bestP.Y;
                    hits[k * 3 + 2] = (float)bestP.Z;
                    mats[k] = (sbyte)bestM;
                }
                else if (sawDark) dropDark++;
            }
        Frames++;
        Last = new TofFrame
        {
            Time = time, Sequence = Frames, Zones = n, FieldOfView = fov, Depression = _p.Depression, MountPosition = _p.Position,
            Ranges = ranges, Valid = valid, TargetCount = nT, TargetDistance = tD, TargetSigma = tSig, TargetSignal = tSnr,
            TargetReflectance = tRefl, DroppedDark = dropDark, ValidCount = nv, MinRange = nv > 0 ? mn : 0, MaxRange = mx,
            EstimatedPosition = estimatedPosition, EstimatedAttitude = estimatedAttitude, GyroRate = gyroRate,
            TrueOrigin = o, TruePosition = truth.Position, TrueAttitude = truth.Attitude, TrueHits = hits, TrueMaterials = mats,
            TrueVegetation = tVeg,
        };
        return Last;
    }

    /// <summary>Insertion sort by distance: stable like JS Array.prototype.sort, no allocation, at most 9 items.</summary>
    private static void SortStable(List<Return> a)
    {
        for (int i = 1; i < a.Count; i++)
        {
            Return x = a[i];
            int j = i - 1;
            while (j >= 0 && a[j].T > x.T)
            {
                a[j + 1] = a[j];
                j--;
            }
            a[j + 1] = x;
        }
    }
}

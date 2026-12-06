using System;
using Saltopto.Sim.Levels;
using Saltopto.Sim.Numerics;

namespace Saltopto.Sim.Sensors;

/// <summary>On-board features of one tile of the picture (what the ESP32 can afford to compute).</summary>
/// <param name="Index">Tile index (row * tiles across + column).</param>
/// <param name="Green">Green chromaticity minus 1/3 (grass is green, wood is brown).</param>
/// <param name="Texture">Fine texture (Laplacian) relative to brightness.</param>
/// <param name="Coherence">1 = parallel edges (slats), 0 = no direction.</param>
/// <param name="Brightness">Mean of R, G, B (0..1).</param>
public readonly record struct CameraTile(int Index, double Green, double Texture, double Coherence, double Brightness);

/// <summary>Where the ESP32's time goes for one still [s].</summary>
public readonly record struct CameraTiming(double Grab, double Features, double Jpeg, double Total);

/// <summary>One still. The full picture stays on the robot's microSD card; the base station gets the thumbnail and
/// the tile labels.</summary>
public sealed class CameraStill
{
    public required double Time { get; init; }
    public required int Width { get; init; }
    public required int Height { get; init; }
    /// <summary>Full picture, 8-bit RGB, row 0 at the top.</summary>
    public required byte[] Image { get; init; }
    public const int ThumbWidth = 80, ThumbHeight = 60;
    /// <summary>80x60 thumbnail, 8-bit RGB (the base station gets it as a ~2.5 kB JPEG).</summary>
    public required byte[] Thumb { get; init; }
    public required int TilesX { get; init; }
    public required int TilesY { get; init; }
    /// <summary>Per tile: 1 vegetation, 0 not, -1 cannot say (too dark or unsure).</summary>
    public required sbyte[] Labels { get; init; }
    public required float[] Confidence { get; init; }
    /// <summary>Features of the tiles that had pixels.</summary>
    public required CameraTile[] Tiles { get; init; }
    /// <summary>Total gain (1 = 2 ms at unity analog gain), exposure [s] and analog gain.</summary>
    public required double Gain { get; init; }
    public required double Exposure { get; init; }
    public required double AnalogGain { get; init; }
    public required bool Led { get; init; }
    /// <summary>Motion blur during the exposure and rolling-shutter skew [px].</summary>
    public required double BlurPx { get; init; }
    public required double SkewPx { get; init; }
    public required int PixelsUsed { get; init; }
    public required CameraTiming Timing { get; init; }
    /// <summary>Taken at the top of a hop (else standing).</summary>
    public required bool AtApex { get; init; }
    /// <summary>Height of the body above the last foothold [m].</summary>
    public required double HeightAboveFoot { get; init; }
    /// <summary>Size on the radio [bytes]: header, two bytes per tile and the thumbnail.</summary>
    public int Bytes => 16 + TilesX * TilesY * 2 + 2500;
}

/// <summary>
/// ESP32-CAM (OV2640): renders a still by ray casting every pixel with a rolling shutter (rows read out one after
/// another) and the exposure smearing motion, lit by ambient light and the LED (inverse square). Then auto exposure
/// (mean towards mid grey, the brightest tenth kept out of clipping), sensor noise, gamma and RGB565; then tile
/// features with a vegetation label, an 80x60 thumbnail and the ESP32's time budget. Owns its random stream.
/// Reference: <c>class Camera</c>.
/// </summary>
public sealed class CameraSensor
{
    private const int CreatureMaterial = 14;
    private const int WoodMaterial = 10;
    private const int FoliageMaterial = 11;

    private CameraParams _p;
    private readonly TofParams _mount;
    private readonly ITerrain _terrain;
    private readonly Rng _rng;
    private double? _exposure;

    public CameraSensor(CameraParams p, TofParams mount, ITerrain terrain, Rng rng)
    {
        _p = p;
        _mount = mount;
        _terrain = terrain;
        _rng = rng;
    }

    /// <summary>Settings; the operator may change them between stills (the exposure state stays).</summary>
    public CameraParams Params { get => _p; set => _p = value; }
    public int Captures { get; private set; }
    public CameraStill? Last { get; private set; }
    /// <summary>Exposure the next still starts from [s] (auto exposure state).</summary>
    public double Exposure => _exposure ?? 0.004;
    /// <summary>Simulated time when the ESP32 is free again and of the last still [s].</summary>
    public double BusyUntil { get; private set; }
    public double LastTime { get; private set; } = -9;

    /// <summary>The next still is due now (the strobe went off), whatever the period.</summary>
    public void Rush() => LastTime = -9;

    /// <summary>Called with the world point of every eighth pixel that sees a creature (reference: <c>sim.thingSeen</c>).</summary>
    public Action<Vec3>? CreatureSeen { get; set; }

    /// <summary>Expected motion blur of a still taken now [px] at angular rate <paramref name="gyroRate"/> [rad/s].</summary>
    public double ExpectedBlur(double gyroRate) => gyroRate * Exposure / (_p.HorizontalFov / _p.Width);

    public CameraStill Capture(double time, TofPose truth, bool inFlight, double heightAboveFoot)
    {
        int w = _p.Width, h = _p.Height;
        Mat3 r = Mat3.FromQuat(truth.Attitude);
        double cd = Math.Cos(_mount.Depression), sd = Math.Sin(_mount.Depression);
        Vec3 o = truth.Position + r * _mount.Position;
        double th = Math.Tan(_p.HorizontalFov / 2), tv = th * h / w;
        double amb = _p.Ambient;
        bool led = _p.Led == CameraLed.On || (_p.Led == CameraLed.Auto && amb < 0.3);
        double ledOn = led ? 1 : 0;
        var img = new float[w * h * 3]; // Float32Array in the reference: every stored value is rounded to float
        double lum = 0;
        // rolling shutter: rows are read out one after another; each pixel also integrates over the exposure (from
        // the previous auto-exposure state, as a real camera does), so motion smears and skews
        double te = _exposure ?? 0.004, ro = _p.Readout;
        Vec3 wb = truth.AngularVelocity, vw = truth.Velocity;
        for (int y = 0; y < h; y++)
            for (int x = 0; x < w; x++)
            {
                double dt = ((y + 0.5) / h - 0.5) * ro + (_rng.NextDouble() - 0.5) * te;
                Vec3 dc = new Vec3(1, -((x + 0.5) / w * 2 - 1) * th, -((y + 0.5) / h * 2 - 1) * tv).Normalized();
                Vec3 db = new(dc.X * cd + dc.Z * sd, dc.Y, -dc.X * sd + dc.Z * cd);
                db += Vec3.Cross(wb, db) * dt;
                Vec3 d = (r * db).Normalized(), os = o + vw * dt;
                int k = (y * w + x) * 3;
                double c0, c1, c2;
                if (_terrain.RayAll(os, d, 9, _rng) is not { } hit)
                {
                    if (amb > 0.3) { c0 = 0.62 * amb; c1 = 0.72 * amb; c2 = 0.86 * amb; }
                    else c0 = c1 = c2 = 0;
                }
                else
                {
                    Vec3 hp = os + d * hit.T;
                    Vec3 col = Materials.All[hit.Material].Color;
                    double a0 = col.X, a1 = col.Y, a2 = col.Z;
                    // surface texture: grass blades vary, wood has grain, stone and concrete are speckled
                    double nz = Hash3(Math.Floor(hp.X * 90), Math.Floor(hp.Y * 90), Math.Floor(hp.Z * 90));
                    if (hit.Leaf)
                    {
                        double v = 0.6 + 0.8 * nz;
                        a0 = a0 * v * 0.9; a1 = a1 * v * 1.1; a2 = a2 * v * 0.8;
                    }
                    else if (hit.Material == WoodMaterial)
                    {
                        double g = 0.85 + 0.15 * Math.Sin((hp.X + hp.Y) * 140 + nz * 2);
                        a0 *= g; a1 *= g; a2 *= g;
                    }
                    else
                    {
                        a0 *= 0.85 + 0.3 * nz; a1 *= 0.85 + 0.3 * nz; a2 *= 0.85 + 0.3 * nz;
                    }
                    if (hit.Material == CreatureMaterial && ((x + y) & 7) == 0) CreatureSeen?.Invoke(hp);
                    double cosI = Math.Max(0, Math.Abs(Vec3.Dot(hit.Normal, d)));
                    double e = amb * (0.55 + 0.45 * Math.Max(0, hit.Normal.Z)) + ledOn * _p.LedK * cosI / (hit.T * hit.T + 0.05);
                    c0 = a0 * e; c1 = a1 * e; c2 = a2 * e;
                }
                img[k] = (float)c0; img[k + 1] = (float)c1; img[k + 2] = (float)c2;
                lum += (c0 + c1 + c2) / 3;
            }

        // auto exposure: mean towards mid grey, but keep the brightest tenth out of clipping (LED right in front of a wall)
        lum /= w * h;
        var ls = new double[(img.Length + 20) / 21];
        int nls = 0;
        for (int k = 0; k < img.Length; k += 3 * 7) ls[nls++] = ((double)img[k] + img[k + 1] + img[k + 2]) / 3;
        Array.Sort(ls, 0, nls);
        double p90 = nls > 0 ? ls[(int)Math.Floor(nls * 0.9)] : 0;
        if (p90 == 0) p90 = 1e-4; // JS: `|| 1e-4`
        double gain = MathUtil.Clamp(Math.Min(0.18 / Math.Max(1e-4, lum), 0.85 / Math.Max(1e-4, p90)), 0.01, _p.MaxGain * _p.MaxExposure / 0.002);
        // split into exposure time (up to one frame) and analog gain; gain 1 = 2 ms at unity analog gain
        double teNew = MathUtil.Clamp(gain * 0.002, 0.0001, _p.MaxExposure), ga = Math.Max(1, gain * 0.002 / teNew);
        _exposure = teNew;
        double nsd = 0.004 + 0.004 * ga;
        for (int k = 0; k < img.Length; k++)
        {
            double q = k % 3 == 1 ? 63 : 31;
            // sensor noise on the linear signal, then the sensor's gamma curve (~1/2.2), then RGB565
            double lin = MathUtil.Clamp(img[k] * gain + _rng.NextGaussian() * nsd, 0, 1);
            img[k] = (float)(MathUtil.JsRound(Math.Pow(lin, 1 / 2.2) * q) / q);
        }

        // on-board features on a tile grid over the whole picture (20x15 by default)
        int gx = _p.TilesX, gy = (int)MathUtil.JsRound(_p.TilesX * 0.75);
        var labels = new sbyte[gx * gy];
        Array.Fill(labels, (sbyte)-1);
        var conf = new float[gx * gy];
        var tiles = new System.Collections.Generic.List<CameraTile>(gx * gy);
        int px = 0;
        for (int i = 0; i < gy; i++)
            for (int j = 0; j < gx; j++)
            {
                int x0 = (int)Math.Floor((double)j * w / gx), x1 = (int)Math.Floor((double)(j + 1) * w / gx);
                int y0 = (int)Math.Floor((double)i * h / gy), y1 = (int)Math.Floor((double)(i + 1) * h / gy);
                double sr = 0, sg = 0, sb = 0, lap = 0, jxx = 0, jyy = 0, jxy = 0;
                int n = 0;
                for (int y = Math.Max(1, y0); y < Math.Min(h - 1, y1); y++)
                    for (int x = Math.Max(1, x0); x < Math.Min(w - 1, x1); x++)
                    {
                        int k = (y * w + x) * 3;
                        sr += img[k]; sg += img[k + 1]; sb += img[k + 2]; n++;
                        double l0 = L(img, k), cl = L(img, k - 3), cr = L(img, k + 3), cu = L(img, k - w * 3), cdn = L(img, k + w * 3);
                        lap += Math.Abs(4 * l0 - cl - cr - cu - cdn);
                        double gxv = cr - cl, gyv = cdn - cu;
                        jxx += gxv * gxv; jyy += gyv * gyv; jxy += gxv * gyv;
                    }
                px += n;
                if (n == 0) continue;
                double mr = sr / n, mg = sg / n, mb = sb / n, ml = (mr + mg + mb) / 3;
                double green = mg / Math.Max(1e-3, mr + mg + mb) - 1.0 / 3;
                double tex = lap / n / Math.Max(0.05, ml * 3);
                double dj = jxx - jyy;
                double coh = Math.Sqrt(dj * dj + 4 * jxy * jxy) / Math.Max(1e-6, jxx + jyy);
                int ti = i * gx + j;
                tiles.Add(new CameraTile(ti, green, tex, coh, ml));
                if (ml < 0.12 || (ga >= _p.MaxGain * 0.98 && ml < 0.3)) continue; // too dark (or all noise) to say
                // logistic score fitted on simulated captures (grass vs everything else): after the gamma curve the
                // green chromaticity alone separates them; texture and straight parallel edges only nudge it
                double score = 180.6 * green - 2.46 * tex - 1.66 * coh - 4.84;
                labels[ti] = (sbyte)(score > 1 ? 1 : score < -1 ? 0 : -1);
                conf[ti] = (float)(MathUtil.Clamp(Math.Abs(score) / 3, 0, 1) * MathUtil.Clamp((ml - 0.12) / 0.25, 0.2, 1));
            }

        // thumbnail for the base station (80x60, box filtered)
        const int tw = CameraStill.ThumbWidth, thh = CameraStill.ThumbHeight;
        var thumb = new byte[tw * thh * 3];
        double fx = (double)w / tw, fy = (double)h / thh;
        for (int y = 0; y < thh; y++)
            for (int x = 0; x < tw; x++)
                for (int c = 0; c < 3; c++)
                {
                    double a = 0;
                    int m = 0;
                    for (int yy = (int)Math.Floor(y * fy); yy < (int)Math.Floor((y + 1) * fy); yy++)
                        for (int xx = (int)Math.Floor(x * fx); xx < (int)Math.Floor((x + 1) * fx); xx++)
                        {
                            a += img[(yy * w + xx) * 3 + c];
                            m++;
                        }
                    thumb[(y * tw + x) * 3 + c] = (byte)MathUtil.JsRound(a / m * 255);
                }

        // time on the ESP32 (estimates): grab with flash (2 frames to settle exposure), features, JPEG
        double tGrab = (w > 200 ? 0.05 : 0.03) * (led ? 2 : 1.3) + teNew;
        double tFeat = px * _p.CyclesPerPixel / 240e6 + w * h * 2 / 40e6;
        double tJpeg = tw * thh * 150 / 240e6;
        double tTot = tGrab + tFeat + tJpeg;
        Captures++;
        LastTime = time;
        BusyUntil = time + tTot;
        double pxAngle = _p.HorizontalFov / w;
        var full = new byte[img.Length];
        for (int i = 0; i < full.Length; i++) full[i] = (byte)MathUtil.JsRound(MathUtil.Clamp(img[i], 0, 1) * 255);
        Last = new CameraStill
        {
            Time = time, Width = w, Height = h, Image = full, Thumb = thumb, TilesX = gx, TilesY = gy, Labels = labels,
            Confidence = conf, Tiles = tiles.ToArray(), Gain = gain, Exposure = teNew, AnalogGain = ga, Led = led,
            BlurPx = wb.Length * teNew / pxAngle, SkewPx = Math.Abs(wb.Z) * ro / pxAngle, PixelsUsed = px,
            Timing = new CameraTiming(tGrab, tFeat, tJpeg, tTot), AtApex = inFlight, HeightAboveFoot = heightAboveFoot,
        };
        return Last;
    }

    private static double L(float[] img, int k) => (double)img[k] + img[k + 1] + img[k + 2];

    /// <summary>Cheap 3D hash 0..1 for surface texture. Reference: <c>hash3</c>.</summary>
    private static double Hash3(double x, double y, double z)
    {
        double h = Math.Sin(x * 127.1 + y * 311.7 + z * 74.7) * 43758.5453;
        return h - Math.Floor(h);
    }
}

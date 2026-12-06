using Saltopto.Base;
using Saltopto.Base.Mapping;
using Saltopto.Sim.Numerics;
using Xunit;

namespace Saltopto.Tests.Mapping;

/// <summary>The laser map's cell size is the minimum spacing of the cloud.</summary>
public class LaserMapSpacingTests
{
    private static int Fill(LaserMap m)
    {
        // a 20 cm square of surface sampled every 2 mm
        for (int i = 0; i < 100; i++)
            for (int j = 0; j < 100; j++)
                m.Add(new Vec3(i * 0.002, j * 0.002, 0.5));
        return m.Count;
    }

    [Fact]
    public void Coarser_cells_keep_fewer_points_of_the_same_surface()
    {
        int fine = Fill(new LaserMap()), coarse = Fill(new LaserMap(0.02));
        Assert.InRange(fine, 4000, 5000);   // 3 mm reference: ~11 per cm²
        Assert.InRange(coarse, 90, 130);    // 2 cm: one per 4 cm²
    }

    [Fact]
    public void The_base_station_uses_the_configured_spacing()
    {
        Assert.Equal(0.02, new BaseStation(new BaseStationParams(), MapBounds.Bunker).Laser.Resolution);
        Assert.Equal(LaserMap.ReferenceResolution, new BaseStation(new BaseStationParams { LaserSpacing = 0.003 }, MapBounds.Bunker).Laser.Resolution);
    }
}

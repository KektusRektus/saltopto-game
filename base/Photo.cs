using Saltopto.Sim.Numerics;
using Saltopto.Sim.Protocol;

namespace Saltopto.Base;

/// <summary>A camera still at the base station: the packet, where the map says it was taken, and when it arrived.</summary>
public sealed record Photo(CameraPacket Packet, Vec3 Position, Quat Attitude, double ReceivedAt);

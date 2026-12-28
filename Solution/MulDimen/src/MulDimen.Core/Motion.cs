namespace MulDimen.Core;

/// <summary>
/// 時刻だけで決まる姿勢（D-10）。時刻 t の姿勢は exp(t·W)·Start。
/// W は、すべての平面の回る速さをまとめた反対称行列で、平面の順番によらない。
/// </summary>
public sealed class Motion
{
    private readonly double[,] start;
    private readonly double[,] speed;

    public Motion(int dimension) : this(Rotation.Identity(dimension), new double[dimension, dimension]) { }

    private Motion(double[,] start, double[,] speed) => (this.start, this.speed) = (start, speed);

    public int Dimension => start.GetLength(0);

    /// <summary>軸 a から軸 b へ回る速さ（ラジアン毎秒）。</summary>
    public double Speed(int a, int b)
    {
        Rotation.CheckPlane(Dimension, a, b);
        return speed[b, a];
    }

    public double[,] At(double time) => Rotation.Multiply(Turned(speed, time), start);

    /// <summary>時刻 now の姿勢を変えずに、回る速さを変える。</summary>
    public Motion WithSpeed(int a, int b, double radiansPerSecond, double now)
    {
        Rotation.CheckPlane(Dimension, a, b);
        var changed = (double[,])speed.Clone();
        changed[b, a] = radiansPerSecond;
        changed[a, b] = -radiansPerSecond;
        return Through(At(now), changed, now);
    }

    /// <summary>時刻 now の姿勢を、軸 a から軸 b へ回す。回る速さは変えない。</summary>
    public Motion Turn(int a, int b, double radians, double now) =>
        Through(Rotation.Multiply(Rotation.InPlane(Dimension, a, b, radians), At(now)), speed, now);

    /// <summary>時刻 0 の姿勢を、回していない姿勢に戻す。回る速さは変えない。</summary>
    public Motion Aligned() => new(Rotation.Identity(Dimension), speed);

    /// <summary>時刻 now に、決めた姿勢になる動き。</summary>
    private static Motion Through(double[,] pose, double[,] speed, double now) =>
        new(Rotation.Orthonormalize(Rotation.Multiply(Turned(speed, -now), pose)), speed);

    private static double[,] Turned(double[,] speed, double time)
    {
        var w = (double[,])speed.Clone();
        for (var i = 0; i < w.GetLength(0); i++)
            for (var j = 0; j < w.GetLength(1); j++)
                w[i, j] *= time;
        return Rotation.Exp(w);
    }
}

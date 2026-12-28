namespace MulDimen.Core;

/// <summary>
/// 時刻だけで決まる姿勢（D-10）。時刻 t の姿勢は exp(t·W)·Start。
/// W は、すべての平面の回る速さをまとめた反対称行列で、平面の順番によらない。
/// </summary>
public sealed class Motion
{
    private readonly double[,] start;
    private readonly double[,] speed;
    private readonly Glide? glide;

    /// <summary>時刻 Begin から End にかけて、start の姿勢から、Turns をすべて行った姿勢へ動く。その前と後は止まっている。</summary>
    private sealed record Glide(IReadOnlyList<(int A, int B, double Radians)> Turns, double Begin, double End)
    {
        public double[,] At(double[,] start, double time)
        {
            var x = Math.Clamp((time - Begin) / (End - Begin), 0, 1);
            // 動き始めと終わりを滑らかにする。
            var part = x * x * x * (10 + x * (6 * x - 15));
            var pose = start;
            foreach (var (a, b, radians) in Turns)
                pose = Rotation.Multiply(Rotation.InPlane(start.GetLength(0), a, b, radians * part), pose);
            return pose;
        }
    }

    public Motion(int dimension) : this(Rotation.Identity(dimension)) { }

    /// <summary>決めた姿勢で止まっている動き。</summary>
    public Motion(double[,] pose) : this(pose, new double[pose.GetLength(0), pose.GetLength(0)]) { }

    private Motion(double[,] start, double[,] speed, Glide? glide = null) => (this.start, this.speed, this.glide) = (start, speed, glide);

    public int Dimension => start.GetLength(0);

    /// <summary>軸 a から軸 b へ回る速さ（ラジアン毎秒）。</summary>
    public double Speed(int a, int b)
    {
        Rotation.CheckPlane(Dimension, a, b);
        return speed[b, a];
    }

    public double[,] At(double time) => glide?.At(start, time) ?? Rotation.Multiply(Turned(speed, time), start);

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

    /// <summary>時刻 0 の姿勢を、決めた姿勢にする。回る速さは変えない。</summary>
    public Motion StartingAt(double[,] pose) => new(pose, speed);

    /// <summary>時刻 now の姿勢で止める。</summary>
    public Motion Stopped(double now) => new(At(now));

    /// <summary>
    /// 時刻 begin の姿勢から、end にかけて target の姿勢へ動いて止まる。
    /// 途中は、2つの姿勢の差を平面での回転に分け、すべての角度を同じ割合で進める。
    /// </summary>
    public Motion GlideTo(double[,] target, double begin, double end)
    {
        if (!(end > begin))
            throw new ArgumentException("着く時刻は、動き始める時刻より後にする");
        var from = At(begin);
        var turns = Rotation.Split(Rotation.Multiply(target, Rotation.Transpose(from)));
        return new(from, new double[Dimension, Dimension], new(turns, begin, end));
    }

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

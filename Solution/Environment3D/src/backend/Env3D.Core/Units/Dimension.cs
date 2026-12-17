namespace Env3D.Core.Units;

/// <summary>物理量の次元。長さ L・時間 T・質量 M・電流 I・温度 Θ の指数。</summary>
public readonly record struct Dimension(int L, int T, int M, int I = 0, int Theta = 0)
{
    public static readonly Dimension None = new(0, 0, 0);
    public static readonly Dimension Length = new(1, 0, 0);
    public static readonly Dimension Time = new(0, 1, 0);
    public static readonly Dimension Mass = new(0, 0, 1);
    public static readonly Dimension Velocity = new(1, -1, 0);
    public static readonly Dimension Acceleration = new(1, -2, 0);
    public static readonly Dimension Force = new(1, -2, 1);
    public static readonly Dimension Energy = new(2, -2, 1);
    public static readonly Dimension Density = new(-3, 0, 1);
    public static readonly Dimension Charge = new(0, 1, 0, 1);
    public static readonly Dimension Temperature = new(0, 0, 0, 0, 1);

    public static Dimension operator *(Dimension a, Dimension b) => new(a.L + b.L, a.T + b.T, a.M + b.M, a.I + b.I, a.Theta + b.Theta);
    public static Dimension operator /(Dimension a, Dimension b) => new(a.L - b.L, a.T - b.T, a.M - b.M, a.I - b.I, a.Theta - b.Theta);
}

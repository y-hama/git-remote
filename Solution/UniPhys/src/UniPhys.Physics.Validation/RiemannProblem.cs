namespace UniPhys.Physics.Validation;

/// <summary>隔膜で隔てた理想気体の、片側の状態。</summary>
public readonly record struct GasState(double Density, double Pressure, double Speed)
{
    public double Sound(double gamma) => Math.Sqrt(gamma * Pressure / Density);
}

/// <summary>静止した隔膜を外した後の理想気体の流れの厳密解。左へ膨張波、右へ衝撃波が進む場合だけを扱う（Sod の衝撃波管）。</summary>
public sealed record RiemannProblem(double Gamma, GasState Left, GasState Right)
{
    /// <summary>接触面の両側の密度、圧力と速さ、衝撃波の速さ。</summary>
    public (double LeftDensity, double RightDensity, double Pressure, double Speed, double ShockSpeed) Middle { get; } = Solve(Gamma, Left, Right);

    private static (double, double, double, double, double) Solve(double gamma, GasState left, GasState right)
    {
        double Expansion(double p) => left.Speed + 2 * left.Sound(gamma) / (gamma - 1) * (1 - Math.Pow(p / left.Pressure, (gamma - 1) / (2 * gamma)));
        double Shock(double p) => right.Speed + (p - right.Pressure) * Math.Sqrt(2 / ((gamma + 1) * right.Density) / (p + (gamma - 1) / (gamma + 1) * right.Pressure));
        // 膨張波と衝撃波の後の速さが一致する圧力を探す。
        var (low, high) = (right.Pressure, left.Pressure);
        for (var i = 0; i < 100; i++)
        {
            var middle = (low + high) / 2;
            if (Expansion(middle) > Shock(middle)) low = middle;
            else high = middle;
        }
        var ratio = (gamma - 1) / (gamma + 1);
        var density = right.Density * (low / right.Pressure + ratio) / (ratio * low / right.Pressure + 1);
        return (left.Density * Math.Pow(low / left.Pressure, 1 / gamma), density, low, Shock(low), right.Speed + (Shock(low) - right.Speed) * density / (density - right.Density));
    }

    /// <summary>隔膜からの距離 ÷ 時間が ratio の所の状態。</summary>
    public GasState At(double ratio)
    {
        var sound = Left.Sound(Gamma);
        if (ratio >= Middle.ShockSpeed)
            return Right;
        if (ratio >= Middle.Speed)
            return new(Middle.RightDensity, Middle.Pressure, Middle.Speed);
        if (ratio >= Middle.Speed - new GasState(Middle.LeftDensity, Middle.Pressure, 0).Sound(Gamma))
            return new(Middle.LeftDensity, Middle.Pressure, Middle.Speed);
        if (ratio <= Left.Speed - sound)
            return Left;
        var local = 2 / (Gamma + 1) * (sound + (Gamma - 1) / 2 * (Left.Speed - ratio));
        return new(Left.Density * Math.Pow(local / sound, 2 / (Gamma - 1)), Left.Pressure * Math.Pow(local / sound, 2 * Gamma / (Gamma - 1)), ratio + local);
    }
}

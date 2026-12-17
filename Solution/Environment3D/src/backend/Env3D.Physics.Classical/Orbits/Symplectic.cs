namespace Env3D.Physics.Classical.Orbits;

/// <summary>
/// シンプレクティック積分 (設計 06 §4、経路 B)。速度ベルレ (キック・ドリフト・キック、2 次) と、
/// それを 3 回重ねた吉田の 4 次 (Yoshida 1990)。保存力だけの系では長時間でもエネルギーが漂流しない。
/// </summary>
public static class Symplectic
{
    /// <summary>吉田の 4 次の重み。w1 = 1/(2 − 2^(1/3))、w0 = 1 − 2·w1。</summary>
    public static readonly double W1 = 1 / (2 - Math.Cbrt(2)), W0 = 1 - 2 * W1;

    /// <summary>速度ベルレで h だけ進める。加速度は前の段の終わりのものを使い回す。</summary>
    public static void VelocityVerlet(Particles p, IAccelerationField f, double h)
    {
        if (!p.AValid) { f.Accelerations(p, p.A); p.AValid = true; }
        int n = p.Count;
        double hh = 0.5 * h;
        for (int i = 0; i < n; i++)
        {
            p.V[i] += hh * p.A[i];
            p.X[i] += h * p.V[i];
        }
        f.Accelerations(p, p.A);
        for (int i = 0; i < n; i++) p.V[i] += hh * p.A[i];
    }

    /// <summary>吉田の 4 次で h だけ進める (速度ベルレを w1·h, w0·h, w1·h で 3 回)。</summary>
    public static void Yoshida4(Particles p, IAccelerationField f, double h)
    {
        VelocityVerlet(p, f, W1 * h);
        VelocityVerlet(p, f, W0 * h);
        VelocityVerlet(p, f, W1 * h);
    }
}

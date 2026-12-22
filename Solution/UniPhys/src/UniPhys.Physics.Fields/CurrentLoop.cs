using UniPhys.Core;

namespace UniPhys.Physics.Fields;

/// <summary>電磁気の定数（SI 単位）。</summary>
public static class Electromagnetism
{
    public const double LightSpeed = 299_792_458;
    /// <summary>真空の透磁率 μ₀ [N/A²]。</summary>
    public const double Permeability = 1.25663706127e-6;
    /// <summary>真空の誘電率 ε₀ [F/m]。</summary>
    public const double Permittivity = 1 / (Permeability * LightSpeed * LightSpeed);

    /// <summary>止まった電荷 charge が、そこから r だけ離れた所に作る電場 [V/m]。</summary>
    public static Vector3D Coulomb(double charge, Vector3D r) => r * (charge / (4 * Math.PI * Permittivity * Math.Pow(r.Length, 3)));
}

/// <summary>
/// 輪の形をした電流。電流が 1 A の時の場を、ビオ–サバールの法則を積分した式（楕円積分）で厳密に求める。
/// 棒磁石は、側面を回る電流の輪を重ねたものに等しい。
/// </summary>
/// <param name="Normal">輪の面に垂直な単位ベクトル。電流は、この向きに右ねじを進める向きに回る。</param>
/// <param name="Turns">巻き数。棒磁石では、輪1つが受け持つ磁化の強さ × 幅 [A]。</param>
public readonly record struct CurrentLoop(Vector3D Center, Vector3D Normal, double Radius, double Turns = 1)
{
    /// <summary>磁束密度 [T]。</summary>
    public Vector3D Magnetic(Vector3D point)
    {
        var (outward, rho, z) = Locate(point);
        var a = Radius;
        var far = (a + rho) * (a + rho) + z * z;
        double along, across;
        if (rho < 1e-5 * a)
        {
            var d = a * a + z * z;
            (along, across) = (Math.PI * a * a / Math.Pow(d, 1.5), 1.5 * Math.PI * a * a * z * rho / Math.Pow(d, 2.5));
        }
        else
        {
            var near = (a - rho) * (a - rho) + z * z;
            var (k, e, _) = Elliptic(4 * a * rho / far);
            var root = Math.Sqrt(far);
            along = (k + (a * a - rho * rho - z * z) / near * e) / root;
            across = z / (rho * root) * ((a * a + rho * rho + z * z) / near * e - k);
        }
        return (Normal * along + outward * across) * (Electromagnetism.Permeability * Turns / (2 * Math.PI));
    }

    /// <summary>たくさんの輪が作る磁束密度の和 [T]。</summary>
    public static Vector3D Sum(CurrentLoop[] loops, Vector3D point)
    {
        var total = Vector3D.Zero;
        foreach (var loop in loops)
            total += loop.Magnetic(point);
        return total;
    }

    /// <summary>ベクトルポテンシャル [T·m]。電流と同じ向きに回る。</summary>
    public Vector3D Potential(Vector3D point)
    {
        var (outward, rho, z) = Locate(point);
        if (rho == 0)
            return Vector3D.Zero;
        var far = (Radius + rho) * (Radius + rho) + z * z;
        var (_, _, difference) = Elliptic(4 * Radius * rho / far);
        return Vector3D.Cross(Normal, outward) * (Electromagnetism.Permeability * Turns / (4 * Math.PI) * Math.Sqrt(far) / rho * difference);
    }

    /// <summary>other に 1 A を流した時に、この輪を貫く磁束 × 巻き数 [Wb]。相互インダクタンス。</summary>
    public double Flux(CurrentLoop other)
    {
        var loop = this;
        return Around(p => Vector3D.Dot(other.Potential(p.Point), p.Along)) * Turns;

        double Around(Func<(Vector3D Point, Vector3D Along), double> value)
        {
            // 輪に沿う台形公式は、点を増やすと急に正確になる。結果が変わらなくなるまで倍にする。
            var before = double.NaN;
            for (var count = 16; ; count *= 2)
            {
                var sum = loop.Points(count).Sum(value);
                if (Math.Abs(sum - before) <= 1e-11 * Math.Abs(sum) || count >= 4096 || sum == 0 && before == 0)
                    return sum;
                before = sum;
            }
        }
    }

    /// <summary>この輪と other に 1 A ずつ流した時に、この輪が受ける力 [N] と、輪の中心のまわりのトルク [N·m]。</summary>
    public (Vector3D Force, Vector3D Torque) Push(CurrentLoop other, int count = 64)
    {
        var (force, torque) = (Vector3D.Zero, Vector3D.Zero);
        foreach (var (point, along) in Points(count))
        {
            var f = Vector3D.Cross(along, other.Magnetic(point)) * Turns;
            (force, torque) = (force + f, torque + Vector3D.Cross(point - Center, f));
        }
        return (force, torque);
    }

    /// <summary>自己インダクタンス [H]。</summary>
    /// <param name="thickness">丸い断面に一様に電流が流れる針金の半径。</param>
    public double SelfOfWire(double thickness) => Turns * Turns * Electromagnetism.Permeability * Radius * (Math.Log(8 * Radius / thickness) - 1.75);

    /// <summary>自己インダクタンス [H]。電流が、輪の軸の向きに幅 width の薄い帯を一様に流れる時。</summary>
    public double SelfOfStrip(double width) => Turns * Turns * Electromagnetism.Permeability * Radius * (Math.Log(8 * Radius / width) - 0.5);

    private IEnumerable<(Vector3D Point, Vector3D Along)> Points(int count)
    {
        var first = Vector3D.Cross(Normal, Math.Abs(Normal.X) < 0.6 ? Vector3D.UnitX : Vector3D.UnitY).Normalized();
        var second = Vector3D.Cross(Normal, first);
        for (var i = 0; i < count; i++)
        {
            var (sin, cos) = Math.SinCos(2 * Math.PI * (i + 0.5) / count);
            yield return (Center + (first * cos + second * sin) * Radius, (second * cos - first * sin) * (2 * Math.PI * Radius / count));
        }
    }

    private (Vector3D Outward, double Rho, double Z) Locate(Vector3D point)
    {
        var r = point - Center;
        var z = Vector3D.Dot(r, Normal);
        var flat = r - Normal * z;
        var rho = flat.Length;
        return (rho > 0 ? flat * (1 / rho) : Vector3D.Zero, rho, z);
    }

    /// <summary>完全楕円積分 K(m)、E(m) と、桁落ちの無い (2 − m)K − 2E。算術幾何平均で求める。</summary>
    private static (double K, double E, double Difference) Elliptic(double m)
    {
        // 針金の上ではちょうど 1 になり、値が発散する。
        var (a, b, power, sum) = (1.0, Math.Sqrt(Math.Max(1 - m, 1e-15)), 1.0, 0.0);
        while (true)
        {
            var c = (a - b) / 2;
            (a, b) = ((a + b) / 2, Math.Sqrt(a * b));
            power *= 2;
            sum += power * c * c;
            if (c < 1e-9 * a)
                break;
        }
        var k = Math.PI / (2 * a);
        return (k, k * (1 - (m + sum) / 2), k * sum);
    }
}

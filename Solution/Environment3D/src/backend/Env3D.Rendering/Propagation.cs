namespace Env3D.Rendering;

/// <summary>
/// 光線の状態 (設計 04 §6)。位置・向き (正規化) と、エネルギーの比 g (観測周波数 / 放出周波数。S04 では常に 1)。
/// 座標はカメラ中心。Segment は今までに返した区間の数。
/// </summary>
public struct RayState<TReal> where TReal : unmanaged
{
    public TReal Ox, Oy, Oz, Dx, Dy, Dz;
    public TReal EnergyRatio;
    public int Segment;
}

/// <summary>直線として扱える 1 区間。Length は区間の長さ (直線なら +∞)。</summary>
public struct Segment<TReal> where TReal : unmanaged
{
    public TReal Ox, Oy, Oz, Dx, Dy, Dz, Length;
}

/// <summary>
/// 光線の進み方 (設計 04 §6)。GPU カーネルでは構造体の型引数として差し替える (仮想呼び出しなし)。
/// S04 は直線 (<see cref="FlatPropagator"/>)。S10 で曲がった光線 (短い線分の連なり) を足す。
/// </summary>
public interface IRayPropagator<TReal> where TReal : unmanaged
{
    /// <summary>次の区間を返す。もう区間がなければ false (光線は無限遠へ抜けた)。</summary>
    bool NextSegment(ref RayState<TReal> ray, out Segment<TReal> seg);

    /// <summary>区間の終点まで物体に当たらなかったとき、光線の状態 (位置・向き・g) を終点の値に進める。</summary>
    void EndSegment(ref RayState<TReal> ray, in Segment<TReal> seg);
}

/// <summary>直線の光線 (平らな時空)。区間は 1 つで長さ無限。</summary>
public struct FlatPropagator : IRayPropagator<float>, IRayPropagator<double>
{
    public bool NextSegment(ref RayState<float> ray, out Segment<float> seg)
    {
        seg = new Segment<float> { Ox = ray.Ox, Oy = ray.Oy, Oz = ray.Oz, Dx = ray.Dx, Dy = ray.Dy, Dz = ray.Dz, Length = float.PositiveInfinity };
        if (ray.Segment > 0) return false;
        ray.Segment++;
        return true;
    }

    public void EndSegment(ref RayState<float> ray, in Segment<float> seg) { }

    public bool NextSegment(ref RayState<double> ray, out Segment<double> seg)
    {
        seg = new Segment<double> { Ox = ray.Ox, Oy = ray.Oy, Oz = ray.Oz, Dx = ray.Dx, Dy = ray.Dy, Dz = ray.Dz, Length = double.PositiveInfinity };
        if (ray.Segment > 0) return false;
        ray.Segment++;
        return true;
    }

    public void EndSegment(ref RayState<double> ray, in Segment<double> seg) { }
}

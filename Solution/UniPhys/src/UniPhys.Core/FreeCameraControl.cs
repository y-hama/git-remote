namespace UniPhys.Core;

/// <summary>自由カメラの操作。入力は画面上の移動量 [画素]。</summary>
public static class FreeCameraControl
{
    /// <summary>注視点を中心に回る。画面の短辺いっぱいのドラッグで半回転する。</summary>
    public static FreeCamera Orbit(FreeCamera c, double dx, double dy, int shortSide)
    {
        var k = Math.PI / shortSide;
        return c with
        {
            Azimuth = Math.IEEERemainder(c.Azimuth - dx * k, 2 * Math.PI),
            Elevation = Math.Clamp(c.Elevation + dy * k, -Math.PI / 2, Math.PI / 2),
        };
    }

    /// <summary>注視点にある物が、ポインタに付いて動くように平行移動する。</summary>
    public static FreeCamera Pan(FreeCamera c, double dx, double dy, int shortSide)
    {
        var k = 2 * Math.Tan(c.Fov / 2) * c.Distance / shortSide;
        var (sa, ca) = Math.SinCos(c.Azimuth);
        var (se, ce) = Math.SinCos(c.Elevation);
        var right = new Vector3D(-sa, ca, 0);
        var up = new Vector3D(-se * ca, -se * sa, ce);
        return c with { Target = c.Target - right * (dx * k) + up * (dy * k) };
    }

    /// <summary>向きを変えずに、見ている方向へ前後に、画面の右方向へ左右に動く。右と、前（画面の上方向）へ動く量を画素で渡す。</summary>
    public static FreeCamera Walk(FreeCamera c, double dx, double dy, int shortSide)
    {
        var k = 2 * Math.Tan(c.Fov / 2) * c.Distance / shortSide;
        var (sa, ca) = Math.SinCos(c.Azimuth);
        var (se, ce) = Math.SinCos(c.Elevation);
        var right = new Vector3D(-sa, ca, 0);
        var forward = new Vector3D(-ce * ca, -ce * sa, -se);
        return c with { Target = c.Target + right * (dx * k) - forward * (dy * k) };
    }

    /// <summary>注視点までの距離を変える。steps が正なら近づく。</summary>
    public static FreeCamera Zoom(FreeCamera c, double steps, SceneScale scale)
    {
        var unit = Units.CharacteristicLength(scale);
        return c with { Distance = Math.Clamp(c.Distance * Math.Pow(0.9, steps), 1e-3 * unit, 1e6 * unit) };
    }
}

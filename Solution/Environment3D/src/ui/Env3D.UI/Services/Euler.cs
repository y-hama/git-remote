namespace Env3D.UI.Services;

/// <summary>オイラー角 (度) と四元数 [x,y,z,w] の変換。Unity と同じく Z → X → Y の順に回す (q = qy · qx · qz)。</summary>
public static class Euler
{
    public static double[] ToQuat(double[] deg)
    {
        var x = deg[0] * Math.PI / 360; var y = deg[1] * Math.PI / 360; var z = deg[2] * Math.PI / 360;
        double cx = Math.Cos(x), sx = Math.Sin(x), cy = Math.Cos(y), sy = Math.Sin(y), cz = Math.Cos(z), sz = Math.Sin(z);
        double ax = cy * sx, ay = sy * cx, az = -sy * sx, aw = cy * cx;
        return [ax * cz + ay * sz, ay * cz - ax * sz, aw * sz + az * cz, aw * cz - az * sz];
    }

    public static double[] FromQuat(double[] q)
    {
        double x = q[0], y = q[1], z = q[2], w = q[3];
        var m12 = 2 * (y * z - w * x);
        var sxv = Math.Max(-1, Math.Min(1, -m12));
        var X = Math.Asin(sxv);
        double Y, Z;
        if (Math.Abs(sxv) < 0.9999999)
        {
            Y = Math.Atan2(2 * (x * z + w * y), 1 - 2 * (x * x + y * y));
            Z = Math.Atan2(2 * (x * y + w * z), 1 - 2 * (x * x + z * z));
        }
        else
        {
            Y = Math.Atan2(-2 * (x * z - w * y), 1 - 2 * (y * y + z * z));
            Z = 0;
        }
        static double D(double r) => r * 180 / Math.PI;
        return [D(X), D(Y), D(Z)];
    }
}

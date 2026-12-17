using Env3D.Core.Mathematics;
using Env3D.Core.Scene;
using Env3D.Geometry.Mesh;

namespace Env3D.Physics.Deformable.Bodies;

/// <summary>
/// 剛体の質量の性質 (設計 05 §2)。慣性は主軸系で持ち、主軸の向き (形の局所座標から見た回転) と、重心の位置 (形の局所座標) を添える。
/// 解析形状は主軸が局所軸に一致し重心は原点。メッシュは慣性行列を対角化する。
/// </summary>
public readonly record struct RigidMass(double Mass, Vec3d PrincipalInertia, Quatd PrincipalFrame, Vec3d CenterOfMass)
{
    public bool IsFinite => double.IsFinite(Mass) && Mass > 0;

    /// <param name="shape">拡大を焼き込んだ形。</param>
    /// <param name="mesh">形がメッシュのとき (拡大を焼き込んだもの)。</param>
    public static RigidMass Of(ShapeComponent shape, PhysicalMaterialComponent pm, MeshAsset? mesh = null)
    {
        if (shape.Kind == "mesh")
        {
            if (mesh is null) throw new ArgumentException("メッシュがありません");
            var mm = MeshMass.Compute(mesh);
            double rho = pm.Mass is double m0 ? m0 / mm.Volume : pm.Density;
            var (vals, frame) = Eigen.Symmetric(mm.Inertia * rho);
            return new RigidMass(rho * mm.Volume, vals, frame, mm.Centroid);
        }
        double mass = MassProperties.Mass(shape, pm);
        return new RigidMass(mass, MassProperties.Inertia(shape, pm), Quatd.Identity, Vec3d.Zero);
    }
}

/// <summary>3×3 対称行列の固有値分解 (ヤコビ法)。</summary>
public static class Eigen
{
    /// <summary>A = R diag(λ) Rᵀ となる λ と R (四元数) を返す。R の列が固有ベクトル (右手系)。</summary>
    public static (Vec3d Values, Quatd Frame) Symmetric(Mat3d a)
    {
        double[,] m = { { a.M00, a.M01, a.M02 }, { a.M10, a.M11, a.M12 }, { a.M20, a.M21, a.M22 } };
        double[,] v = { { 1, 0, 0 }, { 0, 1, 0 }, { 0, 0, 1 } };
        for (int sweep = 0; sweep < 50; sweep++)
        {
            double off = Math.Abs(m[0, 1]) + Math.Abs(m[0, 2]) + Math.Abs(m[1, 2]);
            double scale = Math.Abs(m[0, 0]) + Math.Abs(m[1, 1]) + Math.Abs(m[2, 2]);
            if (off <= 1e-15 * scale) break;
            for (int p = 0; p < 2; p++)
                for (int q = p + 1; q < 3; q++)
                {
                    if (m[p, q] == 0) continue;
                    double theta = (m[q, q] - m[p, p]) / (2 * m[p, q]);
                    double t = Math.Sign(theta == 0 ? 1 : theta) / (Math.Abs(theta) + Math.Sqrt(theta * theta + 1));
                    double c = 1 / Math.Sqrt(t * t + 1), s = t * c;
                    for (int k = 0; k < 3; k++)
                    {
                        double mkp = m[k, p], mkq = m[k, q];
                        m[k, p] = c * mkp - s * mkq; m[k, q] = s * mkp + c * mkq;
                    }
                    for (int k = 0; k < 3; k++)
                    {
                        double mpk = m[p, k], mqk = m[q, k];
                        m[p, k] = c * mpk - s * mqk; m[q, k] = s * mpk + c * mqk;
                    }
                    for (int k = 0; k < 3; k++)
                    {
                        double vkp = v[k, p], vkq = v[k, q];
                        v[k, p] = c * vkp - s * vkq; v[k, q] = s * vkp + c * vkq;
                    }
                }
        }
        // 右手系にする
        double det = v[0, 0] * (v[1, 1] * v[2, 2] - v[1, 2] * v[2, 1]) - v[0, 1] * (v[1, 0] * v[2, 2] - v[1, 2] * v[2, 0]) + v[0, 2] * (v[1, 0] * v[2, 1] - v[1, 1] * v[2, 0]);
        if (det < 0) for (int k = 0; k < 3; k++) v[k, 2] = -v[k, 2];
        var r = new Mat3d(v[0, 0], v[0, 1], v[0, 2], v[1, 0], v[1, 1], v[1, 2], v[2, 0], v[2, 1], v[2, 2]);
        return (new Vec3d(m[0, 0], m[1, 1], m[2, 2]), Quatd.FromMatrix(r));
    }
}

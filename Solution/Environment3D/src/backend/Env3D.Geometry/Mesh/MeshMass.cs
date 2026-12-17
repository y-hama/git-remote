using Env3D.Core.Mathematics;

namespace Env3D.Geometry.Mesh;

/// <summary>
/// 閉じた三角形メッシュの体積・重心・慣性 (密度 1、中実)。原点と各三角形が作る符号付き四面体の和で求める
/// (四面体の共分散行列。Tonon 2004 / Blow &amp; Binstock 2004)。三角形の向きは外向き (反時計回り) を仮定する。
/// </summary>
public readonly record struct MeshMass(double Volume, Vec3d Centroid, Mat3d Inertia)
{
    public static MeshMass Compute(MeshAsset mesh)
    {
        var v = mesh.Vertices; var idx = mesh.Indices;
        double vol = 0; Vec3d first = Vec3d.Zero;
        // 共分散 C = Σ det · A C_can Aᵀ、C_can = 1/120 [[2,1,1],[1,2,1],[1,1,2]]
        double cxx = 0, cyy = 0, czz = 0, cxy = 0, cxz = 0, cyz = 0;
        for (int t = 0; t + 2 < idx.Length; t += 3)
        {
            Vec3d a = v[idx[t]], b = v[idx[t + 1]], c = v[idx[t + 2]];
            double det = Vec3d.Dot(a, Vec3d.Cross(b, c));
            vol += det / 6;
            first += (a + b + c) * (det / 24);
            Vec3d s = a + b + c;
            double f = det / 120;
            cxx += f * (a.X * a.X + b.X * b.X + c.X * c.X + s.X * s.X);
            cyy += f * (a.Y * a.Y + b.Y * b.Y + c.Y * c.Y + s.Y * s.Y);
            czz += f * (a.Z * a.Z + b.Z * b.Z + c.Z * c.Z + s.Z * s.Z);
            cxy += f * (a.X * a.Y + b.X * b.Y + c.X * c.Y + s.X * s.Y);
            cxz += f * (a.X * a.Z + b.X * b.Z + c.X * c.Z + s.X * s.Z);
            cyz += f * (a.Y * a.Z + b.Y * b.Z + c.Y * c.Z + s.Y * s.Z);
        }
        if (!(vol > 0)) throw new InvalidDataException("メッシュが閉じていないか、裏返っています (体積が正になりません)");
        var g = first * (1 / vol);
        // 重心へ平行移動: C' = C − V g gᵀ
        cxx -= vol * g.X * g.X; cyy -= vol * g.Y * g.Y; czz -= vol * g.Z * g.Z;
        cxy -= vol * g.X * g.Y; cxz -= vol * g.X * g.Z; cyz -= vol * g.Y * g.Z;
        double tr = cxx + cyy + czz;
        var inertia = new Mat3d(tr - cxx, -cxy, -cxz, -cxy, tr - cyy, -cyz, -cxz, -cyz, tr - czz);
        return new MeshMass(vol, g, inertia);
    }
}

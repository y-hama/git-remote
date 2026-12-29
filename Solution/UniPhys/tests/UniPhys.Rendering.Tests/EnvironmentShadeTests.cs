using UniPhys.Core;

namespace UniPhys.Rendering.Tests;

/// <summary>周りの光の、遮られない時に面を照らす量の表。</summary>
public class EnvironmentShadeTests
{
    [Fact]
    public void Unshadowed_table_matches_direct_integration_for_a_bright_window()
    {
        const int width = 96, height = 48;
        static Vector3D Radiance(Vector3D d) => Vector3D.One * (d.Z > 0 ? 0.3 : 0.1) + Vector3D.One * (d.X > 0.9 && d.Z > 0 ? 20 : 0);
        var map = EnvironmentMap.Create(width, height, Radiance);
        var data = map.Data;
        var count = width * height;
        // 表の行は天頂から真下まで32、列は64。
        foreach (var (row, column) in new[] { (0, 0), (8, 0), (16, 0), (16, 32), (24, 16), (31, 0) })
        {
            var (theta, phi) = (Math.PI * row / 31, 2 * Math.PI * column / 64);
            var n = new Vector3D(Math.Sin(theta) * Math.Cos(phi), Math.Sin(theta) * Math.Sin(phi), Math.Cos(theta));
            var sum = 0.0;
            for (var y = 0; y < height; y++)
                for (var x = 0; x < width; x++)
                {
                    var (t, p) = (Math.PI * (y + 0.5) / height, 2 * Math.PI * (x + 0.5) / width);
                    var facing = Math.Max(0, n.X * Math.Sin(t) * Math.Cos(p) + n.Y * Math.Sin(t) * Math.Sin(p) + n.Z * Math.Cos(t));
                    var solid = Math.Sin(t) * (Math.PI / height) * (2 * Math.PI / width);
                    sum += data[3 * (y * width + x)] * facing * solid / Math.PI;
                }
            var table = data[count * 3 + height + count + 3 * (row * 64 + column)];
            Assert.InRange(table, sum - 0.01 * sum - 0.002, sum + 0.01 * sum + 0.002);
        }
        // 上を向いた面は、そろえた通り 1。
        Assert.InRange(data[count * 3 + height + count], 0.99f, 1.01f);
    }
}

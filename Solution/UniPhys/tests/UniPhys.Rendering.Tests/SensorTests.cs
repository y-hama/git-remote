namespace UniPhys.Rendering.Tests;

/// <summary>撮像素子の雑音の平均と分散。</summary>
public class SensorTests
{
    [Theory]
    [InlineData(0.002f)]  // 電子が少ない（ポアソン分布をそのまま引く）。
    [InlineData(0.4f)]    // 多い（正規分布）。
    public void Noise_has_the_mean_and_variance_of_shot_and_read_noise(float light)
    {
        const float electrons = 2000, read = 3;
        const int count = 100_000;
        double sum = 0, squares = 0;
        for (var i = 0; i < count; i++)
        {
            var value = Sensor.Read(new(light, light, light), electrons, read, Sensor.Seed((uint)i, 7)).Y * electrons;
            (sum, squares) = (sum + value, squares + value * value);
        }
        var mean = sum / count;
        var variance = squares / count - mean * mean;
        var expected = light * electrons;
        // 電子が少ないと、負の値を 0 にする分だけ平均が上がる。
        Assert.InRange(mean, expected * 0.99, expected * 1.01 + 0.4);
        Assert.InRange(variance, (expected + read * read) * (light < 0.01f ? 0.75 : 0.97), (expected + read * read) * 1.03);
    }
}

namespace UniPhys.Compute.Tests;

public class ComputeDevicesTests
{
    [Fact]
    public void Cpu_serves_every_role_without_gpu()
    {
        using var devices = new ComputeDevices(cpuOnly: true);
        var cpu = Assert.Single(devices.Devices);
        Assert.True(cpu.IsUsable);
        Assert.InRange(cpu.MemoryBytes, 1, 1L << 50);
        Assert.All(Enum.GetValues<DeviceRole>(), r => Assert.Equal(cpu, devices.DeviceFor(r)));
        Assert.False(devices.Assign(DeviceRole.Physics, "Cuda:missing"));
        Assert.Equal(cpu, devices.DeviceFor(DeviceRole.Physics));
    }

    [Fact]
    public void Default_enumeration_always_finds_a_usable_device()
    {
        using var devices = new ComputeDevices();
        Assert.True(devices.DeviceFor(DeviceRole.Physics).IsUsable);
    }

    [Fact]
    public void Benchmark_reports_positive_values_and_cpu_tier()
    {
        using var devices = new ComputeDevices(cpuOnly: true);
        var result = DeviceBenchmark.Run(devices.AcceleratorFor(DeviceRole.Physics), 4096);
        Assert.True(result is { Fp32Gflops: > 0, Fp64Gflops: > 0, BandwidthGBps: > 0 });
        Assert.Equal(PerformanceTier.Cpu, DeviceBenchmark.Classify(devices.Devices[0], result));
    }
}

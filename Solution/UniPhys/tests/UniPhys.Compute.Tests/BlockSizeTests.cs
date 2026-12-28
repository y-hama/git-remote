namespace UniPhys.Compute.Tests;

public class BlockSizeTests
{
    [Theory]
    [InlineData(100_000, 20_000, 1, 1)]
    [InlineData(10_000, 1_000_000, 1, 25)]
    [InlineData(100_000, 1_000_000, 1, 3)]
    [InlineData(100_000, 1_000_000, 7, 7)]
    public void Fills_the_device_without_making_more_partial_values_than_needed(long threads, long cells, int records, int size) =>
        Assert.Equal(size, BlockSize.Gpu(threads, cells, records));

    [Fact]
    public void CPU_uses_one_call_per_block_of_256()
    {
        using var devices = new ComputeDevices(cpuOnly: true);
        Assert.Equal(BlockSize.Cpu, BlockSize.For(devices.AcceleratorFor(DeviceRole.Physics), 1_000_000, 7));
    }
}

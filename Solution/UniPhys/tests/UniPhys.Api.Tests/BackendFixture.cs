using Grpc.Net.Client;
using Microsoft.AspNetCore.Hosting;
using Microsoft.AspNetCore.Mvc.Testing;
using UniPhys.Contracts;

// どのテストもシミュレータを丸ごと動かして全部のコアを使うので、同時に動かすと時間切れになる。
[assembly: CollectionBehavior(DisableTestParallelization = true)]

namespace UniPhys.Api.Tests;

/// <summary>テストごとに新しいバックエンドを CPU で起動する。</summary>
public sealed class Backend : IDisposable
{
    /// <summary>用意したシーンと、見本のグループを置いたフォルダ。</summary>
    internal static string Scenes
    {
        get
        {
            var root = new DirectoryInfo(AppContext.BaseDirectory);
            while (!File.Exists(Path.Combine(root!.FullName, "UniPhys.slnx")))
                root = root.Parent;
            return Path.Combine(root.FullName, "scenes");
        }
    }

    private readonly WebApplicationFactory<Program> factory = new WebApplicationFactory<Program>().WithWebHostBuilder(b => b.UseSetting("cpu", "true").UseSetting("folder", Scenes)
        // 利用者のフォルダを使わないようにする。
        .UseSetting("parts", Path.Combine(Path.GetTempPath(), "uniphys-api-parts")));
    private readonly GrpcChannel channel;

    public Backend()
    {
        channel = GrpcChannel.ForAddress(factory.Server.BaseAddress, new() { HttpHandler = factory.Server.CreateHandler(), MaxReceiveMessageSize = null });
        Scene = new(channel);
        Simulation = new(channel);
        View = new(channel);
        Stream = new(channel);
        Devices = new(channel);
        Output = new(channel);
        Learning = new(channel);
    }

    public SceneService.SceneServiceClient Scene { get; }
    public SimulationService.SimulationServiceClient Simulation { get; }
    public ViewService.ViewServiceClient View { get; }
    public StreamService.StreamServiceClient Stream { get; }
    public DeviceService.DeviceServiceClient Devices { get; }
    public OutputService.OutputServiceClient Output { get; }
    public LearningService.LearningServiceClient Learning { get; }

    public async Task<Result> Edit(bool allowReset, params EditItem[] edits)
    {
        var scene = await Scene.GetSceneAsync(new());
        return await Scene.EditAsync(new() { Edits = { edits }, BaseRevision = scene.Revision, AllowReset = allowReset });
    }

    /// <summary>形状を持つ物体を原点に置く。</summary>
    public async Task<string> AddShape(string kind = "sphere")
    {
        var id = Guid.NewGuid().ToString();
        var result = await Edit(false,
            new EditItem { AddNode = new() { Id = id, Name = kind, Traits = { "shape" } } },
            new EditItem { SetProperty = new() { Id = id, Trait = "shape", Property = "kind", Value = new() { Text = kind } } });
        Assert.Equal(Status.Applied, result.Status);
        return id;
    }

    public void Dispose()
    {
        channel.Dispose();
        factory.Dispose();
    }
}

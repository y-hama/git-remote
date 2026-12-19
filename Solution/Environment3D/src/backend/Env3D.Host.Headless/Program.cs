// Env3D.Host.Headless: 開発・テスト用のコンソールホスト。
// 使い方: Env3D.Host.Headless [--port 5170] [--device auto|cuda|opencl|cpu] 
using Env3D.Server;

var options = AppOptions.Parse(args, defaultPort: 5170);
await using var app = await AppComposition.StartAsync(options, [new Env3D.Physics.Deformable.Bodies.BodiesModule(), new Env3D.Physics.Electromagnetism.ElectromagnetismModule(), new Env3D.Physics.Statistical.StatisticalModule(), new Env3D.Physics.Fluid.FluidModule(), new Env3D.Physics.Relativity.Scene.RelativityModule()]);
Console.WriteLine($"Env3D: {app.Url}  (デバイス: {app.Device.Kind} {app.Device.Name}, 画面: 同じポートで配信)");
Console.WriteLine("終了するには Ctrl+C");
var done = new TaskCompletionSource();
Console.CancelKeyPress += (_, e) => { e.Cancel = true; done.TrySetResult(); };
await done.Task;

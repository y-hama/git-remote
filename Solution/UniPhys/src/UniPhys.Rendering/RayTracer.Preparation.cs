using ILGPU;
using ILGPU.Runtime;
using UniPhys.Compute;
using UniPhys.Core;

namespace UniPhys.Rendering;

/// <summary>
/// 画面を描き始める前の準備。GPU では、光線を追うカーネルの変換に、初めの1回は分の単位の時間がかかる。
/// その間も画面を黒いままにしないように、重い準備（<see cref="PrepareSmoothing"/> と作成）と、軽い絵（<see cref="GuidePreview"/>）を分ける。
/// </summary>
public sealed partial class RayTracer
{
    /// <summary>
    /// 画面の初めの画像で使うカーネル（輪郭を滑らかにする、ざらついた面の映り込みのノイズを除く、間接光）を、描く前に読み込む。
    /// 呼ばなければ初めに使う時に読み込み、GPU ではその変換の間、描画のスレッドが止まる。
    /// </summary>
    public void PrepareSmoothing()
    {
        LoadGlossKernels();
        LoadSoftenKernels();
        LoadBounceKernels();
        LoadTemporalKernels();
        mark ??= accelerator.LoadKernel<int, CameraData, ArrayView<ShapeData>, ArrayView<BvhNode>, ArrayView<TriangleData>, ArrayView<uint>, ArrayView<int>, ArrayView<int>>(MarkBlock);
        supersample ??= accelerator.LoadKernel<int, CameraData, ArrayView<ShapeData>, ArrayView<LightData>, ArrayView<BvhNode>, ArrayView<TriangleData>, ArrayView<float>, ArrayView<int>, ArrayView<uint>, ArrayView<Float3>>(SupersampleBlock);
    }

    /// <summary>物体を描かず、グリッドと軸だけを描く。光線を追わないので、すぐに使える。物体が無いシーンでは、<see cref="Render"/> と同じ絵になる。</summary>
    public sealed class GuidePreview(Accelerator accelerator) : IDisposable
    {
        private readonly Action<Index1D, int, CameraData, GuideData, ArrayView<float>, ArrayView<Float3>, ArrayView<uint>> guide =
            accelerator.LoadKernel<int, CameraData, GuideData, ArrayView<float>, ArrayView<Float3>, ArrayView<uint>>(GuideBlock);
        private readonly int blockSize = accelerator.AcceleratorType == AcceleratorType.CPU ? CpuBlockSize : 1;
        private MemoryBuffer1D<uint, Stride1D.Dense>? color;
        private MemoryBuffer1D<float, Stride1D.Dense>? depth;
        private MemoryBuffer1D<Float3, Stride1D.Dense>? normal;

        public Image Render(Scene scene, Camera camera, int width, int height, byte[]? reuse = null)
        {
            var pixels = width * height;
            if (color?.Length != pixels)
            {
                Dispose();
                color = accelerator.Allocate1D<uint>(pixels);
                depth = accelerator.Allocate1D<float>(pixels);
                normal = accelerator.Allocate1D<Float3>(pixels);
            }
            // 何にも当たらなかった画面と同じ、黒くて奥行きの無い画素から始める。
            color.View.CopyFromCPU(Enumerable.Repeat(Pack(new(0f, 0f, 0f)), pixels).ToArray());
            depth!.View.CopyFromCPU(Enumerable.Repeat(Intersection.Miss, pixels).ToArray());
            normal!.MemSetToZero();
            if (scene.View.ShowGrid || scene.View.ShowAxes)
                guide((pixels + blockSize - 1) / blockSize, blockSize, new CameraData(camera, width, height), GuideData.Create(scene.View, camera), depth!.View, normal!.View, color.View);
            accelerator.Synchronize();
            var packed = color.GetAsArray1D();
            var bytes = reuse?.Length == pixels * 4 ? reuse : new byte[pixels * 4];
            Buffer.BlockCopy(packed, 0, bytes, 0, bytes.Length);
            return new(width, height, bytes);
        }

        public void Dispose()
        {
            color?.Dispose();
            depth?.Dispose();
            normal?.Dispose();
        }
    }
}

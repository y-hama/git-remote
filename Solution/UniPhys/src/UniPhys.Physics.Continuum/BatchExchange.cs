using System.Numerics;
using ILGPU;
using ILGPU.Runtime;

namespace UniPhys.Physics.Continuum;

/// <summary>関節1つへの行動。</summary>
public struct JointGoal
{
    /// <summary>目標の角度 [rad]（スライドでは距離 [m]）。トルクだけを与える関節では使わない。</summary>
    public float Angle;
    /// <summary>出してよいトルク [N·m] の上限。トルクだけを与える関節では、加えるトルク。スライドでは力 [N]。</summary>
    public float Torque;
}

/// <summary>行動の受け方。</summary>
public enum JointControl
{
    /// <summary>目標の角度を、出してよいトルクの範囲で追う。</summary>
    Angle,
    /// <summary>トルクを加えるだけ。</summary>
    Torque,
}

/// <summary>学習などのために、RigidBatch の状態を、デバイスのメモリの中だけで読み書きするカーネル。</summary>
internal static class BatchExchange<T, TReal> where T : unmanaged, INumber<T> where TReal : struct, IReal<T>
{
    /// <summary>1つの姿勢を表す数。位置3つと、四元数 x, y, z, w。</summary>
    public const int PoseSize = 7;

    /// <summary>項目 i が置かれている番号。</summary>
    private static long Index(in BatchData<T> d, int world, int i, int size) => d.Mixed != 0 ? (long)i * d.Worlds + world : (long)world * size + i;

    /// <summary>姿勢を、[世界][物] の順に書く。</summary>
    /// <param name="slots">書く順に並べた、物の計算での番号。</param>
    public static void Poses(Index1D index, BatchData<T> d, ArrayView<int> slots, ArrayView<float> to)
    {
        int world = index / slots.IntLength, k = index % slots.IntLength;
        var at = d.At.MotionAt + slots[k] * BatchSize.Motion;
        var from = index * PoseSize;
        for (var i = 0; i < 3; i++)
            // 位置の端数も足してから、FP32 にする。
            to[from + i] = TReal.ToFloat(d.State[Index(d, world, at + i, d.At.StateSize)] + d.State[Index(d, world, at + 3 + i, d.At.StateSize)]);
        for (var i = 0; i < 4; i++)
            to[from + 3 + i] = TReal.ToFloat(d.State[Index(d, world, at + 6 + i, d.At.StateSize)]);
    }

    /// <summary>印の付いた世界を、時刻0に戻す。</summary>
    public static void Restore(Index1D world, BatchData<T> d, ArrayView<int> marked, ArrayView<T> first, ArrayView<int> firstWhole, ArrayView<T> firstOrders)
    {
        if (marked[world] == 0)
            return;
        for (var i = 0; i < d.At.StateSize; i++)
            d.State[Index(d, world, i, d.At.StateSize)] = first[i];
        for (var i = 0; i < d.At.StateWholeSize; i++)
            d.StateWhole[Index(d, world, i, d.At.StateWholeSize)] = firstWhole[i];
        var orders = d.At.Bodies * BatchSize.Order;
        for (var i = 0; i < orders; i++)
            d.Orders[Index(d, world, i, orders)] = firstOrders[i];
    }

    /// <summary>行動を、関節のモーターへの指示にする。goals は [世界][関節] の順。</summary>
    /// <param name="slots">関節ごとの、計算での番号と、受け方（JointControl）。</param>
    /// <param name="limits">関節ごとの、角度を追う速さと、トルクの上限。</param>
    public static void Command(Index1D index, BatchData<T> d, ArrayView<int> slots, ArrayView<float> limits, ArrayView<JointGoal> goals)
    {
        var count = slots.IntLength / 2;
        int world = index / count, k = index % count;
        var at = slots[k * 2] * BatchSize.Order;
        var size = d.At.Bodies * BatchSize.Order;
        var goal = goals[index];
        float fastest = limits[k * 2], most = limits[k * 2 + 1];
        var push = slots[k * 2 + 1] == (int)JointControl.Torque;
        var torque = goal.Torque < -most ? -most : goal.Torque > most ? most : goal.Torque;
        var strength = torque < 0 ? push ? -torque : 0 : torque;
        d.Orders[Index(d, world, at, size)] = TReal.From(push ? BatchStep<T, TReal, KernelMemory>.Pushing : BatchStep<T, TReal, KernelMemory>.Placing);
        d.Orders[Index(d, world, at + 1, size)] = TReal.FromFloat(push ? torque : goal.Angle);
        d.Orders[Index(d, world, at + 2, size)] = TReal.FromFloat(push ? 0 : fastest);
        d.Orders[Index(d, world, at + 7, size)] = TReal.FromFloat(strength);
    }
}

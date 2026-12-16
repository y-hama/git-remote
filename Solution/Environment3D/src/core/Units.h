// 単位系。内部計算は幾何学単位系 (G = c = 1) を基本とする。
// 長さ・時間・質量はすべて「長さ」の次元に揃う。SI との変換はここに集約する。
#pragma once

namespace env3d::units {

// SI 物理定数 (CODATA 2018)
constexpr double G_SI = 6.67430e-11;      // m^3 kg^-1 s^-2
constexpr double C_SI = 299792458.0;      // m/s
constexpr double MSUN_SI = 1.98847e30;    // kg

// 幾何学単位系での定数
constexpr double G = 1.0;
constexpr double C = 1.0;

// 質量 [kg] -> 幾何学単位の長さ [m] (GM/c^2)
constexpr double MassToLength(double kg) { return kg * G_SI / (C_SI * C_SI); }
// 時間 [s] -> 幾何学単位の長さ [m] (ct)
constexpr double TimeToLength(double s) { return s * C_SI; }

} // namespace env3d::units

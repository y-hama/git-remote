namespace Env3D.Core.Units;

/// <summary>物理定数 (SI, CODATA 2018)。</summary>
public static class Constants
{
    public const double G = 6.67430e-11;                 // m^3 kg^-1 s^-2
    public const double C = 299_792_458.0;               // m/s (定義値)
    public const double KB = 1.380649e-23;               // J/K (定義値)
    public const double ElementaryCharge = 1.602176634e-19; // C (定義値)
    public const double Epsilon0 = 8.8541878128e-12;     // F/m
    public const double Mu0 = 1.25663706212e-6;          // N/A^2
    public const double SigmaSB = 5.670374419e-8;        // W m^-2 K^-4
    public const double ElectronMass = 9.1093837015e-31; // kg
    public const double ProtonMass = 1.67262192369e-27;  // kg
    public const double SolarMass = 1.98847e30;          // kg
    public const double StandardGravity = 9.80665;       // m/s^2 (定義値)
}

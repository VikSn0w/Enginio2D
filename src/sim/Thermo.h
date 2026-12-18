#pragma once

namespace sim {

// ---------------------------------------------------------------------------
// Working fluid.
//
// The charge is a two-component mixture of unburned air/fuel and burned
// products, each with a temperature-dependent specific heat. A constant-gamma
// model overestimates peak pressure badly - gamma really falls from ~1.40 cold
// to ~1.22 at flame temperature - so internal energy is integrated as
//
//     u(T) = a (T - T0) + b/2 (T - T0)^2 ,  cv(T) = a + b (T - T0)
//
// which inverts to a temperature in closed form.
// ---------------------------------------------------------------------------
struct Thermo {
    static constexpr double R    = 287.0;    // J/(kg K)
    static constexpr double T0   = 300.0;
    static constexpr double pAmb = 101325.0; // Pa
    static constexpr double tAmb = 293.0;    // K

    // cv coefficients: unburned (air-like) and burned products.
    static constexpr double cvU0 = 718.0, cvUk = 0.105;
    static constexpr double cvB0 = 880.0, cvBk = 0.190;

    // Used only by the compressible-flow function, which is barely sensitive
    // to it.
    static constexpr double gammaFlow = 1.35;

    static double cvA(double y) { return cvU0 + (cvB0 - cvU0) * y; }
    static double cvB(double y) { return cvUk + (cvBk - cvUk) * y; }

    // Specific internal energy at T for a mixture with burned fraction y.
    static double energy(double T, double y) {
        const double x = T - T0;
        return cvA(y) * x + 0.5 * cvB(y) * x * x;
    }
    // Inverse of energy(): temperature from specific internal energy.
    static double temperature(double e, double y);
    static double enthalpy(double T, double y) { return energy(T, y) + R * T; }
};

} // namespace sim

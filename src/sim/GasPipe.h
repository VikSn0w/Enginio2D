#pragma once
#include "sim/Thermo.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>

namespace sim {

// ---------------------------------------------------------------------------
// A runner, solved as a pipe.
//
// One-dimensional unsteady gas dynamics - the Euler equations for a duct of
// constant section, with wall friction and wall heat transfer as sources -
// integrated on a row of finite volumes with an HLL flux and second-order
// MUSCL-Hancock reconstruction. It replaces a lumped
// column plus one delayed echo, which placed the first reflection correctly
// and nothing after it: here every wave, its reflections off both ends, the
// way it steepens and the way it decays come out of the same conservation
// laws, so a pipe's length, diameter and temperature tune it on their own.
//
// Cell 0 is the valve end. Its outer face is the head: a wall with a hole in
// it, the valve. The flow through that face is solved as a boundary condition,
// the way a 1D engine code does it: the valve is a compressible orifice, the
// pipe answers along its incoming characteristic, and the face velocity is
// the one at which the two agree. That makes the flow at the port a property
// of the valve and the pipe, not of how big the first cell happens to be.
// The last cell's outer face opens into a reservoir - the
// plenum or the collector - through a pressure boundary: it flows out at the
// reservoir's pressure, and in from the reservoir's total pressure and
// temperature. Everything that crosses that face is returned, so the
// reservoir's own books balance exactly.
//
// The gas is the same two-component, variable-cv mixture the cylinders use,
// so energy carried between a cylinder and a pipe means the same thing on both
// sides and nothing jumps in temperature at the port.
// ---------------------------------------------------------------------------

// The state a pipe sees at its open end.
struct GasReservoir {
    double p = Thermo::pAmb;
    double T = Thermo::tAmb;
    double y = 0.0;
};

// What crossed an end during a step. At the open end positive is out of the
// pipe and into the reservoir; at the valve, positive is into the cylinder.
struct PipeTransfer {
    double mass = 0.0, energy = 0.0, burned = 0.0;
};

// The cylinder side of the valve, held for the duration of a pipe step.
struct ValveSide {
    double area = 0.0;          // m^2, effective (discharge coefficient included)
    double p = Thermo::pAmb, T = Thermo::tAmb, y = 0.0;
    double mass = 1.0;          // kg in the cylinder, to bound one step's flow
};

// Compressible orifice flow, kg/s, from the upstream stagnation state to the
// downstream static pressure; zero if the pressures do not drive it that way.
double orificeFlow(double pUp, double tUp, double pDown, double area);

class GasPipe {
public:
    static constexpr std::size_t kMaxCells = 40;
    // Cell length and Courant number. 30 mm cells with a second-order scheme
    // land within about 4% of 6 mm ones on a full dyno sweep; finer costs time
    // the audio thread does not have. MUSCL-Hancock is stable up to a Courant
    // number of one.
    static constexpr double kCell    = 0.030;
    static constexpr double kCourant = 0.9;

    void configure(double length, double area, double darcy, double zeta,
                   double T, double y) {
        m_length = std::max(0.05, length);
        m_area   = std::max(2.0e-5, area);
        m_dia    = std::sqrt(4.0 * m_area / 3.14159265358979323846);
        m_n  = std::clamp<std::size_t>(static_cast<std::size_t>(std::lround(m_length / kCell)),
                                       4, kMaxCells);
        m_dx = m_length / static_cast<double>(m_n);
        m_vol = m_area * m_dx;
        // Darcy friction along the wall, plus whatever form loss the design
        // carries (bends, an entry that is not a bellmouth), spread along the
        // length because a 1D pipe has nowhere else to put it.
        m_loss = std::max(0.0, darcy) / m_dia + std::max(0.0, zeta) / m_length;
        reset(T, y);
    }

    void reset(double T, double y) {
        const double rho = Thermo::pAmb / (Thermo::R * T);
        for (std::size_t i = 0; i < m_n; ++i) {
            m_m[i]  = rho * m_vol;
            m_mu[i] = 0.0;
            m_E[i]  = m_m[i] * Thermo::energy(T, y);
            m_b[i]  = m_m[i] * y;
        }
        m_acc = 0.0;
        m_stable = 1.0e-5;
        m_meanP = Thermo::pAmb;
        m_meanT = T;
    }

    // Advance by dt, with the valve open onto the cylinder state v and the far
    // end open into r. What went through the valve is added to valveOut
    // (positive into the cylinder) and what left through the open end is
    // returned. coolPerKg is taken out of whatever comes in from the
    // reservoir, which is where a port injector's fuel evaporates. With
    // wallTemp above zero the gas also loses heat to a wall at that
    // temperature, and heatOut collects it, in joules.
    //
    // The engine steps far finer than a pipe needs - a quarter of a degree of
    // crank against the time a wave takes to cross a 25 mm cell - so the pipe
    // banks the time it is given and moves only once it has most of a stable
    // step to take.
    PipeTransfer step(double dt, const ValveSide& v, const GasReservoir& r, double coolPerKg,
                      double wallTemp, PipeTransfer& valveOut, double& heatOut) {
        PipeTransfer out;
        m_acc += dt;
        // Wait while another engine step of this size would still fit inside
        // a stable pipe step; so the step taken is nearly always just one.
        if (m_acc + dt <= m_stable) return out;
        const double span = m_acc;
        m_acc = 0.0;

        double smax = 0.0, psum = 0.0, tsum = 0.0;
        for (std::size_t i = 0; i < m_n; ++i) {
            m_q[i] = prim(i);
            smax = std::max(smax, std::abs(m_q[i].u) + m_q[i].c);
            psum += m_q[i].p;
            tsum += m_q[i].T;
        }
        // Kept for the gauges and the sound, which read them every sample.
        m_meanP = psum / static_cast<double>(m_n);
        m_meanT = tsum / static_cast<double>(m_n);
        const double cfl = kCourant * m_dx / std::max(smax, 50.0);
        const int n = std::clamp(static_cast<int>(std::ceil(span / cfl)), 1, 24);
        const double h = span / n;
        for (int k = 0; k < n; ++k) {
            if (k > 0)
                for (std::size_t i = 0; i < m_n; ++i) m_q[i] = prim(i);
            advance(h, v, r, coolPerKg, out, valveOut);
        }
        if (wallTemp > 0.0) {
            // The wall is slow - half a minute of thermal lag - so the film
            // coefficient's power law need not be worked out every step.
            m_wallAcc += span;
            if (++m_wallTick >= 4) {
                heatOut += wallLoss(m_wallAcc, wallTemp);
                m_wallTick = 0;
                m_wallAcc = 0.0;
            }
        }
        // The wave speeds move slowly against a step, and the margin in the
        // Courant number covers what they do meanwhile.
        m_stable = cfl;
        return out;
    }

private:
    // Convective exchange with the wall, J, taken from the gas (negative when
    // the wall heats it). The film coefficient
    // follows the local mass flow, which is what makes a pipe at full load run
    // so much hotter than the same pipe at idle.
    double wallLoss(double dt, double wallTemp) {
        double q = 0.0;
        const double wet = 3.14159265358979323846 * m_dia * m_dx;
        for (std::size_t i = 0; i < m_n; ++i) {
            const Prim& s = m_q[i];
            const double mdot = std::abs(s.rho * s.u * m_area);
            const double hc = 90.0 + 2400.0 * std::pow(mdot, 0.8);
            const double qi = hc * wet * (s.T - wallTemp);
            // Never carry a cell past the wall it is exchanging heat with,
            // whichever way the heat is going.
            const double gap = std::abs(m_m[i] * (Thermo::energy(s.T, s.y) -
                                                  Thermo::energy(wallTemp, s.y)));
            const double dq = std::clamp(qi * dt, -gap, gap);
            m_E[i] -= dq;
            q += dq;
        }
        return q;
    }

public:
    // Mean over the pipe, as of its last step.
    double meanPressure() const { return m_meanP; }
    double meanTemperature() const { return m_meanT; }
    double totalMass() const {
        double s = 0.0;
        for (std::size_t i = 0; i < m_n; ++i) s += m_m[i];
        return s;
    }
    double area() const { return m_area; }
    double length() const { return m_length; }
    std::size_t cells() const { return m_n; }

private:
    struct Prim {
        double rho, u, p, T, y, c, E;   // E per unit volume, total
    };

    static double cvAt(double T, double y) {
        return Thermo::cvA(y) + Thermo::cvB(y) * (T - Thermo::T0);
    }

    Prim prim(std::size_t i) const {
        Prim s;
        const double m = std::max(m_m[i], 1.0e-12);
        s.rho = m / m_vol;
        s.u   = m_mu[i] / m;
        s.y   = std::clamp(m_b[i] / m, 0.0, 1.0);
        const double e = m_E[i] / m - 0.5 * s.u * s.u;
        s.T = Thermo::temperature(e, s.y);
        s.p = s.rho * Thermo::R * s.T;
        const double cv = cvAt(s.T, s.y);
        s.c = std::sqrt((cv + Thermo::R) / cv * Thermo::R * s.T);
        s.E = m_E[i] / m_vol;
        return s;
    }

    struct Flux { double m, mu, E, b; };

    static Flux physical(const Prim& s) {
        const double mf = s.rho * s.u;
        return {mf, mf * s.u + s.p, s.u * (s.E + s.p), mf * s.y};
    }

    static Flux hll(const Prim& L, const Prim& R) {
        const double sl = std::min(L.u - L.c, R.u - R.c);
        const double sr = std::max(L.u + L.c, R.u + R.c);
        const Flux fl = physical(L);
        if (sl >= 0.0) return fl;
        const Flux fr = physical(R);
        if (sr <= 0.0) return fr;
        const double k = 1.0 / (sr - sl);
        const double ss = sl * sr;
        return {
            (sr * fl.m  - sl * fr.m  + ss * (R.rho - L.rho)) * k,
            (sr * fl.mu - sl * fr.mu + ss * (R.rho * R.u - L.rho * L.u)) * k,
            (sr * fl.E  - sl * fr.E  + ss * (R.E - L.E)) * k,
            (sr * fl.b  - sl * fr.b  + ss * (R.rho * R.y - L.rho * L.y)) * k,
        };
    }

    static double vanLeer(double a, double b) {
        const double ab = a * b;
        return ab > 0.0 ? 2.0 * ab / (a + b) : 0.0;
    }

    // A reconstructed edge state, falling back on the cell's own if the
    // reconstruction has gone somewhere a gas cannot be.
    static Prim face(double rho, double u, double p, double y, double g, const Prim& cell) {
        if (!(rho > 0.0 && p > 0.0)) return cell;
        Prim s;
        s.rho = rho; s.u = u; s.p = p;
        s.y = std::clamp(y, 0.0, 1.0);
        s.T = p / (rho * Thermo::R);
        // The cell's own sound speed serves both its edges: it only bounds
        // the wave speeds in the flux, and a square root per edge is time.
        (void)g;
        s.c = cell.c;
        s.E = rho * (Thermo::energy(s.T, s.y) + 0.5 * u * u);
        return s;
    }

    // The state just outside the open end. Leaving the pipe, the gas exits at
    // the reservoir's pressure with its own velocity and temperature; coming
    // in, it is the reservoir's stagnation state expanded to the velocity the
    // pipe already has - the standard pressure boundary of a 1D duct code.
    static Prim ghost(const Prim& in, const GasReservoir& r) {
        Prim g;
        g.u = in.u;
        if (in.u >= 0.0) {
            g.p = r.p;
            g.T = in.T;
            g.y = in.y;
        } else {
            const double cp = cvAt(r.T, r.y) + Thermo::R;
            const double gam = cp / (cp - Thermo::R);
            g.T = std::max(0.5 * r.T, r.T - 0.5 * in.u * in.u / cp);
            g.p = r.p * std::pow(g.T / r.T, gam / (gam - 1.0));
            g.y = r.y;
        }
        g.rho = g.p / (Thermo::R * g.T);
        const double cv = cvAt(g.T, g.y);
        g.c = std::sqrt((cv + Thermo::R) / cv * Thermo::R * g.T);
        g.E = g.rho * (Thermo::energy(g.T, g.y) + 0.5 * g.u * g.u);
        return g;
    }

    // Face 0, the head with the valve in it. Along the characteristic that
    // reaches the head from inside the pipe, p - rho c u is carried unchanged
    // (acoustically), so the face pressure is fixed once the face velocity is:
    //
    //     p_f = p + rho c (u_f - u)
    //
    // Closed, u_f is zero and that is a wall's reflection. Open, u_f is where
    // the orifice flow at p_f equals what the pipe section carries at u_f - one
    // rising and one falling in u_f, so bisection finds it.
    Flux headFlux(const Prim& q, const ValveSide& v) const {
        const double Z = q.rho * q.c;
        auto pf = [&](double u) { return std::max(0.05 * q.p, q.p + Z * (u - q.u)); };
        const double p0 = pf(0.0);
        if (v.area <= 0.0 || v.p == p0) return {0.0, p0, 0.0, 0.0};
        const double A = m_area;
        if (v.p > p0) {
            // Cylinder into the pipe: its gas expands from rest at its own
            // temperature to the face velocity.
            const double cp = cvAt(v.T, v.y) + Thermo::R;
            auto state = [&](double u, double& rho) {
                const double tf = std::max(0.3 * v.T, v.T - 0.5 * u * u / cp);
                rho = pf(u) / (Thermo::R * tf);
            };
            double lo = 0.0, hi = 1.2 * std::sqrt(cp / (cp - Thermo::R) * Thermo::R * v.T);
            for (int it = 0; it < 11; ++it) {
                const double u = 0.5 * (lo + hi);
                double rho;
                state(u, rho);
                if (orificeFlow(v.p, v.T, pf(u), v.area) > rho * u * A) lo = u; else hi = u;
            }
            const double u = 0.5 * (lo + hi);
            double rho;
            state(u, rho);
            const double mf = rho * u;
            const double h = Thermo::enthalpy(v.T, v.y);
            return {mf, mf * u + pf(u), mf * h, mf * v.y};
        }
        // Pipe into the cylinder: the pipe's gas arrives at the valve with the
        // face velocity, and its stagnation state is what drives the orifice.
        const double c2 = q.c * q.c;
        const double cp = cvAt(q.T, q.y) + Thermo::R;
        auto state = [&](double u, double& rho, double& p0f, double& t0f) {
            const double p = pf(u);
            rho = std::max(0.1 * q.rho, q.rho + (p - q.p) / c2);
            p0f = p + 0.5 * rho * u * u;
            t0f = p / (rho * Thermo::R) + 0.5 * u * u / cp;
        };
        double lo = -1.2 * q.c, hi = 0.0;   // u is negative: towards the valve
        for (int it = 0; it < 11; ++it) {
            const double u = 0.5 * (lo + hi);
            double rho, p0f, t0f;
            state(u, rho, p0f, t0f);
            if (orificeFlow(p0f, t0f, v.p, v.area) > -rho * u * A) hi = u; else lo = u;
        }
        const double u = 0.5 * (lo + hi);
        double rho, p0f, t0f;
        state(u, rho, p0f, t0f);
        const double mf = rho * u;
        const double H = Thermo::enthalpy(t0f - 0.5 * u * u / cp, q.y) + 0.5 * u * u;
        return {mf, mf * u + pf(u), mf * H, mf * q.y};
    }

    void advance(double h, const ValveSide& v, const GasReservoir& r, double coolPerKg,
                 PipeTransfer& out, PipeTransfer& valveOut) {
        {
            Flux f = headFlux(m_q[0], v);
            // One step may not empty either side: a quarter of the cylinder or
            // half of the cell behind the valve.
            const double dm = f.m * m_area * h;
            const double cap = dm > 0.0 ? 0.25 * v.mass : 0.5 * m_m[0];
            if (std::abs(dm) > cap) {
                const double k = cap / std::abs(dm);
                const double pf = f.mu - f.m * (f.m / std::max(m_q[0].rho, 1e-6));
                f.m *= k; f.E *= k; f.b *= k;
                f.mu = pf + k * (f.mu - pf);
            }
            m_f[0] = f;
            const double a = m_area * h;
            valveOut.mass   -= a * f.m;
            valveOut.energy -= a * f.E;
            valveOut.burned -= a * f.b;
        }
        // Second order in space and time (MUSCL-Hancock): each cell carries a
        // limited slope in rho, u, p and y, is advanced half a step with the
        // primitive equations, and the faces see the reconstructed states at
        // its two edges. A first-order scheme on cells this size smears a
        // pulse over a few centimetres per pass and loses a third of a tuned
        // wave on its round trip; this keeps it sharp without ringing.
        const double k = 0.5 * h / m_dx;
        for (std::size_t i = 0; i < m_n; ++i) {
            const Prim& q = m_q[i];
            double dr = 0.0, du = 0.0, dp = 0.0, dy = 0.0;
            if (i > 0 && i + 1 < m_n) {
                const Prim& a0 = m_q[i - 1];
                const Prim& a1 = m_q[i + 1];
                dr = vanLeer(q.rho - a0.rho, a1.rho - q.rho);
                du = vanLeer(q.u - a0.u, a1.u - q.u);
                dp = vanLeer(q.p - a0.p, a1.p - q.p);
                dy = vanLeer(q.y - a0.y, a1.y - q.y);
            }
            const double g = q.c * q.c * q.rho / q.p;
            // Half-step predictor, primitive form.
            const double rho = q.rho - k * (q.u * dr + q.rho * du);
            const double u   = q.u   - k * (q.u * du + dp / q.rho);
            const double p   = q.p   - k * (q.u * dp + g * q.p * du);
            const double y   = q.y   - k * (q.u * dy);
            m_lo[i] = face(rho - 0.5 * dr, u - 0.5 * du, p - 0.5 * dp, y - 0.5 * dy, g, q);
            m_hi[i] = face(rho + 0.5 * dr, u + 0.5 * du, p + 0.5 * dp, y + 0.5 * dy, g, q);
        }
        for (std::size_t i = 1; i < m_n; ++i) m_f[i] = hll(m_hi[i - 1], m_lo[i]);
        m_f[m_n] = hll(m_q[m_n - 1], ghost(m_q[m_n - 1], r));

        const double a = m_area * h;
        for (std::size_t i = 0; i < m_n; ++i) {
            const Flux& fl = m_f[i];
            const Flux& fr = m_f[i + 1];
            m_m[i]  -= a * (fr.m  - fl.m);
            m_mu[i] -= a * (fr.mu - fl.mu);
            m_E[i]  -= a * (fr.E  - fl.E);
            m_b[i]  -= a * (fr.b  - fl.b);
            // Friction is a force on the gas from a wall that does not move:
            // it takes momentum and does no work, so the kinetic energy it
            // destroys stays in the gas as heat.
            const Prim& q = m_q[i];
            const double drag = m_loss * 0.5 * q.rho * q.u * std::abs(q.u) * m_vol * h;
            // ... but never so much that it reverses the flow in one step.
            m_mu[i] -= std::clamp(drag, -std::abs(m_mu[i]), std::abs(m_mu[i]));

            m_m[i] = std::max(m_m[i], 1.0e-9);
            m_b[i] = std::clamp(m_b[i], 0.0, m_m[i]);
        }

        const Flux& fo = m_f[m_n];
        out.mass   += a * fo.m;
        out.energy += a * fo.E;
        out.burned += a * fo.b;
        if (fo.m < 0.0 && coolPerKg > 0.0) m_E[m_n - 1] += a * fo.m * coolPerKg;
    }

    std::size_t m_n = 4;
    double m_length = 0.3, m_area = 1.0e-3, m_dia = 0.035;
    double m_dx = 0.075, m_vol = 7.5e-5, m_loss = 0.0;
    double m_acc      = 0.0;   // s banked towards the next step
    double m_wallAcc  = 0.0;   // s since the wall loss was last taken
    int    m_wallTick = 0;
    double m_meanP = Thermo::pAmb, m_meanT = Thermo::tAmb;
    double m_stable   = 1.0e-5;// s, the step the pipe waits for
    std::array<double, kMaxCells> m_m{}, m_mu{}, m_E{}, m_b{};
    std::array<Prim, kMaxCells> m_q{};
    std::array<Prim, kMaxCells> m_lo{}, m_hi{};   // edge states, MUSCL
    std::array<Flux, kMaxCells + 1> m_f{};
};

} // namespace sim

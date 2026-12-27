#pragma once
#include <algorithm>
#include "DspMath.hpp"

namespace ms20 {

// KLM-307 peak amplifier. For positive wiper voltage w solve
// d + 2 Rf Is sinh(d / (3 n VT)) = w Rf / Rg, then Vfb = w + d.
// Build once at plugin load, independent of voices and sample rate.
struct PeakCurve {
    float delta[513]{};
    PeakCurve() {
        for (int i = 1; i <= 512; ++i) {
            double lo = 0, hi = 3;
            for (int j = 0; j < 28; ++j) {
                double d = .5*(lo+hi);
                if (d + .00005*std::sinh(d/.13579) < i/64.0*10/3.3)
                    lo = d;
                else
                    hi = d;
            }
            delta[i] = float(lo);
        }
    }

    float feedback(float w, float& slope) const {
        float x = std::min(512.f, std::abs(w)*64.f);
        int i = std::min(511, int(x));
        float diff = delta[i+1]-delta[i];
        slope = x < 512.f ? 1.f+64.f*diff : 0.f;
        return std::copysign(x/64.f + delta[i] + (x-i)*diff, w);
    }
};

inline const PeakCurve otaPeak;

// tanh(a) via the addition identity at the nearest 1/64 grid point.
// The fifth-order series sees only the remainder, |r| <= 1/128.
struct OtaTransfer {
    double table[641];
    OtaTransfer() {
        for (int i=0; i<=640; ++i)
            table[i] = std::tanh(i/64.);
    }

    float operator()(float x) const {
        double a = std::abs(x);
        if (!(a < 10.))
            return std::tanh(x);
        int i = int(a*64.+.5);
        double u = table[i];
        double r = a-i/64.;
        double t = r + r*r*r*(-1./3 + r*r*(2./15));
        return std::copysign(float((u+t)/(1.+u*t)), x);
    }
};
inline const OtaTransfer otaTransfer;

struct OtaFilter {
    float c1 = 1e-6f, c2 = 0, dc = 0;
    float prevBase = 0, prevRate = 0;
    // OTA transfers from the last two steps, used only as solver guesses.
    float last1 = 0, last2 = 0, prior1 = 0, prior2 = 0;
    float g = 0, peakRatio = 0, coupling = 0, feedbackLoad = 0;
    float knobs[5] = {-1.f}; // Settings used for the resistor network.
    float rc = 0, rm = 0, re = 0, sum = 0;

    // Thevenin resistances in kohms. m and e are electrical wiper fractions.
    void tune(float rate, float cut, float peak, float mg, float m, float eg, float e) {
        const float now[5] = {rate, cut, peak, m, e};
        if (!std::equal(now, now+5, knobs)) {
            std::copy(now, now+5, knobs);
            rc = 1.f/(270.f+100.f*cut*(1-cut));
            rm = 1.f/(47.f+100.f*m*(1-m));
            re = 1.f/(47.f+100.f*e*(1-e));
            sum = 1.f/2.2f+1.f/1025.f+rc+rm+re;
            float top = 10.f*(1-peak);
            float load = 8.2f+10.f*peak+top*2.2f/(top+2.2f);
            peakRatio = 10.f*peak/load;
            coupling = 1.f/(.033f*rate);
            feedbackLoad = 1.f/load;
        }
        float base = (30.f*(cut-.5f)*rc + mg*m*rm + eg*e*re)/sum;
        if (base != prevBase || rate != prevRate) {
            prevBase = base;
            prevRate = rate;
            float hz = 480.4f*dspMath.exp(std::clamp(base/.025865f, -6.f, 4.138f));
            g = dspMath.warp(3.14159265f*std::min(.111f, hz/rate));
        }
    }

    // Trapezoidal histories for V1 - feedback and V2 - high.
    // Solve both buffered node voltages implicitly at each oversample.
    float step(float low, float high, bool lp) {
        constexpr float scale = .05173f*10220.f/220.f;
        float ratio = lp ? 10220.f/10440.f : 1.f;
        float in1 = ratio/scale, gs = g*scale;
        float h2 = c2+high, slope;
        // Start from OTA currents extrapolated over the last two steps.
        float v2 = h2 + gs*(last2+last2-prior2);
        float v1 = c1 + otaPeak.feedback((v2-dc)*peakRatio, slope) - gs*(last1+last1-prior1);
        float t1, t2;
        // Newton, usually one round. At most four.
        for (int i = 0; ; ++i) {
            t1 = otaTransfer((v1+low)*in1);
            t2 = otaTransfer((v1-v2)*(1.f/scale));
            float fb = otaPeak.feedback((v2-dc)*peakRatio, slope);
            float s1 = 1.f-t1*t1, s2 = 1.f-t2*t2;
            float r1 = v1-c1-fb + gs*t1;
            float r2 = v2-h2 - gs*t2;
            float a = 1.f+g*ratio*s1;
            float b = g*s2;
            float inv = 1.f/(a*(1.f+b)-b*peakRatio*slope);
            float d1 = ((1.f+b)*r1+peakRatio*slope*r2)*inv;
            float d2 = (b*r1+a*r2)*inv;
            v1 -= d1;
            v2 -= d2;
            if (i == 3 || std::abs(d1)+std::abs(d2) < 1e-3f) {
                // Carry the last small correction through the tangent.
                t1 -= s1*in1*d1;
                t2 -= s2*(1.f/scale)*(d1-d2);
                break;
            }
        }
        prior1 = last1;
        prior2 = last2;
        last1 = t1;
        last2 = t2;
        c1 -= 2.f*gs*t1;
        c2 += 2.f*gs*t2;
        float out = v2-dc;
        dc += coupling*(feedbackLoad + (lp ? 1.f/3.52f : 1.f/10.22f))*out;
        return out;
    }
};

} // namespace ms20

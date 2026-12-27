#pragma once
#include "DspMath.hpp"
#include <algorithm>

namespace ms20 {

// Voltages are deviations from the DC operating point in thermal volts.
// Tables are built once outside the audio callback.
struct HybridCurves {
    static constexpr float vt = .025865f;
    float junction[1025], diode[2049], bias;

    HybridCurves() {
        for (int i=0; i<=1024; ++i)
            junction[i] = -std::expm1((512-i)/128.);
        for (int i=0; i<=2048; ++i) {
            // Opposed 1S1555 pair across the 270k recovery resistor.
            double lo = 0, hi = 1;
            for (int j=0; j<32; ++j) {
                double d = (lo+hi)/2;
                if (d + .00135*std::sinh(d/.045264) < i/1024.)
                    lo = d;
                else
                    hi = d;
            }
            diode[i] = lo;
        }
        bias = diode[27]+(.027f*1024-27)*(diode[28]-diode[27]);
    }

    float current(float x) const {
        // Accurate near zero, including the startup perturbation.
        if (std::abs(x) < .25f)
            return x*(1.f+x*(-.5f+x*(1.f/6+x*(-1.f/24+x/120))));
        float u = std::clamp(x, -4.f, 4.f)*128+512;
        int i = std::min(int(u),1023);
        return junction[i]+(u-i)*(junction[i+1]-junction[i]);
    }

    float recover(float x, float& slope) const {
        constexpr float gain = 270.f/4.7f;
        float w = x*(vt*gain) + .027f;
        float a = std::min(std::abs(w), 2.f);
        int i = std::min(int(a*1024), 2047);
        float diff = diode[i+1]-diode[i];
        float d = diode[i]+(a*1024-i)*diff;
        slope = 1 + (a < 2 ? gain*1024*diff : 0.f);
        return x*vt + std::copysign(d,w) - bias;
    }
};
inline const HybridCurves hybrid;

struct Korg35 {
    float lastOutput = 0, c1 = 1e-6f, c2 = 0, recoveryDC = 0, outputDC = 0;
    float a = 0, b = 0, feedback = 0, load = 0, dt = 0, prevOct = 0;

    void tune(float rate, float cut, float peak, float mod) {
        float oct = 11.35f*(cut-.5f)+1.84f*mod;
        if (prevOct != oct || dt != 1.f/rate) {
            prevOct = oct;
            dt = 1.f/rate;
            // Fit the small curvature of the converter over the measured range.
            float t = std::clamp(oct/1.7025f, -1.f, 1.f);
            float hz = 518.f*dspMath.exp(dspMath.ln2*std::clamp(oct+t*(.036f+.018f*t),-6.f,5.6f));
            float g = dspMath.warp(3.14159265f*std::min(.111f,hz*dt))/std::sqrt(1.130f);
            a = g / 1.81659021f;
            b = g * 1.81659021f;
        }
        float bottom = 10.f*peak, top = 10.f-bottom;
        float lower = bottom*5.82f/(bottom+5.82f);
        float upper = top*2.2f/(top+2.2f);
        load = 1.f/(lower+upper);
        feedback = 1.553f*lower*load;
    }

    float step(float in, bool hp) {
        float high = hp ? in*(47.f/20047/hybrid.vt) : 0;
        float low = hp ? 0 : 1.14f*hybrid.current(in*(47.f/2247/hybrid.vt));
        float v1 = c1+feedback*lastOutput, v2 = c2+high;
        float y = 0;
        // Q2 and Q3 share their base. For each saturated transistor the
        // transport current is proportional to exp(-Ve/VT)-exp(-Vc/VT).
        // BF=280 and BR=8 set the unequal DC junction currents at pins 3-5.
        // Solve both capacitor histories and the instantaneous feedback.
        for (int i=0; i<4; ++i) {
            float h1 = hybrid.current(v1), h2 = hybrid.current(v2);
            float slope;
            y = hybrid.recover(v2-recoveryDC, slope) - outputDC;
            float i1 = a*(low - 2.126f*h1 + .996f*h2);
            float i2 = b*(h1-h2);
            float r1 = v1-c1-feedback*y-i1;
            float r2 = v2-c2-high-i2;
            if (i == 3 || (i > 0 && std::abs(r1)+std::abs(r2) < 1e-8f)) {
                c1 = std::clamp(c1+2*i1, -5.f, 5.f);
                c2 = std::clamp(c2+2*i2, -5.f, 5.f);
                break;
            }
            float m = 1+2.126f*a*(1-h1), n = feedback*hybrid.vt*slope+.996f*a*(1-h2);
            float p = b*(1-h1), q = 1+b*(1-h2);
            float inv = 1.f/std::max(.5f,m*q-n*p);
            v1 -= std::clamp((q*r1+n*r2)*inv,-1.f,1.f);
            v2 -= std::clamp((p*r1+m*r2)*inv,-1.f,1.f);
        }
        recoveryDC += (v2-recoveryDC)*(dt/.047f);
        outputDC += y*(dt/.033f)*(load+(hp ? 1.f/2.247f : 0.f));
        lastOutput = y;
        return y;
    }
};
} // namespace ms20

#pragma once
#include <algorithm>
#include "DspMath.hpp"

namespace ms20 {

// KLM-307, green/blue selection (R45 cut). Voltages in V, currents in A.
struct Rev2Vca {
    float c8 = 0, c9 = 0, c10 = 0;
    float resistance = 420909.f, conductance = vt/420909.f, baseLog = -15.f, neg = 0;
    // Previous solution, used only as the solver's starting point.
    float lastOpen = 0, lastCollector = 0, tangent = 1, priorTangent = 1, drop = 0;
    float lastEg = std::numeric_limits<float>::quiet_NaN(), lastInitial = 0, leak = 0;
    float prevDt = 0, rate9 = 0, rate10 = 0;
    static constexpr float vt = .025865f;

    // Positive solution of x + log(x) = s, for a diode with series R.
    static float omega(float s) {
        if (s < -10.f)
            return dspMath.exp(s);
        if (s > 8.f) {
            float l = dspMath.log(s);
            return s-l + l/s*(1.f+(.5f*l-1.f)/s);
        }
        float x = s > 1.f ? s-dspMath.log(s) : dspMath.exp(s);
        for (int i = 0; i < 3; ++i)
            x *= (1.f+s-dspMath.log(x))/(1.f+x);
        return x;
    }

    // One fourth-order update (Fritsch) of the same equation from a nearby
    // guess w, where miss = s - w - log(w) and |miss| < .5.
    static float refine(float w, float miss) {
        float p = 1.f+w, q = 2.f*p*(p+(2.f/3)*miss);
        return w + w*miss*(q-miss)/(p*(q-2.f*miss));
    }

    void control(float eg, float initial) {
        if (eg == lastEg && initial == lastInitial)
            return;
        lastEg = eg;
        lastInitial = initial;
        // Linearize D15 about the loaded control node at nominal base bias.
        constexpr float rb = 330000.f, rg = 1000000.f/11.f;
        constexpr float r = rg*rb/(rg+rb), nvt = 1.75f*vt;
        float open = eg*(10.f/11.f);
        float node = open - r*(open-.54f)/rb;
        float s = (initial-node)/nvt + std::log(2.5e-9f*r/nvt);
        float miss = leak > 0.f ? s-leak-dspMath.log(leak) : 1.f;
        float d = std::abs(miss) < .5f ? refine(leak, miss) : omega(s);
        leak = d;
        node += d*nvt;
        float parallel = rg/(1.f+d*rg/r);
        float source = node + parallel*(node-.54f)/rb;
        resistance = rb+parallel;
        conductance = vt/resistance;
        baseLog = source/vt + dspMath.log(2.e-14f*resistance/vt);
    }

    float step(float lp, float dt) {
        // Ebers-Moll with shared base current, BF=280 and fitted reverse gain. Input
        // Thevenin source includes both R38 and R39. Solve Q3 collector
        // voltage with a bounded Newton iteration for the divider loading.
        constexpr float r = 206.25f;
        // Effective reverse gain fitted to the Q2SC945 macro at 440 Hz.
        constexpr float br = 7.7f, reverse = 1.f+1.f/br;
        if (dt != prevDt) {
            prevDt = dt;
            rate9 = dt/(.00094f+dt);
            rate10 = dt/(.11f+dt);
        }
        float open = lp*(1.f/16);
        float z = dspMath.exp(-(c8+neg)*(1.f/vt));
        // Follow the divider along the tangent extrapolated to midstep.
        // Junction voltage and base drive then start close to the solution.
        float collector = lastCollector + (1.5f*tangent-.5f*priorTangent)*(open-lastOpen);
        priorTangent = tangent;
        float w = drop;
        float current;
        for (int i = 0; ; ++i) {
            // Above 18 VT the reverse junction is below float resolution.
            float x = collector > 18.f*vt ? 0.f
                    : dspMath.exp(std::min(-collector*(1.f/vt), 30.f));
            float beta = (2.f/280.f)*z + (1.f+x)*(1.f/br);
            float inv = 1.f/beta;
            // w + log(w) = baseLog + log(beta). One fourth-order update
            // from the last base drive, or a full solve after a jump.
            float miss = w > 0.f ? baseLog - w - dspMath.log(w*inv) : 100.f;
            w = std::abs(miss) < .5f ? refine(w, miss) : omega(baseLog+dspMath.log(beta));
            float scale = conductance*w*inv;
            // d(log scale)/dx, negated.
            float fall = w*inv*(1.f/br)/(1.f+w);
            current = scale*(2.f*(1.f+1.f/280.f)*z-1.f-x);
            float ic = scale*(z-reverse*x);
            float dx = x*(1.f/vt);
            float slope = (reverse*scale + ic*fall)*dx;
            tangent = 1.f/(1.f+r*slope);
            float step = (open-collector-r*ic)*tangent;
            collector += step;
            if (i == 4 || (step*step*dx*inv < 1e-6f*vt &&
                             (std::abs(step) < .1f*vt || collector > 18.f*vt))) {
                // Carry the last small correction through the tangent.
                current += (scale + current*fall)*dx*step;
                break;
            }
        }
        lastOpen = open;
        lastCollector = collector;
        drop = w;

        // C8 into the virtual ground, R41 || (C9 + R42) feedback,
        // then C10, R43 and the 10k linear pot. State is bounded for
        // out-of-range Rack CV and sustained overdrive.
        current -= (c8+neg)*1.e-5f;
        c8 = std::clamp(c8+dt*1.e5f*current, -.05f, .05f);
        float drive = -100000.f*current;
        c9 += (drive-c9)*rate9;
        float amp = std::clamp(.5f*(drive+c9), -13.4f, 13.4f);
        neg = amp*(-1.f/12000);
        c10 += (amp-c10)*rate10;
        return (amp-c10)*(10.f/11.f);
    }
};

} // namespace ms20

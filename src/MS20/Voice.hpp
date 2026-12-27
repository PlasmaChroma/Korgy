#pragma once
#include "Filter.hpp"
#include "Rev2Vca.hpp"
#include <cstdint>

namespace ms20 {

inline float unit(float x) { return std::clamp(x, 0.f, 1.f); }
inline float taper(float x) { return (std::exp2(4.f*x)-1.f) / 15.f; }
// Settled peak-to-peak output for a 400 mVpp, 440 Hz sine, from
// MS20_VCA_OUT. Quarter-volt steps up to 1 V resolve Q19's knee.
inline float gainCurve(float cv) {
    constexpr float response[] = {0.f, .000011f, .02960f, .24821f, .49944f,
        .98257f, 1.42453f, 1.82658f, 2.19260f, 2.52675f, 2.83284f, 3.11418f, 3.37370f};
    cv = std::clamp(cv, 0.f, 5.f);
    float x = cv < 1.f ? 4.f*cv : 2.f*cv+2.f;
    int i = std::min(11, int(x));
    return (response[i]+(x-i)*(response[i+1]-response[i])) / response[12];
}

inline float approach(float value, float goal, float dt, float tau) {
    return value + (goal-value) * (dt / (tau+dt));
}

struct Envelopes {
    float first = 0, second = 0, delay = 0, hold = 0;
    bool key1 = false, key2 = false, attack = false;

    // Time controls arrive with the pot taper already applied.
    void step(float dt, bool g1, bool g2, float d1, float a1, float r1,
              float h2, float a2, float d2, float sustain, float r2) {
        if (g1 && !key1)
            delay = 9.43f*d1;
        key1 = g1;
        delay = std::max(0.f, delay-dt);
        bool open = key1 && delay <= 0;
        first = approach(first, open ? 5.f : 0.f, dt,
                         std::max(.001f, 6.6f*(open ? a1 : r1)));

        if (g2 && !key2)
            attack = true;
        if (!g2 && key2)
            hold = 13.86f*h2;
        key2 = g2;
        hold = std::max(0.f, hold-dt);
        if (!g2 && hold <= 0) {
            second = approach(second, 0, dt, std::max(.002f, 6.8f*r2));
        }
        else if (attack) {
            second = approach(second, 5.5f, dt, std::max(.002f, 13.6f*a2));
            if (second >= 4.86f)
                attack = false;
        }
        else {
            second = approach(second, 5.f*sustain, dt, std::max(.002f, 6.8f*d2));
        }
    }
};

struct Oscillator {
    float phase = 0;

    bool advance(float delta) {
        phase += delta;
        if (phase < 1.f)
            return false;
        phase -= 1.f;
        return true;
    }

    static float blep(float t, float delta) {
        if (t < delta) {
            float x = t/delta - 1.f;
            return -x*x;
        }
        if (t > 1.f-delta) {
            float x = (t-1.f)/delta + 1.f;
            return x*x;
        }
        return 0;
    }

    float saw(float delta) const {
        return 3.33f*(1.f-2.f*phase+blep(phase, delta));
    }

    float pulse(float delta, float width) const {
        float edge = phase-width;
        return .86f*((edge < 0 ? 1.f : -1.f) + blep(phase, delta)
                     - blep(edge < 0 ? edge+1.f : edge, delta));
    }
};

struct Processor {
    float amp = 0, band = 0, env = 0, hz = 0;
    float dc = 0, low = 0, age = 0;
    bool high = false, locked = false, gate = false;

    void step(float in, float dt, float level, float lo, float hi, float threshold) {
        // Reduced ESP. Detect periods between positive crossings of the
        // band-limited signal. Ignore the first edge after a gap.
        amp = 5.f*std::tanh(in*(.5f+20.f*level));
        dc = approach(dc, amp, dt, .0033f*(1.02f-lo));
        low = approach(low, amp-dc, dt, .0015f*(1.02f-hi));
        band = low;
        env = approach(env, std::abs(amp), dt, std::abs(amp)>env ? .001f : .022f);
        gate = env > (.02f+4.9f*threshold)*(gate ? .9f : 1.f);
        age = std::min(age+dt, .1f);
        if (age >= .1f || env < .005f) {
            locked = false;
            hz = 0;
        }
        if (band < -.02f)
            high = false;
        if (!high && band > .02f) {
            high = true;
            if (locked && age > .0002f)
                hz = 1.f/age;
            locked = true;
            age = 0;
        }
    }
};

struct Voice {
    static constexpr int factor = 4;
    Oscillator one, two, mg;
    Envelopes eg;
    Filter hp, lp;
    Rev2Vca output;
    Processor esp;
    uint32_t random = 0x53ca7b19u;
    float pitch = 0, held = 0, pink1 = 0, pink2 = 0, pink3 = 0;
    float white = 0, pink = 0, triangle = 0, pulse = 0;
    float oldExternal = 0, dc = 0;

    void sources(float dt, float rate, float shape) {
        random ^= random << 13;
        random ^= random >> 17;
        random ^= random << 5;
        white = float(random >> 8)*(5.f/16777216.f)-2.5f;
        pink1 = approach(pink1, white, dt, .003f);
        pink2 = approach(pink2, white, dt, .0003f);
        pink3 = approach(pink3, white, dt, .00003f);
        pink = std::clamp(6.f*pink1+2.f*pink2+.7f*pink3+.2f*white, -5.f, 5.f);
        mg.advance(dt*.08f*rate);
        float skew = .01f+.98f*shape;
        bool rising = mg.phase < skew;
        triangle = 5.f*(rising ? mg.phase/skew : (1.f-mg.phase)/(1.f-skew))-2.5f;
        pulse = rising ? 5.f : 0.f;
    }

    void render(float* out, float rate, float freq1, float freq2, int wave1, int wave2,
                float width, float level1, float level2, bool sync, bool fm, float ext) {
        float d1 = std::clamp(freq1 / (factor*rate), 1e-7f, .112f);
        float d2 = std::clamp(freq2 / (factor*rate), 1e-7f, .112f);
        float step = 1.f/(rate*factor);
        for (int i=0; i<factor; ++i) {
            bool wrap = one.advance(d1);
            float a;
            switch (wave1) {
                case 0: a = 1.55f - 6.2f*std::abs(one.phase-.5f); break;
                case 1: a = one.saw(d1); break;
                case 2: a = one.pulse(d1, width); break;
                default: a = white;
            }
            float delta = fm ? std::clamp(d2*(1.f+.28f*a), 1e-7f, .112f) : d2;
            if (sync && wrap)
                two.phase = delta * (one.phase/d1);
            else
                two.advance(delta);
            float b;
            switch (wave2) {
                case 0: b = two.saw(delta); break;
                case 1: b = two.pulse(delta, .5f); break;
                case 2: b = two.pulse(delta, .15f); break;
                default: b = ((one.phase < width) != (two.phase < .5f)) ? 2.4f : -2.4f;
            }
            float external = oldExternal + (ext-oldExternal)*float(i+1)/factor;
            float mix = -(level1*a + level2*b + external);
            float filtered = lp.lowpass(hp.highpass(mix + (i==0 ? 1e-7f*white : 0.f)));
            out[i] = lp.late ? output.step(filtered, step) : filtered;
        }
        oldExternal = ext;
    }
};

} // namespace ms20

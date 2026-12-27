#pragma once
#include "OtaFilter.hpp"
#include "Korg35.hpp"
#include <cmath>

namespace ms20 {

struct Filter {
    bool late = false;
    Korg35 early;
    OtaFilter ota;

    void tuneOta(float rate, float cut, float peak, float mg, float m, float eg, float e) {
        if (!late)
            ota = OtaFilter{};
        late = true;
        ota.tune(rate, cut, peak, mg, m, eg, e);
    }

    void tune(float rate, float cut, float peak, float mod) {
        if (late)
            early = Korg35{};
        late = false;
        early.tune(rate, cut, peak, mod);
    }

    float highpass(float in) { return late ? ota.step(0, in, false) : early.step(in, true); }
    float lowpass(float in) { return late ? ota.step(in, 0, true) : early.step(in, false); }
};

} // namespace ms20

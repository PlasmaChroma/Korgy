#pragma once
#include <cmath>
#include <cstdint>
#include <cstring>
#include <limits>

namespace ms20 {

// Fast scalar functions for the collector solve and filter tuning.
// Reduce the argument to a small interval and evaluate in double
// before rounding once to float. Tables are built at plugin load.
struct DspMath {
    static_assert(sizeof(float)==4 && sizeof(double)==8 &&
                  std::numeric_limits<float>::is_iec559 && std::numeric_limits<double>::is_iec559);
    static constexpr double ln2 = 0.69314718055994530942;
    struct LogEntry { double reciprocal, log; };
    LogEntry logs[128];
    double powers[64];

    DspMath() {
        for (int i = 0; i < 128; ++i) {
            double center = 1. + (i+.5)/128.;
            logs[i] = {1./center, std::log(center)};
        }
        for (int i = 0; i < 64; ++i)
            powers[i] = std::exp2(i/64.);
    }

    float log(float x) const {
        if (x == 1.f)
            return 0.f;
        if (!(x >= std::numeric_limits<float>::min() && std::isfinite(x)))
            return std::log(x);
        uint32_t bits;
        std::memcpy(&bits, &x, sizeof(bits));
        int exponent = int(bits >> 23) - 127;
        auto& entry = logs[(bits >> 16) & 127];
        bits = (bits & 0x7fffffu) | 0x3f800000u;
        float mantissa;
        std::memcpy(&mantissa, &bits, sizeof(bits));
        // |r| <= 1/256. Use log1p around the bucket center.
        double r = mantissa*entry.reciprocal - 1.;
        double rr = r*r;
        double p = r + rr*((-.5 + r*(1./3)) + rr*((-.25 + r*.2) - rr*(1./6)));
        return float((exponent*ln2 + entry.log) + p);
    }

    // tan(x) on the prewarped filter domain (0 to 0.111*pi).
    // Continued fraction truncated after seven levels.
    static float warp(float x) {
        double z = double(x)*x;
        return float(x*(135135. + z*(-17325. + z*(378.-z))) /
                     (135135. + z*(-62370. + z*(3150.-28.*z))));
    }

    float exp(double x) const {
        if (!(std::abs(x) <= 80.f))
            return float(std::exp(x));
        // Nearest multiple of ln(2)/64. Offset the index to keep it
        // positive even for negative collector and diode voltages.
        int index = int(x*(64./ln2) + 8192.5);
        uint64_t bits = uint64_t(index/64 + 1023 - 128) << 52;
        double scale;
        std::memcpy(&scale, &bits, sizeof(scale));
        double r = x - (index-8192)*(ln2/64.);
        double rr = r*r;
        // |r| <= ln(2)/128.
        double p = (1. + r) + rr*((.5 + r*(1./6)) + rr*(1./24 + r*(1./120)));
        return float(scale*powers[index%64]*p);
    }
};

inline const DspMath dspMath;

} // namespace ms20

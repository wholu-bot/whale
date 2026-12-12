// FFI smoke test for the Rust audio bridge (WHALE_AUDIO_RUST_BRIDGE):
// the pure AudioTypes math helpers through the public C++ API.

#include "whale/audio/AudioTypes.h"

#include <cmath>
#include <cstdio>

namespace {

int failures = 0;

void check(bool condition, const char* what) {
    if (!condition) {
        std::fprintf(stderr, "ffi_smoke: check failed: %s\n", what);
        ++failures;
    }
}

bool near(float a, float b, float eps = 1e-5f) {
    return std::fabs(a - b) <= eps;
}

} // namespace

int main() {
    using namespace whale;

    check(db_to_linear(0.0f) == 1.0f, "0 dB is unity gain");
    check(near(linear_to_db(1.0f), 0.0f), "unity gain is 0 dB");
    check(near(db_to_linear(linear_to_db(0.25f)), 0.25f, 1e-6f), "round trip preserves gain");
    check(attenuation_gain(1.0f, 1.0f, 100.0f, 1.0f) == 1.0f, "at reference distance gain is 1");
    const float rolled = attenuation_gain(11.0f, 1.0f, 100.0f, 1.0f);
    check(rolled > 0.0f && rolled < 1.0f, "rolloff attenuates past the reference");
    check(occlusion_cutoff_hz(0.0f) == 20000.0f, "no occlusion keeps the cutoff open");
    check(occlusion_cutoff_hz(1.0f) < occlusion_cutoff_hz(0.5f), "more occlusion cuts lower");

    float left = 0.0f;
    float right = 0.0f;
    equal_power_pan(0.0f, left, right);
    check(near(left, right) && near(left * left + right * right, 1.0f, 1e-6f),
          "centre pan is equal power");

    check(soft_clip(2.0f) == 2.0f / 3.0f, "soft clip saturates at 2/3");
    check(flush_denormal(1e-45f) == 0.0f, "denormals flush to zero");
    check(doppler_rate(0.0f, 1.0f) == 1.0f, "no radial velocity keeps pitch");

    return failures == 0 ? 0 : 1;
}

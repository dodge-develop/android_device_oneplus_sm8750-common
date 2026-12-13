/*
 * Copyright (c) 2020, The Linux Foundation. All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions are
 * met:
 *     * Redistributions of source code must retain the above copyright
 *       notice, this list of conditions and the following disclaimer.
 *     * Redistributions in binary form must reproduce the above
 *       copyright notice, this list of conditions and the following
 *       disclaimer in the documentation and/or other materials provided
 *       with the distribution.
 *     * Neither the name of The Linux Foundation nor the names of its
 *       contributors may be used to endorse or promote products derived
 *       from this software without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED "AS IS" AND ANY EXPRESS OR IMPLIED
 * WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED WARRANTIES OF
 * MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE AND NON-INFRINGEMENT
 * ARE DISCLAIMED.  IN NO EVENT SHALL THE COPYRIGHT OWNER OR CONTRIBUTORS
 * BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
 * CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
 * SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR
 * BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY,
 * WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE
 * OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN
 * IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 *
 * Changes from Qualcomm Innovation Center are provided under the following license:
 * Copyright (c) 2022 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#include "effect.h"
#include "VibrationEffectLoader.h"

#include <aidl/android/hardware/vibrator/CompositePrimitive.h>

#include <algorithm>
#include <cmath>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

#define ARRAY_SIZE(a) (sizeof(a) / sizeof(*(a)))

/* ~170 HZ sine waveform */
static const int8_t effect_0[] = {
    17,  34,  50,  65,  79,  92,  103, 112, 119, 124,
    127, 127, 126, 122, 116, 108, 98,  86,  73,  58,
    42,  26,  9,   -8,  -25, -41, -57, -72, -85, -97,
    -108, -116, -122, -126, -127, -127, -125, -120,
    -113, -104, -93,  -80, -66, -51, -35, -18, -1,
};

static const int8_t effect_1[] = {
    -1, -18, -35, -51, -66, -80, -93, -104, -113,
    -120, -125, -127, -127, -126, -122, -116, -108,
    -97, -85, -72, -57, -41, -25, -8, 9, 26, 42,
    58, 73, 86, 98, 108, 116, 122, 126, 127, 127,
    124, 119, 112, 103, 92, 79, 65, 50, 34, 17,
};

static const int8_t primitive_0[] = {
    0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
};

static const int8_t primitive_1[] = {
    17,  34,  50,  65,  79,  92,  103, 112, 119, 124,
    127, 127, 126, 122, 116, 108, 98,  86,  73,  58,
    42,  26,  9,   -8,  -25, -41, -57, -72, -85, -97,
    -108, -116, -122, -126, -127, -127, -125, -120,
    -113, -104, -93,  -80, -66, -51, -35, -18, -1,
};

static const int8_t primitive_2[] = {
    17,  34,  50,  65,  79,  92,  103, 112, 119, 124,
    127, 127, 126, 122, 116, 108, 98,  86,  73,  58,
    42,  26,  9,   -8,  -25, -41, -57, -72, -85, -97,
    -108, -116, -122, -126, -127, -127, -125, -120,
    -113, -104, -93,  -80, -66, -51, -35, -18, -1,
};

static const struct effect_stream effects[] = {
    {
        .effect_id = 0,
        .length = ARRAY_SIZE(effect_0),
        .play_rate_hz = 8000,
        .data = effect_0,
    },

    {
        .effect_id = 1,
        .length = ARRAY_SIZE(effect_1),
        .play_rate_hz = 8000,
        .data = effect_1,
    },
};

static const struct effect_stream primitives[] = {
    {
        .effect_id = 0,
        .length = ARRAY_SIZE(primitive_0),
        .play_rate_hz = 8000,
        .data = primitive_0,
    },

    {
        .effect_id = 1,
        .length = ARRAY_SIZE(primitive_1),
        .play_rate_hz = 8000,
        .data = primitive_1,
    },

    {
        .effect_id = 2,
        .length = ARRAY_SIZE(primitive_2),
        .play_rate_hz = 8000,
        .data = primitive_2,
    },
};

const struct effect_stream *get_effect_stream(uint32_t effect_id)
{
    int i;

    auto ret = VibrationEffectLoader::getInstance().getEffectStream(effect_id);
    if (ret) return ret;

    if ((effect_id & 0x8000) != 0) {
        effect_id = effect_id & 0x7fff;

        for (i = 0; i < ARRAY_SIZE(primitives); i++) {
            if (effect_id == primitives[i].effect_id)
                return &primitives[i];
        }
    } else {
        for (i = 0; i < ARRAY_SIZE(effects); i++) {
            if (effect_id == effects[i].effect_id)
                return &effects[i];
        }
    }

    return NULL;
}

namespace {

// dodge's device-tree LRA period is 7692 us.
constexpr double kPrimitiveCarrierHz = 130.0052;
constexpr size_t kMaxPrimitiveSamples = 64 * kPrimitiveSampleRateHz / 1000;

enum EnvelopeShape {
    SHAPE_RAISED_COS,   /* 0.5 - 0.5*cos(pi*x): C1-continuous in and out */
    SHAPE_LINEAR,
    SHAPE_EXP_ATTACK,   /* 1 - exp(-4x): snappy, still continuous at 0 */
};

enum DecayShape {
    DECAY_RAISED_COS,   /* 0.5 + 0.5*cos(pi*x): C1-continuous to zero */
    DECAY_EXP,          /* Normalized exponential ending at zero */
    DECAY_LINEAR,
};

struct pulse_lobe {
    uint32_t duration_us;
    double level;
};

/*
 * The stock dodge touch streams concentrate their drive in short alternating
 * lobes. Generate independent pulses with that timing and leave a quiet tail
 * inside each advertised duration so rapid sequences retain their spacing.
 */
constexpr pulse_lobe kThudPulse[] = {
    {3200, 0.72}, {2700, -1.00}, {2350, 0.61}, {2100, -0.29},
};

constexpr pulse_lobe kLowTickPulse[] = {
    {2300, 1.00}, {2200, -0.82}, {1900, 0.61}, {1700, -0.34},
};

struct primitive_shape {
    uint32_t duration_ms;
    uint32_t attack_ms;
    EnvelopeShape attack_shape;
    uint32_t hold_ms;
    DecayShape decay_shape;
    double carrier_hz;
    float min_drive;
    float max_drive;
    const pulse_lobe* pulse = nullptr;
    size_t pulse_size = 0;
};

/*
 * Drive brackets for dodge at the existing FIFO voltage, interpolated by
 * CompositeEffect.scale. Stock 24 kHz effects 105 (slider), 305 (key release)
 * and 2 (click) give short, progressively stronger reference pulses. The
 * values below are electrical drive estimates pending actuator measurements.
 */
constexpr primitive_shape kPrimitiveShapes[] = {
    /* Duration, attack, attack shape, hold, decay shape, carrier, min/max drive. */
    /* NOOP       */ {0,  0, SHAPE_LINEAR,     0, DECAY_LINEAR,     kPrimitiveCarrierHz, 0.f,    0.f},
    /* CLICK      */ {14, 2, SHAPE_RAISED_COS, 1, DECAY_RAISED_COS, kPrimitiveCarrierHz, 0.085f, 0.60f},
    /* THUD       */ {24, 0, SHAPE_LINEAR,     0, DECAY_LINEAR,     0.0, 0.11f, 0.78f,
                       kThudPulse, ARRAY_SIZE(kThudPulse)},
    /* SPIN       */ {64, 3, SHAPE_RAISED_COS, 1, DECAY_LINEAR,     kPrimitiveCarrierHz, 0.070f, 0.56f},
    /* QUICK_RISE */ {20, 8, SHAPE_RAISED_COS, 1, DECAY_EXP,        kPrimitiveCarrierHz, 0.075f, 0.57f},
    /* SLOW_RISE  */ {48, 30, SHAPE_RAISED_COS, 2, DECAY_RAISED_COS, kPrimitiveCarrierHz, 0.060f, 0.53f},
    /* QUICK_FALL */ {20, 2, SHAPE_EXP_ATTACK, 2, DECAY_EXP,        kPrimitiveCarrierHz, 0.085f, 0.63f},
    /* LIGHT_TICK */ {6,  1, SHAPE_EXP_ATTACK, 0, DECAY_EXP,        140.0,               0.055f, 0.29f},
    /* LOW_TICK   */ {12, 0, SHAPE_LINEAR,     0, DECAY_LINEAR,     0.0, 0.105f, 0.50f,
                       kLowTickPulse, ARRAY_SIZE(kLowTickPulse)},
};

constexpr size_t kPrimitiveCount =
        sizeof(kPrimitiveShapes) / sizeof(kPrimitiveShapes[0]);

constexpr double kExpTail = 0.01831563888873418;  // exp(-4)

double envelope_at(EnvelopeShape shape, double x) {
    switch (shape) {
        case SHAPE_RAISED_COS:  return 0.5 - 0.5 * cos(M_PI * x);
        case SHAPE_LINEAR:      return x;
        case SHAPE_EXP_ATTACK:  return (1.0 - exp(-4.0 * x)) / (1.0 - kExpTail);
    }
    return x;
}

double decay_factor(DecayShape shape, double x) {
    switch (shape) {
        case DECAY_RAISED_COS:  return 0.5 + 0.5 * cos(M_PI * x);
        case DECAY_EXP:         return (exp(-4.0 * x) - kExpTail) / (1.0 - kExpTail);
        case DECAY_LINEAR:      return 1.0 - x;
    }
    return 1.0 - x;
}

/* Three lobes over the tail: the strength rises and falls three times. */
double spin_lobe_gain(double t, double tail_s) {
    const double lobe_hz = tail_s > 0.0 ? 3.0 / tail_s : 0.0;
    return 0.25 + 0.75 * (0.5 + 0.5 * cos(2.0 * M_PI * lobe_hz * t));
}

uint32_t make_transient_waveform(const primitive_shape& shape, uint32_t total,
                                 int8_t* out) {
    uint32_t offset = 0;
    for (size_t i = 0; i < shape.pulse_size; ++i) {
        const auto& lobe = shape.pulse[i];
        const uint32_t count = (lobe.duration_us * kPrimitiveSampleRateHz + 500000) / 1000000;
        if (count < 2 || count > total - offset)
            return 0;

        const double peak = lobe.level * shape.max_drive * 127.0;
        for (uint32_t j = 0; j < count; ++j) {
            const double window = 0.5 - 0.5 * cos(2.0 * M_PI * j / (count - 1));
            out[offset + j] = static_cast<int8_t>(lround(peak * window));
        }
        offset += count;
    }

    std::fill(out + offset, out + total, 0);
    return total;
}

uint32_t make_primitive_waveform(size_t idx, int8_t* out) {
    const primitive_shape &s = kPrimitiveShapes[idx];
    const uint32_t total = s.duration_ms * kPrimitiveSampleRateHz / 1000;

    if (total == 0 || total > kMaxPrimitiveSamples)
        return 0;
    if (s.pulse_size != 0)
        return make_transient_waveform(s, total, out);

    const uint32_t attack_n = s.attack_ms * kPrimitiveSampleRateHz / 1000;
    const uint32_t hold_n = s.hold_ms * kPrimitiveSampleRateHz / 1000;
    const uint32_t decay_n = total - attack_n - hold_n;
    using aidl::android::hardware::vibrator::CompositePrimitive;
    const bool is_spin = idx == static_cast<size_t>(CompositePrimitive::SPIN);
    const double tail_s = (double)(total - attack_n) / (double)kPrimitiveSampleRateHz;
    const double dphi = 2.0 * M_PI * s.carrier_hz / kPrimitiveSampleRateHz;

    double phase = 0.0;
    for (uint32_t i = 0; i < total; i++) {
        double gain;
        if (i < attack_n) {
            gain = envelope_at(s.attack_shape, (double)i / (double)attack_n);
        } else if (i < attack_n + hold_n) {
            gain = 1.0;
        } else {
            const double t = decay_n > 1
                    ? static_cast<double>(i - attack_n - hold_n) / (decay_n - 1)
                    : 1.0;
            gain = decay_factor(s.decay_shape, t);
        }

        if (is_spin && i >= attack_n)
            gain *= spin_lobe_gain((double)(i - attack_n) / (double)kPrimitiveSampleRateHz,
                                   tail_s);

        const double sample = sin(phase) * gain * s.max_drive * 127.0;
        phase += dphi;
        if (phase >= 2.0 * M_PI)
            phase -= 2.0 * M_PI;

        out[i] = (int8_t)lround(sample);
    }

    out[0] = 0;
    out[total - 1] = 0;
    return total;
}

struct PrimitiveStreams {
    int8_t samples[kPrimitiveCount][kMaxPrimitiveSamples] = {};
    effect_stream streams[kPrimitiveCount] = {};

    PrimitiveStreams() {
        for (size_t i = 0; i < kPrimitiveCount; ++i) {
            streams[i] = {static_cast<uint32_t>(i), make_primitive_waveform(i, samples[i]),
                          kPrimitiveSampleRateHz, samples[i]};
        }
    }
};

}  // namespace

const struct effect_stream *get_primitive_stream(uint32_t primitive_id,
                                                uint32_t *waveform_id) {
    if (waveform_id)
        *waveform_id = UINT32_MAX;
    if (primitive_id == 0 || primitive_id >= kPrimitiveCount)
        return nullptr;

    const auto* stream = VibrationEffectLoader::getFactoryPrimitiveStream(primitive_id);
    if (stream == nullptr) {
        static const PrimitiveStreams data;
        stream = &data.streams[primitive_id];
    }
    if (stream->length == 0)
        return nullptr;

    if (waveform_id)
        *waveform_id = stream->effect_id;
    return stream;
}

float get_primitive_gain(uint32_t primitive_id, const effect_stream& stream, float scale) {
    if (primitive_id >= kPrimitiveCount)
        return 0.f;

    using aidl::android::hardware::vibrator::CompositePrimitive;
    if (primitive_id == static_cast<uint32_t>(CompositePrimitive::LOW_TICK) &&
            stream.effect_id == kDodgeFactoryLowTickWaveformId) {
        // Calibrate the Dodge factory sample independently of the synthesized fallback.
        // Keep weak drag textures light and use the full factory signal at scale 1.
        constexpr float kMinimumGain = 0.08f;
        constexpr float kWeakScale = 0.20f;
        constexpr float kWeakGain = 0.18f;

        if (scale <= kWeakScale)
            return std::lerp(kMinimumGain, kWeakGain, scale / kWeakScale);

        return std::lerp(kWeakGain, 1.f, (scale - kWeakScale) / (1.f - kWeakScale));
    }

    const auto& shape = kPrimitiveShapes[primitive_id];
    if (shape.max_drive == 0.f)
        return 0.f;

    const float minGain = shape.min_drive / shape.max_drive;
    const float gain = minGain + (1.f - minGain) * scale;
    if (primitive_id == static_cast<uint32_t>(CompositePrimitive::QUICK_FALL) &&
            stream.effect_id == kDodgeFactoryQuickFallWaveformId) {
        // Keep the peak drive of the previous Dodge waveform (BIN 9).
        constexpr float kPreviousPeak = 39.f;
        constexpr float kFactoryFallPeak = 96.f;
        return gain * (kPreviousPeak / kFactoryFallPeak);
    }
    return gain;
}

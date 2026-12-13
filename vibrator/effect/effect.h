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
 */

#ifndef QTI_VIBRATOR_EFFECT_STREAM_H
#define QTI_VIBRATOR_EFFECT_STREAM_H
#include <stdint.h>

struct effect_stream {
    uint32_t   	    effect_id;
    uint32_t        length;
    uint32_t        play_rate_hz;
    const int8_t    *data;
};

const struct effect_stream *get_effect_stream(uint32_t effect_id);

inline constexpr uint32_t kPrimitiveSampleRateHz = 24000;
inline constexpr uint32_t kDodgeFactoryQuickFallWaveformId = 110;
inline constexpr uint32_t kDodgeFactoryLowTickWaveformId = 305;

// Resolve the playback stream for an AIDL primitive.
const struct effect_stream *get_primitive_stream(uint32_t primitive_id, uint32_t *waveform_id);

// Convert a validated AIDL scale in [0, 1] to the gain for the resolved waveform.
float get_primitive_gain(uint32_t primitive_id, const effect_stream& stream, float scale);

#endif

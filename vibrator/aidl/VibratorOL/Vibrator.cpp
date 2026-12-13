/*
 * Copyright (c) 2018-2021, The Linux Foundation. All rights reserved.
 *
 * Not a contribution.
 */

/*
 * Copyright 2018 The Android Open Source Project
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *      http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

/*
 * Changes from Qualcomm Innovation Center, Inc. are provided under the following license:
 * Copyright (c) 2022-2024, Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#define LOG_TAG "vendor.qti.vibratorOL"

#include <dirent.h>
#include <inttypes.h>
#include <linux/input.h>
#include <log/log.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <sys/ioctl.h>
#include <thread>
#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <vector>

#include "Vibrator.h"
#ifdef USE_EFFECT_STREAM
#include "effect.h"
#endif

namespace aidl {
namespace android {
namespace hardware {
namespace vibrator {

/*
 * Amplitude ladder. Pixel's cs40l26 HAL drives STRONG/MEDIUM/LIGHT at
 * 1.0 / 0.7 / 0.5 of full scale; mirror those ratios here.
 *
 * These are raw ff_effect magnitudes in the 0..0x7fff domain, and the PMIH010x
 * driver scales them linearly:
 *   play->vmax_mv = (magnitude * effect->vmax_mv) / 0x7fff
 * (qcom-hv-haptics.c, haptics_load_periodic_effect). So the ratio to 0x7fff is
 * exactly the fraction of the configured drive voltage.
 *   STRONG = 0x7fff -> 1.000
 *   MEDIUM = 0x5999 -> 0.700  (was 0x5fff, i.e. 0.750, before this change)
 *   LIGHT  = 0x3fff -> 0.500
 */
#define STRONG_MAGNITUDE        0x7fff
#define MEDIUM_MAGNITUDE        0x5999
#define LIGHT_MAGNITUDE         0x3fff
#define INVALID_VALUE           -1
#define CUSTOM_DATA_LEN         3
#define NAME_BUF_SIZE           32
#define MAX_PATTERN_ID          32767

#define test_bit(bit, array)    ((array)[(bit)/8] & (1<<((bit)%8)))

static const char LED_DEVICE[] = "/sys/class/leds/vibrator";
static const char HAPTICS_SYSFS[] = "/sys/class/qcom-haptics";

static constexpr int32_t ComposeDelayMaxMs = 1000;
static constexpr int32_t ComposeSizeMax = 256;

static constexpr double kPwleCarrierHz = 130.0052;
static constexpr uint32_t kPwleSampleRateHz = 16000;
static constexpr int32_t kPwlePrimitiveDurationMaxMs = 16383;
static constexpr int32_t kPwleCompositionSizeMax = 127;
/*
 * The kernel stores the calculated FIFO play time in u32 microseconds.
 * For F_16KHZ it calculates 1000 * samples / 16, so keep the multiplication
 * below UINT32_MAX to avoid an early or wrapped stop on long compositions.
 */
static constexpr size_t kPwleMaxSamples = UINT32_MAX / 1000U;

InputFFDevice::InputFFDevice()
{
    DIR *dp;
    struct dirent *dir;
    uint8_t ffBitmask[FF_CNT / 8];
    char devicename[PATH_MAX];
    const char *INPUT_DIR = "/dev/input/";
    char name[NAME_BUF_SIZE];
    int fd, ret;

    mVibraFd = INVALID_VALUE;
    mSupportGain = false;
    mSupportEffects = false;
    mSupportExternalControl = false;
    mCurrAppId = INVALID_VALUE;
    mCurrMagnitude = 0x7fff;
    mInExternalControl = false;

    dp = opendir(INPUT_DIR);
    if (!dp) {
        ALOGE("open %s failed, errno = %d", INPUT_DIR, errno);
        return;
    }

    memset(ffBitmask, 0, sizeof(ffBitmask));
    while ((dir = readdir(dp)) != NULL){
        if (dir->d_name[0] == '.' &&
            (dir->d_name[1] == '\0' ||
             (dir->d_name[1] == '.' && dir->d_name[2] == '\0')))
            continue;

        snprintf(devicename, PATH_MAX, "%s%s", INPUT_DIR, dir->d_name);
        fd = TEMP_FAILURE_RETRY(open(devicename, O_RDWR));
        if (fd < 0) {
            ALOGE("open %s failed, errno = %d", devicename, errno);
            continue;
        }

        ret = TEMP_FAILURE_RETRY(ioctl(fd, EVIOCGNAME(sizeof(name)), name));
        if (ret == -1) {
            ALOGE("get input device name %s failed, errno = %d\n", devicename, errno);
            close(fd);
            continue;
        }

        if (strcmp(name, "qcom-hv-haptics") && strcmp(name, "qti-haptics")) {
            ALOGD("not a qcom/qti haptics device\n");
            close(fd);
            continue;
        }

        ALOGI("%s is detected at %s\n", name, devicename);
        ret = TEMP_FAILURE_RETRY(ioctl(fd, EVIOCGBIT(EV_FF, sizeof(ffBitmask)), ffBitmask));
        if (ret == -1) {
            ALOGE("ioctl failed, errno = %d", errno);
            close(fd);
            continue;
        }

        if (test_bit(FF_CONSTANT, ffBitmask) ||
                test_bit(FF_PERIODIC, ffBitmask)) {
            mVibraFd = fd;
            if (test_bit(FF_CUSTOM, ffBitmask))
                mSupportEffects = true;
            if (test_bit(FF_GAIN, ffBitmask))
                mSupportGain = true;

            // Assume this soc is MSM_CPU_SUN.
            mSupportExternalControl = true;

            break;
        }

        close(fd);
    }

    closedir(dp);
}

bool InputFFDevice::isPresent() {
    return (mVibraFd != INVALID_VALUE);
}

/** Play vibration
 *
 *  @param effectId:  ID of the predefined effect will be played. If effectId is valid
 *                    (non-negative value), the timeoutMs value will be ignored, and the
 *                    real playing length will be set in param@playLengtMs and returned
 *                    to VibratorService. If effectId is invalid, value in param@timeoutMs
 *                    will be used as the play length for playing a constant effect.
 *  @param timeoutMs: playing length, non-zero means playing, zero means stop playing.
 *  @param playLengthMs: the playing length in ms unit which will be returned to
 *                    VibratorService if the request is playing a predefined effect.
 *                    The custom_data in periodic is reused for returning the playLengthMs
 *                    from kernel space to userspace if the pattern is defined in kernel
 *                    driver. It's been defined with following format:
 *                       <effect-ID, play-time-in-seconds, play-time-in-milliseconds>.
 *                    The effect-ID is used for passing down the predefined effect to
 *                    kernel driver, and the rest two parameters are used for returning
 *                    back the real playing length from kernel driver.
 */
int InputFFDevice::play(int effectId, uint32_t timeoutMs, long *playLengthMs) {
    struct ff_effect effect;
    struct input_event play;
    int16_t data[CUSTOM_DATA_LEN] = {0, 0, 0};
    int ret;
#ifdef USE_EFFECT_STREAM
    const struct effect_stream *stream;
#endif

    mtx.lock();
    /* For QMAA compliance, return OK even if vibrator device doesn't exist */
    if (!isPresent()) {
        if (playLengthMs != NULL)
            *playLengthMs = 0;
        mtx.unlock();
        return 0;
    }

    if (timeoutMs != 0) {
        if (mCurrAppId != INVALID_VALUE) {
            ret = TEMP_FAILURE_RETRY(ioctl(mVibraFd, EVIOCRMFF, mCurrAppId));
            if (ret == -1) {
                ALOGE("ioctl EVIOCRMFF failed, errno = %d", -errno);
                goto errout;
            }
            mCurrAppId = INVALID_VALUE;
        }

        memset(&effect, 0, sizeof(effect));
        if (effectId != INVALID_VALUE) {
            data[0] = effectId;
            effect.type = FF_PERIODIC;
            effect.u.periodic.waveform = FF_CUSTOM;
            effect.u.periodic.magnitude = mCurrMagnitude;
            effect.u.periodic.custom_data = data;
            effect.u.periodic.custom_len = sizeof(int16_t) * CUSTOM_DATA_LEN;
            effect.replay.length = timeoutMs;
#ifdef USE_EFFECT_STREAM
            stream = get_effect_stream(effectId);
            if (stream != NULL) {
                effect.u.periodic.custom_data = (int16_t *)stream;
                effect.u.periodic.custom_len = sizeof(*stream);
            }
#endif
        } else {
            effect.type = FF_CONSTANT;
            effect.u.constant.level = mCurrMagnitude;
            effect.replay.length = timeoutMs;
        }

        effect.id = mCurrAppId;
        effect.replay.delay = 0;

        ret = TEMP_FAILURE_RETRY(ioctl(mVibraFd, EVIOCSFF, &effect));
        if (ret == -1) {
            ALOGE("ioctl EVIOCSFF failed, errno = %d", -errno);
            goto errout;
        }

        mCurrAppId = effect.id;
        if (effectId != INVALID_VALUE && playLengthMs != NULL) {
            *playLengthMs = data[1] * 1000 + data[2];
#ifdef USE_EFFECT_STREAM
            if (stream != NULL && stream->play_rate_hz != 0)
                *playLengthMs = ((stream->length * 1000) / stream->play_rate_hz) + 1;
#endif
        }

        play.value = 1;
        play.type = EV_FF;
        play.code = mCurrAppId;
        play.time.tv_sec = 0;
        play.time.tv_usec = 0;
        ret = TEMP_FAILURE_RETRY(write(mVibraFd, (const void*)&play, sizeof(play)));
        if (ret == -1) {
            ALOGE("write failed, errno = %d\n", -errno);
            ret = TEMP_FAILURE_RETRY(ioctl(mVibraFd, EVIOCRMFF, mCurrAppId));
            if (ret == -1)
                ALOGE("ioctl EVIOCRMFF failed, errno = %d", -errno);
            goto errout;
        }
    } else if (mCurrAppId != INVALID_VALUE) {
        ret = TEMP_FAILURE_RETRY(ioctl(mVibraFd, EVIOCRMFF, mCurrAppId));
        if (ret == -1) {
            ALOGE("ioctl EVIOCRMFF failed, errno = %d", -errno);
            goto errout;
        }
        mCurrAppId = INVALID_VALUE;
    }
    mtx.unlock();
    return 0;

errout:
    mCurrAppId = INVALID_VALUE;
    mtx.unlock();
    return ret;
}

int InputFFDevice::on(int32_t timeoutMs) {
    // The driver stops FF_CONSTANT at replay.length. Keep the ID valid for off().
    return play(INVALID_VALUE, timeoutMs, nullptr);
}

int InputFFDevice::setAmplitude(uint8_t amplitude) {
    int tmp, ret;
    struct input_event ie;

    /* For QMAA compliance, return OK even if vibrator device doesn't exist */
    if (!isPresent())
        return 0;

    tmp = amplitude * (STRONG_MAGNITUDE - LIGHT_MAGNITUDE) / 255;
    tmp += LIGHT_MAGNITUDE;
    ie.type = EV_FF;
    ie.code = FF_GAIN;
    ie.value = tmp;

    ret = TEMP_FAILURE_RETRY(write(mVibraFd, &ie, sizeof(ie)));
    if (ret == -1) {
        ALOGE("write FF_GAIN failed, errno = %d", -errno);
        return ret;
    }

    mCurrMagnitude = tmp;
    return 0;
}

int InputFFDevice::playEffect(int effectId, EffectStrength es, long *playLengthMs) {
    if (effectId > MAX_PATTERN_ID) {
        ALOGE("effect id %d exceeds %d", effectId, MAX_PATTERN_ID);
        return -1;
    }

    switch (es) {
    case EffectStrength::LIGHT:
        mCurrMagnitude = LIGHT_MAGNITUDE;
        break;
    case EffectStrength::MEDIUM:
        mCurrMagnitude = MEDIUM_MAGNITUDE;
        break;
    case EffectStrength::STRONG:
        mCurrMagnitude = STRONG_MAGNITUDE;
        break;
    default:
        return -1;
    }

    return play(effectId, INVALID_VALUE, playLengthMs);
}

int InputFFDevice::stop() {
    std::lock_guard lock(mtx);
    if (mCurrAppId == INVALID_VALUE)
        return 0;

    if (TEMP_FAILURE_RETRY(ioctl(mVibraFd, EVIOCRMFF, mCurrAppId)) == -1) {
        ALOGE("ioctl EVIOCRMFF failed, errno = %d", errno);
        return -1;
    }

    mCurrAppId = INVALID_VALUE;
    return 0;
}

int InputFFDevice::playFifo(const int8_t* samples, size_t numSamples, uint32_t playRateHz,
                            long* playLengthMs) {
    struct ff_effect effect;
    struct input_event play;
    int ret;

    struct {
        uint32_t idx;
        uint32_t length;
        uint32_t play_rate_hz;
        const uint8_t *data;
    } fifo = {
        .idx = 0,
        .length = (uint32_t)numSamples,
        .play_rate_hz = playRateHz,
        .data = (const uint8_t *)samples,
    };

    if (playLengthMs)
        *playLengthMs = 0;

    std::lock_guard lock(mtx);
    if (!isPresent())
        return -ENODEV;

    if (mCurrAppId != INVALID_VALUE) {
        if (TEMP_FAILURE_RETRY(ioctl(mVibraFd, EVIOCRMFF, mCurrAppId)) == -1) {
            ALOGE("playFifo: EVIOCRMFF failed, errno = %d", errno);
            return -1;
        }
        mCurrAppId = INVALID_VALUE;
    }

    memset(&effect, 0, sizeof(effect));
    effect.type = FF_PERIODIC;
    effect.u.periodic.waveform = FF_CUSTOM;
    effect.u.periodic.magnitude = STRONG_MAGNITUDE;
    effect.u.periodic.custom_data = (int16_t *)&fifo;
    effect.u.periodic.custom_len = sizeof(fifo);
    effect.id = INVALID_VALUE;

    ret = TEMP_FAILURE_RETRY(ioctl(mVibraFd, EVIOCSFF, &effect));
    if (ret == -1) {
        ALOGE("playFifo: EVIOCSFF failed, errno = %d", errno);
        return ret;
    }

    mCurrAppId = effect.id;
    play = {};
    play.value = 1;
    play.type = EV_FF;
    play.code = mCurrAppId;
    ret = TEMP_FAILURE_RETRY(write(mVibraFd, &play, sizeof(play)));
    if (ret != static_cast<int>(sizeof(play))) {
        const int error = ret < 0 ? errno : EIO;
        ALOGE("playFifo: write failed, errno = %d", error);
        if (TEMP_FAILURE_RETRY(ioctl(mVibraFd, EVIOCRMFF, mCurrAppId)) != -1)
            mCurrAppId = INVALID_VALUE;
        return -error;
    }

    if (playLengthMs)
        *playLengthMs = (numSamples * 1000L + playRateHz - 1) / playRateHz;
    return 0;
}

LedVibratorDevice::LedVibratorDevice() {
    char devicename[PATH_MAX];
    int fd;

    mDetected = false;

    snprintf(devicename, sizeof(devicename), "%s/%s", LED_DEVICE, "activate");
    fd = TEMP_FAILURE_RETRY(open(devicename, O_RDWR));
    if (fd < 0) {
        ALOGE("open %s failed, errno = %d", devicename, errno);
        return;
    }

    mDetected = true;
}

int LedVibratorDevice::write_value(const char *file, const char *value) {
    int fd;
    int ret;

    fd = TEMP_FAILURE_RETRY(open(file, O_WRONLY));
    if (fd < 0) {
        ALOGE("open %s failed, errno = %d", file, errno);
        return -errno;
    }

    ret = TEMP_FAILURE_RETRY(write(fd, value, strlen(value) + 1));
    if (ret == -1) {
        ret = -errno;
    } else if (ret != strlen(value) + 1) {
        /* even though EAGAIN is an errno value that could be set
           by write() in some cases, none of them apply here.  So, this return
           value can be clearly identified when debugging and suggests the
           caller that it may try to call vibrator_on() again */
        ret = -EAGAIN;
    } else {
        ret = 0;
    }

    errno = 0;
    close(fd);

    return ret;
}

int LedVibratorDevice::on(int32_t timeoutMs) {
    char file[PATH_MAX];
    char value[32];
    int ret;

    snprintf(file, sizeof(file), "%s/%s", LED_DEVICE, "state");
    ret = write_value(file, "1");
    if (ret < 0)
       goto error;

    snprintf(file, sizeof(file), "%s/%s", LED_DEVICE, "duration");
    snprintf(value, sizeof(value), "%u\n", timeoutMs);
    ret = write_value(file, value);
    if (ret < 0)
       goto error;

    snprintf(file, sizeof(file), "%s/%s", LED_DEVICE, "activate");
    ret = write_value(file, "1");
    if (ret < 0)
       goto error;

    return 0;

error:
    ALOGE("Failed to turn on vibrator ret: %d\n", ret);
    return ret;
}

int LedVibratorDevice::off()
{
    char file[PATH_MAX];
    int ret;

    snprintf(file, sizeof(file), "%s/%s", LED_DEVICE, "activate");
    ret = write_value(file, "0");
    return ret;
}

static bool is_VI_sense_supported() {
    char visense_sysfs[50];
    char visense[3];
    int fd, ret;

    ret = snprintf(visense_sysfs, sizeof(visense_sysfs), "%s%s", HAPTICS_SYSFS, "/visense_enabled");
    if (ret < 0) {
        ALOGE("Failed to generate visense_enabled path name, ret = %d\n", ret);
        return false;
    }

    fd = TEMP_FAILURE_RETRY(open(visense_sysfs, O_RDONLY));
    if (fd < 0) {
        ALOGE("Open %s failed, fd = %d\n", visense_sysfs, fd);
        return false;
    }

    ret = TEMP_FAILURE_RETRY(read(fd, visense, sizeof(visense)));
    close(fd);
    if (ret < 0) {
        ALOGE("Failed to read %s, errno = %d\n", visense_sysfs, errno);
        return false;
    }

    return atoi(visense);
}

/*
 * LRA resonant period, in microseconds, of the actuator fitted to dodge.
 *
 * Source: the DT property qcom,lra-period-us is overridden to <7692> for this
 * board by oplus/oplus_misc/oplus-misc-23821.dtsi, which the dodge overlay
 * (dodge-23821-sun-overlay.dts) includes on top of the pmih010x.dtsi default of
 * <6667>. The driver stores it verbatim into chip->config.t_lra_us and never
 * writes it back, so 7692 is effectively a build-time constant here.
 *
 * Deliberately NOT read from /sys/class/qcom-haptics/t_lra_us at runtime:
 * that node carries the generic sysfs label, and hal_vibrator_default is only
 * granted write (not read) access to vendor_sysfs_haptics, so a runtime read
 * always fails EACCES under SELinux. See AUDIT_A.md.
 *
 * Note lra_frequency_hz (the closed-loop value) reads 0 on dodge because no
 * calibration has run, so it cannot be used as a source either.
 */
static constexpr uint32_t LRA_PERIOD_US = 7692;

VibratorOL::VibratorOL() {
    mSupportVISense = is_VI_sense_supported();
}

VibratorOL::~VibratorOL() {
    cancelComposition();
}

ndk::ScopedAStatus VibratorOL::getCapabilities(int32_t* _aidl_return) {
    *_aidl_return = IVibrator::CAP_ON_CALLBACK;

    /*
     * Advertised before the ledVib early-return below, because the value does
     * not depend on which playback backend is selected: getResonantFrequency()
     * reports a compile-time constant (LRA_PERIOD_US) and cannot fail, so every
     * backend can honour it. VibratorService only queries f0 when this bit is
     * set; IVibrator.aidl documents the flag as "Support is reflected in
     * getCapabilities (CAP_GET_RESONANT_FREQUENCY)".
     */
    *_aidl_return |= IVibrator::CAP_GET_RESONANT_FREQUENCY;

    if (ledVib.mDetected) {
        *_aidl_return |= IVibrator::CAP_PERFORM_CALLBACK;
        ALOGD("QTI Vibrator reporting capabilities: %d", *_aidl_return);
        return ndk::ScopedAStatus::ok();
    }

    if (ff.mSupportGain)
        *_aidl_return |= IVibrator::CAP_AMPLITUDE_CONTROL;
    if (ff.mSupportEffects) {
       *_aidl_return |= IVibrator::CAP_PERFORM_CALLBACK;
       *_aidl_return |= IVibrator::CAP_COMPOSE_EFFECTS;
    }
    if (ff.mSupportExternalControl)
        *_aidl_return |= IVibrator::CAP_EXTERNAL_CONTROL;

    /*
     * composePwle() is advertised only when the FF device is actually there:
     * it is implemented entirely on top of FF_CUSTOM FIFO playback, and
     * composePwle() itself rejects the request with EX_UNSUPPORTED_OPERATION
     * when the device is missing. Advertising it unconditionally made the
     * framework choose PWLE for effects this HAL could then not play.
     */
    if (ff.isPresent())
        *_aidl_return |= IVibrator::CAP_COMPOSE_PWLE_EFFECTS;

    ALOGD("QTI Vibrator reporting capabilities: %d", *_aidl_return);
    return ndk::ScopedAStatus::ok();
}

ndk::ScopedAStatus VibratorOL::off() {
    ALOGD("QTI Vibrator off");
    cancelComposition();

    const int ret = ledVib.mDetected ? ledVib.off() : ff.stop();
    if (ret != 0)
        return ndk::ScopedAStatus::fromExceptionCode(EX_SERVICE_SPECIFIC);

    return ndk::ScopedAStatus::ok();
}

ndk::ScopedAStatus VibratorOL::on(int32_t timeoutMs,
                                const std::shared_ptr<IVibratorCallback>& callback) {
    int ret;

    cancelComposition();
    ALOGD("Vibrator on for timeoutMs: %d", timeoutMs);
    if (ledVib.mDetected)
        ret = ledVib.on(timeoutMs);
    else
        ret = ff.on(timeoutMs);

    if (ret != 0)
        return ndk::ScopedAStatus(AStatus_fromExceptionCode(EX_SERVICE_SPECIFIC));

    if (callback != nullptr) {
        std::thread([=] {
            ALOGD("Starting on on another thread");
            usleep(timeoutMs * 1000);
            ALOGD("Notifying on complete");
            if (!callback->onComplete().isOk()) {
                ALOGE("Failed to call onComplete");
            }
        }).detach();
    }

    return ndk::ScopedAStatus::ok();
}

ndk::ScopedAStatus VibratorOL::perform(Effect effect, EffectStrength es, const std::shared_ptr<IVibratorCallback>& callback, int32_t* _aidl_return) {
    long playLengthMs;
    int ret;

    if (ledVib.mDetected)
        return ndk::ScopedAStatus(AStatus_fromExceptionCode(EX_UNSUPPORTED_OPERATION));

    ALOGD("Vibrator perform effect %d", effect);

    if (es != EffectStrength::LIGHT && es != EffectStrength::MEDIUM && es != EffectStrength::STRONG)
        return ndk::ScopedAStatus(AStatus_fromExceptionCode(EX_UNSUPPORTED_OPERATION));

    /*
     * Map AOSP Effect to a ColorOS waveform id.
     *
     * The id passed down is a *waveform id*: the key space used both by
     * /odm/etc/vibrator/9999/def/effect_<id>.bin and by vibrator_effect.json.
     * With USE_EFFECT_STREAM enabled, get_effect_stream(id) resolves it to the
     * raw FIFO sample data from that json, so any id present in def_style plays
     * directly and never touches the kernel DT effect table.
     *
     * Every id below is cross-checked against the official scene table
     * (my_product/etc/vibrator/effect_waveform.xml, 442 entries) where
     * "effect_id" is the logical scene and "waveform_id" is the bin index.
     * Only waveform_id values that actually ship as a .bin are used.
     */
    int effectId;
    switch (effect) {
        /*
         * wav=2 -> effect_moderate_short_vibrate_once (RAM, TOUCH, 110ms).
         * Kept over wav=10 pressure_key_click_effect: that bin is 13650 B and
         * its official duration is 37ms, so it is a pressure-shell artifact
         * rather than a core UI click, and at 24 kHz it would play 569ms.
         * wav=2 is the shortest "moderate" entry in the official short-vibrate
         * ladder (weakest=wav1, weak=wav2... ) and is already field-proven.
         */
        case Effect::CLICK:        effectId = 2;   break;
        /* wav=315 -> effect_lockacreen_feedback (RTP, TOUCH, 115ms). */
        case Effect::DOUBLE_CLICK: effectId = 315; break;
        /* wav=111 -> effect_other_keyboard_medium (RTP, TOUCH, 36ms). */
        case Effect::TICK:         effectId = 111; break;
        /* wav=1 -> effect_weak_short_vibrate_once (RAM, TOUCH, 35ms). */
        case Effect::THUD:         effectId = 1;   break;
        /* wav=7 -> effect_customized_weak_granular (RAM, TOUCH, 30ms). */
        case Effect::POP:          effectId = 7;   break;
        /* wav=6 -> effect_customized_strong_granular (RAM, TOUCH, 45ms). */
        case Effect::HEAVY_CLICK:  effectId = 6;   break;
        /*
         * wav=105 -> effect_other_stepable_regulate (RTP, TOUCH, 66ms).
         * Official slider-step feedback, 126 B / 5.2ms of waveform: exactly the
         * granularity a texture tick wants.
         */
        case Effect::TEXTURE_TICK: effectId = 105; break;

        /*
         * RINGTONE_1..RINGTONE_11 -> two official series, interleaved.
         *
         * Only five RINGTONE-usage bins ship (wav 41..45). They have exact
         * NOTIFICATION brothers with the same name suffix (wav 366..370,
         * effect_message_*). Both series are the same five motifs at
         * different lengths, so RINGTONE_1..10 walks short/long per motif and
         * RINGTONE_11 reuses the longest one:
         *
         *   RINGTONE_1  wav367 message_streak      390ms
         *   RINGTONE_2  wav42  notification_streak 2081ms
         *   RINGTONE_3  wav369 message_remind      330ms
         *   RINGTONE_4  wav44  notification_remind 6000ms
         *   RINGTONE_5  wav368 message_heartbeat   470ms
         *   RINGTONE_6  wav43  notification_heartbeat 3968ms
         *   RINGTONE_7  wav366 message_symphonic   580ms
         *   RINGTONE_8  wav41  notification_symphonic 2729ms
         *   RINGTONE_9  wav370 message_rapid       430ms
         *   RINGTONE_10 wav45  notification_rapid  4516ms
         *   RINGTONE_11 wav43  notification_heartbeat 3968ms (longest motif)
         */
        case Effect::RINGTONE_1:   effectId = 367; break;
        case Effect::RINGTONE_2:   effectId = 42;  break;
        case Effect::RINGTONE_3:   effectId = 369; break;
        case Effect::RINGTONE_4:   effectId = 44;  break;
        case Effect::RINGTONE_5:   effectId = 368; break;
        case Effect::RINGTONE_6:   effectId = 43;  break;
        case Effect::RINGTONE_7:   effectId = 366; break;
        case Effect::RINGTONE_8:   effectId = 41;  break;
        case Effect::RINGTONE_9:   effectId = 370; break;
        case Effect::RINGTONE_10:  effectId = 45;  break;
        case Effect::RINGTONE_11:  effectId = 43;  break;

        /* Pre-existing offload-only mappings, unchanged. */
        case Effect::RINGTONE_12:  effectId = 41;  break;
        case Effect::RINGTONE_13:  effectId = 42;  break;
        case Effect::RINGTONE_14:  effectId = 43;  break;
        case Effect::RINGTONE_15:  effectId = 45;  break;

        /*
         * No waveform id exists for any other Effect. Reject instead of
         * forwarding the raw enum value downstream: an unmapped number would
         * otherwise be interpreted as a waveform id.
         */
        default:
            ALOGE("Vibrator perform: unsupported effect %d", static_cast<int>(effect));
            return ndk::ScopedAStatus(AStatus_fromExceptionCode(EX_UNSUPPORTED_OPERATION));
    }

    cancelComposition();
    ret = ff.playEffect(effectId, es, &playLengthMs);
    if (ret != 0)
        return ndk::ScopedAStatus(AStatus_fromExceptionCode(EX_SERVICE_SPECIFIC));

    if (callback != nullptr) {
        std::thread([=] {
            ALOGD("Starting perform on another thread");
            usleep(playLengthMs * 1000);
            ALOGD("Notifying perform complete");
            callback->onComplete();
        }).detach();
    }

    *_aidl_return = playLengthMs;
    return ndk::ScopedAStatus::ok();
}

ndk::ScopedAStatus VibratorOL::getSupportedEffects(std::vector<Effect>* _aidl_return) {
    if (ledVib.mDetected)
        return ndk::ScopedAStatus::ok();

    /*
     * Keep this list in sync with the switch in perform(): only report an
     * effect there when it has a real waveform id from the official scene
     * table, otherwise VibratorService will forward requests that we then
     * have to reject.
     *
     * The offload branch only adds the four RINGTONE slots that the AON offload
     * path was written for; on dodge ro.vendor.qc_aon_presence is unset, so
     * Offload.mEnabled is always 0 and that branch stays dormant.
     */
    *_aidl_return = {Effect::CLICK, Effect::DOUBLE_CLICK, Effect::TICK, Effect::THUD,
                     Effect::POP, Effect::HEAVY_CLICK, Effect::TEXTURE_TICK,
                     Effect::RINGTONE_1, Effect::RINGTONE_2, Effect::RINGTONE_3,
                     Effect::RINGTONE_4, Effect::RINGTONE_5, Effect::RINGTONE_6,
                     Effect::RINGTONE_7, Effect::RINGTONE_8, Effect::RINGTONE_9,
                     Effect::RINGTONE_10, Effect::RINGTONE_11};

    if (Offload.mEnabled == 1) {
        _aidl_return->insert(_aidl_return->end(), {Effect::RINGTONE_12, Effect::RINGTONE_13,
                                                   Effect::RINGTONE_14, Effect::RINGTONE_15});
    }

    return ndk::ScopedAStatus::ok();
}

ndk::ScopedAStatus VibratorOL::setAmplitude(float amplitude) {
    uint8_t tmp;
    int ret;

    if (ledVib.mDetected)
        return ndk::ScopedAStatus(AStatus_fromExceptionCode(EX_UNSUPPORTED_OPERATION));

    ALOGD("Vibrator set amplitude: %f", amplitude);

    if (amplitude <= 0.0f || amplitude > 1.0f)
        return ndk::ScopedAStatus(AStatus_fromExceptionCode(EX_ILLEGAL_ARGUMENT));

    if (ff.mInExternalControl)
        return ndk::ScopedAStatus(AStatus_fromExceptionCode(EX_UNSUPPORTED_OPERATION));

    tmp = (uint8_t)(amplitude * 0xff);
    ret = ff.setAmplitude(tmp);
    if (ret != 0)
        return ndk::ScopedAStatus(AStatus_fromExceptionCode(EX_SERVICE_SPECIFIC));

    return ndk::ScopedAStatus::ok();
}

ndk::ScopedAStatus VibratorOL::setExternalControl(bool enabled) {
    if (ledVib.mDetected)
        return ndk::ScopedAStatus(AStatus_fromExceptionCode(EX_UNSUPPORTED_OPERATION));

    ALOGD("Vibrator set external control: %d", enabled);
    if (!ff.mSupportExternalControl)
        return ndk::ScopedAStatus(AStatus_fromExceptionCode(EX_UNSUPPORTED_OPERATION));

    ff.mInExternalControl = enabled;
    return ndk::ScopedAStatus::ok();
}

ndk::ScopedAStatus VibratorOL::getCompositionDelayMax(int32_t* maxDelayMs) {
    *maxDelayMs = ComposeDelayMaxMs;
    return ndk::ScopedAStatus::ok();
}

ndk::ScopedAStatus VibratorOL::getCompositionSizeMax(int32_t* maxSize) {
    *maxSize = ComposeSizeMax;
    return ndk::ScopedAStatus::ok();
}

ndk::ScopedAStatus VibratorOL::getSupportedPrimitives(std::vector<CompositePrimitive>* supported) {
    *supported =  {
        CompositePrimitive::NOOP,   CompositePrimitive::CLICK,
        CompositePrimitive::THUD,   CompositePrimitive::SPIN,
        CompositePrimitive::QUICK_RISE, CompositePrimitive::SLOW_RISE,
        CompositePrimitive::QUICK_FALL, CompositePrimitive::LIGHT_TICK,
        CompositePrimitive::LOW_TICK,
    };
    return ndk::ScopedAStatus::ok();
}

#ifndef USE_EFFECT_STREAM
static int getPrimitiveDurationFromSysfs(uint32_t primitive_id, int32_t* durationMs) {
    int count = 0;
    int fd = 0;
    int ret = 0;
    /* the Max primitive id is 32767, so define the size of primitive_buf to 6 */
    char primitive_buf[6];
    /* the max primitive_duration is the max value of int32, so define the size to 10 */
    char primitive_duration[10];
    char primitive_duration_sysfs[50];

    ret = snprintf(primitive_duration_sysfs, sizeof(primitive_duration_sysfs), "%s%s", HAPTICS_SYSFS, "/primitive_duration");
    if (ret < 0) {
        ALOGE("Failed to get primitive duration node, ret = %d\n", ret);
        return ret;
    }

    count = snprintf(primitive_buf, sizeof(primitive_buf), "%d%c", primitive_id, '\n');
    if (count < 0) {
        ALOGE("Failed to get primitive id, count = %d\n", count);
        ret = count;
        return ret;
    }

    fd = TEMP_FAILURE_RETRY(open(primitive_duration_sysfs, O_RDWR));
    if (fd < 0) {
        ALOGE("open %s failed, errno = %d", primitive_duration_sysfs, errno);
        ret = fd;
        return ret;
    }

    ret = TEMP_FAILURE_RETRY(write(fd, primitive_buf, count));
    if (ret < 0) {
        ALOGE("write primitive %d failed, errno = %d", primitive_id, errno);
        goto close_fd;
    }

    ret = TEMP_FAILURE_RETRY(lseek(fd, 0, SEEK_SET));
    if (ret < 0) {
        ALOGE("lseek fd to file head failed, errno = %d", errno);
        goto close_fd;
    }

    ret = TEMP_FAILURE_RETRY(read(fd, primitive_duration, sizeof(primitive_duration)));
    if (ret < 0) {
        ALOGE("read primitive %d failed, errno = %d", primitive_id, errno);
        goto close_fd;
    }

    *durationMs = atoi(primitive_duration);
    *durationMs /= 1000;

close_fd:
    ret = TEMP_FAILURE_RETRY(close(fd));
    if (ret < 0) {
        ALOGE("close primitive duration device failed, errno = %d", errno);
        return ret;
    }

    return ret;
}
#endif  /* !USE_EFFECT_STREAM */

ndk::ScopedAStatus VibratorOL::getPrimitiveDuration(CompositePrimitive primitive,
                                                  int32_t* durationMs) {
    uint32_t primitive_id = static_cast<uint32_t>(primitive);

    if (durationMs == nullptr)
        return ndk::ScopedAStatus::fromExceptionCode(EX_ILLEGAL_ARGUMENT);

    /*
     * Same resolution as playback (compose -> get_primitive_stream),
     * so the duration the framework plans a composition with is derived from
     * the exact samples that will be played. Under the old code this function
     * and playback used two different paths, and a primitive whose waveform
     * was missing left *durationMs untouched -- an uninitialised read.
     */
    *durationMs = 0;

    if (primitive == CompositePrimitive::NOOP) {
        /* No waveform: a NOOP contributes nothing but its delayMs. */
        ALOGD("primitive-%d duration is 0ms", primitive);
        return ndk::ScopedAStatus::ok();
    }

#ifdef USE_EFFECT_STREAM
    uint32_t waveform_id = UINT32_MAX;
    const struct effect_stream *stream =
            get_primitive_stream(primitive_id, &waveform_id);

    if (stream != nullptr && stream->play_rate_hz != 0 && stream->length > 0) {
        *durationMs = (stream->length * 1000L + stream->play_rate_hz - 1) /
                stream->play_rate_hz;
        ALOGD("primitive-%d duration is %dms (waveform %u, %u samples @ %u Hz)",
              primitive, *durationMs, waveform_id, stream->length,
              stream->play_rate_hz);
        return ndk::ScopedAStatus::ok();
    }

    ALOGE("primitive-%d has no waveform", primitive);
    return ndk::ScopedAStatus::fromExceptionCode(EX_UNSUPPORTED_OPERATION);
#else
    /* For QMAA compliance */
    if (!ff.isPresent()) {
        *durationMs = 0;
        return ndk::ScopedAStatus::ok();
    }

    int ret = getPrimitiveDurationFromSysfs(primitive_id, durationMs);
    if (ret < 0)
        return ndk::ScopedAStatus::fromExceptionCode(EX_UNSUPPORTED_OPERATION);

    ALOGD("primitive-%d duration is %dms", primitive, *durationMs);
    return ndk::ScopedAStatus::ok();
#endif
}

void VibratorOL::cancelComposition() {
    if (!composeThread.joinable())
        return;

    {
        std::lock_guard lock(composeMutex);
        compositionCancelled = true;
    }
    composeCondition.notify_one();
    composeThread.join();
}

#ifdef USE_EFFECT_STREAM
namespace {

struct ComposeSlot {
    const effect_stream* stream;
    size_t offset;
    float gain;
};

std::vector<int8_t> buildComposeSamples(const std::vector<ComposeSlot>& slots,
                                        size_t sampleCount) {
    std::vector<int8_t> samples(sampleCount, 0);
    for (const auto& slot : slots) {
        for (size_t i = 0; i < slot.stream->length; ++i) {
            samples[slot.offset + i] =
                    static_cast<int8_t>(std::lround(slot.stream->data[i] * slot.gain));
        }
    }
    return samples;
}

}  // namespace
#endif

ndk::ScopedAStatus VibratorOL::compose(const std::vector<CompositeEffect>& composite,
                                     const std::shared_ptr<IVibratorCallback>& callback) {
#ifdef USE_EFFECT_STREAM
    if (composite.empty() || composite.size() > ComposeSizeMax)
        return ndk::ScopedAStatus::fromExceptionCode(EX_ILLEGAL_ARGUMENT);
    if (ledVib.mDetected || !ff.mSupportEffects)
        return ndk::ScopedAStatus::fromExceptionCode(EX_UNSUPPORTED_OPERATION);

    size_t sampleCount = 0;
    std::vector<ComposeSlot> slots;
    slots.reserve(composite.size());
    for (const auto& effect : composite) {
        if (effect.delayMs < 0 || effect.delayMs > ComposeDelayMaxMs ||
                !(effect.scale >= 0.0f && effect.scale <= 1.0f)) {
            return ndk::ScopedAStatus::fromExceptionCode(EX_ILLEGAL_ARGUMENT);
        }

        sampleCount += effect.delayMs * kPrimitiveSampleRateHz / 1000;
        if (effect.primitive == CompositePrimitive::NOOP)
            continue;

        const auto primitive_id = static_cast<uint32_t>(effect.primitive);
        const auto* stream = get_primitive_stream(primitive_id, nullptr);
        if (stream == nullptr || stream->play_rate_hz != kPrimitiveSampleRateHz)
            return ndk::ScopedAStatus::fromExceptionCode(EX_UNSUPPORTED_OPERATION);
        const float gain = get_primitive_gain(primitive_id, *stream, effect.scale);
        slots.push_back({stream, sampleCount, gain});
        sampleCount += stream->length;
    }

    cancelComposition();
    long playLengthMs = sampleCount * 1000L / kPrimitiveSampleRateHz;
    if (!slots.empty()) {
        // Copy the original PCM at its native rate, with only requested delays.
        // The driver refills its hardware FIFO for effects longer than one load.
        const auto samples = buildComposeSamples(slots, sampleCount);
        if (ff.playFifo(samples.data(), samples.size(), kPrimitiveSampleRateHz,
                        &playLengthMs) != 0) {
            return ndk::ScopedAStatus::fromExceptionCode(EX_SERVICE_SPECIFIC);
        }
    } else if (ff.stop() != 0) {
        return ndk::ScopedAStatus::fromExceptionCode(EX_SERVICE_SPECIFIC);
    }

    ALOGD("compose: %zu primitives, %zu samples @ %u Hz, %ld ms",
          slots.size(), sampleCount, kPrimitiveSampleRateHz, playLengthMs);
    const auto deadline = std::chrono::steady_clock::now() +
            std::chrono::milliseconds(playLengthMs);

    {
        std::lock_guard lock(composeMutex);
        compositionCancelled = false;
    }
    composeThread = std::thread([this, deadline, callback, hasPlayback = !slots.empty()] {
        {
            std::unique_lock lock(composeMutex);
            const bool cancelled = composeCondition.wait_until(lock, deadline,
                    [this] { return compositionCancelled; });
            if (!cancelled && hasPlayback)
                ff.stop();
        }
        if (callback)
            callback->onComplete();
    });
    return ndk::ScopedAStatus::ok();
#else
    (void)composite;
    (void)callback;
    return ndk::ScopedAStatus::fromExceptionCode(EX_UNSUPPORTED_OPERATION);
#endif
}

ndk::ScopedAStatus VibratorOL::getSupportedAlwaysOnEffects(std::vector<Effect>* _aidl_return __unused) {
    return ndk::ScopedAStatus(AStatus_fromExceptionCode(EX_UNSUPPORTED_OPERATION));
}

ndk::ScopedAStatus VibratorOL::alwaysOnEnable(int32_t id __unused, Effect effect __unused,
                                            EffectStrength strength __unused) {
    return ndk::ScopedAStatus(AStatus_fromExceptionCode(EX_UNSUPPORTED_OPERATION));
}

ndk::ScopedAStatus VibratorOL::alwaysOnDisable(int32_t id __unused) {
    return ndk::ScopedAStatus(AStatus_fromExceptionCode(EX_UNSUPPORTED_OPERATION));
}

ndk::ScopedAStatus VibratorOL::getResonantFrequency(float *resonantFreqHz) {
    /*
     * f0 = 1e6 / LRA_PERIOD_US = 1e6 / 7692 = 130.0052 Hz.
     *
     * Not gated on ff.isPresent(): unlike composePwle() the value does not come
     * from the FF device, so a non-functional input node should not stop us
     * from reporting the actuator resonance the DT describes.
     */
    *resonantFreqHz = 1000000.0f / (float)LRA_PERIOD_US;
    ALOGD("Vibrator resonant frequency: %f Hz (lra period %u us)",
          *resonantFreqHz, LRA_PERIOD_US);

    return ndk::ScopedAStatus::ok();
}

ndk::ScopedAStatus VibratorOL::getQFactor(float *qFactor __unused) {
    return ndk::ScopedAStatus(AStatus_fromExceptionCode(EX_UNSUPPORTED_OPERATION));
}

ndk::ScopedAStatus VibratorOL::getFrequencyResolution(float *freqResolutionHz __unused) {
    return ndk::ScopedAStatus(AStatus_fromExceptionCode(EX_UNSUPPORTED_OPERATION));
}

ndk::ScopedAStatus VibratorOL::getFrequencyMinimum(float *freqMinimumHz __unused) {
    return ndk::ScopedAStatus(AStatus_fromExceptionCode(EX_UNSUPPORTED_OPERATION));
}

ndk::ScopedAStatus VibratorOL::getBandwidthAmplitudeMap(std::vector<float> *_aidl_return __unused) {
    return ndk::ScopedAStatus(AStatus_fromExceptionCode(EX_UNSUPPORTED_OPERATION));
}

ndk::ScopedAStatus VibratorOL::getPwlePrimitiveDurationMax(int32_t *durationMs) {
    *durationMs = kPwlePrimitiveDurationMaxMs;
    return ndk::ScopedAStatus::ok();
}

ndk::ScopedAStatus VibratorOL::getPwleCompositionSizeMax(int32_t *maxSize) {
    *maxSize = kPwleCompositionSizeMax;
    return ndk::ScopedAStatus::ok();
}

ndk::ScopedAStatus VibratorOL::getSupportedBraking(std::vector<Braking> *supported) {
    *supported = {Braking::NONE};
    return ndk::ScopedAStatus::ok();
}

ndk::ScopedAStatus VibratorOL::composePwle(const std::vector<PrimitivePwle> &composite,
                           const std::shared_ptr<IVibratorCallback> &callback) {
    if (composite.empty() || composite.size() > kPwleCompositionSizeMax)
        return ndk::ScopedAStatus::fromExceptionCode(EX_ILLEGAL_ARGUMENT);

    if (!ff.isPresent())
        return ndk::ScopedAStatus(AStatus_fromExceptionCode(EX_UNSUPPORTED_OPERATION));

    /*
     * The FIFO is a realtime sample stream: one sample per FIFO clock, no
     * carrier generated by the chip (haptics_init_custom_effect() sets
     * auto_res_disable on the FIFO sink, so there is no resonance-driven
     * synthetic carrier to lean on). What the buffer contains IS the drive
     * signal, so it has to be a continuous carrier with the amplitude envelope
     * from the request multiplied onto it.
     *
     * Two consequences that shape the code below:
     *  - amplitude 0 is the only thing that means silence; a non-zero start or
     *    end amplitude is honoured and is not remapped to "minimum feelable";
     *  - the carrier phase is carried across segment boundaries, so a segment
     *    that starts where the previous one ended cannot produce a step.
     *
     * The carrier frequency is NOT taken from the request yet: the requested
     * start/end frequency needs a frequency response measurement before a
     * mapping from requested Hz to drive amplitude can be justified, and
     * writing one in without that measurement would be a guess. Every segment
     * is generated at f0 until then.
     */
    int64_t totalDurationMs = 0;
    for (const auto &segment : composite) {
        if (segment.getTag() == PrimitivePwle::active) {
            const auto &active = segment.get<PrimitivePwle::active>();
            if (active.duration <= 0 || active.duration > kPwlePrimitiveDurationMaxMs) {
                ALOGE("composePwle: active segment with duration %d", active.duration);
                return ndk::ScopedAStatus::fromExceptionCode(EX_ILLEGAL_ARGUMENT);
            }
            totalDurationMs += active.duration;
        } else if (segment.getTag() == PrimitivePwle::braking) {
            const auto &braking = segment.get<PrimitivePwle::braking>();
            if (braking.duration < 0 || braking.duration > kPwlePrimitiveDurationMaxMs) {
                ALOGE("composePwle: braking segment with duration %d", braking.duration);
                return ndk::ScopedAStatus::fromExceptionCode(EX_ILLEGAL_ARGUMENT);
            }
            totalDurationMs += braking.duration;
        }
    }

    if (totalDurationMs <= 0)
        return ndk::ScopedAStatus::fromExceptionCode(EX_ILLEGAL_ARGUMENT);

    const size_t totalSamples = (size_t)(totalDurationMs * kPwleSampleRateHz / 1000);
    if (totalSamples == 0 || totalSamples > kPwleMaxSamples) {
        ALOGE("composePwle: %zu samples exceeds the safe FIFO duration limit (%zu)", totalSamples,
              kPwleMaxSamples);
        return ndk::ScopedAStatus::fromExceptionCode(EX_ILLEGAL_ARGUMENT);
    }

    std::vector<int8_t> samples(totalSamples, 0);
    const double dphi = 2.0 * M_PI * kPwleCarrierHz / (double)kPwleSampleRateHz;
    double phase = 0.0;
    size_t offset = 0;

    for (const auto &segment : composite) {
        if (segment.getTag() != PrimitivePwle::active) {
            /* Braking segment: zero drive, and the carrier keeps its phase. */
            const auto &braking = segment.get<PrimitivePwle::braking>();
            const size_t n = (size_t)braking.duration * kPwleSampleRateHz / 1000;
            offset = std::min(offset + n, totalSamples);
            phase += dphi * (double)n;
            phase = fmod(phase, 2.0 * M_PI);
            continue;
        }

        const auto &active = segment.get<PrimitivePwle::active>();
        const size_t n = std::min((size_t)active.duration * kPwleSampleRateHz / 1000,
                                  totalSamples - offset);
        if (!std::isfinite(active.startAmplitude) || !std::isfinite(active.endAmplitude) ||
                active.startAmplitude < 0.0f || active.startAmplitude > 1.0f ||
                active.endAmplitude < 0.0f || active.endAmplitude > 1.0f) {
            ALOGE("composePwle: amplitude outside [0, 1]");
            return ndk::ScopedAStatus::fromExceptionCode(EX_ILLEGAL_ARGUMENT);
        }
        const double startAmp = active.startAmplitude;
        const double endAmp = active.endAmplitude;
        const double startFreq = active.startFrequency;
        const double endFreq = active.endFrequency;

        if (startFreq > 0.0f && endFreq > 0.0f &&
            (std::fabs(startFreq - endFreq) > 0.5 ||
             std::fabs(startFreq - (float)kPwleCarrierHz) > 0.5)) {
            ALOGI("composePwle: frequency sweep %.1f -> %.1f Hz is not synthesised, "
                  "every segment is played at f0 %.1f Hz",
                  startFreq, endFreq, kPwleCarrierHz);
        }

        for (size_t i = 0; i < n; i++) {
            const double t = (n > 1) ? (double)i / (double)(n - 1) : 1.0;
            const double amp = startAmp + t * (endAmp - startAmp);
            samples[offset + i] = (int8_t)lround(sin(phase) * amp * 127.0);
            phase += dphi;
            if (phase >= 2.0 * M_PI)
                phase -= 2.0 * M_PI;
        }

        offset += n;
    }

    long playLengthMs = 0;
    cancelComposition();
    int ret = ff.playFifo(samples.data(), samples.size(), kPwleSampleRateHz, &playLengthMs);
    if (ret < 0) {
        ALOGE("composePwle: play failed, ret=%d", ret);
        return ndk::ScopedAStatus(AStatus_fromExceptionCode(EX_SERVICE_SPECIFIC));
    }

    ALOGD("composePwle: %zu samples, %ld ms, %zu segments", samples.size(),
          playLengthMs, composite.size());

    const auto deadline = std::chrono::steady_clock::now() +
            std::chrono::milliseconds(playLengthMs);
    {
        std::lock_guard lock(composeMutex);
        compositionCancelled = false;
    }
    composeThread = std::thread([this, deadline, callback] {
        {
            std::unique_lock lock(composeMutex);
            const bool cancelled = composeCondition.wait_until(lock, deadline,
                    [this] { return compositionCancelled; });
            if (!cancelled && ff.stop() != 0)
                ALOGE("composePwle: failed to stop completed playback");
        }
        if (callback && !callback->onComplete().isOk())
            ALOGE("composePwle: failed to call onComplete");
    });

    return ndk::ScopedAStatus::ok();
}

}  // namespace vibrator
}  // namespace hardware
}  // namespace android
}  // namespace aidl

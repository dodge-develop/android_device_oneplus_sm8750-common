/*
 * Copyright (C) 2025 The LineageOS Project
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#define LOG_TAG "VibrationEffectLoader"

#include "VibrationEffectLoader.h"

#include <aidl/android/hardware/vibrator/CompositePrimitive.h>
#include <android-base/logging.h>
#include <android-base/properties.h>

#include <array>
#include <fstream>
#include <memory>

/*
 * Example of valid vibrator_effect.json:
 *
 * {
 *   "9999": {
 *     "def_style": [
 *       {
 *         "effect_file": "/odm/etc/vibrator/9999/def/effect_0.bin",
 *         "effect_id": 0,
 *         "play_rate_hz": 24000
 *       },
 *       ...
 *     ],
 *     "soft_style": [
 *       {
 *         "effect_file": "/odm/etc/vibrator/9999/soft/effect_0.bin",
 *         "effect_id": 0,
 *         "play_rate_hz": 24000
 *       },
 *       ...
 *     ]
 *   },
 *   ...
 * }
 */

namespace {
const auto kConfigPath = "/odm/etc/vibrator/vibrator_effect.json";

const auto kKeyDefStyle = "def_style";
const auto kKeySoftStyle = "soft_style";
const auto kKeyEffectFile = "effect_file";
const auto kKeyEffectId = "effect_id";
const auto kKeyPlayRateHz = "play_rate_hz";

const int8_t* LoadEffectDataFromFile(const std::string& path, uint32_t& length) {
    std::ifstream file(path, std::ios::binary);
    if (!file.is_open()) {
        LOG(ERROR) << "Failed to open data file: " << path;
        return nullptr;
    }

    file.seekg(0, std::ios::end);
    const std::streamoff size = file.tellg();
    if (size <= 0 || size > UINT32_MAX) {
        LOG(ERROR) << "Invalid waveform size for " << path << ": " << size;
        return nullptr;
    }
    length = static_cast<uint32_t>(size);
    file.seekg(0, std::ios::beg);

    int8_t* data = new int8_t[length];
    if (!file.read(reinterpret_cast<char*>(data), length)) {
        LOG(ERROR) << "Failed to read data file: " << path;
        delete[] data;
        return nullptr;
    }

    LOG(DEBUG) << "Successfully read data from " << path << ", length=" << length;

    return data;
}
};  // anonymous namespace

VibrationEffectLoader &VibrationEffectLoader::getInstance() {
    static VibrationEffectLoader instance;
    return instance;
}

const effect_stream* VibrationEffectLoader::getFactoryPrimitiveStream(uint32_t primitive_id) {
    struct FactoryPrimitive {
        std::unique_ptr<const int8_t[]> samples;
        effect_stream stream{};
    };

    static const auto primitives = [] {
        // Indexed by CompositePrimitive. IDs refer to Dodge's factory default BINs.
        constexpr std::array<uint32_t, 9> waveformIds = {
            0,    // NOOP
            2,    // CLICK: short single vibration
            6,    // THUD: strong granular impact
            5,    // SPIN: left-to-right movement
            303,  // QUICK_RISE: simulated key release
            363,  // SLOW_RISE: progressively stronger buildup
            kDodgeFactoryQuickFallWaveformId,  // QUICK_FALL: short pulse with a decaying tail
            105,  // LIGHT_TICK: adjustable slider step
            kDodgeFactoryLowTickWaveformId,  // LOW_TICK: weak simulated key release
        };
        std::array<FactoryPrimitive, waveformIds.size()> streams{};

        const auto device = android::base::GetProperty("ro.product.odm.device", "");
        if (device != "dodge" && device != "OP5D0DL1" && device != "OP5D55L1")
            return streams;

        // Use the original paths because vibrator_effect.json can redirect these IDs.
        for (size_t i = 1; i < waveformIds.size(); ++i) {
            const uint32_t id = waveformIds[i];
            const auto path = "/odm/etc/vibrator/9999/def/effect_" + std::to_string(id) + ".bin";
            auto& primitive = streams[i];
            uint32_t length;
            primitive.samples.reset(LoadEffectDataFromFile(path, length));
            if (primitive.samples)
                primitive.stream = {id, length, kPrimitiveSampleRateHz, primitive.samples.get()};
        }
        return streams;
    }();

    if (primitive_id >= primitives.size() || !primitives[primitive_id].samples)
        return nullptr;
    return &primitives[primitive_id].stream;
}

effect_stream* VibrationEffectLoader::getEffectStream(uint32_t effect_id) {
    if ((effect_id & 0x8000) != 0) {
        effect_id = translatePrimitiveToEffect(effect_id & 0x7fff);
    }

    auto entry = effect_map_.find(effect_id);
    if (entry != effect_map_.end()) {
        LOG(DEBUG) << __func__ << ": Found an effect for id: " << effect_id;
        return &entry->second;
    }
    LOG(WARNING) << __func__ << ": Cannot find an effect for id: " << effect_id;
    return nullptr;
}

VibrationEffectLoader::VibrationEffectLoader() {
    std::ifstream config_stream(kConfigPath);
    if (!config_stream) {
        LOG(INFO) << "Couldn't open " << kConfigPath
                  << " for parsing, falling back to built-in effects.";
        return;
    }
    auto node = parseEffectJson(config_stream);
    if (node.isNull()) {
        LOG(ERROR) << "Failed to parse " << kConfigPath << ", falling back to built-in effects.";
        return;
    }
    loadEffects(std::move(node));
}

VibrationEffectLoader::~VibrationEffectLoader() {
    std::for_each(effect_map_.begin(), effect_map_.end(), [](auto&& v) { delete[] v.second.data; });
}

Json::Value VibrationEffectLoader::parseEffectJson(std::ifstream& config_stream) {
    Json::Value root;
    Json::CharReaderBuilder builder;
    std::string errs;

    if (!Json::parseFromStream(builder, config_stream, &root, &errs)) {
        LOG(ERROR) << "Failed to parse config JSON stream, error: " << errs;
        return Json::Value::null;
    }
    if (!root.isObject()) {
        LOG(ERROR) << "Root must be an object";
        return Json::Value::null;
    }

    /*
     * Every profile object (one per vibrator type, e.g. "9999") carries both
     * def_style and soft_style, which are two different sets of bins. Load
     * both instead of returning only the first def_style found: a profile
     * whose def_style ships fewer ids than soft_style would otherwise drop
     * those primitives entirely (soft_style on dodge is missing 305, for
     * example), and the HAL would lose the waveform for them.
     */
    Json::Value merged(Json::arrayValue);
    for (auto&& node : root) {
        if (!node.isObject())
            continue;

        for (const auto* key : {kKeyDefStyle, kKeySoftStyle}) {
            const auto &arr = node[key];
            if (!arr.isArray())
                continue;
            for (const auto &entry : arr)
                merged.append(entry);
        }
    }

    if (!merged.empty()) {
        return merged;
    }
    LOG(ERROR) << "No effect node found in config";
    return Json::Value::null;
}

void VibrationEffectLoader::loadEffects(Json::Value&& effect_nodes) {
    for (auto&& node : effect_nodes) {
        auto attr = node[kKeyEffectId];
        if (!attr.isUInt()) {
            LOG(ERROR) << "Invalid effect_id";
            continue;
        }
        uint32_t effect_id = attr.asUInt();

        attr = node[kKeyPlayRateHz];
        if (!attr.isUInt()) {
            LOG(ERROR) << "Invalid play_rate_hz";
            continue;
        }
        uint32_t play_rate_hz = attr.asUInt();

        uint32_t length;
        auto data = LoadEffectDataFromFile(node[kKeyEffectFile].asString(), length);
        if (!data) {
            continue;
        }

        LOG(INFO) << "Loaded an effect. id: " << effect_id << ", length: " << length
            << ", play_rate_hz: " << play_rate_hz;

        /*
         * def_style is appended before soft_style, so an id present in both is
         * already loaded from def_style and the soft_style copy of the same id
         * is dropped here -- matching which bin the device ships as the
         * default style.
         */
        auto inserted = effect_map_.emplace(effect_id,
                effect_stream{effect_id, length, play_rate_hz, data});
        if (!inserted.second) {
            LOG(INFO) << "Ignoring duplicate effect id " << effect_id
                      << " from the secondary style";
            delete[] data;
        }
    }
}

uint32_t VibrationEffectLoader::translatePrimitiveToEffect(uint32_t primitive_id) {
    using namespace aidl::android::hardware::vibrator;
    const auto prim = static_cast<CompositePrimitive>(primitive_id);

    LOG(DEBUG) << __func__ << ": trying to translate a composite primitive: " << primitive_id;

    using enum CompositePrimitive;
    // Tagged effect lookups use the legacy numbering. Compositions resolve their own streams.
    switch (prim) {
        case NOOP:
            return 0xFFFF;
        case CLICK:
            return static_cast<uint32_t>(CLICK);
        case THUD:
            return static_cast<uint32_t>(THUD);
        case SPIN:
            return static_cast<uint32_t>(SPIN);
        case QUICK_RISE:
            return static_cast<uint32_t>(QUICK_RISE);
        case SLOW_RISE:
            return static_cast<uint32_t>(SLOW_RISE);
        case QUICK_FALL:
            return static_cast<uint32_t>(QUICK_FALL);
        case LIGHT_TICK:
            return static_cast<uint32_t>(LIGHT_TICK);
        case LOW_TICK:
            return static_cast<uint32_t>(LOW_TICK);
        default:
            break;
    }

    return 0xFFFF;
}

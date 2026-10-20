/*
 * SPDX-FileCopyrightText: 2025 The LineageOS Project
 * SPDX-License-Identifier: Apache-2.0
 */

#define LOG_TAG "vibrator.richtap.oplus"

#include "Vibrator.h"

#include <android-base/properties.h>
#include <log/log.h>
#include <unistd.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdlib>

#include "aac_vibra_function.h"

namespace aidl {
namespace android {
namespace hardware {
namespace vibrator {

namespace {

constexpr char kDevicePath[] = "/dev/awinic_haptic";
constexpr char kConfigPath[] = "/odm/etc/aac_richtap.config";
constexpr char kComposeStepProp[] = "persist.vendor.vibrator.richtap.compose_step";

/*
 * aac_vibra_looper_prebaked_effect() ids, offset by the blob before indexing
 * aac_richtap.config:
 *   0x1000 + n: prebaked table, n = 0..2
 *   0x3001 + n: JND transients, n = 0..10, low to high sharpness
 */
constexpr uint32_t kPrebakedClick = 0x1000;        // 12ms, ~177Hz
constexpr uint32_t kPrebakedDoubleClick = 0x1001;  // 85ms
constexpr uint32_t kJndThud = 0x3001;              // 36ms
constexpr uint32_t kJndPop = 0x3006;               // 19ms, ~109Hz
/* 3 cycles at f0 with a hard stop; 0x1002 is an ~85Hz push that feels like an ERM. */
constexpr uint32_t kJndHeavyClick = 0x3008;        // 18ms, ~166Hz
constexpr uint32_t kJndTick = 0x300b;              // 11ms

/* Output scales with strength; < 70, 70..89 and >= 90 pick the waveform level. */
constexpr int32_t kStrengthLight = 69;
constexpr int32_t kStrengthMedium = 89;
constexpr int32_t kStrengthStrong = 99;

constexpr uint8_t kTextureTickGain = 179;

constexpr int32_t kCompletionMarginMs = 20;

/* How long on() waits for its setAmplitude() before starting anyway. */
constexpr int32_t kAmplitudeWaitMs = 5;

/* A prebaked id missing from the config plays nothing and reports 1ms. */
constexpr int32_t kMinValidDurationMs = 2;

/* Lowest amplitude the LRA still renders perceptibly. */
constexpr uint8_t kMinAmplitude = 16;

/* HE v1 pattern: one header int, then 17 ints per event. */
constexpr int32_t kHeVersion = 1;
constexpr int32_t kHeEventInts = 17;
constexpr int32_t kHeContinuous = 0x1000;
constexpr int32_t kHeTransient = 0x1001;
constexpr int32_t kHePoints = 4;
constexpr int32_t kComposeSizeMax = 16;
constexpr int32_t kComposeDelayMaxMs = 1000;

struct CurvePoint {
    int32_t timeMs;
    /* HE: percentage of the event intensity.  Envelope: 0..100. */
    int32_t intensity;
    /* HE: offset added to the event frequency (-50..150). */
    int32_t freq;
};

struct PrimitiveDef {
    bool transient;
    /* HE frequency, 0..100.  Selects the JND waveform for transients. */
    int32_t freq;
    /* For transients, the duration of the JND waveform the frequency selects. */
    int32_t durationMs;
    uint32_t jndId;
    CurvePoint points[kHePoints];
};

const PrimitiveDef* primitiveDef(CompositePrimitive primitive) {
    static const PrimitiveDef kClick = {true, 80, 12, 0x300a, {}};
    static const PrimitiveDef kTick = {true, 95, 11, kJndTick, {}};
    static const PrimitiveDef kLowTick = {true, 45, 19, kJndPop, {}};
    static const PrimitiveDef kThud = {true, 0, 36, kJndThud, {}};
    static const PrimitiveDef kSpin = {
            false, 50, 150, 0, {{0, 0, -10}, {50, 100, 10}, {100, 100, 10}, {150, 0, -10}}};
    static const PrimitiveDef kQuickRise = {
            false, 50, 150, 0, {{0, 0, 0}, {100, 50, 0}, {140, 100, 0}, {150, 0, 0}}};
    static const PrimitiveDef kSlowRise = {
            false, 50, 400, 0, {{0, 0, 0}, {250, 40, 0}, {390, 100, 0}, {400, 0, 0}}};
    static const PrimitiveDef kQuickFall = {
            false, 50, 100, 0, {{0, 0, 0}, {10, 100, 0}, {40, 50, 0}, {100, 0, 0}}};

    switch (primitive) {
        case CompositePrimitive::CLICK:
            return &kClick;
        case CompositePrimitive::LIGHT_TICK:  // VibrationEffect.Composition.PRIMITIVE_TICK
            return &kTick;
        case CompositePrimitive::LOW_TICK:
            return &kLowTick;
        case CompositePrimitive::THUD:
            return &kThud;
        case CompositePrimitive::SPIN:
            return &kSpin;
        case CompositePrimitive::QUICK_RISE:
            return &kQuickRise;
        case CompositePrimitive::SLOW_RISE:
            return &kSlowRise;
        case CompositePrimitive::QUICK_FALL:
            return &kQuickFall;
        default:
            return nullptr;
    }
}

/*
 * The HE player shapes transient intensities as
 *   out = I * (1 + jnd_value) ^ ((I - 100) / jnd_step)
 * with jnd 0.14 / 10.0 from aac_richtap.config, which leaves low scales
 * barely perceptible.  AIDL expects scale to track output strength, so feed
 * the player the inverse of that curve.
 */
constexpr double kJndValue = 0.14;
constexpr double kJndStep = 10.0;
/* Output for scale 0, as a fraction of full scale. */
constexpr double kMinFeelableOutput = 0.1;

int32_t heTransientIntensity(float scale) {
    double target = 100.0 * (kMinFeelableOutput + (1.0 - kMinFeelableOutput) * scale);
    double lo = 0.0, hi = 100.0;

    for (int i = 0; i < 24; i++) {
        double mid = (lo + hi) / 2;
        double out = mid * std::pow(1.0 + kJndValue, (mid - 100.0) / kJndStep);
        (out < target ? lo : hi) = mid;
    }

    return std::clamp(static_cast<int32_t>(std::lround(hi)), 1, 100);
}

int32_t strengthForScale(float scale) {
    if (scale >= 0.9f) return kStrengthStrong;
    if (scale >= 0.6f) return kStrengthMedium;
    return kStrengthLight;
}

ndk::ScopedAStatus unsupported() {
    return ndk::ScopedAStatus::fromExceptionCode(EX_UNSUPPORTED_OPERATION);
}

ndk::ScopedAStatus serviceError() {
    return ndk::ScopedAStatus::fromExceptionCode(EX_SERVICE_SPECIFIC);
}

ndk::ScopedAStatus illegalArgument() {
    return ndk::ScopedAStatus::fromExceptionCode(EX_ILLEGAL_ARGUMENT);
}

}  // namespace

Vibrator::Vibrator() {
    setenv("RICHTAP_DEVICE_PATH", kDevicePath, 0);
    setenv("ENV_RICHTAP_CONFIG_PATH", kConfigPath, 0);

    /* aac_vibra_init() is not safe to retry, so wait for the node instead. */
    for (int i = 0; i < 40 && access(kDevicePath, R_OK | W_OK) != 0; i++) {
        usleep(50 * 1000);
    }

    uint32_t deviceType = 0;
    int ret = aac_vibra_init(&deviceType);
    if (ret) {
        ALOGE("RichTap init failed: %d", ret);
        return;
    }

    aac_vibra_looper_start();
    mReady = true;
    ALOGI("RichTap ready, device type %u", deviceType);
}

Vibrator::~Vibrator() {
    cancelPendingOn();
    stopStepPlayer();
}

void Vibrator::startPendingOnLocked() {
    int32_t ret = aac_vibra_looper_on(mPendingOnMs);
    if (ret < 0) ALOGE("RichTap on(%d) failed: %d", mPendingOnMs, ret);
    mPendingOnMs = 0;
}

void Vibrator::cancelPendingOn() {
    {
        std::lock_guard<std::mutex> lock(mOnLock);
        mPendingOnMs = 0;
    }
    mOnCond.notify_all();
    if (mOnThread.joinable()) mOnThread.join();
}

void Vibrator::applyGain(uint8_t amplitude) {
    if (aac_vibra_setAmplitude(amplitude)) ALOGW("Failed to set gain %u", amplitude);
}

void Vibrator::notifyComplete(int32_t durationMs,
                              const std::shared_ptr<IVibratorCallback>& callback) {
    if (callback == nullptr) return;

    /*
     * The looper and the kernel stream worker start the waveform a few ms
     * after the call returns.  The framework turns the vibrator off on this
     * callback, so firing it exactly at durationMs would cut the braking
     * cycles at the end and let the LRA ring out.
     */
    std::thread([durationMs, callback] {
        usleep((durationMs + kCompletionMarginMs) * 1000);
        if (!callback->onComplete().isOk()) ALOGE("Failed to call onComplete");
    }).detach();
}

ndk::ScopedAStatus Vibrator::getCapabilities(int32_t* _aidl_return) {
    *_aidl_return = IVibrator::CAP_ON_CALLBACK | IVibrator::CAP_PERFORM_CALLBACK |
                    IVibrator::CAP_AMPLITUDE_CONTROL | IVibrator::CAP_COMPOSE_EFFECTS;
    return ndk::ScopedAStatus::ok();
}

ndk::ScopedAStatus Vibrator::off() {
    cancelPendingOn();
    stopStepPlayer();
    if (!mReady) return ndk::ScopedAStatus::ok();

    /*
     * aac_vibra_off() is an empty stub.  Stop the performer before the looper:
     * if the looper's own stop finds an effect still playing it marks it
     * interrupted, and then holds the next effect back by interrupt_protect_time
     * (30ms) while our completion callback still fires on the original
     * schedule, so the framework turns that effect off before it plays.
     */
    int32_t index = -1;
    if (aac_vibra_stop(&index)) {
        ALOGE("RichTap stop failed");
        return serviceError();
    }
    /* Drops queued and resumable patterns so nothing replays after this. */
    aac_vibra_looper_stopPerformHe();

    return ndk::ScopedAStatus::ok();
}

ndk::ScopedAStatus Vibrator::on(int32_t timeoutMs,
                                const std::shared_ptr<IVibratorCallback>& callback) {
    if (!mReady) return serviceError();
    if (timeoutMs <= 0) return illegalArgument();

    cancelPendingOn();
    stopStepPlayer();

    /*
     * The framework calls setAmplitude() right after on().  Starting here
     * would play the head of the waveform at the previous vibration's gain,
     * and the kernel holds its lock for the whole RTP write, so the new gain
     * only lands near the end: a weak notification makes the next oneshot
     * feel soft and drawn out.  Start from setAmplitude() instead, or after
     * a short wait if it never comes.
     */
    {
        std::lock_guard<std::mutex> lock(mOnLock);
        mPendingOnMs = timeoutMs;
    }
    mOnThread = std::thread([this] {
        std::unique_lock<std::mutex> lock(mOnLock);
        if (mOnCond.wait_for(lock, std::chrono::milliseconds(kAmplitudeWaitMs),
                             [this] { return mPendingOnMs == 0; }))
            return;
        applyGain(mAmplitude);
        startPendingOnLocked();
    });

    notifyComplete(timeoutMs, callback);
    return ndk::ScopedAStatus::ok();
}

ndk::ScopedAStatus Vibrator::perform(Effect effect, EffectStrength es,
                                     const std::shared_ptr<IVibratorCallback>& callback,
                                     int32_t* _aidl_return) {
    uint32_t id;
    int32_t strength;
    uint8_t gain = UINT8_MAX;

    switch (es) {
        case EffectStrength::LIGHT:
            strength = kStrengthLight;
            break;
        case EffectStrength::MEDIUM:
            strength = kStrengthMedium;
            break;
        case EffectStrength::STRONG:
            strength = kStrengthStrong;
            break;
        default:
            return unsupported();
    }

    switch (effect) {
        case Effect::CLICK:
            id = kPrebakedClick;
            break;
        case Effect::DOUBLE_CLICK:
            id = kPrebakedDoubleClick;
            break;
        case Effect::HEAVY_CLICK:
            id = kJndHeavyClick;
            break;
        case Effect::TICK:
            id = kJndTick;
            break;
        case Effect::TEXTURE_TICK:
            /* Softer than TICK via the gain, so all three strengths stay distinct. */
            id = kJndTick;
            gain = kTextureTickGain;
            break;
        case Effect::THUD:
            id = kJndThud;
            break;
        case Effect::POP:
            id = kJndPop;
            break;
        default:
            return unsupported();
    }

    if (!mReady) return serviceError();

    cancelPendingOn();
    stopStepPlayer();
    applyGain(gain);

    int32_t durationMs = aac_vibra_looper_prebaked_effect(id, strength);
    if (durationMs < kMinValidDurationMs) {
        ALOGE("Effect %d (id 0x%x) unavailable: %d", static_cast<int>(effect), id, durationMs);
        return serviceError();
    }

    notifyComplete(durationMs, callback);
    *_aidl_return = durationMs;
    return ndk::ScopedAStatus::ok();
}

ndk::ScopedAStatus Vibrator::getSupportedEffects(std::vector<Effect>* _aidl_return) {
    *_aidl_return = {Effect::CLICK, Effect::DOUBLE_CLICK, Effect::TICK,        Effect::THUD,
                     Effect::POP,   Effect::HEAVY_CLICK,  Effect::TEXTURE_TICK};
    return ndk::ScopedAStatus::ok();
}

ndk::ScopedAStatus Vibrator::setAmplitude(float amplitude) {
    if (amplitude <= 0.0f || amplitude > 1.0f) return illegalArgument();
    if (!mReady) return serviceError();

    uint8_t value = static_cast<uint8_t>(std::lround(amplitude * UINT8_MAX));
    {
        std::lock_guard<std::mutex> lock(mOnLock);
        mAmplitude = std::max(value, kMinAmplitude);
        applyGain(mAmplitude);
        if (mPendingOnMs > 0) startPendingOnLocked();
    }
    mOnCond.notify_all();
    return ndk::ScopedAStatus::ok();
}

ndk::ScopedAStatus Vibrator::setExternalControl(bool enabled __unused) {
    return unsupported();
}

ndk::ScopedAStatus Vibrator::getCompositionDelayMax(int32_t* maxDelayMs) {
    *maxDelayMs = kComposeDelayMaxMs;
    return ndk::ScopedAStatus::ok();
}

ndk::ScopedAStatus Vibrator::getCompositionSizeMax(int32_t* maxSize) {
    *maxSize = kComposeSizeMax;
    return ndk::ScopedAStatus::ok();
}

ndk::ScopedAStatus Vibrator::getSupportedPrimitives(std::vector<CompositePrimitive>* supported) {
    *supported = {CompositePrimitive::NOOP,       CompositePrimitive::CLICK,
                  CompositePrimitive::THUD,       CompositePrimitive::SPIN,
                  CompositePrimitive::QUICK_RISE, CompositePrimitive::SLOW_RISE,
                  CompositePrimitive::QUICK_FALL, CompositePrimitive::LIGHT_TICK,
                  CompositePrimitive::LOW_TICK};
    return ndk::ScopedAStatus::ok();
}

ndk::ScopedAStatus Vibrator::getPrimitiveDuration(CompositePrimitive primitive,
                                                  int32_t* durationMs) {
    if (primitive == CompositePrimitive::NOOP) {
        *durationMs = 0;
        return ndk::ScopedAStatus::ok();
    }

    const PrimitiveDef* def = primitiveDef(primitive);
    if (def == nullptr) return unsupported();

    *durationMs = def->durationMs;
    return ndk::ScopedAStatus::ok();
}

/* One HE pattern for the whole composition, so the blob keeps the timing exact. */
int32_t Vibrator::composeHe(const std::vector<CompositeEffect>& composite) {
    /* type, relativeTime, intensity, freq, duration, then the curve points. */
    static_assert(5 + kHePoints * 3 == kHeEventInts);

    std::vector<int32_t> pattern = {kHeVersion};
    pattern.reserve(1 + composite.size() * kHeEventInts);
    int32_t cursorMs = 0;

    for (const auto& e : composite) {
        cursorMs += e.delayMs;

        const PrimitiveDef* def = primitiveDef(e.primitive);
        if (def == nullptr || e.scale <= 0.0f) continue;

        int32_t intensity =
                def->transient
                        ? heTransientIntensity(e.scale)
                        : std::clamp(static_cast<int32_t>(std::lround(e.scale * 100)), 1, 100);
        pattern.insert(pattern.end(),
                       {def->transient ? kHeTransient : kHeContinuous, cursorMs, intensity,
                        def->freq, def->transient ? 0 : def->durationMs});
        for (const auto& p : def->points) {
            pattern.insert(pattern.end(), {p.timeMs, p.intensity, p.freq});
        }

        cursorMs += def->durationMs;
    }

    if (pattern.size() == 1) return cursorMs;

    stopStepPlayer();
    int32_t ret = aac_vibra_looper_post(pattern.data(), pattern.size(), 0, 1, UINT8_MAX, 0);
    if (ret < 0) {
        ALOGE("RichTap HE post failed: %d", ret);
        return ret;
    }

    return std::max(cursorMs, ret);
}

/* Fallback that plays each primitive separately from a worker thread. */
int32_t Vibrator::composeStep(const std::vector<CompositeEffect>& composite) {
    int32_t totalMs = 0;
    for (const auto& e : composite) {
        const PrimitiveDef* def = primitiveDef(e.primitive);
        totalMs += e.delayMs + (def ? def->durationMs : 0);
    }

    stopStepPlayer();
    applyGain(UINT8_MAX);
    mStepThread = std::thread([this, composite] {
        std::unique_lock<std::mutex> lock(mStepLock);
        auto wait = [&](int32_t ms) {
            return !mStepCond.wait_for(lock, std::chrono::milliseconds(ms),
                                       [this] { return mStepStop; });
        };

        for (const auto& e : composite) {
            if (e.delayMs > 0 && !wait(e.delayMs)) return;
            if (mStepStop) return;

            const PrimitiveDef* def = primitiveDef(e.primitive);
            if (def == nullptr || e.scale <= 0.0f) continue;

            int32_t ret;
            if (def->transient) {
                ret = aac_vibra_looper_prebaked_effect(def->jndId, strengthForScale(e.scale));
            } else {
                /* {time, intensity 0..100, freq Hz}; freq 0 means f0. */
                int32_t env[kHePoints * 3];
                for (int i = 0; i < kHePoints; i++) {
                    env[i * 3] = def->points[i].timeMs;
                    env[i * 3 + 1] = static_cast<int32_t>(def->points[i].intensity * e.scale);
                    env[i * 3 + 2] = 0;
                }
                ret = aac_vibra_looper_envelope(env, kHePoints * 3, false);
            }

            if (ret < 0) ALOGE("Step primitive %d failed: %d", static_cast<int>(e.primitive), ret);
            if (!wait(def->durationMs)) return;
        }
    });

    return totalMs;
}

void Vibrator::stopStepPlayer() {
    if (!mStepThread.joinable()) return;

    {
        std::lock_guard<std::mutex> lock(mStepLock);
        mStepStop = true;
    }
    mStepCond.notify_all();
    mStepThread.join();
    mStepStop = false;
}

ndk::ScopedAStatus Vibrator::compose(const std::vector<CompositeEffect>& composite,
                                     const std::shared_ptr<IVibratorCallback>& callback) {
    if (composite.empty() || composite.size() > kComposeSizeMax) return illegalArgument();

    for (const auto& e : composite) {
        if (e.delayMs < 0 || e.delayMs > kComposeDelayMaxMs) return illegalArgument();
        if (e.scale < 0.0f || e.scale > 1.0f) return illegalArgument();
        if (e.primitive != CompositePrimitive::NOOP && primitiveDef(e.primitive) == nullptr)
            return unsupported();
    }

    if (!mReady) return serviceError();

    cancelPendingOn();
    bool step = ::android::base::GetBoolProperty(kComposeStepProp, false);
    int32_t durationMs = step ? composeStep(composite) : composeHe(composite);
    if (durationMs < 0) return serviceError();

    notifyComplete(durationMs, callback);
    return ndk::ScopedAStatus::ok();
}

ndk::ScopedAStatus Vibrator::getSupportedAlwaysOnEffects(
        std::vector<Effect>* _aidl_return __unused) {
    return unsupported();
}

ndk::ScopedAStatus Vibrator::alwaysOnEnable(int32_t id __unused, Effect effect __unused,
                                            EffectStrength strength __unused) {
    return unsupported();
}

ndk::ScopedAStatus Vibrator::alwaysOnDisable(int32_t id __unused) {
    return unsupported();
}

ndk::ScopedAStatus Vibrator::getResonantFrequency(float* resonantFreqHz __unused) {
    return unsupported();
}

ndk::ScopedAStatus Vibrator::getQFactor(float* qFactor __unused) {
    return unsupported();
}

ndk::ScopedAStatus Vibrator::getFrequencyResolution(float* freqResolutionHz __unused) {
    return unsupported();
}

ndk::ScopedAStatus Vibrator::getFrequencyMinimum(float* freqMinimumHz __unused) {
    return unsupported();
}

ndk::ScopedAStatus Vibrator::getBandwidthAmplitudeMap(std::vector<float>* _aidl_return __unused) {
    return unsupported();
}

ndk::ScopedAStatus Vibrator::getPwlePrimitiveDurationMax(int32_t* durationMs __unused) {
    return unsupported();
}

ndk::ScopedAStatus Vibrator::getPwleCompositionSizeMax(int32_t* maxSize __unused) {
    return unsupported();
}

ndk::ScopedAStatus Vibrator::getSupportedBraking(std::vector<Braking>* supported __unused) {
    return unsupported();
}

ndk::ScopedAStatus Vibrator::composePwle(const std::vector<PrimitivePwle>& composite __unused,
                                         const std::shared_ptr<IVibratorCallback>& callback
                                                 __unused) {
    return unsupported();
}

}  // namespace vibrator
}  // namespace hardware
}  // namespace android
}  // namespace aidl

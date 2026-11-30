// VolumeControl VC4: Matter Fan Control adapter over the VC3 relay driver.
#include <esp_log.h>
#include <math.h>
#include <nvs.h>

#include "driver/i2c.h"           // ESP-IDF v5.2.3 legacy I2C master API.
#include "esp_adc/adc_oneshot.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "esp_matter.h"
#include "bsp/esp-bsp.h"
#include "app_priv.h"

using namespace chip::app::Clusters;
using namespace esp_matter;

static const char *TAG = "app_driver";
extern uint16_t light_endpoint_id;

#define I2C_MASTER_NUM I2C_NUM_0
#define I2C_POWER_PIN GPIO_NUM_20
#define I2C_MASTER_SDA_IO 19
#define I2C_MASTER_SCL_IO 18
#define I2C_MASTER_FREQ_HZ 100000
#define RELAY_ADDR_0 0x20
#define RELAY_ADDR_1 0x21
#define MUTE 0
#define MAX_VOLUME 127 // Physical relay code, not a percentage.
static constexpr int kPercentMax = 100;
#define RELAY_TEST_MODE 0 // 1 = simulate, 0 = hardware.
#ifndef VC_VERBOSE_DIAGNOSTICS
#define VC_VERBOSE_DIAGNOSTICS 1
#endif

// Fixed calibration from VC2; preserve the reverse-taper compensation and 10% buckets.
static constexpr int kPotAdcMin = 0;
static constexpr int kPotAdcMax = 3296;
static constexpr float kPotMidpointFraction = 0.85f;
static constexpr bool kPotReverseDirection = false;
static constexpr float kPotHysteresis = 0.015f;
static constexpr float kPotFullScaleEnter = 0.990f;
static constexpr float kPotFullScaleExit = 0.980f;
static constexpr int kAdcSamples = 9;
static constexpr int kStableBucketSamples = 3;
static constexpr int kPotPollMs = 100;
static constexpr int kOnSettleMs = 300;
static constexpr int kRetryMs = 1000;
static constexpr int kDiagnosticMs = VC_VERBOSE_DIAGNOSTICS ? 5000 : 30000;
static constexpr int kI2cTimeoutMs = 50;

static SemaphoreHandle_t relayMutex = nullptr;
static SemaphoreHandle_t controlMutex = nullptr;
// Control state below is guarded by controlMutex, except relaySequence.
static uint8_t requestedPercent = 25; // Last nonzero requested volume, 1..100.
// FanMode Off clears the public PercentSetting. Retain the last nonzero
// request separately, with debounced NVS persistence (never store zero).
static constexpr char kFanNvsNamespace[] = "vc4_fan";
static constexpr char kFanNvsKey[] = "last_percent";
static constexpr int kPersistMs = 3000;
static uint8_t savedPercent = 25;
static bool persistDirty = false;
static bool persistEnabled = true;
static TickType_t percentChangedAt = 0;
static bool fanStateDirty = false;
static TickType_t fanSyncAttemptAt = 0;
static bool fanSyncFailed = false;
// Accessed only with the CHIP stack lock held (including callbacks).
static bool publishingFanState = false;
// Matter FanModeSequence Off/High (5): High denotes enabled, NOT 100%.
static constexpr uint8_t kFanOff = 0;
static constexpr uint8_t kFanHigh = 3;
static int potLimit = 0;                  // 0..100 percent, in 10-point increments
static int lastPotBucket = -1;
static bool potReady = false;             // Do not apply uncontrolled gain before first ADC reading
static bool matterOn = false;
static bool armed = false;                // Cold-boot safety latch; Matter On explicitly arms output
static int lastAppliedRelayLevel = -1;    // Last verified two-board relay code
static bool onPending = false;             // Wait for Matter's temporary On-level updates.
static TickType_t onChangedAt = 0;
static TickType_t lastWriteAttempt = 0;
static bool writeAttempted = false;
static bool controlsReady = false;         // Ignore startup callbacks for physical control.
static uint32_t relaySequence = 0;         // Guarded by relayMutex.


static int clampInt(int v, int lo, int hi)
{
    return (v < lo) ? lo : (v > hi ? hi : v);
}

// Invert a smooth exponential approximation to the pot taper, so equally
// spaced knob rotations approximate equally spaced 10%-volume commands.
// A measured multi-point calibration would be more accurate than one midpoint.
static float adcToNormalizedFraction(int reading)
{
    float x = (float)(reading - kPotAdcMin) / (float)(kPotAdcMax - kPotAdcMin);
    x = fminf(1.0f, fmaxf(0.0f, x));
    return kPotReverseDirection ? (1.0f - x) : x;
}

static float adcToKnobFraction(int reading)
{
    const float x = adcToNormalizedFraction(reading);
    const float midpoint = kPotMidpointFraction;
    if (midpoint <= 0.01f || midpoint >= 0.99f || fabsf(midpoint - 0.5f) < 0.01f) {
        return x;
    }
    static const float k = 2.0f * logf(midpoint / (1.0f - midpoint));
    static const float span = 1.0f - expf(-k);
    // exp(-k) is finite for midpoint in [0.01,0.99].
    float rotation = -log1pf(-x * span) / k;
    return fminf(1.0f, fmaxf(0.0f, rotation));
}

// Return 0..10 so the physical control still has ELEVEN deliberate 10% stops.
static int bucketFromKnob(float rotation)
{
    return clampInt((int)lroundf(rotation * 10.0f), 0, 10);
}

// Transition only if we've passed the nominal boundary with some hysteresis.
// A stationary knob near a 5%-boundary no longer chatters between two relays.
static bool bucketMovedFarEnough(float rotation, int oldBucket, int newBucket)
{
    if (newBucket == oldBucket) return false;
    float boundary = (newBucket > oldBucket)
        ? (oldBucket + 0.5f) / 10.0f
        : (oldBucket - 0.5f) / 10.0f;
    return (newBucket > oldBucket)
        ? (rotation >= boundary + kPotHysteresis)
        : (rotation <= boundary - kPotHysteresis);
}

esp_err_t enable_i2c_power()
{
    gpio_config_t io_conf = {
        .pin_bit_mask = (1ULL << I2C_POWER_PIN),
        .mode = GPIO_MODE_OUTPUT,
    };
    esp_err_t err = gpio_config(&io_conf);
    if (err != ESP_OK) return err;
    return gpio_set_level(I2C_POWER_PIN, 1);
}

esp_err_t i2c_master_init()
{
    i2c_config_t conf = {};
    conf.mode = I2C_MODE_MASTER;
    conf.sda_io_num = I2C_MASTER_SDA_IO;
    conf.sda_pullup_en = GPIO_PULLUP_ENABLE;
    conf.scl_io_num = I2C_MASTER_SCL_IO;
    conf.scl_pullup_en = GPIO_PULLUP_ENABLE;
    conf.master.clk_speed = I2C_MASTER_FREQ_HZ;
    conf.clk_flags = 0;
    esp_err_t err = i2c_param_config(I2C_MASTER_NUM, &conf);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "I2C param config failed: %s", esp_err_to_name(err));
        return err;
    }
    err = i2c_driver_install(I2C_MASTER_NUM, conf.mode, 0, 0, 0);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "I2C driver install failed: %s", esp_err_to_name(err));
        return err;
    }
    err = enable_i2c_power();
    if (err != ESP_OK) ESP_LOGE(TAG, "Failed to enable I2C power: %s", esp_err_to_name(err));
    return err;
}

// A single MCP23008 register write. Used for both safe startup and direct
// relay updates; it does not change any other relay outputs between levels.
static esp_err_t mcp23008_write_register(uint8_t address, uint8_t reg, uint8_t value)
{
#if RELAY_TEST_MODE
    (void)address;
    (void)reg;
    (void)value;
    return ESP_OK;
#else
    i2c_cmd_handle_t cmd = i2c_cmd_link_create();
    if (!cmd) return ESP_ERR_NO_MEM;
    i2c_master_start(cmd);
    i2c_master_write_byte(cmd, (address << 1) | I2C_MASTER_WRITE, true);
    i2c_master_write_byte(cmd, reg, true);
    i2c_master_write_byte(cmd, value, true);
    i2c_master_stop(cmd);
    esp_err_t err = i2c_master_cmd_begin(I2C_MASTER_NUM, cmd, pdMS_TO_TICKS(kI2cTimeoutMs));
    i2c_cmd_link_delete(cmd);
    return err;
#endif
}

// Verify actual expander direction, output pins and latch; quiet on success.
#if !RELAY_TEST_MODE
static esp_err_t verifyExpander(uint8_t address, uint8_t expected, const char *reason)
{
    const uint8_t regs[] = {0x00, 0x09, 0x0A}; // IODIR, GPIO, OLAT
    uint8_t values[3] = {};
    for (int i = 0; i < 3; ++i) {
        esp_err_t err = i2c_master_write_read_device(I2C_MASTER_NUM, address,
            &regs[i], 1, &values[i], 1, pdMS_TO_TICKS(kI2cTimeoutMs));
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "READBACK %s addr=0x%02X reg=0x%02X failed: %s",
                     reason, (unsigned)address, (unsigned)regs[i], esp_err_to_name(err));
            return err;
        }
    }
    const bool match = values[0] == 0 && values[1] == expected && values[2] == expected;
    if (!match) {
        ESP_LOGE(TAG, "READBACK %s addr=0x%02X expected=0x%02X IODIR=0x%02X GPIO=0x%02X OLAT=0x%02X MISMATCH",
                 reason, (unsigned)address, (unsigned)expected, (unsigned)values[0],
                 (unsigned)values[1], (unsigned)values[2]);
        return ESP_FAIL;
    }
#if VC_VERBOSE_DIAGNOSTICS
    ESP_LOGI(TAG, "READBACK %s addr=0x%02X expected=0x%02X IODIR=0x%02X GPIO=0x%02X OLAT=0x%02X MATCH",
             reason, (unsigned)address, (unsigned)expected, (unsigned)values[0],
             (unsigned)values[1], (unsigned)values[2]);
#endif
    return ESP_OK;
}
#endif

// Put the output latches LOW *before* changing IODIR from inputs to outputs.
// Important after a Feather-only reboot: the expander may have stayed powered
// and retained a previously energized K16. Writing OLAT=0 releases K16 first.
static esp_err_t attenuator_init(uint8_t address)
{
    esp_err_t err = mcp23008_write_register(address, 0x0A, 0x00); // OLAT: all low
    if (err != ESP_OK) return err;
    return mcp23008_write_register(address, 0x00, 0x00); // IODIR: all outputs
}

// EXACT original bit mapping: bit-reverse the 8-bit value.
int nibbleShift(int num)
{
    int var = 0;
    int s = 8;
    for (int i = 0; i < (s / 2); i++) {
        int p = s - i - 1;
        int x = (num >> p) & 1;
        int y = (num >> i) & 1;
        var |= x << i;
        var |= y << p;
    }
    return var;
}

static esp_err_t attenuator_set_value(uint8_t address, uint8_t value)
{
    return mcp23008_write_register(address, 0x09, value); // MCP23008 GPIO
}

static uint8_t relayByte(int level)
{
    level = clampInt(level, MUTE, MAX_VOLUME);
    return (uint8_t)(nibbleShift(level) | (level > MUTE ? 1 : 0));
}

esp_err_t setVolume(int newLevel)
{
    newLevel = clampInt(newLevel, MUTE, MAX_VOLUME);
    const uint8_t value = relayByte(newLevel);
    // K16 is released only at zero. No inserted mute between nonzero levels.
    xSemaphoreTake(relayMutex, portMAX_DELAY);
    const unsigned seq = (unsigned)++relaySequence;
#if RELAY_TEST_MODE
    ESP_LOGI(TAG, "RELAY #%u SIMULATED code=%d GPIO=0x%02X", seq, newLevel, (unsigned)value);
    esp_err_t result = ESP_OK;
#else
    const esp_err_t left = attenuator_set_value(RELAY_ADDR_0, value);
    const esp_err_t right = attenuator_set_value(RELAY_ADDR_1, value);
    const esp_err_t leftRead = verifyExpander(RELAY_ADDR_0, value, "command");
    const esp_err_t rightRead = verifyExpander(RELAY_ADDR_1, value, "command");
    esp_err_t result = left != ESP_OK ? left : right != ESP_OK ? right :
                       leftRead != ESP_OK ? leftRead : rightRead;
    if (result == ESP_OK) {
        ESP_LOGI(TAG, "RELAY #%u code=%d/127 GPIO=0x%02X 0x20=MATCH 0x21=MATCH Fan=%u/100 pot=%d%% power=%u",
                 seq, newLevel, (unsigned)value, (unsigned)requestedPercent, potLimit, (unsigned)matterOn);
    } else {
        ESP_LOGE(TAG, "RELAY #%u code=%d GPIO=0x%02X write=%s/%s verify=%s/%s",
                 seq, newLevel, (unsigned)value, esp_err_to_name(left), esp_err_to_name(right),
                 esp_err_to_name(leftRead), esp_err_to_name(rightRead));
    }
#endif
    xSemaphoreGive(relayMutex);
    return result;
}

// Fan PercentSetting is already 0..100. Preserve VC3's integer rounding,
// independent physical ceiling and 0..127 hardware encoding.
static int scaledRequestedTargetLocked()
{
    constexpr int denominator = kPercentMax * kPercentMax;
    return clampInt(((int)requestedPercent * potLimit * MAX_VOLUME + denominator / 2)
                    / denominator, MUTE, MAX_VOLUME);
}

static int scaledRelayTargetLocked()
{
    if (!controlsReady || !matterOn || !armed || !potReady || onPending) return MUTE;
    return scaledRequestedTargetLocked();
}

// Caller holds controlMutex. Only changed or unverified codes cause I2C writes.
static esp_err_t applyVolumeLocked(const char *reason = nullptr, int rawAdc = -1)
{
    const int target = scaledRelayTargetLocked();
    esp_err_t err = ESP_OK;
    if (target != lastAppliedRelayLevel) {
        const TickType_t now = xTaskGetTickCount();
        if (reason || !writeAttempted || now - lastWriteAttempt >= pdMS_TO_TICKS(kRetryMs)) {
            writeAttempted = true;
            lastWriteAttempt = now;
            err = setVolume(target);
            lastAppliedRelayLevel = err == ESP_OK ? target : -1;
        }
    }
#if VC_VERBOSE_DIAGNOSTICS
    if (reason) {
        ESP_LOGI(TAG, "%s: Fan=%u/100 pot=%d%% ADC=%d code=%d/127 power=%u pending=%u",
                 reason, (unsigned)requestedPercent, potLimit, rawAdc, target,
                 (unsigned)matterOn, (unsigned)onPending);
    }
#else
    (void)rawAdc;
#endif
    return err;
}

// Update desired state, never call Matter attribute APIs under controlMutex.
// A zero/Off request always mutes immediately. Nonzero percent is explicit On.
// Mode High alone resumes the retained level; it must not force full volume.
static void setFanRequestLocked(bool on, uint8_t percent, bool hasPercent)
{
    if (!controlsReady) return;
    if (!on) {
        matterOn = false;
        armed = false;
        onPending = false;
    } else {
        if (hasPercent && percent != requestedPercent) {
            requestedPercent = percent;
            persistDirty = requestedPercent != savedPercent;
            percentChangedAt = xTaskGetTickCount();
        }
        if (!matterOn || !armed) {
            matterOn = true;
            armed = true;
            onPending = true;
            onChangedAt = xTaskGetTickCount();
        } else if (onPending && hasPercent) {
            onChangedAt = xTaskGetTickCount();
        }
    }
    fanStateDirty = true;
    applyVolumeLocked(on ? "Fan request" : "Fan Off");
}

esp_err_t app_driver_attribute_update(app_driver_handle_t, uint16_t endpoint_id,
                                      uint32_t cluster_id, uint32_t attribute_id,
                                      esp_matter_attr_val_t *val)
{
    if (!val || endpoint_id != light_endpoint_id || cluster_id != FanControl::Id || publishingFanState)
        return ESP_OK;
    const uint8_t value = val->val.u8;
#if VC_VERBOSE_DIAGNOSTICS
    ESP_LOGI(TAG, "Fan PRE_UPDATE attr=0x%04lX value=%u", (unsigned long)attribute_id, (unsigned)value);
#endif
    if (attribute_id == FanControl::Attributes::PercentSetting::Id ||
        attribute_id == FanControl::Attributes::SpeedSetting::Id) {
        // Null/Auto is unsupported; do not allow an invalid value to arm audio.
        if (value > kPercentMax) return ESP_ERR_INVALID_ARG;
        xSemaphoreTake(controlMutex, portMAX_DELAY);
        setFanRequestLocked(value != 0, value, value != 0);
        xSemaphoreGive(controlMutex);
    } else if (attribute_id == FanControl::Attributes::FanMode::Id) {
        // SDK may normalize deprecated On/Smart to High before this callback.
        if (value != kFanOff && value != kFanHigh && value != 4 && value != 6)
            return ESP_ERR_INVALID_ARG;
        xSemaphoreTake(controlMutex, portMAX_DELAY);
        setFanRequestLocked(value != kFanOff, 0, false);
        xSemaphoreGive(controlMutex);
    }
    return ESP_OK;
}

// All calls require the CHIP stack lock. Preserve the actual attribute type
// (nullable uint8 for PercentSetting; enum8 for FanMode). Update only changes.
static esp_err_t publishFanAttribute(uint32_t id, uint8_t desired)
{
    endpoint_t *ep = endpoint::get(node::get(), light_endpoint_id);
    if (!ep) return ESP_ERR_NOT_FOUND;
    cluster_t *cl = cluster::get(ep, FanControl::Id);
    if (!cl) return ESP_ERR_NOT_FOUND;
    attribute_t *attr = attribute::get(cl, id);
    if (!attr) return ESP_ERR_NOT_FOUND;
    esp_matter_attr_val_t value = esp_matter_invalid(nullptr);
    esp_err_t err = attribute::get_val(attr, &value);
    if (err != ESP_OK || value.val.u8 == desired) return err;
    value.val.u8 = desired;
    return attribute::update(light_endpoint_id, FanControl::Id, id, &value);
}

// Publish after the original write and all SDK-generated callbacks have
// completed. Own writes must never reenter the audio control state machine.
static esp_err_t publishFanState(bool on, uint8_t percent)
{
    publishingFanState = true;
    esp_err_t err = publishFanAttribute(FanControl::Attributes::FanMode::Id,
                                       on ? kFanHigh : kFanOff);
    if (err == ESP_OK)
        err = publishFanAttribute(FanControl::Attributes::PercentSetting::Id, on ? percent : 0);
    if (err == ESP_OK)
        err = publishFanAttribute(FanControl::Attributes::SpeedSetting::Id, on ? percent : 0);
    if (err == ESP_OK)
        err = publishFanAttribute(FanControl::Attributes::PercentCurrent::Id, on ? percent : 0);
    if (err == ESP_OK)
        err = publishFanAttribute(FanControl::Attributes::SpeedCurrent::Id, on ? percent : 0);
    publishingFanState = false;
    return err;
}

// Called without controlMutex: never invert CHIP-lock -> controlMutex order.
// Skip the CHIP lock entirely while idle. The pot does not change fan attributes.
static void syncFanStateIfNeeded()
{
    xSemaphoreTake(controlMutex, portMAX_DELAY);
    const bool needed = fanStateDirty && !onPending &&
        (!fanSyncFailed || xTaskGetTickCount() - fanSyncAttemptAt >= pdMS_TO_TICKS(kRetryMs));
    xSemaphoreGive(controlMutex);
    if (!needed) return;
    const auto lockStatus = esp_matter::lock::chip_stack_lock(portMAX_DELAY);
    if (lockStatus == esp_matter::lock::FAILED) return;
    xSemaphoreTake(controlMutex, portMAX_DELAY);
    const bool ready = fanStateDirty && !onPending;
    const bool on = matterOn && armed;
    const uint8_t percent = requestedPercent;
    xSemaphoreGive(controlMutex);
    if (ready) {
        const esp_err_t err = publishFanState(on, percent);
        xSemaphoreTake(controlMutex, portMAX_DELAY);
        fanStateDirty = err != ESP_OK;
        fanSyncFailed = err != ESP_OK;
        fanSyncAttemptAt = xTaskGetTickCount();
        xSemaphoreGive(controlMutex);
        if (err != ESP_OK) ESP_LOGE(TAG, "Fan attribute sync failed: %s", esp_err_to_name(err));
    }
    if (lockStatus == esp_matter::lock::SUCCESS) esp_matter::lock::chip_stack_unlock();
}

static esp_err_t storeFanPercent(uint8_t percent)
{
    nvs_handle_t handle;
    esp_err_t err = nvs_open(kFanNvsNamespace, NVS_READWRITE, &handle);
    if (err != ESP_OK) return err;
    err = nvs_set_u8(handle, kFanNvsKey, percent);
    if (err == ESP_OK) err = nvs_commit(handle);
    nvs_close(handle);
    return err;
}

static uint8_t loadFanPercent()
{
    nvs_handle_t handle;
    uint8_t percent = 25;
    esp_err_t err = nvs_open(kFanNvsNamespace, NVS_READONLY, &handle);
    if (err == ESP_OK) {
        err = nvs_get_u8(handle, kFanNvsKey, &percent);
        nvs_close(handle);
    }
    if (err != ESP_OK && err != ESP_ERR_NVS_NOT_FOUND)
        ESP_LOGW(TAG, "Cannot load previous fan volume: %s", esp_err_to_name(err));
    return err == ESP_OK && percent >= 1 && percent <= 100 ? percent : 25;
}

// Called with controlMutex. Debounce flash writes; retry a failure quietly
// at the persistence interval instead of writing on every ADC poll.
static void persistFanPercentIfDueLocked(TickType_t now)
{
    if (!persistEnabled || !persistDirty || now - percentChangedAt < pdMS_TO_TICKS(kPersistMs)) return;
    const esp_err_t err = storeFanPercent(requestedPercent);
    if (err == ESP_OK) { savedPercent = requestedPercent; persistDirty = false; }
    else {
        percentChangedAt = now;
        ESP_LOGW(TAG, "Cannot save previous fan volume: %s", esp_err_to_name(err));
    }
}

// Explicit BOOT reset also clears the application-owned last-volume key.
void app_driver_prepare_factory_reset()
{
    xSemaphoreTake(controlMutex, portMAX_DELAY);
    persistEnabled = false;
    setFanRequestLocked(false, 0, false);
    controlsReady = false;
    nvs_handle_t handle;
    esp_err_t err = nvs_open(kFanNvsNamespace, NVS_READWRITE, &handle);
    if (err == ESP_OK) {
        err = nvs_erase_key(handle, kFanNvsKey);
        if (err == ESP_OK || err == ESP_ERR_NVS_NOT_FOUND) err = nvs_commit(handle);
        nvs_close(handle);
    }
    if (err != ESP_OK) ESP_LOGW(TAG, "Cannot clear saved fan volume: %s", esp_err_to_name(err));
    xSemaphoreGive(controlMutex);
}

// Called after Matter starts with the CHIP lock held. Force public Off, retain
// the private last nonzero volume, and arm only on a later controller request.
esp_err_t app_driver_light_set_defaults(uint16_t endpoint_id)
{
    if (endpoint_id != light_endpoint_id) return ESP_ERR_INVALID_ARG;
    const esp_err_t publishErr = publishFanState(false, 0);
    if (publishErr != ESP_OK) return publishErr;
    xSemaphoreTake(controlMutex, portMAX_DELAY);
    requestedPercent = savedPercent = loadFanPercent();
    matterOn = false;
    armed = false;
    onPending = false;
    controlsReady = true;
    const esp_err_t err = applyVolumeLocked("Boot safe mute (Fan Off)");
    ESP_LOGI(TAG, "Boot Off: retained fan volume=%u%%", (unsigned)requestedPercent);
    xSemaphoreGive(controlMutex);
    return err;
}

// Median of nine readings, spaced in time to reject isolated ADC excursions.
static bool readPotMedian(adc_oneshot_unit_handle_t handle, int &median, int &low, int &high)
{
    int samples[kAdcSamples];
    for (int i = 0; i < kAdcSamples; ++i) {
        if (adc_oneshot_read(handle, ADC_CHANNEL_1, &samples[i]) != ESP_OK) return false;
        if (i + 1 < kAdcSamples) vTaskDelay(pdMS_TO_TICKS(5) > 0 ? pdMS_TO_TICKS(5) : 1);
    }
    for (int i = 1; i < kAdcSamples; ++i) {
        int v = samples[i], j = i;
        while (j > 0 && samples[j - 1] > v) { samples[j] = samples[j - 1]; --j; }
        samples[j] = v;
    }
    low = samples[0]; high = samples[kAdcSamples - 1]; median = samples[kAdcSamples / 2];
    return true;
}

// Bucket-state update (under controlMutex), shared with host regression tests.
static bool updatePotBucketLocked(int reading, bool &fullScaleLatched,
                                  int &candidateBucket, int &candidateCount,
                                  float &normalized, float &rotation)
{
    const bool firstSample = lastPotBucket < 0;
    bool bucketChanged = false;
    normalized = adcToNormalizedFraction(reading);
    if (normalized >= kPotFullScaleEnter) fullScaleLatched = true;
    else if (normalized <= kPotFullScaleExit) fullScaleLatched = false;
    rotation = fullScaleLatched ? 1.0f : adcToKnobFraction(reading);
    const int bucket = bucketFromKnob(rotation);
    const bool eligible = firstSample || bucketMovedFarEnough(rotation, lastPotBucket, bucket);
    if (eligible) {
        if (candidateBucket != bucket) { candidateBucket = bucket; candidateCount = 1; }
        else ++candidateCount;
        // Minimum ceiling takes effect immediately after the median read;
        // other changes require three consistent filtered observations.
        if (candidateCount >= kStableBucketSamples || (!firstSample && bucket == 0)) {
            lastPotBucket = bucket;
            potLimit = bucket * (kPercentMax / 10);
            potReady = true;
            bucketChanged = true;
            candidateBucket = -1; candidateCount = 0;
            // Never arm from ADC, even if noise looks like movement.
            // While Home is On, real movement still rescales the output.
        }
    } else { candidateBucket = -1; candidateCount = 0; }
    return bucketChanged;
}

static bool finishOnIfSettledLocked(TickType_t now)
{
    if (onPending && now - onChangedAt >= pdMS_TO_TICKS(kOnSettleMs)) {
        onPending = false;
        return true;
    }
    return false;
}

static void PotentiometerTask(void *)
{
    adc_oneshot_unit_handle_t adc_handle;
    adc_oneshot_unit_init_cfg_t init_config = {.unit_id = ADC_UNIT_1};
    ESP_ERROR_CHECK(adc_oneshot_new_unit(&init_config, &adc_handle));
    adc_oneshot_chan_cfg_t channel_config = {
        .atten = ADC_ATTEN_DB_12,
        .bitwidth = ADC_BITWIDTH_DEFAULT,
    };
    ESP_ERROR_CHECK(adc_oneshot_config_channel(adc_handle, ADC_CHANNEL_1, &channel_config));

    bool fullScaleLatched = false;
    int candidateBucket = -1, candidateCount = 0;
    TickType_t lastDiagnostic = xTaskGetTickCount();
    int adcFailures = 0;
    ESP_LOGI(TAG, "Pot calibration: min=%d max=%d taper=%.2f enter=%.3f exit=%.3f median=%d stable=%d",
             kPotAdcMin, kPotAdcMax, kPotMidpointFraction, kPotFullScaleEnter,
             kPotFullScaleExit, kAdcSamples, kStableBucketSamples);

    while (true) {
        int reading = 0, low = 0, high = 0;
        const bool adcOk = readPotMedian(adc_handle, reading, low, high);
        xSemaphoreTake(controlMutex, portMAX_DELAY);
        bool bucketChanged = false;
        bool firstSample = lastPotBucket < 0;
        float normalized = 0, rotation = 0;
        if (adcOk) {
            adcFailures = 0;
            bucketChanged = updatePotBucketLocked(reading, fullScaleLatched,
                                                 candidateBucket, candidateCount, normalized, rotation);
        } else {
            candidateBucket = -1; candidateCount = 0;
            if (adcFailures < 3 && ++adcFailures == 3) {
                ESP_LOGE(TAG, "Pot ADC unavailable; muting until stable readings return");
                potReady = false;
                lastPotBucket = -1;
                fullScaleLatched = false;
            }
        }
        const TickType_t now = xTaskGetTickCount();
        const bool settled = finishOnIfSettledLocked(now);
        const char *reason = settled ? "Fan On settled" :
            (bucketChanged ? (firstSample ? "Pot initialized" : "Pot moved") : nullptr);
        applyVolumeLocked(reason, adcOk && bucketChanged ? reading : -1);
        if (now - lastDiagnostic >= pdMS_TO_TICKS(kDiagnosticMs)) {
            lastDiagnostic = now;
#if VC_VERBOSE_DIAGNOSTICS
            if (adcOk) {
                ESP_LOGI(TAG, "POT_RAW=%d span=%d..%d normalized=%.4f rotation=%.3f bucket=%d%% pending=%u candidate=%d/%d",
                         reading, low, high, normalized, rotation, potLimit, (unsigned)onPending,
                         candidateBucket, candidateCount);
            }
#endif
#if !RELAY_TEST_MODE
            if (lastAppliedRelayLevel >= 0) {
                xSemaphoreTake(relayMutex, portMAX_DELAY);
                const uint8_t expected = relayByte(lastAppliedRelayLevel);
                const esp_err_t a = verifyExpander(RELAY_ADDR_0, expected, "idle");
                const esp_err_t b = verifyExpander(RELAY_ADDR_1, expected, "idle");
                xSemaphoreGive(relayMutex);
                if (a != ESP_OK || b != ESP_OK) lastAppliedRelayLevel = -1;
            }
#endif
        }
        persistFanPercentIfDueLocked(now);
        xSemaphoreGive(controlMutex);
        syncFanStateIfNeeded();
        vTaskDelay(pdMS_TO_TICKS(kPotPollMs));
    }
}

// Call from app_main only after esp_matter::start() + boot defaults.
void app_driver_start_potentiometer()
{
    BaseType_t ok = xTaskCreate(PotentiometerTask, "PotentiometerTask", 4096, NULL, 5, NULL);
    ESP_ERROR_CHECK(ok == pdPASS ? ESP_OK : ESP_ERR_NO_MEM);
}

app_driver_handle_t app_driver_light_init()
{
    ESP_LOGI(TAG, "VolumeControl VC4.1: Matter Fan Multi-Speed, 0..127 ladder, boot Off, quiet verified writes; simulation=%d", RELAY_TEST_MODE);
    relayMutex = xSemaphoreCreateMutex();
    controlMutex = xSemaphoreCreateMutex();
    ESP_ERROR_CHECK((relayMutex && controlMutex) ? ESP_OK : ESP_ERR_NO_MEM);
    if (RELAY_TEST_MODE) {
        ESP_LOGW(TAG, "RELAY TEST MODE: no I2C; 0%% mute and relay steps are SIMULATED");
    } else {
        ESP_ERROR_CHECK(i2c_master_init());
        // Force LOW output latches on both boards immediately, before Matter.
        ESP_ERROR_CHECK(attenuator_init(RELAY_ADDR_0));
        ESP_ERROR_CHECK(attenuator_init(RELAY_ADDR_1));
    }
    // First command in all modes, before the Matter stack is started.
    ESP_ERROR_CHECK(setVolume(MUTE));
    lastAppliedRelayLevel = MUTE;
    if (!RELAY_TEST_MODE) {
        ESP_LOGI(TAG, "Startup HARD MUTE commanded on both expanders (GPIO=0x00)");
    }
    // Actual hardware mode still fails fast if an expander is unavailable.
    return NULL;
}

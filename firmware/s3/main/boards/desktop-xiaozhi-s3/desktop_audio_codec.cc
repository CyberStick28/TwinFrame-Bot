#include "desktop_audio_codec.h"
#include <driver/pulse_cnt.h>
#include <esp_check.h>
#include <esp_log.h>
#include <esp_timer.h>
#include <algorithm>
#include "config.h"

namespace {
constexpr char kTag[] = "DesktopAudio";
void RecordPeak(std::atomic_uint32_t& target, uint32_t peak) {
    uint32_t previous = target.load(std::memory_order_relaxed);
    while (peak > previous &&
           !target.compare_exchange_weak(previous, peak, std::memory_order_relaxed)) {
    }
}
int16_t ConvertSample(int32_t sample) {
    return static_cast<int16_t>(std::clamp<int32_t>(sample >> 12, -32767, 32767));
}
void CountPadEdges(gpio_num_t pin) {
    pcnt_unit_handle_t unit = nullptr;
    pcnt_channel_handle_t channel = nullptr;
    bool enabled = false, running = false;
    int edges = -1;
    int64_t duration = 0;
    const auto measure = [&]() -> esp_err_t {
        pcnt_unit_config_t config = {};
        config.low_limit = -32768;
        config.high_limit = 32767;
        // The short gate fits the 16-bit counter; avoid ISR allocation on this two-core task.
        config.flags.accum_count = false;
        ESP_RETURN_ON_ERROR(pcnt_new_unit(&config, &unit), kTag, "PCNT unit");
        pcnt_chan_config_t input = {};
        input.edge_gpio_num = pin;
        input.level_gpio_num = -1;
        input.flags.virt_level_io_level = true;
        // PCNT only enables pad input; it never disables the existing I2S output.
        ESP_RETURN_ON_ERROR(pcnt_new_channel(unit, &input, &channel), kTag, "PCNT channel");
        ESP_RETURN_ON_ERROR(pcnt_channel_set_edge_action(channel, PCNT_CHANNEL_EDGE_ACTION_INCREASE,
                                                         PCNT_CHANNEL_EDGE_ACTION_HOLD),
                            kTag, "PCNT edges");
        ESP_RETURN_ON_ERROR(pcnt_channel_set_level_action(channel, PCNT_CHANNEL_LEVEL_ACTION_KEEP,
                                                          PCNT_CHANNEL_LEVEL_ACTION_KEEP),
                            kTag, "PCNT control");
        ESP_RETURN_ON_ERROR(pcnt_unit_enable(unit), kTag, "PCNT enable");
        enabled = true;
        ESP_RETURN_ON_ERROR(pcnt_unit_clear_count(unit), kTag, "PCNT clear");
        ESP_RETURN_ON_ERROR(pcnt_unit_start(unit), kTag, "PCNT start");
        running = true;
        const int64_t started = esp_timer_get_time();
        vTaskDelay(pdMS_TO_TICKS(10));
        ESP_RETURN_ON_ERROR(pcnt_unit_stop(unit), kTag, "PCNT stop");
        running = false;
        duration = esp_timer_get_time() - started;
        return pcnt_unit_get_count(unit, &edges);
    };
    const esp_err_t result = measure();
    if (running)
        pcnt_unit_stop(unit);
    if (enabled)
        pcnt_unit_disable(unit);
    if (channel)
        pcnt_del_channel(channel);
    if (unit)
        pcnt_del_unit(unit);
    ESP_LOGI(kTag, "PAD GPIO%d: status=%s rising_edges=%d window_us=%lld level=%d",
             static_cast<int>(pin), esp_err_to_name(result), edges,
             static_cast<long long>(duration), gpio_get_level(pin));
}
}  // namespace

DesktopAudioCodec::DesktopAudioCodec()
    : NoAudioCodecSimplex(AUDIO_INPUT_SAMPLE_RATE, AUDIO_OUTPUT_SAMPLE_RATE, AUDIO_SPEAKER_BCLK,
                          AUDIO_SPEAKER_WS, AUDIO_SPEAKER_DATA, AUDIO_MIC_SCK, AUDIO_MIC_WS,
                          AUDIO_MIC_DATA) {
    // Capture both physical slots without changing the shared 64-BCLK frame.
    // Some microphone modules strap their L/R selector to the right slot.
    i2s_std_slot_config_t slots =
        I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_32BIT, I2S_SLOT_MODE_STEREO);
    ESP_ERROR_CHECK(i2s_channel_reconfig_std_slot(rx_handle_, &slots));
    // Only aggregate levels are logged, never recorded speech. Logging runs off the audio task.
    if (xTaskCreate([](void* p) { static_cast<DesktopAudioCodec*>(p)->Diagnostics(); },
                    "mic_levels", 3072, this, 1, nullptr) != pdPASS) {
        ESP_LOGW(kTag, "Microphone level diagnostics unavailable");
    }
}

void DesktopAudioCodec::EnableInput(bool enable) {
    NoAudioCodec::EnableInput(enable);
    capturing_.store(enable);
}

int DesktopAudioCodec::Read(int16_t* dest, int samples) {
    if (samples <= 0)
        return 0;
    std::vector<int32_t> stereo(static_cast<size_t>(samples) * 2);
    size_t bytes_read = 0;
    const esp_err_t result = i2s_channel_read(rx_handle_, stereo.data(),
                                              stereo.size() * sizeof(int32_t), &bytes_read, 200);
    const int count = bytes_read / (2 * sizeof(int32_t));
    if (result != ESP_OK || count <= 0) {
        failures_.fetch_add(1, std::memory_order_relaxed);
        return 0;
    }
    uint32_t left_peak = 0, right_peak = 0, raw_bits = 0;
    for (int i = 0; i < count; ++i) {
        const int left = ConvertSample(stereo[2 * i]);
        const int right = ConvertSample(stereo[2 * i + 1]);
        const uint32_t left_abs = left < 0 ? -left : left;
        const uint32_t right_abs = right < 0 ? -right : right;
        left_peak = std::max(left_peak, left_abs);
        right_peak = std::max(right_peak, right_abs);
        raw_bits |= static_cast<uint32_t>(stereo[2 * i]) | static_cast<uint32_t>(stereo[2 * i + 1]);
        if (selection_pending_) {
            left_energy_ += left_abs;
            right_energy_ += right_abs;
        }
    }
    if (selection_pending_) {
        selection_samples_ += count;
        // Wait for a quarter-second of nonzero input, then lock the physical slot.
        if (selection_samples_ >= AUDIO_INPUT_SAMPLE_RATE / 4) {
            if (right_energy_ > left_energy_ * 8 && right_energy_ > selection_samples_ * 4ULL) {
                selected_slot_.store(1);
                selection_pending_ = false;
            } else if (left_energy_ > right_energy_ * 8 &&
                       left_energy_ > selection_samples_ * 4ULL) {
                selection_pending_ = false;
            }
            selection_samples_ = 0;
            left_energy_ = right_energy_ = 0;
        }
    }
    const int selected = selected_slot_.load();
    for (int i = 0; i < count; ++i)
        dest[i] = ConvertSample(stereo[2 * i + selected]);
    samples_.fetch_add(count, std::memory_order_relaxed);
    RecordPeak(peak_, selected ? right_peak : left_peak);
    RecordPeak(left_peak_, left_peak);
    RecordPeak(right_peak_, right_peak);
    raw_bits_.fetch_or(raw_bits, std::memory_order_relaxed);
    return count;
}

void DesktopAudioCodec::Diagnostics() {
    // Bounded startup diagnostic window; the task releases itself after one minute.
    for (int i = 0; i < 12; ++i) {
        vTaskDelay(pdMS_TO_TICKS(5000));
        const auto samples = samples_.exchange(0);
        const auto failures = failures_.exchange(0);
        const auto peak = peak_.exchange(0);
        const auto left = left_peak_.exchange(0);
        const auto right = right_peak_.exchange(0);
        const auto raw = raw_bits_.exchange(0);
        ESP_LOGI(kTag,
                 "MIC 5s: enabled=%d samples=%lu read_failures=%lu peak=%lu "
                 "left=%lu right=%lu raw_bits=%08lx selected=%s",
                 capturing_.load(), static_cast<unsigned long>(samples),
                 static_cast<unsigned long>(failures), static_cast<unsigned long>(peak),
                 static_cast<unsigned long>(left), static_cast<unsigned long>(right),
                 static_cast<unsigned long>(raw), selected_slot_.load() ? "right" : "left");
        if (capturing_.load() && i >= 1 && i <= 3)
            CheckPadSignals();
    }
    vTaskDelete(nullptr);
}

void DesktopAudioCodec::CheckPadSignals() {
    CountPadEdges(AUDIO_MIC_SCK);
    CountPadEdges(AUDIO_MIC_WS);
    CountPadEdges(AUDIO_MIC_DATA);
}

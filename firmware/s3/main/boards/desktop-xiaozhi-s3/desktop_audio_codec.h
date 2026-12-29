#pragma once

#include <atomic>
#include "codecs/no_audio_codec.h"

// Independent I2S masters: playback can stop without interrupting microphone clocks.
class DesktopAudioCodec : public NoAudioCodecSimplex {
public:
    DesktopAudioCodec();
    void EnableInput(bool enable) override;

protected:
    int Read(int16_t* dest, int samples) override;

private:
    void Diagnostics();
    void CheckPadSignals();
    std::atomic_bool capturing_ = false;
    std::atomic_uint32_t samples_ = 0;
    std::atomic_uint32_t failures_ = 0;
    std::atomic_uint32_t peak_ = 0;
    std::atomic_uint32_t left_peak_ = 0;
    std::atomic_uint32_t right_peak_ = 0;
    std::atomic_uint32_t raw_bits_ = 0;
    std::atomic_int selected_slot_ = 0;
    bool selection_pending_ = true;  // Only the audio input task uses these fields.
    uint32_t selection_samples_ = 0;
    uint64_t left_energy_ = 0;
    uint64_t right_energy_ = 0;
};

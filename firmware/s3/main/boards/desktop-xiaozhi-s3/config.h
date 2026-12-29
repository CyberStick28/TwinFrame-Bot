#pragma once
#include <driver/gpio.h>

// One physical I2C bus: OLED and PAJ7620U2 share these two wires.
constexpr gpio_num_t SHARED_I2C_SDA = GPIO_NUM_1;
constexpr gpio_num_t SHARED_I2C_SCL = GPIO_NUM_2;
constexpr gpio_num_t AUDIO_SPEAKER_BCLK = GPIO_NUM_18;
constexpr gpio_num_t AUDIO_SPEAKER_WS = GPIO_NUM_17;
constexpr gpio_num_t AUDIO_MIC_DATA = GPIO_NUM_11;
constexpr gpio_num_t AUDIO_SPEAKER_DATA = GPIO_NUM_8;
constexpr gpio_num_t AUDIO_MIC_SCK = GPIO_NUM_10;
constexpr gpio_num_t AUDIO_MIC_WS = GPIO_NUM_9;
constexpr gpio_num_t RANGE_FRONT_XSHUT = GPIO_NUM_41;
constexpr gpio_num_t RANGE_REAR_XSHUT = GPIO_NUM_42;
constexpr gpio_num_t RANGE_SCL = GPIO_NUM_15;
constexpr gpio_num_t RANGE_SDA = GPIO_NUM_16;
constexpr uint64_t RANGE_XSHUT_MASK = (1ULL << RANGE_FRONT_XSHUT) | (1ULL << RANGE_REAR_XSHUT);
// Independent I2S controllers and clocks, matching the vendor's audio architecture.
constexpr int AUDIO_INPUT_SAMPLE_RATE = 16000;
constexpr int AUDIO_OUTPUT_SAMPLE_RATE = 24000;
constexpr uint64_t MAGNETIC_C3_GPIO_MASK =
    (1ULL << 4) | (1ULL << 5) | (1ULL << 6) | (1ULL << 7) | (1ULL << 15) | (1ULL << 16);
constexpr uint64_t AUDIO_GPIO_MASK = (1ULL << AUDIO_SPEAKER_BCLK) | (1ULL << AUDIO_SPEAKER_WS) |
                                     (1ULL << AUDIO_SPEAKER_DATA) | (1ULL << AUDIO_MIC_SCK) |
                                     (1ULL << AUDIO_MIC_WS) | (1ULL << AUDIO_MIC_DATA);
static_assert((AUDIO_GPIO_MASK & MAGNETIC_C3_GPIO_MASK) == 0,
              "Audio must not occupy the C3 magnetic motor/sensor bus");
static_assert((AUDIO_GPIO_MASK & ((1ULL << 19) | (1ULL << 20))) == 0,
              "Audio must not occupy the native USB pins");
constexpr gpio_num_t BOOT_BUTTON_GPIO = GPIO_NUM_0;
constexpr gpio_num_t CHASSIS_UART_TX = GPIO_NUM_43;
constexpr gpio_num_t CHASSIS_UART_RX = GPIO_NUM_44;
constexpr gpio_num_t BODY_PRESENT_GPIO = GPIO_NUM_14;
constexpr gpio_num_t HEAD_YAW_GPIO = GPIO_NUM_12;
constexpr gpio_num_t HEAD_PITCH_GPIO = GPIO_NUM_13;
constexpr uint64_t HEAD_GPIO_MASK = (1ULL << HEAD_YAW_GPIO) | (1ULL << HEAD_PITCH_GPIO);
static_assert((HEAD_GPIO_MASK &
               (AUDIO_GPIO_MASK | MAGNETIC_C3_GPIO_MASK | (1ULL << 19) | (1ULL << 20))) == 0);
static_assert((RANGE_XSHUT_MASK & (HEAD_GPIO_MASK | AUDIO_GPIO_MASK | MAGNETIC_C3_GPIO_MASK |
                                   (1ULL << BODY_PRESENT_GPIO) | (1ULL << CHASSIS_UART_TX) |
                                   (1ULL << CHASSIS_UART_RX) | (1ULL << 19) | (1ULL << 20))) == 0);
constexpr int DISPLAY_WIDTH = 128;
constexpr int DISPLAY_HEIGHT = 64;

#include <Arduino.h>
#include "BluetoothA2DPSource.h"
#include "driver/i2s.h"
#include "freertos/FreeRTOS.h"
#include "freertos/stream_buffer.h"

BluetoothA2DPSource a2dp_source;

// ---------------- BLUETOOTH ----------------

const char *EARPHONE_NAME = "OnePlus Buds Pro 2";

// ---------------- I2S PINS ----------------

#define I2S_BCLK 26
#define I2S_LRCK 25
#define I2S_DIN  27

#define I2S_PORT I2S_NUM_0

// ---------------- AUDIO CONFIGURATION ----------------

#define SAMPLE_RATE        44100
#define DMA_BUFFER_COUNT   8
#define DMA_BUFFER_LENGTH  128

// Larger buffer + prefill watermark to smooth Teensy/ESP32 clock drift
#define AUDIO_BUFFER_SIZE  16384
#define PREFILL_BYTES      4096
#define READ_FRAMES        128

StreamBufferHandle_t audioBuffer = NULL;
volatile bool streamPrimed = false;

// ============================================================
// I2S SLAVE RECEIVER
// ============================================================

bool setupI2S() {

    i2s_config_t i2s_config = {};

    i2s_config.mode = (i2s_mode_t)(
        I2S_MODE_SLAVE | I2S_MODE_RX
    );

    i2s_config.sample_rate = SAMPLE_RATE;

    i2s_config.bits_per_sample =
        I2S_BITS_PER_SAMPLE_32BIT;

    i2s_config.channel_format =
        I2S_CHANNEL_FMT_RIGHT_LEFT;

    i2s_config.communication_format =
        I2S_COMM_FORMAT_STAND_I2S;

    i2s_config.intr_alloc_flags =
        ESP_INTR_FLAG_LEVEL1;

    i2s_config.dma_buf_count =
        DMA_BUFFER_COUNT;

    i2s_config.dma_buf_len =
        DMA_BUFFER_LENGTH;

    i2s_config.use_apll = false;

    i2s_config.tx_desc_auto_clear = false;

    i2s_config.fixed_mclk = 0;

    esp_err_t result = i2s_driver_install(
        I2S_PORT,
        &i2s_config,
        0,
        NULL
    );

    if (result != ESP_OK) {
        return false;
    }

    i2s_pin_config_t pin_config = {};

    pin_config.mck_io_num = I2S_PIN_NO_CHANGE;

    pin_config.bck_io_num = I2S_BCLK;

    pin_config.ws_io_num = I2S_LRCK;

    pin_config.data_out_num = I2S_PIN_NO_CHANGE;

    pin_config.data_in_num = I2S_DIN;

    result = i2s_set_pin(
        I2S_PORT,
        &pin_config
    );

    if (result != ESP_OK) {
        return false;
    }

    return true;
}

// ============================================================
// RECEIVE AUDIO FROM TEENSY
// ============================================================

void i2sReceiveTask(void *parameter) {

    int32_t rawAudio[READ_FRAMES * 2];

    Frame convertedAudio[READ_FRAMES];

    size_t bytesRead = 0;

    while (true) {

        bytesRead = 0;

        esp_err_t result = i2s_read(
            I2S_PORT,
            rawAudio,
            sizeof(rawAudio),
            &bytesRead,
            pdMS_TO_TICKS(100)
        );

        if (result != ESP_OK || bytesRead == 0) {

            vTaskDelay(1);

            continue;
        }

        int frameCount = bytesRead / 8;

        for (int i = 0; i < frameCount; i++) {

            convertedAudio[i].channel1 =
                (int16_t)(rawAudio[i * 2] >> 16);

            convertedAudio[i].channel2 =
                (int16_t)(rawAudio[i * 2 + 1] >> 16);
        }

        if (!a2dp_source.is_connected()) {
            streamPrimed = false;
            continue;
        }

        size_t requestedBytes =
            frameCount * sizeof(Frame);

        size_t availableSpace =
            xStreamBufferSpacesAvailable(audioBuffer);

        availableSpace -=
            availableSpace % sizeof(Frame);

        // If buffer is nearly full from clock drift, drop oldest
        // frames to keep latency low without stalling.
        if (availableSpace < requestedBytes) {

            size_t dropBytes = requestedBytes - availableSpace;

            dropBytes += sizeof(Frame) - (dropBytes % sizeof(Frame));

            uint8_t discard[512];

            while (dropBytes > 0) {

                size_t chunk = min(dropBytes, sizeof(discard));

                xStreamBufferReceive(audioBuffer, discard, chunk, 0);

                dropBytes -= chunk;
            }
        }

        size_t writeBytes = min(
            requestedBytes,
            xStreamBufferSpacesAvailable(audioBuffer)
        );

        writeBytes -= writeBytes % sizeof(Frame);

        if (writeBytes > 0) {

            xStreamBufferSend(
                audioBuffer,
                convertedAudio,
                writeBytes,
                0
            );
        }

        if (xStreamBufferBytesAvailable(audioBuffer) >= PREFILL_BYTES) {
            streamPrimed = true;
        }
    }
}

// ============================================================
// SEND AUDIO TO BLUETOOTH EARPHONES
// ============================================================

int32_t get_sound_data(
    Frame *frame,
    int32_t frame_count
) {

    if (!streamPrimed) {

        for (int i = 0; i < frame_count; i++) {

            frame[i].channel1 = 0;

            frame[i].channel2 = 0;
        }

        return frame_count;
    }

    size_t requestedBytes =
        frame_count * sizeof(Frame);

    size_t bytesReceived =
        xStreamBufferReceive(
            audioBuffer,
            (uint8_t *)frame,
            requestedBytes,
            0
        );

    int32_t actualFrames =
        bytesReceived / sizeof(Frame);

    if (actualFrames == 0) {
        // Re-prime if buffer drained completely
        streamPrimed = false;
    }

    for (int i = actualFrames; i < frame_count; i++) {

        frame[i].channel1 = 0;

        frame[i].channel2 = 0;
    }

    return frame_count;
}

// ============================================================
// SETUP
// ============================================================

void setup() {

    Serial.begin(115200);

    audioBuffer = xStreamBufferCreate(
        AUDIO_BUFFER_SIZE,
        1
    );

    if (audioBuffer == NULL) {

        Serial.println("Failed to create audio StreamBuffer");

        while (true) {
            delay(1000);
        }
    }

    if (!setupI2S()) {

        Serial.println("Failed to initialize I2S slave");

        while (true) {
            delay(1000);
        }
    }

    a2dp_source.set_volume(75);

    a2dp_source.start(
        EARPHONE_NAME,
        get_sound_data
    );

    BaseType_t taskResult =
        xTaskCreatePinnedToCore(
            i2sReceiveTask,
            "I2S_RX",
            4096,
            NULL,
            3,
            NULL,
            1
        );

    if (taskResult != pdPASS) {

        Serial.println("Failed to start I2S_RX task");

        while (true) {
            delay(1000);
        }
    }

    Serial.println("ESP32 I2S-to-A2DP ready");
}

// ============================================================
// MAIN LOOP
// ============================================================

void loop() {

    delay(1000);
}

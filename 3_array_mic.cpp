#include <Arduino.h>
#include <Audio.h>
#include <math.h>
#include <arm_math.h>

// ============================================================
// NOVAVOX - SPEECH ENHANCEMENT AND NOISE SUPPRESSION
// Teensy 4.0 -> ESP32 -> Bluetooth Earphones
//
// BCLK  : Pin 21
// LRCLK : Pin 20
// DOUT  : Pin 7
// ============================================================

// ================= MICROPHONE CONFIGURATION =================

const bool MIC_A_ENABLED = true;
const bool MIC_B_ENABLED = false;
const bool MIC_C_ENABLED = true;

const int TOUCH_PIN = 2;

const float FS = AUDIO_SAMPLE_RATE_EXACT;

// ================= AUDIO CONFIGURATION =================

const float LOW_FREQ = 120.0f;
const float HIGH_FREQ = 7500.0f;

const float MAX_VOICE_GAIN = 14.0f;
const float TARGET_RMS = 6500.0f;

const float MIN_SPECTRAL_GAIN = 0.05f;

const float OUTPUT_LIMIT = 24000.0f;

volatile float masterVolume = 0.85f;

enum Mode {
    QUIET = 0,
    NOISY = 1,
    DIRECTIONAL = 2
};

volatile int mode = NOISY;

volatile bool bypassDSP = false;
volatile bool calibrationRequested = false;

// ================= FFT CONFIGURATION =================

constexpr int FFT_SIZE = 512;
constexpr int HOP_SIZE = AUDIO_BLOCK_SAMPLES;
constexpr int NUM_BINS = FFT_SIZE / 2 + 1;

static_assert(
    HOP_SIZE == 128,
    "Requires standard 128-sample audio blocks"
);

// Approximately two seconds of noise calibration.

const int CALIBRATION_FRAMES = 690;

// ================= TELEMETRY =================

volatile float rmsA = 0.0f;
volatile float rmsB = 0.0f;
volatile float rmsC = 0.0f;

volatile float outputRMS = 0.0f;
volatile float directionAngle = 0.0f;

volatile float speechProbability = 0.0f;
volatile float automaticGain = 1.0f;
volatile float directionalGain = 1.0f;

volatile int dominantMic = 0;

// ============================================================
// BIQUAD FILTER
// ============================================================

struct Biquad {

    float b0 = 1.0f;
    float b1 = 0.0f;
    float b2 = 0.0f;

    float a1 = 0.0f;
    float a2 = 0.0f;

    float z1 = 0.0f;
    float z2 = 0.0f;

    inline float process(float x) {

        float y = b0 * x + z1;

        z1 = b1 * x - a1 * y + z2;

        z2 = b2 * x - a2 * y;

        return y;
    }

    void reset() {

        z1 = 0.0f;
        z2 = 0.0f;
    }

    void highPass(float freq, float Q) {

        float w = 2.0f * PI * freq / FS;

        float c = cosf(w);

        float alpha = sinf(w) / (2.0f * Q);

        float a0 = 1.0f + alpha;

        b0 = (1.0f + c) / (2.0f * a0);

        b1 = -(1.0f + c) / a0;

        b2 = b0;

        a1 = -2.0f * c / a0;

        a2 = (1.0f - alpha) / a0;

        reset();
    }

    void lowPass(float freq, float Q) {

        float w = 2.0f * PI * freq / FS;

        float c = cosf(w);

        float alpha = sinf(w) / (2.0f * Q);

        float a0 = 1.0f + alpha;

        b0 = (1.0f - c) / (2.0f * a0);

        b1 = (1.0f - c) / a0;

        b2 = b0;

        a1 = -2.0f * c / a0;

        a2 = (1.0f - alpha) / a0;

        reset();
    }
};

// ============================================================
// REAL-TIME SPEECH PROCESSOR
// ============================================================

class SpeechProcessor : public AudioStream {

private:

    audio_block_t *inputQueueArray[3];

    arm_rfft_fast_instance_f32 fftInstance;

    Biquad hp[3];
    Biquad lp[3];

    // ================= FFT BUFFERS =================

    float inputHistory[FFT_SIZE] = {};

    float fftInput[FFT_SIZE] = {};

    float fftOutput[FFT_SIZE] = {};

    float inverseOutput[FFT_SIZE] = {};

    float overlapBuffer[FFT_SIZE] = {};

    float window[FFT_SIZE] = {};

    // ================= NOISE ESTIMATION =================

    float noisePower[NUM_BINS] = {};

    float smoothedPower[NUM_BINS] = {};

    float spectralGain[NUM_BINS] = {};

    float targetGain[NUM_BINS] = {};

    float frequencyMask[NUM_BINS] = {};

    // ================= MICROPHONE PROCESSING =================

    float filtered[3][HOP_SIZE];

    float microphoneNoise[3] = {
        1.0f, 1.0f, 1.0f
    };

    float microphoneWeight[3] = {
        0.5f, 0.0f, 0.5f
    };

    // ================= OUTPUT PROCESSING =================

    float smoothVoiceGain = 0.0f;

    float limiterGain = 1.0f;

    float smoothVolume = 0.0f;

    float activity = 0.0f;

    float outputEnvelope = 0.0f;

    int calibrationCount = 0;

    int speechHold = 0;

    bool ready = false;

    // ========================================================
    // RESET NOISE CALIBRATION
    // ========================================================

    void resetCalibration() {

        calibrationCount = 0;

        speechHold = 0;

        activity = 0.0f;

        smoothVoiceGain = 0.0f;

        limiterGain = 1.0f;

        outputEnvelope = 0.0f;

        for (int k = 0; k < NUM_BINS; k++) {

            noisePower[k] = 1.0f;

            smoothedPower[k] = 1.0f;

            spectralGain[k] = MIN_SPECTRAL_GAIN;

            targetGain[k] = MIN_SPECTRAL_GAIN;
        }

        for (int ch = 0; ch < 3; ch++) {

            microphoneNoise[ch] = 1.0f;
        }

        memset(
            overlapBuffer,
            0,
            sizeof(overlapBuffer)
        );

        memset(
            inputHistory,
            0,
            sizeof(inputHistory)
        );
    }

    // ========================================================
    // FREQUENCY BIN POWER
    // ========================================================

    inline float getBinPower(int k) {

        if (k == 0) {

            return fftOutput[0] *
                   fftOutput[0];
        }

        if (k == FFT_SIZE / 2) {

            return fftOutput[1] *
                   fftOutput[1];
        }

        float real = fftOutput[2 * k];

        float imag = fftOutput[2 * k + 1];

        return real * real + imag * imag;
    }

    // ========================================================
    // APPLY FREQUENCY BIN GAIN
    // ========================================================

    inline void applyBinGain(int k, float gain) {

        if (k == 0) {

            fftOutput[0] *= gain;

        } else if (k == FFT_SIZE / 2) {

            fftOutput[1] *= gain;

        } else {

            fftOutput[2 * k] *= gain;

            fftOutput[2 * k + 1] *= gain;
        }
    }

    // ========================================================
    // OUTPUT PEAK LIMITER
    // ========================================================

    inline float limitSample(float sample) {

        float magnitude = fabsf(sample);

        float requiredGain = 1.0f;

        if (magnitude > OUTPUT_LIMIT) {

            requiredGain =
                OUTPUT_LIMIT /
                (magnitude + 1.0f);
        }

        if (requiredGain < limiterGain) {

            limiterGain = requiredGain;

        } else {

            limiterGain +=
                0.00015f *
                (1.0f - limiterGain);
        }

        return constrain(
            sample * limiterGain,
            -OUTPUT_LIMIT,
            OUTPUT_LIMIT
        );
    }

    // ========================================================
    // FFT NOISE REDUCTION
    // ========================================================

    void processSpectrum(
        int selectedMode,
        bool bypass
    ) {

        // Apply analysis window.

        for (int i = 0; i < FFT_SIZE; i++) {

            fftInput[i] =
                inputHistory[i] * window[i];
        }

        // Forward FFT.

        arm_rfft_fast_f32(
            &fftInstance,
            fftInput,
            fftOutput,
            0
        );

        bool calibrating =
            calibrationCount <
            CALIBRATION_FRAMES;

        float speechScore = 0.0f;

        float speechBins = 0.0f;

        float totalSpeechPower = 0.0f;

        float totalNoisePower = 0.0f;

        // ================= NOISE LEARNING =================

        for (int k = 0; k < NUM_BINS; k++) {

            float power = getBinPower(k);

            smoothedPower[k] +=
                0.35f *
                (power - smoothedPower[k]);

            float frequency =
                k * FS / FFT_SIZE;

            if (calibrating) {

                float coefficient =
                    1.0f /
                    (calibrationCount + 1.0f);

                noisePower[k] +=
                    coefficient *
                    (power - noisePower[k]);

                noisePower[k] =
                    fmaxf(noisePower[k], 1.0f);
            }

            // Detect speech-band activity.

            if (
                frequency >= 250.0f &&
                frequency <= 5500.0f
            ) {

                float ratio =
                    smoothedPower[k] /
                    (noisePower[k] + 1.0f);

                speechScore += constrain(
                    (ratio - 1.4f) / 5.0f,
                    0.0f,
                    1.0f
                );

                speechBins += 1.0f;

                totalSpeechPower +=
                    smoothedPower[k];

                totalNoisePower +=
                    noisePower[k];
            }
        }

        if (calibrating) {

            calibrationCount++;
        }

        // ================= SPEECH DETECTION =================

        float probability =
            speechScore /
            fmaxf(speechBins, 1.0f);

        float broadbandSNR =
            totalSpeechPower /
            (totalNoisePower + 1.0f);

        probability = fmaxf(
            probability,
            0.65f * constrain(
                (broadbandSNR - 1.6f) / 5.0f,
                0.0f,
                1.0f
            )
        );

        if (calibrating) {

            probability = 0.0f;
        }

        float activityRate =
            probability > activity
            ? 0.40f
            : 0.035f;

        activity +=
            activityRate *
            (probability - activity);

        speechProbability = activity;

        // Preserve quieter syllables between words.

        if (activity > 0.16f) {

            speechHold = 85;

        } else if (speechHold > 0) {

            speechHold--;
        }

        // ================= MODE SETTINGS =================

        float noiseStrength;

        float minimumGain;

        if (selectedMode == QUIET) {

            noiseStrength = 1.1f;

            minimumGain = 0.15f;

        } else if (selectedMode == NOISY) {

            noiseStrength = 1.7f;

            minimumGain = 0.05f;

        } else {

            noiseStrength = 1.4f;

            minimumGain = 0.10f;
        }

        // ================= SPECTRAL SUPPRESSION =================

        for (int k = 0; k < NUM_BINS; k++) {

            float power = fmaxf(
                smoothedPower[k],
                1.0f
            );

            float noise = fmaxf(
                noisePower[k],
                1.0f
            );

            float ratio = power / noise;

            // Adapt noise estimation without rapidly
            // absorbing speech into the noise profile.

            if (!calibrating) {

                float updateRate = 0.0f;

                if (speechHold == 0) {

                    updateRate =
                        power < noise
                        ? 0.02f
                        : 0.003f;

                } else if (power < noise) {

                    updateRate = 0.001f;
                }

                noisePower[k] +=
                    updateRate *
                    (power - noisePower[k]);

                noisePower[k] = fmaxf(
                    noisePower[k],
                    1.0f
                );
            }

            // Estimate clean speech power.

            float cleanPower = fmaxf(
                power -
                noiseStrength * noisePower[k],
                0.0f
            );

            float gain = sqrtf(
                cleanPower /
                (power + 1.0f)
            );

            float floorGain = minimumGain;

            // Preserve strong speech components.

            if (
                speechHold > 0 &&
                ratio > 4.0f
            ) {

                floorGain = 0.35f;
            }

            targetGain[k] = constrain(
                gain,
                floorGain,
                1.0f
            );
        }

        // ================= SPECTRAL SMOOTHING =================

        for (int k = 0; k < NUM_BINS; k++) {

            float gain = targetGain[k];

            // Smooth neighbouring bins to reduce
            // metallic and musical-noise artifacts.

            if (k > 0 && k < NUM_BINS - 1) {

                gain =
                    0.20f * targetGain[k - 1] +
                    0.60f * targetGain[k] +
                    0.20f * targetGain[k + 1];
            }

            float rate =
                gain > spectralGain[k]
                ? 0.40f
                : 0.09f;

            spectralGain[k] +=
                rate *
                (gain - spectralGain[k]);

            float finalGain =
                spectralGain[k] *
                frequencyMask[k];

            if (bypass) {

                finalGain = frequencyMask[k];
            }

            if (calibrating && !bypass) {

                finalGain = 0.0f;
            }

            applyBinGain(k, finalGain);
        }

        // Remove DC and Nyquist components.

        fftOutput[0] = 0.0f;

        fftOutput[1] = 0.0f;

        // ================= INVERSE FFT =================

        arm_rfft_fast_f32(
            &fftInstance,
            fftOutput,
            inverseOutput,
            1
        );

        // Weighted overlap-add reconstruction.
        // 75% overlap with square-root Hann windows.

        for (int i = 0; i < FFT_SIZE; i++) {

            overlapBuffer[i] +=
                inverseOutput[i] *
                window[i] *
                0.5f;
        }
    }

public:

    SpeechProcessor()
        : AudioStream(3, inputQueueArray) {
    }

    // ========================================================
    // INITIALIZATION
    // ========================================================

    void begin() {

        if (
            arm_rfft_fast_init_f32(
                &fftInstance,
                FFT_SIZE
            ) != ARM_MATH_SUCCESS
        ) {

            ready = false;

            return;
        }

        // Square-root periodic Hann window.

        for (int i = 0; i < FFT_SIZE; i++) {

            float hann =
                0.5f -
                0.5f * cosf(
                    2.0f * PI * i / FFT_SIZE
                );

            window[i] = sqrtf(
                fmaxf(hann, 0.0f)
            );
        }

        // Smooth speech-band frequency mask.

        for (int k = 0; k < NUM_BINS; k++) {

            float freq =
                k * FS / FFT_SIZE;

            float lowMask = constrain(
                (freq - 70.0f) / 90.0f,
                0.0f,
                1.0f
            );

            float highMask = constrain(
                (9000.0f - freq) / 2000.0f,
                0.0f,
                1.0f
            );

            frequencyMask[k] =
                lowMask * highMask;
        }

        // Speech-band filters for microphones.

        for (int ch = 0; ch < 3; ch++) {

            hp[ch].highPass(
                LOW_FREQ,
                0.707f
            );

            lp[ch].lowPass(
                HIGH_FREQ,
                0.707f
            );
        }

        resetCalibration();

        ready = true;
    }

    // ========================================================
    // REAL-TIME AUDIO UPDATE
    // ========================================================

    virtual void update(void) override {

        audio_block_t *input[3];

        input[0] = receiveReadOnly(0);

        input[1] = receiveReadOnly(1);

        input[2] = receiveReadOnly(2);

        if (!ready) {

            for (int ch = 0; ch < 3; ch++) {

                if (input[ch]) {

                    release(input[ch]);
                }
            }

            return;
        }

        if (calibrationRequested) {

            calibrationRequested = false;

            resetCalibration();
        }

        audio_block_t *out = allocate();

        if (!out) {

            for (int ch = 0; ch < 3; ch++) {

                if (input[ch]) {

                    release(input[ch]);
                }
            }

            return;
        }

        const bool enabled[3] = {

            MIC_A_ENABLED &&
            input[0] != nullptr,

            MIC_B_ENABLED &&
            input[1] != nullptr,

            MIC_C_ENABLED &&
            input[2] != nullptr
        };

        int selectedMode = mode;

        bool bypass = bypassDSP;

        float volumeTarget = masterVolume;

        float energy[3] = {};

        float targetWeight[3] = {};

        // ================= MICROPHONE FILTERING =================

        for (int ch = 0; ch < 3; ch++) {

            for (int i = 0; i < HOP_SIZE; i++) {

                float sample = enabled[ch]
                    ? (float)input[ch]->data[i]
                    : 0.0f;

                sample = hp[ch].process(sample);

                sample = lp[ch].process(sample);

                filtered[ch][i] = sample;

                energy[ch] += sample * sample;
            }

            energy[ch] /= HOP_SIZE;
        }

        rmsA += 0.15f * (
            sqrtf(energy[0]) - rmsA
        );

        rmsB += 0.15f * (
            sqrtf(energy[1]) - rmsB
        );

        rmsC += 0.15f * (
            sqrtf(energy[2]) - rmsC
        );

        // ================= MICROPHONE NOISE ESTIMATION =================

        for (int ch = 0; ch < 3; ch++) {

            if (!enabled[ch]) {

                continue;
            }

            if (
                calibrationCount <
                CALIBRATION_FRAMES
            ) {

                float rate =
                    1.0f /
                    (calibrationCount + 1.0f);

                microphoneNoise[ch] +=
                    rate *
                    (
                        energy[ch] -
                        microphoneNoise[ch]
                    );

            } else if (speechHold == 0) {

                float rate =
                    energy[ch] <
                    microphoneNoise[ch]
                    ? 0.015f
                    : 0.002f;

                microphoneNoise[ch] +=
                    rate *
                    (
                        energy[ch] -
                        microphoneNoise[ch]
                    );
            }

            microphoneNoise[ch] = fmaxf(
                microphoneNoise[ch],
                1.0f
            );
        }

        // ================= MICROPHONE WEIGHTING =================

        int strongest = 0;

        float bestSNR = -1.0f;

        float weightSum = 0.0f;

        for (int ch = 0; ch < 3; ch++) {

            if (!enabled[ch]) {

                targetWeight[ch] = 0.0f;

                continue;
            }

            float snr =
                energy[ch] /
                (microphoneNoise[ch] + 1.0f);

            if (snr > bestSNR) {

                strongest = ch;

                bestSNR = snr;
            }

            targetWeight[ch] = constrain(
                sqrtf(fmaxf(snr, 0.0f)),
                0.3f,
                4.0f
            );
        }

        dominantMic = strongest;

        if (
            selectedMode == DIRECTIONAL &&
            enabled[strongest]
        ) {

            targetWeight[strongest] *= 2.0f;

            directionalGain = 2.0f;

        } else {

            directionalGain = 1.0f;
        }

        if (bypass && enabled[0]) {

            targetWeight[0] = 1.0f;

            targetWeight[1] = 0.0f;

            targetWeight[2] = 0.0f;
        }

        for (int ch = 0; ch < 3; ch++) {

            weightSum += targetWeight[ch];
        }

        for (int ch = 0; ch < 3; ch++) {

            targetWeight[ch] /=
                fmaxf(weightSum, 0.001f);
        }

        // ================= DIRECTION TELEMETRY =================

        float dx =
            energy[0] -
            0.5f * energy[1] -
            0.5f * energy[2];

        float dy =
            0.8660254f *
            (energy[1] - energy[2]);

        if (
            energy[0] +
            energy[1] +
            energy[2] > 100.0f
        ) {

            float angle =
                atan2f(dy, dx) *
                180.0f / PI;

            if (angle < 0.0f) {

                angle += 360.0f;
            }

            float difference =
                angle - directionAngle;

            if (difference > 180.0f) {

                difference -= 360.0f;

            } else if (difference < -180.0f) {

                difference += 360.0f;
            }

            float nextAngle =
                directionAngle +
                0.04f * difference;

            if (nextAngle < 0.0f) {

                nextAngle += 360.0f;

            } else if (nextAngle >= 360.0f) {

                nextAngle -= 360.0f;
            }

            directionAngle = nextAngle;
        }

        // ================= SHIFT INPUT HISTORY =================

        memmove(
            inputHistory,
            inputHistory + HOP_SIZE,
            (FFT_SIZE - HOP_SIZE) *
            sizeof(float)
        );

        // ================= MICROPHONE MIXING =================

        for (int i = 0; i < HOP_SIZE; i++) {

            float mixed = 0.0f;

            float actualWeight = 0.0f;

            for (int ch = 0; ch < 3; ch++) {

                microphoneWeight[ch] +=
                    0.001f *
                    (
                        targetWeight[ch] -
                        microphoneWeight[ch]
                    );

                if (enabled[ch]) {

                    mixed +=
                        filtered[ch][i] *
                        microphoneWeight[ch];

                    actualWeight +=
                        microphoneWeight[ch];
                }
            }

            mixed /=
                fmaxf(actualWeight, 0.001f);

            inputHistory[
                FFT_SIZE - HOP_SIZE + i
            ] = mixed;
        }

        // Release microphone blocks.

        for (int ch = 0; ch < 3; ch++) {

            if (input[ch]) {

                release(input[ch]);
            }
        }

        // ================= FFT DENOISING =================

        processSpectrum(
            selectedMode,
            bypass
        );

        // ================= CLEAN SIGNAL LEVEL =================

        float cleanPower = 0.0f;

        for (int i = 0; i < HOP_SIZE; i++) {

            float sample = overlapBuffer[i];

            cleanPower += sample * sample;
        }

        float cleanRMS = sqrtf(
            cleanPower / HOP_SIZE
        );

        outputEnvelope +=
            0.12f *
            (cleanRMS - outputEnvelope);

        // ================= SELECTIVE SPEECH AMPLIFICATION =================

        float desiredGain = 0.25f;

        if (bypass) {

            desiredGain = 1.0f;

        } else if (
            speechHold > 0 &&
            outputEnvelope > 10.0f
        ) {

            float voiceGain = constrain(
                TARGET_RMS /
                (outputEnvelope + 1.0f),
                0.5f,
                MAX_VOICE_GAIN
            );

            float confidence = constrain(
                activity * 3.0f,
                0.0f,
                1.0f
            );

            desiredGain =
                0.5f +
                (voiceGain - 0.5f) *
                confidence;

        } else {

            desiredGain = 0.25f;
        }

        if (
            calibrationCount <
            CALIBRATION_FRAMES &&
            !bypass
        ) {

            desiredGain = 0.0f;
        }

        // ================= FINAL AUDIO OUTPUT =================

        float sumOutputPower = 0.0f;

        for (int i = 0; i < HOP_SIZE; i++) {

            float gainRate =
                desiredGain > smoothVoiceGain
                ? 0.04f
                : 0.015f;

            smoothVoiceGain +=
                gainRate *
                (
                    desiredGain -
                    smoothVoiceGain
                );

            float sample =
                overlapBuffer[i] *
                smoothVoiceGain;

            smoothVolume +=
                0.001f *
                (
                    volumeTarget -
                    smoothVolume
                );

            sample *= smoothVolume;

            if (!isfinite(sample)) {

                sample = 0.0f;
            }

            sample = limitSample(sample);

            out->data[i] = (int16_t)sample;

            sumOutputPower +=
                sample * sample;
        }

        automaticGain = smoothVoiceGain;

        outputRMS = sqrtf(
            sumOutputPower / HOP_SIZE
        );

        // ================= OVERLAP BUFFER SHIFT =================

        memmove(
            overlapBuffer,
            overlapBuffer + HOP_SIZE,
            (FFT_SIZE - HOP_SIZE) *
            sizeof(float)
        );

        memset(
            overlapBuffer +
            FFT_SIZE -
            HOP_SIZE,
            0,
            HOP_SIZE * sizeof(float)
        );

        // ================= I2S OUTPUT =================

        transmit(out, 0);

        release(out);
    }
};

// ============================================================
// AUDIO OBJECTS AND CONNECTIONS
// ============================================================

AudioInputI2SQuad i2sQuad;

SpeechProcessor speechProcessor;

AudioOutputI2S i2sOut;

AudioConnection patchA(
    i2sQuad,
    0,
    speechProcessor,
    0
);

AudioConnection patchB(
    i2sQuad,
    1,
    speechProcessor,
    1
);

AudioConnection patchC(
    i2sQuad,
    2,
    speechProcessor,
    2
);

AudioConnection patchOutL(
    speechProcessor,
    0,
    i2sOut,
    0
);

AudioConnection patchOutR(
    speechProcessor,
    0,
    i2sOut,
    1
);

// ============================================================
// TOUCH CONTROL
// ============================================================

bool lastTouch = false;

unsigned long lastTouchTime = 0;

void checkTouch() {

    bool touch = digitalRead(TOUCH_PIN);

    unsigned long now = millis();

    if (
        touch &&
        !lastTouch &&
        now - lastTouchTime > 350
    ) {

        mode = (mode + 1) % 3;

        lastTouchTime = now;
    }

    lastTouch = touch;
}

// ============================================================
// SERIAL COMMANDS
// ============================================================

void processCommand(String cmd) {

    cmd.trim();

    if (cmd.startsWith("MODE:")) {

        mode = constrain(
            cmd.substring(5).toInt(),
            0,
            2
        );

    } else if (cmd.startsWith("VOL:")) {

        masterVolume = constrain(
            cmd.substring(4).toInt(),
            0,
            100
        ) / 100.0f;

    } else if (cmd.startsWith("BYPASS:")) {

        bypassDSP =
            cmd.substring(7).toInt() == 1;

    } else if (cmd == "CALIBRATE") {

        calibrationRequested = true;
    }
}

void processUSB() {

    static String command = "";

    int budget = 32;

    while (
        Serial.available() &&
        budget-- > 0
    ) {

        char c = Serial.read();

        if (c == '\n' || c == '\r') {

            if (command.length() > 0) {

                processCommand(command);

                command = "";
            }

        } else if (command.length() < 80) {

            command += c;
        }
    }
}

// ============================================================
// DASHBOARD TELEMETRY
// ============================================================

unsigned long lastTelemetry = 0;

void printTelemetry() {

    if (!Serial) {

        return;
    }

    char message[240];

    int length = snprintf(
        message,
        sizeof(message),

        "DATA,MODE=%d,BYPASS=%d,"
        "RMSA=%.1f,RMSB=%.1f,RMSC=%.1f,"
        "ANGLE=%.1f,DOM=%d,GAIN=%.2f,"
        "OUT=%.1f,AGC=%.2f,SPEECH=%.2f\n",

        (int)mode,
        bypassDSP ? 1 : 0,
        (float)rmsA,
        (float)rmsB,
        (float)rmsC,
        (float)directionAngle,
        (int)dominantMic,
        (float)directionalGain,
        (float)outputRMS,
        (float)automaticGain,
        (float)speechProbability
    );

    if (
        length > 0 &&
        length < (int)sizeof(message) &&
        Serial.availableForWrite() >= length
    ) {

        Serial.write(
            (const uint8_t *)message,
            length
        );
    }
}

// ============================================================
// SETUP
// ============================================================

void setup() {

    Serial.begin(115200);

    pinMode(TOUCH_PIN, INPUT);

    AudioMemory(64);

    AudioNoInterrupts();

    speechProcessor.begin();

    AudioInterrupts();
}

// ============================================================
// MAIN LOOP
// ============================================================

void loop() {

    checkTouch();

    processUSB();

    if (millis() - lastTelemetry >= 150) {

        lastTelemetry = millis();

        printTelemetry();
    }
}

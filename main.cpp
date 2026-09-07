#include <Arduino.h>
#include <Audio.h>

// ============================================================
// 3-MIC HEARING ASSISTANT
// Teensy 4.0
//
// MIC A/B -> I2S1
//   SD  = 8
//   SCK = 21
//   WS  = 20
//
// MIC C -> I2S2
//   SD  = 5
//   SCK = 4
//   WS  = 3
//
// TOUCH:
//   TTP223 OUT -> pin 2
//
// HC-05:
//   HC05 TX -> Teensy RX3 pin 15
//   HC05 RX -> Teensy TX3 pin 14
//   Serial3 = 9600
//
// USB (Serial):
//   Same telemetry + command protocol as Serial3, so a
//   Chrome dashboard using the Web Serial API can talk to
//   the board directly over the USB cable. (Web Bluetooth
//   only supports BLE GATT, not the classic SPP protocol
//   the HC-05 uses, so a browser can't connect to it directly.)
//
// ============================================================


// ---------------- AUDIO INPUTS ----------------

AudioInputI2S  i2s1;
AudioInputI2S2 i2s2;


// ---------------- RECORD QUEUES ----------------

AudioRecordQueue queueA;
AudioRecordQueue queueB;
AudioRecordQueue queueC;


// I2S1 channels -> A/B
AudioConnection patchA(i2s1, 0, queueA, 0);
AudioConnection patchB(i2s1, 1, queueB, 0);

// I2S2 channel 0 -> C
AudioConnection patchC(i2s2, 0, queueC, 0);


// ---------------- HARDWARE ----------------

const int TOUCH_PIN = 2;


// ---------------- MODES ----------------

enum Mode {
  QUIET = 0,
  NOISY = 1,
  DIRECTIONAL = 2
};

volatile int mode = QUIET;


// ---------------- AUDIO ----------------

const float SAMPLE_RATE = 44100.0f;

// Bandpass approximately 300 Hz - 4000 Hz

const float HP_FREQ = 300.0f;
const float LP_FREQ = 4000.0f;


// ---------------- MIC GEOMETRY ----------------
//
// 3 microphones separated by approximately 3.5 cm.
// Angles:
//
// A = 0 degrees
// B = 120 degrees
// C = 240 degrees
//

const float MIC_ANGLE_A = 0.0f;
const float MIC_ANGLE_B = 120.0f;
const float MIC_ANGLE_C = 240.0f;

const float MIC_SPACING = 0.035f;
const float SOUND_SPEED = 343.0f;


// Maximum physical delay:
//
// 0.035 / 343 = 102 us
//
// At 44.1 kHz:
//
// ~4.5 samples
//
// Therefore we limit delay to 5 samples.

const int MAX_DELAY = 5;


// ---------------- FILTER STRUCTURE ----------------

struct Biquad {
  float b0;
  float b1;
  float b2;
  float a1;
  float a2;

  float x1;
  float x2;
  float y1;
  float y2;
};


Biquad hpA;
Biquad hpB;
Biquad hpC;

Biquad lpA;
Biquad lpB;
Biquad lpC;


// ---------------- DELAY BUFFERS ----------------

float delayA[MAX_DELAY + 2];
float delayB[MAX_DELAY + 2];
float delayC[MAX_DELAY + 2];

int delayIndex = 0;


// ---------------- LEVEL VARIABLES ----------------

float rmsA = 0;
float rmsB = 0;
float rmsC = 0;

float peakA = 0;
float peakB = 0;
float peakC = 0;

float outputRMS = 0;

float directionAngle = 0;

int dominantMic = 0;

float directionalGain = 1.0f;


// ---------------- VOLUME ----------------

float masterVolume = 1.0f;


// ---------------- TIMERS ----------------

unsigned long lastTelemetry = 0;
unsigned long lastPlot = 0;

const unsigned long TELEMETRY_INTERVAL = 100;
const unsigned long PLOT_INTERVAL = 100;


// ---------------- TOUCH ----------------

bool lastTouch = false;
unsigned long lastTouchTime = 0;

const unsigned long TOUCH_DEBOUNCE = 350;


// ============================================================
// BIQUAD FUNCTIONS
// ============================================================

void makeLowPass(Biquad &f, float freq, float Q)
{
  float w0 = 2.0f * PI * freq / SAMPLE_RATE;

  float alpha = sin(w0) / (2.0f * Q);

  float cosw = cos(w0);

  float b0 = (1.0f - cosw) / 2.0f;
  float b1 = 1.0f - cosw;
  float b2 = (1.0f - cosw) / 2.0f;

  float a0 = 1.0f + alpha;
  float a1 = -2.0f * cosw;
  float a2 = 1.0f - alpha;

  f.b0 = b0 / a0;
  f.b1 = b1 / a0;
  f.b2 = b2 / a0;

  f.a1 = a1 / a0;
  f.a2 = a2 / a0;

  f.x1 = 0;
  f.x2 = 0;
  f.y1 = 0;
  f.y2 = 0;
}


void makeHighPass(Biquad &f, float freq, float Q)
{
  float w0 = 2.0f * PI * freq / SAMPLE_RATE;

  float alpha = sin(w0) / (2.0f * Q);

  float cosw = cos(w0);

  float b0 = (1.0f + cosw) / 2.0f;
  float b1 = -(1.0f + cosw);
  float b2 = (1.0f + cosw) / 2.0f;

  float a0 = 1.0f + alpha;
  float a1 = -2.0f * cosw;
  float a2 = 1.0f - alpha;

  f.b0 = b0 / a0;
  f.b1 = b1 / a0;
  f.b2 = b2 / a0;

  f.a1 = a1 / a0;
  f.a2 = a2 / a0;

  f.x1 = 0;
  f.x2 = 0;
  f.y1 = 0;
  f.y2 = 0;
}


float processBiquad(Biquad &f, float x)
{
  float y =
      f.b0 * x
    + f.b1 * f.x1
    + f.b2 * f.x2
    - f.a1 * f.y1
    - f.a2 * f.y2;

  f.x2 = f.x1;
  f.x1 = x;

  f.y2 = f.y1;
  f.y1 = y;

  return y;
}


// ============================================================
// MODE NAME
// ============================================================

const char* modeName()
{
  if (mode == QUIET)
    return "QUIET";

  if (mode == NOISY)
    return "NOISY";

  return "DIRECTIONAL";
}


// ============================================================
// DETERMINE DIRECTION
// ============================================================

void calculateDirection()
{
  float eA = rmsA * rmsA;
  float eB = rmsB * rmsB;
  float eC = rmsC * rmsC;

  float total = eA + eB + eC + 0.0001f;

  // Vector representation of the 3 microphone directions.

  float x =
      eA * cos(MIC_ANGLE_A * PI / 180.0f)
    + eB * cos(MIC_ANGLE_B * PI / 180.0f)
    + eC * cos(MIC_ANGLE_C * PI / 180.0f);

  float y =
      eA * sin(MIC_ANGLE_A * PI / 180.0f)
    + eB * sin(MIC_ANGLE_B * PI / 180.0f)
    + eC * sin(MIC_ANGLE_C * PI / 180.0f);

  directionAngle = atan2(y, x) * 180.0f / PI;

  if (directionAngle < 0)
    directionAngle += 360.0f;


  // Determine strongest microphone.

  if (eA >= eB && eA >= eC)
    dominantMic = 0;

  else if (eB >= eA && eB >= eC)
    dominantMic = 1;

  else
    dominantMic = 2;


  // Directional gain.

  if (mode == DIRECTIONAL) {

    float maxEnergy = max(eA, max(eB, eC));

    float avgEnergy = total / 3.0f;

    if (avgEnergy > 0.1f) {

      float ratio = maxEnergy / avgEnergy;

      ratio = constrain(ratio, 1.0f, 3.0f);

      directionalGain = 1.0f + 0.35f * (ratio - 1.0f);

      directionalGain =
          constrain(directionalGain, 1.0f, 1.7f);
    }
    else {
      directionalGain = 1.0f;
    }
  }
  else {
    directionalGain = 1.0f;
  }
}


// ============================================================
// DETERMINE INTEGER DELAYS
// ============================================================

void getDelays(int &dA, int &dB, int &dC)
{
  dA = 0;
  dB = 0;
  dC = 0;

  if (mode != DIRECTIONAL)
    return;


  // Convert direction to radians.

  float theta = directionAngle * PI / 180.0f;


  // Microphone positions on a circle.
  //
  // The relative propagation delay is approximated
  // from the microphone geometry.

  float a =
      cos(theta - MIC_ANGLE_A * PI / 180.0f);

  float b =
      cos(theta - MIC_ANGLE_B * PI / 180.0f);

  float c =
      cos(theta - MIC_ANGLE_C * PI / 180.0f);


  // Convert projection into seconds.
  //
  // We normalize around the smallest delay.

  float da = -MIC_SPACING * a / SOUND_SPEED;
  float db = -MIC_SPACING * b / SOUND_SPEED;
  float dc = -MIC_SPACING * c / SOUND_SPEED;


  float minimum = min(da, min(db, dc));

  da -= minimum;
  db -= minimum;
  dc -= minimum;


  dA = round(da * SAMPLE_RATE);
  dB = round(db * SAMPLE_RATE);
  dC = round(dc * SAMPLE_RATE);


  dA = constrain(dA, 0, MAX_DELAY);
  dB = constrain(dB, 0, MAX_DELAY);
  dC = constrain(dC, 0, MAX_DELAY);
}


// ============================================================
// TOUCH SENSOR
// ============================================================

void checkTouch()
{
  bool touch = digitalRead(TOUCH_PIN);

  unsigned long now = millis();

  if (touch && !lastTouch) {

    if (now - lastTouchTime > TOUCH_DEBOUNCE) {

      mode++;

      if (mode > DIRECTIONAL)
        mode = QUIET;

      lastTouchTime = now;

      Serial.print("TOUCH -> MODE:");
      Serial.println(modeName());
    }
  }

  lastTouch = touch;
}


// ============================================================
// COMMAND PROCESSOR (shared by HC-05 and USB)
// ============================================================

void processCommand(String cmd)
{
  cmd.trim();

  // MODE:0
  // MODE:1
  // MODE:2

  if (cmd.startsWith("MODE:")) {

    int newMode =
        cmd.substring(5).toInt();

    if (newMode >= 0 && newMode <= 2) {

      mode = newMode;

      Serial.print("BT MODE -> ");
      Serial.println(modeName());
    }
  }


  // VOL:0-100

  else if (cmd.startsWith("VOL:")) {

    int v =
        cmd.substring(4).toInt();

    v = constrain(v, 0, 100);

    masterVolume =
        (float)v / 100.0f;

    Serial.print("VOLUME=");
    Serial.println(v);
  }


  // STEER:angle
  //
  // Currently retained as a dashboard control.
  // The actual direction continues to be calculated
  // from the microphone levels.

  else if (cmd.startsWith("STEER:")) {

    float requested =
        cmd.substring(6).toFloat();

    requested =
        constrain(requested, 0, 360);

    directionAngle = requested;

    Serial.print("STEER=");
    Serial.println(directionAngle);
  }


  else if (cmd == "PING") {

    Serial3.println("PONG");
    Serial.println("PONG");
  }
}


// ---------------- HC-05 (Serial3) command buffer ----------------

String bluetoothCommand = "";

void processBluetooth()
{
  while (Serial3.available()) {

    char c = Serial3.read();

    if (c == '\n' || c == '\r') {

      if (bluetoothCommand.length() > 0) {

        processCommand(bluetoothCommand);

        bluetoothCommand = "";
      }
    }
    else {

      bluetoothCommand += c;

      if (bluetoothCommand.length() > 80)
        bluetoothCommand = "";
    }
  }
}


// ---------------- USB (Serial) command buffer ----------------
//
// Lets a Chrome dashboard built with the Web Serial API send
// the exact same MODE:/VOL:/STEER:/PING commands over the
// USB cable.

String usbCommand = "";

void processUSB()
{
  while (Serial.available()) {

    char c = Serial.read();

    if (c == '\n' || c == '\r') {

      if (usbCommand.length() > 0) {

        processCommand(usbCommand);

        usbCommand = "";
      }
    }
    else {

      usbCommand += c;

      if (usbCommand.length() > 80)
        usbCommand = "";
    }
  }
}


// ============================================================
// TELEMETRY
// ============================================================

void printTelemetry(Stream &out)
{
  out.print("DATA");

  out.print(",MODE=");
  out.print(mode);

  out.print(",A=");
  out.print(rmsA, 1);

  out.print(",B=");
  out.print(rmsB, 1);

  out.print(",C=");
  out.print(rmsC, 1);

  out.print(",RMSA=");
  out.print(rmsA, 1);

  out.print(",RMSB=");
  out.print(rmsB, 1);

  out.print(",RMSC=");
  out.print(rmsC, 1);

  out.print(",ANGLE=");
  out.print(directionAngle, 1);

  out.print(",DOM=");
  out.print(dominantMic);

  out.print(",GAIN=");
  out.print(directionalGain, 2);

  out.print(",OUT=");
  out.print(outputRMS, 1);

  out.print(",VOL=");
  out.print((int)round(masterVolume * 100.0f));

  out.println();
}


void sendTelemetry()
{
  // HC-05 (phone / external BT app)
  printTelemetry(Serial3);

  // USB (Chrome dashboard via Web Serial)
  printTelemetry(Serial);
}


// ============================================================
// SERIAL PLOTTER
// ============================================================

void sendPlot()
{
  Serial.print("MicA:");
  Serial.print(rmsA, 1);

  Serial.print("\tMicB:");
  Serial.print(rmsB, 1);

  Serial.print("\tMicC:");
  Serial.print(rmsC, 1);

  Serial.print("\tOutput:");
  Serial.println(outputRMS, 1);
}


// ============================================================
// SETUP
// ============================================================

void setup()
{
  Serial.begin(115200);

  Serial3.begin(9600);

  pinMode(TOUCH_PIN, INPUT);

  AudioMemory(30);

  queueA.begin();
  queueB.begin();
  queueC.begin();


  // Band-pass:
  //
  // 300 Hz high-pass
  // 4000 Hz low-pass

  makeHighPass(hpA, HP_FREQ, 0.707f);
  makeHighPass(hpB, HP_FREQ, 0.707f);
  makeHighPass(hpC, HP_FREQ, 0.707f);

  makeLowPass(lpA, LP_FREQ, 0.707f);
  makeLowPass(lpB, LP_FREQ, 0.707f);
  makeLowPass(lpC, LP_FREQ, 0.707f);


  for (int i = 0; i < MAX_DELAY + 2; i++) {

    delayA[i] = 0;
    delayB[i] = 0;
    delayC[i] = 0;
  }


  Serial.println();
  Serial.println("==========================================");
  Serial.println("3-MIC HEARING ASSISTANT");
  Serial.println("==========================================");

  Serial.println("Mic A : I2S1 LEFT");
  Serial.println("Mic B : I2S1 RIGHT");
  Serial.println("Mic C : I2S2 LEFT");

  Serial.println("Bandpass: 300-4000 Hz");
  Serial.println("Spacing: 3.5 cm");
  Serial.println("Geometry: 120 degrees");

  Serial.println("Modes:");
  Serial.println("0 = QUIET");
  Serial.println("1 = NOISY");
  Serial.println("2 = DIRECTIONAL");

  Serial.println("HC-05: Serial3 @ 9600");
  Serial.println("USB dashboard: Serial @ 115200");

  Serial.println("SYSTEM READY");
}


// ============================================================
// MAIN LOOP
// ============================================================

void loop()
{
  checkTouch();

  processBluetooth();
  processUSB();


  // Need one block from all three microphones.

  if (!queueA.available() ||
      !queueB.available() ||
      !queueC.available()) {

    return;
  }


  int16_t *rawA =
      queueA.readBuffer();

  int16_t *rawB =
      queueB.readBuffer();

  int16_t *rawC =
      queueC.readBuffer();


  float sumSqA = 0;
  float sumSqB = 0;
  float sumSqC = 0;
  float sumSqOut = 0;

  float blockPeakA = 0;
  float blockPeakB = 0;
  float blockPeakC = 0;


  // Determine direction from the previous block.

  calculateDirection();


  int dA;
  int dB;
  int dC;

  getDelays(dA, dB, dC);


  for (int i = 0; i < AUDIO_BLOCK_SAMPLES; i++) {

    float a = (float)rawA[i];
    float b = (float)rawB[i];
    float c = (float)rawC[i];


    // ----------------------------
    // BANDPASS
    // ----------------------------

    a = processBiquad(hpA, a);
    a = processBiquad(lpA, a);

    b = processBiquad(hpB, b);
    b = processBiquad(lpB, b);

    c = processBiquad(hpC, c);
    c = processBiquad(lpC, c);


    // ----------------------------
    // LEVEL CALCULATION
    // ----------------------------

    sumSqA += a * a;
    sumSqB += b * b;
    sumSqC += c * c;


    if (fabs(a) > blockPeakA)
      blockPeakA = fabs(a);

    if (fabs(b) > blockPeakB)
      blockPeakB = fabs(b);

    if (fabs(c) > blockPeakC)
      blockPeakC = fabs(c);


    // ----------------------------
    // STORE DELAYED SAMPLES
    // ----------------------------

    delayA[delayIndex] = a;
    delayB[delayIndex] = b;
    delayC[delayIndex] = c;


    int idxA =
        (delayIndex - dA + MAX_DELAY + 2)
        % (MAX_DELAY + 2);

    int idxB =
        (delayIndex - dB + MAX_DELAY + 2)
        % (MAX_DELAY + 2);

    int idxC =
        (delayIndex - dC + MAX_DELAY + 2)
        % (MAX_DELAY + 2);


    float da = delayA[idxA];
    float db = delayB[idxB];
    float dc = delayC[idxC];


    // ----------------------------
    // MODE PROCESSING
    // ----------------------------

    float output = 0;


    if (mode == QUIET) {

      // Conservative amplification.

      output =
          0.30f * da +
          0.30f * db +
          0.30f * dc;

      output *= masterVolume;
    }


    else if (mode == NOISY) {

      // More aggressive spatial averaging.

      output =
          0.40f * da +
          0.40f * db +
          0.40f * dc;

      output *= masterVolume;
    }


    else if (mode == DIRECTIONAL) {

      float wa = 1.0f;
      float wb = 1.0f;
      float wc = 1.0f;


      // Strongest microphone gets additional
      // emphasis.

      if (dominantMic == 0)
        wa *= directionalGain;

      else if (dominantMic == 1)
        wb *= directionalGain;

      else
        wc *= directionalGain;


      // Delay-and-sum.

      output =
          (wa * da +
           wb * db +
           wc * dc) / 3.0f;

      output *= masterVolume;
    }


    sumSqOut += output * output;


    delayIndex++;

    if (delayIndex >= MAX_DELAY + 2)
      delayIndex = 0;
  }


  // ----------------------------
  // UPDATE LEVELS
  // ----------------------------

  rmsA =
      sqrt(sumSqA / AUDIO_BLOCK_SAMPLES);

  rmsB =
      sqrt(sumSqB / AUDIO_BLOCK_SAMPLES);

  rmsC =
      sqrt(sumSqC / AUDIO_BLOCK_SAMPLES);

  outputRMS =
      sqrt(sumSqOut / AUDIO_BLOCK_SAMPLES);


  peakA = blockPeakA;
  peakB = blockPeakB;
  peakC = blockPeakC;


  // Recalculate direction using current levels.

  calculateDirection();


  // ----------------------------
  // FREE AUDIO BLOCKS
  // ----------------------------

  queueA.freeBuffer();
  queueB.freeBuffer();
  queueC.freeBuffer();


  // ----------------------------
  // SERIAL PLOTTER
  // ----------------------------

  if (millis() - lastPlot >= PLOT_INTERVAL) {

    lastPlot = millis();

    sendPlot();
  }


  // ----------------------------
  // TELEMETRY (HC-05 + USB)
  // ----------------------------

  if (millis() - lastTelemetry >= TELEMETRY_INTERVAL) {

    lastTelemetry = millis();

    sendTelemetry();
  }
}


#include <FlexCAN_T4.h>
#include <Encoder.h>
#include <math.h>

FlexCAN_T4<CAN2, RX_SIZE_256, TX_SIZE_16> can2;
Encoder myEnc(5, 6);

// ======================================
// TIMERS
// ======================================
unsigned long lastSend = 0;
unsigned long lastPrint = 0;
unsigned long lastEncTime = 0;

// ======================================
// MOTOR CONTROL
// ======================================
int32_t targetErpm = 0;
float currentErpm = 0.0f;

const float RAMP_STEP = 80.0f;

// ======================================
// FILTERS
// ======================================
const int FILTER_SIZE = 20;

// CAN RPM FILTER
float rpmBuffer[FILTER_SIZE] = {0};
int rpmIndex = 0;

// ENCODER RPM FILTER
float encBuffer[FILTER_SIZE] = {0};
int encIndex = 0;

// ======================================
// PARAMETERS
// ======================================
float CPR = 4096.0f;
float POLE_PAIRS = 5.0f;

// MORE STABLE TIMING
const unsigned long ENC_INTERVAL_MS = 20;

// ======================================
// VARIABLES
// ======================================
long lastEncPos = 0;

float encRpm = 0.0f;
float canRpm = 0.0f;
float rpmFiltered = 0.0f;

float encoderDegree = 0.0f;

String inputBuffer = "";

// ======================================
// MOVING AVERAGE FILTER
// ======================================
float movingAverage(float newVal)
{
  rpmBuffer[rpmIndex] = newVal;

  rpmIndex = (rpmIndex + 1) % FILTER_SIZE;

  float sum = 0;

  for (int i = 0; i < FILTER_SIZE; i++)
    sum += rpmBuffer[i];

  return sum / FILTER_SIZE;
}

float encMovingAverage(float newVal)
{
  encBuffer[encIndex] = newVal;

  encIndex = (encIndex + 1) % FILTER_SIZE;

  float sum = 0;

  for (int i = 0; i < FILTER_SIZE; i++)
    sum += encBuffer[i];

  return sum / FILTER_SIZE;
}

// ======================================
// SEND SPEED COMMAND
// ======================================
void sendSpeed(int32_t erpm)
{
  CAN_message_t msg;

  msg.id = 0x310;
  msg.flags.extended = 1;
  msg.len = 4;

  msg.buf[0] = (erpm >> 24) & 0xFF;
  msg.buf[1] = (erpm >> 16) & 0xFF;
  msg.buf[2] = (erpm >> 8) & 0xFF;
  msg.buf[3] = erpm & 0xFF;

  can2.write(msg);
}

// ======================================
// SETUP
// ======================================
void setup()
{
  delay(1000);

  Serial.begin(115200);

  while (!Serial && millis() < 3000)
    ;

  can2.begin();
  can2.setBaudRate(500000);
  can2.enableFIFO();

  lastEncTime = millis();

  Serial.println("\n========== FINAL RPM MATCH SYSTEM ==========");

  Serial.print("CPR = ");
  Serial.println(CPR);

  Serial.print("PolePairs = ");
  Serial.println(POLE_PAIRS);

  Serial.println("\nCommands:");
  Serial.println("number  -> set eRPM");
  Serial.println("C4096   -> set CPR");
  Serial.println("P5.0    -> set PolePairs");

  Serial.println("============================================");
}

// ======================================
// LOOP
// ======================================
void loop()
{
  // ======================================
  // SERIAL COMMANDS
  // ======================================
  while (Serial.available())
  {
    char c = Serial.read();

    if (c == '\n' || c == '\r')
    {
      if (inputBuffer.length() > 0)
      {
        // SET CPR
        if (inputBuffer.startsWith("C"))
        {
          CPR = inputBuffer.substring(1).toFloat();

          Serial.print("NEW CPR = ");
          Serial.println(CPR);
        }

        // SET POLE PAIRS
        else if (inputBuffer.startsWith("P"))
        {
          POLE_PAIRS = inputBuffer.substring(1).toFloat();

          Serial.print("NEW PolePairs = ");
          Serial.println(POLE_PAIRS);
        }

        // SET TARGET eRPM
        else
        {
          targetErpm = (int32_t)inputBuffer.toFloat();

          Serial.print("TARGET eRPM = ");
          Serial.println(targetErpm);
        }

        inputBuffer = "";
      }
    }
    else
    {
      inputBuffer += c;
    }
  }

  // ======================================
  // ENCODER RPM + CONTINUOUS DEGREE
  // ======================================
  unsigned long encNow = millis();

  if (encNow - lastEncTime >= ENC_INTERVAL_MS)
  {
    long currentPos = myEnc.read();

    long delta = currentPos - lastEncPos;

    lastEncPos = currentPos;

    float dt = (encNow - lastEncTime) / 1000.0f;

    lastEncTime = encNow;

    // RPM CALCULATION
    float rawEncRpm =
        ((float)delta / CPR) *
        (60.0f / dt);

    encRpm = encMovingAverage(rawEncRpm);

    // CONTINUOUS DEGREE
    encoderDegree =
        (currentPos * 360.0f) / CPR;
  }

  // ======================================
  // MOTOR SPEED RAMP
  // ======================================
  if (millis() - lastSend >= 20)
  {
    lastSend = millis();

    float diff = targetErpm - currentErpm;

    if (diff > RAMP_STEP)
      currentErpm += RAMP_STEP;

    else if (diff < -RAMP_STEP)
      currentErpm -= RAMP_STEP;

    else
      currentErpm = targetErpm;

    sendSpeed((int32_t)currentErpm);
  }

  // ======================================
  // CAN RECEIVE
  // ======================================
  CAN_message_t rx;

  if (can2.read(rx))
  {
    if (rx.id == 0x910)
    {
      // eRPM FROM ESC
      int32_t rawRpm =
          ((int32_t)rx.buf[0] << 24) |
          ((int32_t)rx.buf[1] << 16) |
          ((int32_t)rx.buf[2] << 8) |
          rx.buf[3];

      // CURRENT
      int16_t rawAC =
          ((int16_t)rx.buf[4] << 8) |
          rx.buf[5];

      // DUTY
      int16_t rawDuty =
          ((int16_t)rx.buf[6] << 8) |
          rx.buf[7];

      // eRPM -> Mechanical RPM
      canRpm = (float)rawRpm / POLE_PAIRS;

      // FILTERED RPM
      rpmFiltered = movingAverage(canRpm);

      // ======================================
      // PRINT
      // ======================================
      if (millis() - lastPrint >= 500)
      {
        lastPrint = millis();

        // ROUNDED DISPLAY VALUES
        int canDisplay = round(rpmFiltered);
        int encDisplay = round(encRpm);

        int error = canDisplay - encDisplay;

        // REMOVE ±1 RPM NOISE
        if (abs(error) <= 1)
          error = 0;

        Serial.print("CAN=");
        Serial.print(canDisplay);

        Serial.print(" RPM   ENC=");
        Serial.print(encDisplay);

        Serial.print(" RPM   ERR=");
        Serial.print(error);

        Serial.print("   Ratio=");

        if (encDisplay != 0)
          Serial.print((float)canDisplay / encDisplay, 3);
        else
          Serial.print(0);

        Serial.print("   Current=");
        Serial.print(rawAC * 0.1f);

        Serial.print("A");

        Serial.print("   Duty=");
        Serial.print(rawDuty * 0.1f);

        Serial.print("%");

        Serial.print("   CPR=");
        Serial.print(CPR);

        Serial.print("   PP=");
        Serial.print(POLE_PAIRS);

        Serial.print("   DEG=");
        Serial.print(encoderDegree, 2);

        Serial.println();
      }
    }
  }
}
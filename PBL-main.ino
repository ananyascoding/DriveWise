/*
DriveWise – Real-Time Eco Driving Assistant
Copyright (c) 2026 Ananya Sharma, Sammed Sagare, and Ayaan Shaikh.

Unauthorized copying, modification, or distribution of this code is prohibited.
*/

// DriveWise — CSV real-time simulator (Mode B) with improved tip logic (drop-in, full)
// File: /data-obd.csv
// CSV columns (zero-based):
// 0: Device Time
// 1: Accelerator PedalPosition D(%)
// 2: Air Fuel Ratio(Commanded)(:1)
// 3: Engine RPM(rpm)
// 4: Fuel flow rate/hour(l/hr)
// 5: Kilometers Per Litre(Instant)(kpl)
// 6: Miles Per Gallon(Instant)(mpg)
// 7: Speed (OBD)(mph)

#include <Wire.h>
#include <LittleFS.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>

#define SCREEN_WIDTH 128
#define SCREEN_HEIGHT 64

// Displays on separate I2C buses
Adafruit_SSD1306 display1(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, -1);  // stats (Wire => SDA=21,SCL=22)
Adafruit_SSD1306 display2(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire1, -1); // tips  (Wire1 => SDA=32,SCL=33)

// CSV file
const char *FILENAME = "/data-obd.csv";

// timing (Mode B)
const uint16_t SAMPLE_DELAY_MS = 1000; // 1 s per sample
unsigned long lastSampleMillis = 0;
unsigned long lastTipChangeMs = 0;
// CHANGED: faster to make tips actually update during simulation
const unsigned long TIP_CHANGE_MIN_MS = 1000; // was 2500
const unsigned long TIP_DEBOUNCE_MS = 1000;   // was 3000
const unsigned long STATS_TOGGLE_MS = 5000;   // unchanged

// unit conversion
const float MPH_TO_KMH = 1.60934f;

// Trip / state variables
float trip_distance_km = 0.0f;
float trip_fuel_L = 0.0f;
unsigned long total_time_ms = 0;
unsigned long idle_time_ms = 0;

int harsh_accel_events = 0;
int harsh_brake_events = 0;
float prev_speed_kmh = NAN;
unsigned long prev_sample_time = 0;

// overspeed tracking (ms spent > OVERSPEED_KMH)
unsigned long overspeed_ms = 0;

// weights
const float W_ACCEL = 0.35f;
const float W_BRAKE = 0.35f;
const float W_IDLE = 0.15f;
const float W_OVERSPEED = 0.15f;

// Tip repository
const char *TIP_TEXTS[] = {
    "Drive Smoothly",
    "Avoid Hard Braking",
    "Avoid Long Idling",
    "Reduce Speed",
    "Maintain Lower RPM",
    "Good driving - keep it up"};
enum TipId
{
  TIP_SMOOTH = 0,
  TIP_BRAKE = 1,
  TIP_IDLE = 2,
  TIP_OVERSPEED = 3,
  TIP_RPM = 4,
  TIP_GOOD = 5
};
int currentTipId = TIP_GOOD;
int screenState = 0; // Toggles between 0 and 1 for display1 views

// Recent-window buffers (short-term context)
const int RECENT_N = 8; // ~8 seconds window at 1s sampling
float recentSpeeds[RECENT_N];
float recentAccels[RECENT_N];
float recentFuelFlows[RECENT_N];
int recentIndex = 0;
int recentCount = 0;

// thresholds and tuning
// CHANGED: slightly easier triggers & early-trip handling for simulation responsiveness
const float ACCEL_THRESH = 1.5f;                       // was 2.5 m/s^2
const float BRAKE_THRESH = -2.0f;                      // was -3.0 m/s^2
const float OVERSPEED_KMH = 90.0f;                     // keep threshold, other gates prevent false positives at low speeds
const float MIN_SPEED_FOR_OVERSPEED_TIP = 40.0f;       // unchanged (prevents "reduce speed" at 13 km/h)
const float RECENT_OVERSPEED_FRACTION = 0.10f;         // was 0.20
const float MIN_TRIP_DISTANCE_FOR_EVENT_RATES = 0.05f; // was 0.2 km - earlier penalties for short sims
const unsigned long IDLE_CONSIDER_MS = 3000;           // was 5000 - quicker idle tip in sims

// forward decs
String getField(const String &line, int idx);
float toFloatSafe(const String &s);
void parseAndProcessLine(const String &line);
float computeEcoScoreComponentWise(float &outP_accel, float &outP_brake, float &outP_idle, float &outP_overspeed);
// Updated signature to pass current speed for idling check
void evaluateAndSetTip(float ecoScore, float avgSpeedRecent, float recentOverspeedFrac, float idleRatio, float P_accel, float P_brake, float P_idle, float P_overspeed, float current_speed_kmh);
void showStatsOnOLED1(float speed_kmh, float rpm, float fuelFlow_Lph, float inst_kmpl, float ecoScore);
void showTipOnOLED2(int tipId);
float meanRecent(float *arr);

void setup()
{
  Serial.begin(115200);
  delay(200);

  if (!LittleFS.begin(true))
  {
    Serial.println("LittleFS mount failed");
    while (1)
      ;
  }

  // I2C buses init
  Wire.begin(21, 22);  // OLED1
  Wire1.begin(32, 33); // OLED2

  // init displays
  if (!display1.begin(SSD1306_SWITCHCAPVCC, 0x3C))
  {
    Serial.println("OLED1 init failed");
    while (1)
      ;
  }
  if (!display2.begin(SSD1306_SWITCHCAPVCC, 0x3C))
  {
    Serial.println("OLED2 init failed");
    while (1)
      ;
  }

  display1.clearDisplay();
  display2.clearDisplay();
  display1.setTextColor(SSD1306_WHITE);
  display2.setTextColor(SSD1306_WHITE);

  // init recents
  for (int i = 0; i < RECENT_N; i++)
  {
    recentSpeeds[i] = NAN;
    recentAccels[i] = NAN;
    recentFuelFlows[i] = NAN;
  }
  recentIndex = 0;
  recentCount = 0;

  prev_speed_kmh = NAN;
  prev_sample_time = 0;
  lastSampleMillis = millis();
  lastTipChangeMs = 0;

  Serial.println("DriveWise improved tip logic (full, responsive) starting...");
}

void loop()
{
  File f = LittleFS.open(FILENAME, "r");
  if (!f)
  {
    Serial.println("Failed to open CSV file: " + String(FILENAME));
    display2.clearDisplay();
    display2.setTextSize(1);
    display2.setCursor(0, 20);
    display2.print("CSV open error");
    display2.display();
    delay(2000);
    return;
  }

  // read first line: detect header or data
  String firstLine = f.readStringUntil('\n');
  firstLine.trim();
  String tok0 = getField(firstLine, 0);
  // Check if first field starts with a digit or a minus sign (indicating data)
  bool firstWasHeader = !(tok0.length() > 0 && (isDigit(tok0.charAt(0)) || tok0.charAt(0) == '-'));
  if (!firstWasHeader)
  {
    // process first line as data if no header detected
    parseAndProcessLine(firstLine);
  }

  // iterate remaining lines in Mode B timing
  while (f.available())
  {
    String line = f.readStringUntil('\n');
    line.trim();
    if (line.length() == 0)
      continue;

    unsigned long now = millis();
    if (now - lastSampleMillis < SAMPLE_DELAY_MS)
    {
      delay(SAMPLE_DELAY_MS - (now - lastSampleMillis));
    }
    lastSampleMillis = millis();

    parseAndProcessLine(line);
  }

  f.close();
  delay(500); // short pause then restart file
}

// ---------------- Parsing & processing ----------------
String getField(const String &line, int idx)
{
  int start = 0;
  for (int i = 0; i < idx; ++i)
  {
    int comma = line.indexOf(',', start);
    if (comma == -1)
      return String();
    start = comma + 1;
  }
  int comma2 = line.indexOf(',', start);
  String field = (comma2 == -1) ? line.substring(start) : line.substring(start, comma2);
  field.trim();
  // Handle quoted fields (if any)
  if (field.length() >= 2 && field.startsWith("\"") && field.endsWith("\""))
  {
    field = field.substring(1, field.length() - 1);
  }
  return field;
}

float toFloatSafe(const String &s)
{
  String t = s;
  t.trim();
  if (t.length() == 0 || t.equalsIgnoreCase("NAN"))
    return NAN;
  return t.toFloat();
}

void pushRecent(float spd, float accel, float fuelFlow)
{
  recentSpeeds[recentIndex] = spd;
  recentAccels[recentIndex] = accel;
  recentFuelFlows[recentIndex] = fuelFlow;
  recentIndex = (recentIndex + 1) % RECENT_N;
  if (recentCount < RECENT_N)
    recentCount++;
}

float meanRecent(float *arr)
{
  float sum = 0.0f;
  int cnt = 0;
  for (int i = 0; i < RECENT_N; i++)
  {
    if (!isnan(arr[i]))
    {
      sum += arr[i];
      cnt++;
    }
  }
  return (cnt > 0) ? (sum / cnt) : NAN;
}

void parseAndProcessLine(const String &line)
{
  // parse columns
  String sTime = getField(line, 0);
  float accelPct = toFloatSafe(getField(line, 1)); // %
  float afr = toFloatSafe(getField(line, 2));
  float rpm = toFloatSafe(getField(line, 3));
  float fuelFlowLph = toFloatSafe(getField(line, 4)); // CSV preferred
  float csv_kpl = toFloatSafe(getField(line, 5));
  float csv_mpg = toFloatSafe(getField(line, 6));
  float speed_mph = toFloatSafe(getField(line, 7));
  float speed_kmh = NAN;
  if (!isnan(speed_mph))
    speed_kmh = speed_mph * MPH_TO_KMH;

  unsigned long now_ms = millis();
  unsigned long delta_ms = (prev_sample_time == 0) ? SAMPLE_DELAY_MS : (now_ms - prev_sample_time);
  if (delta_ms == 0)
    delta_ms = SAMPLE_DELAY_MS;
  prev_sample_time = now_ms;
  total_time_ms += delta_ms;
  float delta_s = (float)delta_ms / 1000.0f;
  float delta_h = (float)delta_ms / 3600000.0f;

  // fallback for fuel flow if missing
  if (isnan(fuelFlowLph))
  {
    // If kpl and speed are available, estimate fuel flow
    if (!isnan(csv_kpl) && !isnan(speed_kmh) && csv_kpl > 0.0001f)
    {
      fuelFlowLph = speed_kmh / csv_kpl;
    }
    else
    {
      fuelFlowLph = 0.0f;
    }
  }

  // compute instantaneous km/L
  float inst_kmpl = NAN;
  if (fuelFlowLph > 0.001f && !isnan(speed_kmh))
    inst_kmpl = speed_kmh / fuelFlowLph;

  // integrate trip
  if (!isnan(speed_kmh))
    trip_distance_km += speed_kmh * delta_h;
  trip_fuel_L += fuelFlowLph * delta_h;

  // idle detection
  if (!isnan(speed_kmh) && speed_kmh < 1.0f)
  {
    idle_time_ms += delta_ms;
  }

  // acceleration calculation
  float accel_ms2 = 0.0f;
  if (!isnan(speed_kmh) && !isnan(prev_speed_kmh))
  {
    float speed_mps = speed_kmh / 3.6f;
    float prev_mps = prev_speed_kmh / 3.6f;
    accel_ms2 = (speed_mps - prev_mps) / max(delta_s, 0.001f);
    if (accel_ms2 > ACCEL_THRESH)
      harsh_accel_events++;
    if (accel_ms2 < BRAKE_THRESH)
      harsh_brake_events++;
  }
  if (!isnan(speed_kmh))
    prev_speed_kmh = speed_kmh;

  // overspeed ms update
  if (!isnan(speed_kmh) && speed_kmh > OVERSPEED_KMH)
    overspeed_ms += delta_ms;

  // push recent-window values
  float recentAccelForBuffer = accel_ms2;
  pushRecent(isnan(speed_kmh) ? NAN : speed_kmh, recentAccelForBuffer, fuelFlowLph);

  // compute recent stats
  float avgSpeedRecent = meanRecent(recentSpeeds);
  // compute recent accel spike counts and recent overspeed fraction
  int recentOverspeedCount = 0;
  int recentAccelSpikes = 0;
  int recentBrakeSpikes = 0;
  int recentValidSpeedSamples = 0;
  for (int i = 0; i < RECENT_N; i++)
  {
    float s = recentSpeeds[i];
    float a = recentAccels[i];
    if (!isnan(s))
    {
      recentValidSpeedSamples++;
      if (s > OVERSPEED_KMH)
        recentOverspeedCount++;
    }
    if (!isnan(a))
    {
      if (a > ACCEL_THRESH)
        recentAccelSpikes++;
      if (a < BRAKE_THRESH)
        recentBrakeSpikes++;
    }
  }
  float recentOverspeedFrac = (recentValidSpeedSamples > 0) ? ((float)recentOverspeedCount / recentValidSpeedSamples) : 0.0f;

  // compute ecoScore and component penalties
  float P_accel, P_brake, P_idle, P_overspeed;
  float ecoScore = computeEcoScoreComponentWise(P_accel, P_brake, P_idle, P_overspeed);

  // compute idleRatio (overall)
  float idleRatio = (total_time_ms > 0) ? ((float)idle_time_ms / (float)total_time_ms) : 0.0f;

  // evaluate and set tip (context-aware, debounced)
  // Passed speed_kmh to the tip evaluation function
  evaluateAndSetTip(ecoScore, avgSpeedRecent, recentOverspeedFrac, idleRatio, P_accel, P_brake, P_idle, P_overspeed, speed_kmh);

  // display results
  showStatsOnOLED1(speed_kmh, rpm, fuelFlowLph, inst_kmpl, ecoScore);
  showTipOnOLED2(currentTipId);

  // --- Screen state toggle logic ---
  static unsigned long lastSwitch = 0;
  if (now_ms - lastSwitch > STATS_TOGGLE_MS)
  {
    screenState = 1 - screenState; // toggle between 0 and 1
    lastSwitch = now_ms;
  }
  // --- END Screen state toggle logic ---

  // debug
  Serial.printf("spd=%.1f km/h avgRecent=%.1f accel=%.2f eco=%.0f Pacc=%.1f Pbrk=%.1f Pidle=%.1f Pover=%.1f recentOverFrac=%.2f idleRatio=%.2f tip=%d\n",
                (isnan(speed_kmh) ? 0.0f : speed_kmh),
                (isnan(avgSpeedRecent) ? 0.0f : avgSpeedRecent),
                accel_ms2,
                ecoScore, P_accel, P_brake, P_idle, P_overspeed, recentOverspeedFrac, idleRatio, currentTipId);
}

// ---------------- Scoring and tip decision ----------------
float computeEcoScoreComponentWise(float &outP_accel, float &outP_brake, float &outP_idle, float &outP_overspeed)
{
  // Events per km scaling (guard small trip distance)
  float events_per_km_accel = (trip_distance_km > MIN_TRIP_DISTANCE_FOR_EVENT_RATES) ? ((float)harsh_accel_events / trip_distance_km) : ((float)harsh_accel_events);
  float events_per_km_brake = (trip_distance_km > MIN_TRIP_DISTANCE_FOR_EVENT_RATES) ? ((float)harsh_brake_events / trip_distance_km) : ((float)harsh_brake_events);

  outP_accel = min(events_per_km_accel * 10.0f, 100.0f); // scale factor: 1 event/km -> 100
  outP_brake = min(events_per_km_brake * 10.0f, 100.0f);

  outP_idle = (total_time_ms > 0) ? ((float)idle_time_ms / (float)total_time_ms) * 100.0f : 0.0f;
  outP_overspeed = (total_time_ms > 0) ? ((float)overspeed_ms / (float)total_time_ms) * 100.0f : 0.0f;

  float weighted = (W_ACCEL * outP_accel) + (W_BRAKE * outP_brake) + (W_IDLE * outP_idle) + (W_OVERSPEED * outP_overspeed);
  float score = 100.0f - weighted;
  if (score < 0.0f)
    score = 0.0f;
  if (score > 100.0f)
    score = 100.0f;
  return score;
}

void evaluateAndSetTip(float ecoScore, float avgSpeedRecent, float recentOverspeedFrac, float idleRatio,
                       float P_accel, float P_brake, float P_idle, float P_overspeed, float current_speed_kmh)
{
  // Build sorted list of contributors (value,id)
  struct C
  {
    float v;
    int id;
  };
  C list[4] = {{P_accel, TIP_SMOOTH}, {P_brake, TIP_BRAKE}, {P_idle, TIP_IDLE}, {P_overspeed, TIP_OVERSPEED}};
  // simple bubble sort descending by v
  for (int i = 0; i < 4; i++)
    for (int j = i + 1; j < 4; j++)
      if (list[j].v > list[i].v)
      {
        C t = list[i];
        list[i] = list[j];
        list[j] = t;
      }

  // Determine allowed top contributor by context and debounce
  int chosen = -1;
  unsigned long nowMs = millis();
  static unsigned long condStartMs[4] = {0, 0, 0, 0}; // track when a condition first became true

  // Define if the vehicle is currently stopped
  bool isCurrentlyStopped = isnan(current_speed_kmh) || current_speed_kmh < 1.0f;

  // evaluate each contributor in priority order (sorted by penalty value)
  for (int i = 0; i < 4; ++i)
  {
    int cid = list[i].id;
    float val = list[i].v;

    bool cond = false;
    int recentSpikeCount = 0; // Local counter for recent spikes

    switch (cid)
    {
    case TIP_SMOOTH:
      // Check for recent harsh acceleration spikes (immediate feedback)
      for (int j = 0; j < RECENT_N; j++)
      {
        if (!isnan(recentAccels[j]) && recentAccels[j] > ACCEL_THRESH)
        {
          recentSpikeCount++;
        }
      }
      // Trigger if there is a recent spike (immediate) OR a significant cumulative penalty (long term)
      cond = (recentSpikeCount >= 1) || (val > 5.0f);
      break;
    case TIP_BRAKE:
      // Check for recent harsh braking spikes (immediate feedback)
      for (int j = 0; j < RECENT_N; j++)
      {
        if (!isnan(recentAccels[j]) && recentAccels[j] < BRAKE_THRESH)
        {
          recentSpikeCount++;
        }
      }
      // Trigger if there is a recent spike (immediate) OR a significant cumulative penalty (long term)
      cond = (recentSpikeCount >= 1) || (val > 5.0f);
      break;
    case TIP_IDLE:
      // CHANGED: Tip shows only when stopped long enough AND overall idle is meaningful
      cond = (idleRatio > 0.03f && idle_time_ms > IDLE_CONSIDER_MS && isCurrentlyStopped);
      break;
    case TIP_OVERSPEED:
      // CHANGED: fraction requirement relaxed to 10%, min speed gate kept to avoid false tips at low speed
      cond = (!isnan(avgSpeedRecent) && avgSpeedRecent >= MIN_SPEED_FOR_OVERSPEED_TIP && recentOverspeedFrac >= RECENT_OVERSPEED_FRACTION);
      break;
    }

    // debounce logic: condition must be continuously true for TIP_DEBOUNCE_MS
    if (cond)
    {
      if (condStartMs[cid] == 0)
        condStartMs[cid] = nowMs; // start timer
      if (nowMs - condStartMs[cid] >= TIP_DEBOUNCE_MS)
      {
        chosen = cid;
        // Reset timers for other conditions to ensure this new tip has priority
        for (int j = 0; j < 4; j++)
          if (j != cid)
            condStartMs[j] = 0;
        break; // top allowed contributor chosen
      }
    }
    else
    {
      condStartMs[cid] = 0; // reset start time
    }
  }

  // If none chosen, pick positive tip or RPM tip if eco is moderate
  int newTip = TIP_GOOD;
  if (chosen >= 0)
    newTip = chosen;
  else
  {
    if (ecoScore < 70.0f)
      newTip = TIP_RPM; // suggest RPM improvements if score moderately low
    else
      newTip = TIP_GOOD;
  }

  // Rate-limit tip changes
  if (newTip != currentTipId)
  {
    if (millis() - lastTipChangeMs >= TIP_CHANGE_MIN_MS)
    {
      currentTipId = newTip;
      lastTipChangeMs = millis();
    }
  }
}

void showStatsOnOLED1(float speed_kmh, float rpm, float fuelFlow_Lph, float inst_kmpl, float ecoScore)
{
  display1.clearDisplay();
  display1.setTextColor(SSD1306_WHITE);
  display1.setTextSize(1);

  const int LEFT_X = 0;
  const int ROW_H = 14; // spacing between rows

  if (screenState == 0)
  {
    // -------- Screen 1 --------
    display1.setCursor(LEFT_X, 0);
    display1.printf("Speed: %.1f km/h", isnan(speed_kmh) ? 0.0 : speed_kmh);

    display1.setCursor(LEFT_X, ROW_H);
    display1.printf("RPM:   %.0f", isnan(rpm) ? 0.0 : rpm);

    display1.setCursor(LEFT_X, ROW_H * 2);
    display1.printf("Inst:  %.2f km/L", isnan(inst_kmpl) ? 0.0 : inst_kmpl);

    display1.setCursor(LEFT_X, ROW_H * 3);
    display1.printf("Flow:  %.2f L/h", isnan(fuelFlow_Lph) ? 0.0 : fuelFlow_Lph);

    display1.drawLine(0, ROW_H * 4, 127, ROW_H * 4, SSD1306_WHITE);
    display1.setCursor(30, ROW_H * 4 + 2);
    display1.print("DriveWise 1/2");
  }

  else
  {
    // -------- Screen 2 --------
    display1.setCursor(LEFT_X, 0);
    display1.printf("Trip:  %.2f km", trip_distance_km);

    display1.setCursor(LEFT_X, ROW_H);
    display1.printf("Fuel:  %.2f L", trip_fuel_L);

    display1.setCursor(LEFT_X, ROW_H * 2);
    display1.printf("Eco:   %.0f /100", ecoScore);

    display1.setCursor(LEFT_X, ROW_H * 3);
    display1.printf("A/B:   %d / %d", harsh_accel_events, harsh_brake_events);

    display1.drawLine(0, ROW_H * 4, 127, ROW_H * 4, SSD1306_WHITE);
    display1.setCursor(30, ROW_H * 4 + 2);
    display1.print("DriveWise 2/2");
  }

  display1.display();
}

void showTipOnOLED2(int tipId)
{
  display2.clearDisplay();
  display2.setTextColor(SSD1306_WHITE);

  // Choose size dynamically based on text length
  int len = strlen(TIP_TEXTS[tipId]);
  int textSize = (len <= 10) ? 2 : 1; // big text for short tips

  display2.setTextSize(textSize);

  // Center text horizontally
  int16_t x = 0, y = 0;
  if (textSize == 2)
  {
    y = 22; // vertically centered for large text
  }
  else
  {
    y = 26; // smaller text baseline
  }

  // Center horizontally (6 pixels per char for size 1, 12 for size 2)
  int charWidth = 6 * textSize;
  int16_t x_center = (SCREEN_WIDTH - (len * charWidth)) / 2;
  if (x_center < 0)
    x_center = 0;

  display2.setCursor(x_center, y);
  display2.print(TIP_TEXTS[tipId]);
  display2.display();
}
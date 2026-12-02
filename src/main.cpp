/**
 * ════════════════════════════════════════════════════════════
 *  AchternSensorik  v2.01 –  SensESP Edition
 *  Marine Wellendrehzahl & Richtungserkennung für ESP32
 * ════════════════════════════════════════════════════════════
 *
 *  Framework: SensESP (https://github.com/SignalK/SensESP)
 *    → WiFi Access-Point + Captive-Portal (Konfig-UI Port 80)
 *    → Signal K Server Integration (über Web-UI konfigurierbar)
 *    → OTA Update über SensESP Web-UI oder mDNS
 *    → AsyncWebServer (ESPAsyncWebServer) Port 80
 *    → ReactESP Event-Loop (kein manuelles millis() nötig)
 *
 *  Zusätzlich parallel:
 *    → NMEA2000 CAN (PGN 127488 / 127245 / 127489)
 *    → SSD1306 OLED  3 Seiten, auto-Wechsel 5 s
 *    → Serial 115200 Bd, alle 1 s
 *
 *  Signal K Pfade (SI-Einheiten!):
 *    propulsion.1.revolutions          [Hz]  = RPM / 60   ← Welle, Instanz 1
 *    propulsion.1.state                [str] "ahead|astern|stopped"
 *    propulsion.0.oilPressure          [Pa]
 *    propulsion.0.oilTemperature       [K]
 *    propulsion.0.coolantTemperature   [K]
 *    propulsion.0.exhaustTemperature   [K]   ← DS18B20 T3
 *    steering.rudderAngle              [rad]
 *    environment.inside.engineRoom.airSensorTemp    [K]   ← BME680 (Sensor-SensorTemperatur)
 *    environment.inside.engineRoom.relativeHumidity  [0-1] ← BME680
 *    environment.inside.engineRoom.gasResistance     [Ω]   ← BME680 (Luftgüte/Gas)
 *    environment.inside.wellenlager.temperature [K]  ← DS18B20 T2 (Wellenlager)
 *    (Außenluft/Barometer liefert jetzt der Mast-Kompass, nicht mehr achtern)
 *
 *  WiFi AP (SensESP Konfig-Portal):
 *    SSID: AchternSensorik   Pass: siehe secrets.h
 *    IP:   192.168.4.1
 *    Konfigurationsseite:  http://192.168.4.1
 *    Echtzeit-Dashboard:   http://192.168.4.1/dash
 *    JSON-API:             http://192.168.4.1/api/data
 *
 *  OTA:
 *    Hostname:   AchternSensorik
 *    Passwort:   siehe secrets.h
 *    Upload:     pio run -t upload --upload-port AchternSensorik.local
 *
 *  Messprinzip Drehrichtung (Abstände 44 / 77 / 220 mm → Verhältnis 1.00 : 1.75 : 5.00):
 *    Umfang = 341 mm
 *    M1 = 0°,  M2 ≈ 46.5°,  M3 ≈ 127.7°
 *    CW  (Vorwärts) : kurz → mittel → lang  (1.00 : 1.75 : 5.00)
 *    CCW (Rückwärts): lang → mittel → kurz  (5.00 : 1.75 : 1.00)
 *    Toleranz 25% für Erkennung
 *
 * ════════════════════════════════════════════════════════════
 */

// ── CAN-Pins VOR NMEA2000_CAN.h definieren ──────────────────────────────
#define ESP32_CAN_TX_PIN GPIO_NUM_5
#define ESP32_CAN_RX_PIN GPIO_NUM_4

// ════════════════════════════════════════════════════════════
//  SENSESP – Framework Includes
// ════════════════════════════════════════════════════════════
#include "sensesp_app_builder.h"
#include "heap_watchdog.h"
#include "ws_reboot_watchdog.h"
#include "reboot_reason.h"
#include "sk_client_id.h"
#include "sensesp/sensors/sensor.h"
#include "sensesp/signalk/signalk_output.h"
#include "sensesp/transforms/lambda_transform.h"
#include "sensesp/system/lambda_consumer.h"
#include "sensesp/net/http_server.h"
#include "sensesp/net/ota.h"
#include "sensesp/system/saveable.h"
#include "sensesp/ui/config_item.h"
#include "sensesp/ui/status_page_item.h"
#include "sensesp/ui/ui_button.h"
#include "sensesp/transforms/linear.h"
#include "sensesp_onewire/onewire_temperature.h"

using namespace sensesp;
using namespace sensesp::onewire;

// ════════════════════════════════════════════════════════════
//  HARDWARE Includes
// ════════════════════════════════════════════════════════════
#include "secrets.h"
#include <Arduino.h>
#include <Wire.h>
#include <WiFi.h>
#include <SPIFFS.h>
#include <NMEA2000_esp32.h>
#include <N2kMessages.h>
#include <Adafruit_SSD1306.h>
#include <Adafruit_BME680.h>

// ════════════════════════════════════════════════════════════
//  KONFIGURATION
// ════════════════════════════════════════════════════════════

#define AP_SSID          "AchternSensorik"
#define DEVICE_HOSTNAME  "AchternSensorik"
// OTA_PASSWORD wird aus secrets.h geladen (gitignored, nicht im Repo).

// ── GPIO ─────────────────────────────────────────────────
#define ENGINE_RPM_PIN   27
#define ADC_RUDDER_PIN   34
#define ADC_OILPRESS_PIN 35
#define ONE_WIRE_BUS     13
#define BME_SDA          21
#define BME_SCL          22

// ── ADC Kalibrierung (100 kΩ / 27 kΩ Teiler) ────────────
// Teiler-Faktor (R1+R2)/R2 = 127/27 = 4.70, empirisch abgeglichen:
//   Ruder:    18.5 V Eingang / ~3.90 V ADC-Max = 4.74
//   Öldruck:  18.1 V Eingang / ~3.90 V ADC-Max = 4.64
#define ADC_CAL_RUDDER    4.74f
#define ADC_CAL_OILPRESS  4.64f
#define ADC_SAMPLES       16

// ── Ruder-Geber: Spannung → Winkel ──────────────────────
#define RUDDER_V_MIN    0.5f
#define RUDDER_V_MAX    9.5f
#define RUDDER_DEG_MIN -35.0f
#define RUDDER_DEG_MAX  35.0f

// ── Öldruckgeber VDO: 0.5–4.5 V = 0–10 bar ────────────
#define OIL_V_MIN       0.5f
#define OIL_V_MAX       4.5f
#define OIL_PA_MIN      0.0f
#define OIL_PA_MAX   1000000.0f

// ── Sensor-Intervalle [ms] ───────────────────────────────
// Sende-/Rechentakt der Drehzahl, daran haengt auch der N2K-Versand. Vom
// 08.10. bis 02.12.2026 stand er auf 250 ms, damit das Bordbedienfeld die
// Welle fluessiger zeigt. Zurueck auf 500 ms: das reicht fuer die Anzeige, und
// Achtern schickte damit doppelt so viele Signal-K-Deltas und N2K-PGNs wie
// noetig.
#define INTERVAL_RPM_MS     500
#define INTERVAL_TEMP_MS   2000
#define INTERVAL_BME_MS    3000
#define INTERVAL_ADC_MS     200
#define INTERVAL_SERIAL_MS 1000
#define INTERVAL_OLED_MS    500
#define INTERVAL_N2K_MS      10
// So lange ohne Impuls gilt die Welle als stehend. Die 3 Magnete sitzen
// UNGLEICH (44/77/220 mm), die laengste Luecke ist 5/7.75 = 65 % einer
// Umdrehung. 1200 ms heisst deshalb: alles unter rund 32 1/min zaehlt als
// Stillstand (nicht 15, wie hier frueher stand — das galt nur fuer gleich
// verteilte Magnete). Vorher 3000 ms, da stand die Anzeige nach dem
// Auskuppeln drei Sekunden lang auf der alten Drehzahl.
#define RPM_TIMEOUT_MS     1200

// ── OLED ─────────────────────────────────────────────────
#define SCREEN_WIDTH    128
#define SCREEN_HEIGHT    64
#define OLED_RESET       -1
#define OLED_ADDRESS   0x3C
#define DISPLAY_PAGES     3
#define PAGE_INTERVAL_MS 7000

// ── Drehrichtungs-Toleranz ───────────────────────────────
#define DIR_TOLERANCE   0.25f

// ── Spitzenfilter: ab welchem Faktor ein Sprung erst bestaetigt werden muss ──
#define RPM_JUMP_FACTOR 1.5f

// ── NMEA2000 ─────────────────────────────────────────────
// Engine instance 1 (Signal K: propulsion.starboard). Instance 0 belongs to the
// Perkins engine monitor, which measures the engine itself — this board only
// sees the propeller shaft, and the gearbox ratio makes its RPM a different
// number. Sharing an instance made the two overwrite each other's PGN 127488.
#define N2K_ENGINE_INST 1
#define N2K_RUDDER_INST 0

// ── Wellenlager-Temperatur über CAN (PGN 130316) ─────────
// Der Achtern-Sensor misst die Welle. Ein DS18B20 sitzt am Wellenlager; er haengt
// am Config-Slot /Temp/Maschinenraum → sd.temp[SHAFT_TEMP_IDX], per Web-UI auf den
// SK-Pfad environment.inside.wellenlager.temperature gelegt und "Wellenlager"
// benannt (nach Fahrt der heisseste Fuehler). Zusaetzlich zum WiFi-SK-Pfad wird er
// als NMEA2000 Temperatur-PGN 130316 mit Quelle ShaftSeal gesendet, damit die
// Wellentemperatur auch bei WLAN-Aussetzern auf dem Bus verfuegbar bleibt — analog
// zur Wellendrehzahl (siehe Memory esp32-wifi-hang-after-ap-outage).
#define SHAFT_TEMP_IDX       2   // sd.temp[]-Index des Wellenlager-Fuehlers
#define N2K_SHAFT_TEMP_INST  1   // Temperatur-Instanz fuer PGN 130316

// ════════════════════════════════════════════════════════════
//  GLOBALE VARIABLEN
// ════════════════════════════════════════════════════════════

// ── Hall-Sensor ISR Ring-Buffer (4 Zeitstempel) ──────────
#define PULSE_BUF 4
volatile uint32_t pulseBuf[PULSE_BUF] = {0};
volatile uint8_t  pulseBufHead        = 0;
volatile uint32_t pulseCount          = 0;
volatile uint32_t lastPulseMs         = 0;
volatile uint32_t pulseGlitches       = 0;  // vom Glitch-Filter verworfene Flanken
uint32_t          rpmRejected         = 0;  // wg. Geometrie verworfene RPM-Messfenster
uint32_t          rpmSpikes           = 0;  // unbestaetigte Ausreisser (Spitzenfilter)
static float      rpmPending          = 0.0f;  // wartet auf Bestaetigung

// Glitch-Filter: Die Welle hat 3 ungleich verteilte Magnete (44/77/220 mm),
// der kleinste echte Pulsabstand ist ~1/7.75 (≈12.9 %) einer Umdrehung.
// Rauschen/Prellen am Hall-Ausgang nahe der Schaltschwelle kann Zusatzflanken
// erzeugen; die verkuerzen das 4-Zeitstempel-Fenster und lassen die berechnete
// RPM auf ~das Doppelte springen. Deshalb Flanken verwerfen, die naeher als 5 %
// der letzten Umdrehungsdauer (revSpan/20) an der vorigen liegen — deutlich
// unter den 12.9 % echtem Minimum, mit Reserve auch bei starker Beschleunigung
// (selbst bei Verdopplung der Drehzahl pro Umdrehung bleibt ~6.5 % > 5 %).
// Zusaetzlich ein absoluter Boden von 300 µs (greift erst jenseits ~25000 RPM,
// stoert also echte Pulse nie) als Schutz gegen Muell-Zeitstempel beim Start.
void IRAM_ATTR hallISR() {
  uint32_t now  = micros();
  uint8_t  head = pulseBufHead;
  uint32_t prev = pulseBuf[(head + PULSE_BUF - 1) % PULSE_BUF];  // letzter Zeitstempel
  // Neuanlauf nach Stillstand: die gespeicherten Zeitstempel stammen von VOR
  // dem Stillstand, revSpan unten waere Minuten lang und minGap entsprechend —
  // jeder echte Puls galt als Glitch, lastPulseMs blieb stehen und die Welle
  // meldete nach dem Ablegen minutenlang 0 (nach 30 min am Steg gut 5 min).
  // Deshalb: wer laenger als der Stillstands-Timeout auf sich warten liess,
  // beginnt eine neue Messung mit leerem Puffer. millis statt micros: micros
  // laeuft alle 71 min ueber und koennte einen langen Stillstand kurz aussehen
  // lassen.
  if (pulseCount > 0 && millis() - lastPulseMs > RPM_TIMEOUT_MS) {
    pulseCount = 0;
  }
  if (pulseCount >= PULSE_BUF) {
    uint32_t revSpan  = prev - pulseBuf[head];  // Spanne der letzten 3 Abstaende ≈ 1 Umdrehung
    uint32_t minGap   = revSpan / 20;           // 5 % einer Umdrehung
    if (minGap < 300) minGap = 300;             // absoluter Boden (µs)
    if ((uint32_t)(now - prev) < minGap) {      // unplausibel kurz → Glitch
      pulseGlitches++;
      return;
    }
  }
  pulseBuf[pulseBufHead] = now;
  pulseBufHead = (pulseBufHead + 1) % PULSE_BUF;
  pulseCount++;
  lastPulseMs = millis();
}

// ── Geteilter Messwert-State ─────────────────────────────
struct SensorData {
  float   rpm        = 0.0f;
  int8_t  direction  = 0;       // +1 CW / -1 CCW / 0 Stillstand
  bool    shaftValid = false;
  float   temp[4]    = {NAN, NAN, NAN, NAN};
  int     tempCount  = 0;
  float   airTempRaw = NAN;    // BME680-Rohtemperatur (vor Offset-Kalibrierung)
  float   airTemp    = NAN;    // kalibriert (Rohwert + Offset), für Dash/OLED/SK
  float   humidity   = NAN;
  float   pressure   = NAN;    // hPa
  float   gasRes     = NAN;    // kΩ
  bool    bmeOk      = false;
  float   rudderVolt  = 0.0f;
  float   rudderAngle = 0.0f;  // Grad
  float   oilVolt     = 0.0f;
  float   oilPressure = 0.0f;  // Pa
} sd;

// ── Objekte ──────────────────────────────────────────────
Adafruit_SSD1306  display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, OLED_RESET);
Adafruit_BME680   bme;
// DS18B20 temperatures are handled by SensESP OneWireTemperature (see setup()).
DallasTemperatureSensors* dts = nullptr;

// ── OLED-State ───────────────────────────────────────────
uint8_t  displayPage    = 0;
uint32_t lastPageSwitch = 0;

// ── CAN-Bus Status & Zähler ──────────────────────────────
bool     canBusOk   = false;
uint32_t canTxPkts  = 0;
uint32_t canErrPkts = 0;
uint32_t canRxPkts  = 0;
uint32_t canRecoveries = 0;
uint32_t canLastRecoveryMs = 0;
uint32_t canTxErr = 0;   // SJA1000 TX error counter, cached from the event loop
uint32_t canRxErr = 0;   // SJA1000 RX error counter, cached from the event loop
uint8_t  canN2kAddr = 255; // live N2K source address after address claiming

// ── NMEA2000 ─────────────────────────────────────────────
tNMEA2000* nmea2000;
uint8_t    n2k_addr = 0;  // Abgeleitete N2K-Adresse

// ── SensESP Device-Status Items (in setup() instanziiert) ────
static StatusPageItem<String>*   g_st_can_state = nullptr;
static StatusPageItem<uint32_t>* g_st_can_tx    = nullptr;
static StatusPageItem<uint32_t>* g_st_can_err   = nullptr;
static StatusPageItem<uint32_t>* g_st_can_rx    = nullptr;
static StatusPageItem<uint32_t>* g_st_can_rxerr = nullptr;
static StatusPageItem<uint32_t>* g_st_can_recov = nullptr;
static StatusPageItem<uint8_t>*  g_st_n2k_addr  = nullptr;

// ── NMEA2000 PGN-Liste ───────────────────────────────────
const unsigned long TransmitMessages[] PROGMEM = {
  127488L, 127245L, 127489L, 130316L, 0
};

// SensESP 3.x: sensesp_app wird von get_app() gesetzt (kein eigenes ReactESP nötig)

// ════════════════════════════════════════════════════════════
//  DREHRICHTUNGS-KONFIG (Vorwaerts/Rueckwaerts vertauschen)
//  Vor dem Algorithmus definiert, da calcRPMandDirection() es nutzt.
// ════════════════════════════════════════════════════════════

class DirConfig : public FileSystemSaveable {
 public:
  bool invert = false;   // true = CW/CCW (Vorwaerts/Rueckwaerts) vertauschen

  DirConfig() : FileSystemSaveable("/dir/config") { load(); }

  bool to_json(JsonObject& root) override {
    root["invert"] = invert;
    return true;
  }

  bool from_json(const JsonObject& cfg) override {
    if (cfg["invert"].is<bool>())
      invert = cfg["invert"].as<bool>();
    return true;
  }
};

inline const String ConfigSchema(const DirConfig&) {
  return R"###({"type":"object","properties":{
    "invert":{"title":"Richtung umdrehen","type":"boolean",
      "description":"Vertauscht Vorwaerts/Rueckwaerts (CW/CCW) der Wellendrehrichtung, falls der Hallsensor andersherum eingebaut ist."}
  }})###";
}

static std::shared_ptr<DirConfig> g_dir_cfg;

// ════════════════════════════════════════════════════════════
//  DREHRICHTUNGS- & RPM-ALGORITHMUS
// ════════════════════════════════════════════════════════════

static inline bool approx(float r, float target, float tol = DIR_TOLERANCE) {
  return fabsf(r - target) <= target * tol;
}

void calcRPMandDirection() {
  if (millis() - lastPulseMs > RPM_TIMEOUT_MS || pulseCount < 4) {
    sd.rpm       = 0.0f;
    sd.direction = 0;
    sd.shaftValid = false;
    rpmPending   = 0.0f;
    return;
  }

  noInterrupts();
  uint8_t  head = pulseBufHead;
  uint32_t t[PULSE_BUF];
  for (int i = 0; i < PULSE_BUF; i++)
    t[i] = pulseBuf[(head - PULSE_BUF + i + PULSE_BUF) % PULSE_BUF];
  interrupts();

  float dt0 = (float)(t[1] - t[0]);
  float dt1 = (float)(t[2] - t[1]);
  float dt2 = (float)(t[3] - t[2]);
  if (dt0 <= 0 || dt1 <= 0 || dt2 <= 0) return;

  // Normierung auf kleinsten Abstand → Verhältnisse
  float dtMin = min({dt0, dt1, dt2});
  float r0 = dt0 / dtMin, r1 = dt1 / dtMin, r2 = dt2 / dtMin;

  // Abstände 44 / 77 / 220 mm → normiert 1.00 / 1.75 / 5.00
  // CW: [1.00, 1.75, 5.00] und zyklische Rotationen
  bool isCW  = (approx(r0,1.00f) && approx(r1,1.75f) && approx(r2,5.00f)) ||
               (approx(r0,1.75f) && approx(r1,5.00f) && approx(r2,1.00f)) ||
               (approx(r0,5.00f) && approx(r1,1.00f) && approx(r2,1.75f));

  // CCW: [5.00, 1.75, 1.00] und zyklische Rotationen
  bool isCCW = (approx(r0,5.00f) && approx(r1,1.75f) && approx(r2,1.00f)) ||
               (approx(r0,1.75f) && approx(r1,1.00f) && approx(r2,5.00f)) ||
               (approx(r0,1.00f) && approx(r1,5.00f) && approx(r2,1.75f));

  // ── Plausibilitaetspruefung (Geometrie) ────────────────────────────────
  // Die 3 Abstaende MUESSEN eine zyklische Permutation des Magnetmusters
  // 1.00/1.75/5.00 sein — nur dann ueberspannt das Fenster exakt eine
  // Umdrehung und 60e6/(dt0+dt1+dt2) ist die echte Drehzahl.
  // Rutscht ein Stoerpuls durch den ISR-Glitch-Filter (weil er nicht eng
  // genug am echten Puls liegt), deckt das Fenster nur einen Bruchteil einer
  // Umdrehung ab und die RPM liest deutlich zu hoch — in den Influx-Daten als
  // gequantelte Ausreisser auf ~2.4x/2.7x/3.2x der echten Drehzahl sichtbar
  // (890 -> 2125/2425/2810). Solche Fenster passen nie auf 1.00/1.75/5.00,
  // also Messung verwerfen statt einen falschen Wert auszugeben.
  if (!isCW && !isCCW) {
    rpmRejected++;
    sd.shaftValid = false;
    return;  // sd.rpm und sd.direction behalten den letzten gueltigen Wert
  }

  float cand = 60000000.0f / (dt0 + dt1 + dt2);

  // ── Spitzenfilter (Bestaetigung) ───────────────────────────────────────
  // Restliche Stoerfenster (in den Influx-Daten die Familie ~2827 = 3.18x der
  // echten 889 RPM) erfuellen das 1.00/1.75/5.00-Muster zufaellig in
  // verkleinertem Massstab und passieren die Geometriepruefung. Sie treten
  // aber immer als EINZELNE Spitze auf (890 -> 2827 -> 888), waehrend die
  // Welle wegen ihrer Traegheit gar nicht so springen kann.
  // Deshalb: einen grossen Sprung — und ebenso den allerersten Wert nach
  // Boot/Stillstand, damit ein Ausreisser direkt nach dem Reset nicht
  // durchrutscht — erst uebernehmen, wenn die naechste Messung ihn bestaetigt.
  // Echte schnelle Aenderungen kommen so mit einer Messung (0.5 s) Verzug durch.
  bool haveRef  = (sd.rpm > 20.0f);
  bool bigJump  = haveRef && (cand > sd.rpm * RPM_JUMP_FACTOR ||
                              cand * RPM_JUMP_FACTOR < sd.rpm);
  if (bigJump || !haveRef) {
    bool confirmed = (rpmPending > 0.0f) &&
                     (fabsf(cand - rpmPending) <= rpmPending * 0.25f);
    if (!confirmed) {
      rpmPending = cand;   // merken und auf Bestaetigung warten
      if (haveRef) rpmSpikes++;
      sd.shaftValid = false;
      return;              // sd.rpm/sd.direction bleiben unveraendert
    }
  }
  rpmPending = 0.0f;

  sd.rpm        = cand;
  sd.direction  = isCW ? +1 : -1;
  sd.shaftValid = true;

  // Optional: Vorwaerts/Rueckwaerts vertauschen (Web-UI Flag "Richtung umdrehen").
  if (g_dir_cfg && g_dir_cfg->invert) sd.direction = -sd.direction;
}

// ════════════════════════════════════════════════════════════
//  ADC KONFIGURATION (über SensESP Web-UI einstellbar)
// ════════════════════════════════════════════════════════════

class ADCConfig : public FileSystemSaveable {
 public:
  float div_rudder   = ADC_CAL_RUDDER;
  float div_oilpress = ADC_CAL_OILPRESS;
  // Nullpunkt des Ruderwinkels in Grad. Wird vom gemessenen Winkel abgezogen,
  // korrigiert also den Versatz, nicht die Verstaerkung (das macht div_rudder).
  // Setzbar ueber die Schaltflaeche "Ruder-Nullpunkt setzen" auf der
  // Control-Seite oder von Hand hier in der Konfiguration.
  float off_rudder   = 0.0f;

  ADCConfig() : FileSystemSaveable("/adc/config") { load(); }

  bool to_json(JsonObject& root) override {
    root["div_rudder"]   = div_rudder;
    root["div_oilpress"] = div_oilpress;
    root["off_rudder"]   = off_rudder;
    return true;
  }

  bool from_json(const JsonObject& cfg) override {
    if (cfg["div_rudder"].is<float>())
      div_rudder   = cfg["div_rudder"].as<float>();
    if (cfg["div_oilpress"].is<float>())
      div_oilpress = cfg["div_oilpress"].as<float>();
    if (cfg["off_rudder"].is<float>())
      off_rudder   = cfg["off_rudder"].as<float>();
    return true;
  }
};

inline const String ConfigSchema(const ADCConfig&) {
  return R"###({"type":"object","properties":{
    "div_rudder":{"title":"Ruder Teiler-Faktor","type":"number",
      "description":"(R1+R2)/R2 des Spannungsteilers, empirisch kalibriert (Standard: 4.74)"},
    "div_oilpress":{"title":"Öldruck Teiler-Faktor","type":"number",
      "description":"(R1+R2)/R2 des Spannungsteilers, empirisch kalibriert (Standard: 4.64)"},
    "off_rudder":{"title":"Ruder Nullpunkt (Grad)","type":"number",
      "description":"Wird vom gemessenen Ruderwinkel abgezogen. Bequemer über die Schaltfläche 'Ruder-Nullpunkt setzen' auf der Control-Seite — Ruder dabei mittschiffs!"}
  }})###";
}

static std::shared_ptr<ADCConfig> g_adc_cfg;

// ════════════════════════════════════════════════════════════
//  TEMPERATURSENSOR-KONFIG (Namen + Offset, je 4 Sensoren)
// ════════════════════════════════════════════════════════════

class TempConfig : public FileSystemSaveable {
 public:
  String names[4] = {"Kuehlwasser", "Oel", "Maschinenraum", "Abgas"};

  TempConfig() : FileSystemSaveable("/temp/config") { load(); }

  bool to_json(JsonObject& root) override {
    for (int i = 0; i < 4; i++) root[String("t") + i + "_name"] = names[i];
    return true;
  }

  bool from_json(const JsonObject& cfg) override {
    for (int i = 0; i < 4; i++) {
      String kn = String("t") + i + "_name";
      if (cfg[kn].is<const char*>()) names[i] = cfg[kn].as<const char*>();
    }
    return true;
  }
};

inline const String ConfigSchema(const TempConfig&) {
  return R"###({"type":"object","properties":{
    "t0_name":{"title":"T0 Name","type":"string","description":"Anzeigename Sensor 0 (Standard: Kuehlwasser)"},
    "t1_name":{"title":"T1 Name","type":"string","description":"Anzeigename Sensor 1 (Standard: Oel)"},
    "t2_name":{"title":"T2 Name","type":"string","description":"Anzeigename Sensor 2 (Standard: Maschinenraum)"},
    "t3_name":{"title":"T3 Name","type":"string","description":"Anzeigename Sensor 3 (Standard: Abgas)"}
  }})###";
}

static std::shared_ptr<TempConfig> g_temp_cfg;

// ════════════════════════════════════════════════════════════
//  AP-KONFIG (Auto-Abschaltung)
// ════════════════════════════════════════════════════════════

class APConfig : public FileSystemSaveable {
 public:
  uint32_t shutoff_min = 0;   // 0 = nie

  APConfig() : FileSystemSaveable("/ap/config") { load(); }

  bool to_json(JsonObject& root) override {
    root["shutoff_min"] = shutoff_min;
    return true;
  }

  bool from_json(const JsonObject& cfg) override {
    if (cfg["shutoff_min"].is<uint32_t>())
      shutoff_min = cfg["shutoff_min"].as<uint32_t>();
    return true;
  }
};

inline const String ConfigSchema(const APConfig&) {
  return R"###({"type":"object","properties":{
    "shutoff_min":{"title":"AP Auto-Abschaltung (Minuten)","type":"integer",
      "description":"Access-Point nach N Minuten Laufzeit ausschalten. 0 = nie."}
  }})###";
}

static std::shared_ptr<APConfig> g_ap_cfg;

// ════════════════════════════════════════════════════════════
//  ADC
// ════════════════════════════════════════════════════════════

float readADC_V(uint8_t pin, float divider) {
  uint32_t sum = 0;
  for (int i = 0; i < ADC_SAMPLES; i++) {
    sum += analogReadMilliVolts(pin);
    delayMicroseconds(80);
  }
  return (float)(sum / ADC_SAMPLES) / 1000.0f * divider;
}

static float clampf(float v, float lo, float hi) {
  return v < lo ? lo : (v > hi ? hi : v);
}

float mapf(float x, float i0, float i1, float o0, float o1) {
  return o0 + (clampf(x,i0,i1) - i0) * (o1 - o0) / (i1 - i0);
}

void readADC() {
  sd.rudderVolt  = readADC_V(ADC_RUDDER_PIN,   g_adc_cfg->div_rudder);
  sd.rudderAngle = mapf(sd.rudderVolt,  RUDDER_V_MIN, RUDDER_V_MAX,
                        RUDDER_DEG_MIN, RUDDER_DEG_MAX)
                   - g_adc_cfg->off_rudder;
  sd.oilVolt     = readADC_V(ADC_OILPRESS_PIN, g_adc_cfg->div_oilpress);
  sd.oilPressure = mapf(sd.oilVolt, OIL_V_MIN, OIL_V_MAX,
                        OIL_PA_MIN, OIL_PA_MAX);
}

// ════════════════════════════════════════════════════════════
//  TEMPERATURSENSOREN
// ════════════════════════════════════════════════════════════

// DS18B20 temperatures are read by SensESP OneWireTemperature sensors set up in
// setup(); each updates sd.temp[i] via its own consumer (see below).

// Relative Feuchte auf die kalibrierte Lufttemperatur umrechnen: der BME680 misst
// die Feuchte bei seiner eigenen (durch Eigenerwaermung hoeheren) Temperatur.
// Gleicher Wasserdampf-Partialdruck -> RH_luft = RH_sensor * Es(T_roh) / Es(T_kal) (Magnus).
static float esMagnus(float t) { return 6.112f * expf(17.62f * t / (243.12f + t)); }
static float humidityAir() {
  if (isnan(sd.humidity)) return NAN;
  if (isnan(sd.airTempRaw) || isnan(sd.airTemp)) return sd.humidity;
  float h = sd.humidity * esMagnus(sd.airTempRaw) / esMagnus(sd.airTemp);
  return h > 100.0f ? 100.0f : h;
}

void readBME680() {
  if (!sd.bmeOk) return;
  if (bme.performReading()) {
    sd.airTempRaw = bme.temperature;   // kalibriert wird in der SK-Pipeline (Linear-Offset)
    sd.humidity = bme.humidity;
    sd.pressure = bme.pressure / 100.0f;
    sd.gasRes   = bme.gas_resistance / 1000.0f;
  }
}

// ════════════════════════════════════════════════════════════
//  NMEA2000
// ════════════════════════════════════════════════════════════

static void onN2kRx(const tN2kMsg&) {
  canRxPkts++;
  if (g_st_can_rx) g_st_can_rx->set(canRxPkts);
}

void sendNMEA2000() {
  tN2kMsg msg;
  bool cycleOk = false;

  SetN2kEngineParamRapid(msg, N2K_ENGINE_INST, sd.rpm);
  if (nmea2000->SendMsg(msg)) { canTxPkts++; cycleOk = true; }
  else                        { canErrPkts++;               }

  SetN2kRudder(msg, (double)(sd.rudderAngle * DEG_TO_RAD), N2K_RUDDER_INST);
  if (nmea2000->SendMsg(msg)) { canTxPkts++; cycleOk = true; }
  else                        { canErrPkts++;               }

  double coolantK = isnan(sd.temp[0]) ? N2kDoubleNA : (double)(sd.temp[0] + 273.15f);
  double oilTempK = isnan(sd.temp[1]) ? N2kDoubleNA : (double)(sd.temp[1] + 273.15f);
  // Engine hours: NA. This board has no hour meter — it used to report its own
  // uptime here, which collided with the Perkins monitor's real hour meter on
  // the same engine instance and won on the bus. The Perkins board is the sole
  // authority for PGN 127489 engine hours.
  SetN2kEngineDynamicParam(msg, N2K_ENGINE_INST,
    (double)sd.oilPressure, oilTempK, coolantK,
    N2kDoubleNA, N2kDoubleNA,
    N2kDoubleNA,
    N2kDoubleNA, N2kDoubleNA, N2kInt8NA, N2kInt8NA,
    tN2kEngineDiscreteStatus1(0), tN2kEngineDiscreteStatus2(0));
  if (nmea2000->SendMsg(msg)) { canTxPkts++; cycleOk = true; }
  else                        { canErrPkts++;               }

  // Wellenlager-Temperatur (PGN 130316, Quelle ShaftSeal). Nur senden, wenn der
  // Fuehler einen gueltigen Wert liefert (temp3/Abgas ist z.B. haeufig NaN).
  if (!isnan(sd.temp[SHAFT_TEMP_IDX])) {
    SetN2kTemperatureExt(msg, 0xFF, N2K_SHAFT_TEMP_INST,
                         N2kts_ShaftSealTemperature,
                         (double)(sd.temp[SHAFT_TEMP_IDX] + 273.15f), N2kDoubleNA);
    if (nmea2000->SendMsg(msg)) { canTxPkts++; cycleOk = true; }
    else                        { canErrPkts++;               }
  }

  canBusOk = cycleOk;

  // Cache the SJA1000 TX/RX error counters here (event-loop task) so the HTTP
  // handler can read them without concurrent CAN-peripheral access.
  canTxErr = MODULE_CAN->TXERR.B.TXERR;
  canRxErr = MODULE_CAN->RXERR.B.RXERR;

  canN2kAddr = nmea2000->GetN2kSource();

  if (g_st_can_state) g_st_can_state->set(canBusOk ? "OK (online)" : "Fehler");
  if (g_st_can_tx)    g_st_can_tx->set(canTxPkts);
  if (g_st_can_err)   g_st_can_err->set(canTxErr);
  if (g_st_can_rxerr) g_st_can_rxerr->set(canRxErr);
  if (g_st_can_recov) g_st_can_recov->set(canRecoveries);
  if (g_st_n2k_addr)  g_st_n2k_addr->set(canN2kAddr);
}

// ════════════════════════════════════════════════════════════
//  OLED DISPLAY
// ════════════════════════════════════════════════════════════

void displayPage0_Shaft() {
  display.clearDisplay();
  display.setTextColor(SSD1306_WHITE);
  display.setTextSize(1);
  display.setCursor(0,0);  display.print(F("-- WELLE --"));
  display.setCursor(90,0); display.print(F("1/3"));
  display.setTextSize(2);
  display.setCursor(0,14); display.print((int)sd.rpm);
  display.setTextSize(1);  display.print(F(" RPM"));
  display.setCursor(0,36); display.print(F("Richtung: "));
  if      (sd.direction > 0) display.print(F("CW  Vorw."));
  else if (sd.direction < 0) display.print(F("CCW Rueck."));
  else                        display.print(F("STILLSTAND"));
  int bar = constrain((int)(sd.rpm / 3000.0f * 126.0f), 0, 126);
  display.drawRect(0,52,128,10,SSD1306_WHITE);
  display.fillRect(1,53,bar,8,SSD1306_WHITE);
  display.display();
}

void displayPage1_Temps() {
  display.clearDisplay();
  display.setTextSize(1);
  display.setCursor(0,0);  display.print(F("-- TEMP --"));
  display.setCursor(90,0); display.print(F("2/3"));
  for (int i = 0; i < 4; i++) {
    display.setCursor(0, 12 + i*12);
    String name = g_temp_cfg ? g_temp_cfg->names[i] : String("T") + i;
    if (name.length() > 7) name = name.substring(0, 7);
    display.print(name);
    display.print(F(":"));
    display.setCursor(78, 12 + i*12);
    if (isnan(sd.temp[i])) display.print(F("--"));
    else { display.print(sd.temp[i], 1); display.print(F("C")); }
  }
  display.display();
}

void displayPage2_Engine() {
  display.clearDisplay();
  display.setTextSize(1);
  display.setCursor(0,0);  display.print(F("-- MOTOR/RUDER --"));
  display.setCursor(90,0); display.print(F("3/3"));
  display.setCursor(0,14); display.print(F("Oeldruck: "));
  display.print(sd.oilPressure/100000.0f, 2); display.print(F(" bar"));
  display.setCursor(0,26); display.print(F("Ruder:    "));
  if (sd.rudderAngle >= 0) display.print(F("+"));
  display.print(sd.rudderAngle, 1); display.print(F(" Grad"));
  display.setCursor(0,38);
  if (!isnan(sd.airTemp)) {
    display.print(F("Sensor: "));
    display.print(sd.airTemp, 1); display.print(F("C "));
    display.print((int)humidityAir()); display.print(F("%"));
  }
  display.setCursor(0,46);
  if (!isnan(sd.gasRes)) {
    display.print(F("Gas:  "));
    display.print(sd.gasRes, 0); display.print(F(" kOhm"));
  }
  uint32_t us = millis() / 1000UL;
  display.setCursor(0,54);
  display.print(F("SK+N2K Up:")); display.print(us/3600);
  display.print(F("h ")); display.print((us%3600)/60); display.print(F("m"));
  display.display();
}

void updateDisplay() {
  uint32_t now = millis();
  if (now - lastPageSwitch >= PAGE_INTERVAL_MS) {
    displayPage = (displayPage + 1) % DISPLAY_PAGES;
    lastPageSwitch = now;
  }
  switch (displayPage) {
    case 0: displayPage0_Shaft();  break;
    case 1: displayPage1_Temps();  break;
    case 2: displayPage2_Engine(); break;
  }
}

// ════════════════════════════════════════════════════════════
//  SERIAL AUSGABE
// ════════════════════════════════════════════════════════════

void printSerial() {
  const char* d = (sd.direction>0) ? "CW/Vorwaerts" :
                  (sd.direction<0) ? "CCW/Rueckwaerts" : "STILLSTAND";
  Serial.printf(
    "RPM=%.1f  Dir=%s  Glitch=%lu  Rej=%lu  Spike=%lu  Ruder=%.1f°  Oel=%.2fbar "
    "T0=%.1f T1=%.1f T2=%.1f T3=%.1f  "
    "Sensor=%.1f°C  Up=%lus\n",
    sd.rpm, d, (unsigned long)pulseGlitches, (unsigned long)rpmRejected,
    (unsigned long)rpmSpikes,
    sd.rudderAngle, sd.oilPressure/100000.0f,
    isnan(sd.temp[0])?0.0f:sd.temp[0],
    isnan(sd.temp[1])?0.0f:sd.temp[1],
    isnan(sd.temp[2])?0.0f:sd.temp[2],
    isnan(sd.temp[3])?0.0f:sd.temp[3],
    isnan(sd.airTemp)?0.0f:sd.airTemp,
    millis()/1000UL
  );
}

// ════════════════════════════════════════════════════════════
//  JSON API + HTML DASHBOARD
// ════════════════════════════════════════════════════════════

// Escape double-quotes / backslashes for safe JSON string embedding
static String jsEsc(const String& s) {
  String o; o.reserve(s.length() + 4);
  for (size_t i = 0; i < s.length(); i++) {
    char c = s[i];
    if (c == '"' || c == '\\') o += '\\';
    o += c;
  }
  return o;
}

// Signal-K WebSocket-Client Verbindungsstatus als kurzer Anzeige-String.
// get_connection_state() ist protected, daher das public get_connection_status()
// (liefert englische Strings) nutzen und ins Deutsche uebersetzen.
// Eine Stelle fuer die Richtungsbenennung. sd.direction ist bereits fertig
// korrigiert (die invert-Option wirkt davor), also gilt schlicht: +1 voraus.
// Web-UI, OLED, Serial und Signal K muessen hier dasselbe sagen — sie liefen
// frueher auseinander, Signal K meldete "astern" fuer Vorausfahrt.
static const char* dirWord(int8_t d) {
  return d > 0 ? "ahead" : d < 0 ? "astern" : "stopped";
}

static const char* skStatusStr() {
  if (!sensesp_app) return "n/a";
  auto ws = sensesp_app->get_ws_client();
  if (!ws) return "n/a";
  String s = ws->get_connection_status();
  if (s == "Connected")   return "verbunden";
  if (s == "Connecting")  return "verbindet…";
  if (s.startsWith("Authorizing")) return "autorisiert…";
  if (s == "Disconnected") return "getrennt";
  return "unbekannt";
}

String buildJsonData() {
  char buf[1100], t[4][12];
  for (int i = 0; i < 4; i++) {
    if (isnan(sd.temp[i])) snprintf(t[i],12,"null");
    else                    snprintf(t[i],12,"%.2f",sd.temp[i]);
  }
  String n0 = g_temp_cfg ? jsEsc(g_temp_cfg->names[0]) : "T0";
  String n1 = g_temp_cfg ? jsEsc(g_temp_cfg->names[1]) : "T1";
  String n2 = g_temp_cfg ? jsEsc(g_temp_cfg->names[2]) : "T2";
  String n3 = g_temp_cfg ? jsEsc(g_temp_cfg->names[3]) : "T3";
  const char* dStr = dirWord(sd.direction);
  String hn = jsEsc(SensESPBaseApp::get_hostname());
  snprintf(buf, sizeof(buf),
    "{\"hostname\":\"%s\",\"rpm\":%.2f,\"direction\":\"%s\",\"dirNum\":%d,"
    "\"shaftValid\":%s,\"rudder_deg\":%.2f,\"rudder_v\":%.3f,"
    "\"oil_pa\":%.0f,\"oil_bar\":%.3f,\"oil_v\":%.3f,"
    "\"temp0\":%s,\"temp1\":%s,\"temp2\":%s,\"temp3\":%s,"
    "\"t0_name\":\"%s\",\"t1_name\":\"%s\",\"t2_name\":\"%s\",\"t3_name\":\"%s\","
    "\"air_temp\":%.2f,\"humidity\":%.1f,\"pressure_hpa\":%.1f,"
    "\"gas_kohm\":%.1f,\"uptime_s\":%lu,\"sk_ready\":true,\"sk\":\"%s\","
    "\"can_ok\":%s,\"n2k_addr\":%u,\"can_tx\":%lu,\"can_err\":%lu,\"can_rx\":%lu,"
    "\"can_txerr\":%lu,\"can_rxerr\":%lu,\"can_recoveries\":%lu,\"ip\":\"%s\",\"wifi\":%s,"
    "\"free_heap\":%lu}",
    hn.c_str(),
    sd.rpm, dStr, sd.direction,
    sd.shaftValid?"true":"false",
    sd.rudderAngle, sd.rudderVolt,
    sd.oilPressure, sd.oilPressure/100000.0f, sd.oilVolt,
    t[0], t[1], t[2], t[3],
    n0.c_str(), n1.c_str(), n2.c_str(), n3.c_str(),
    isnan(sd.airTemp) ?0.0f:sd.airTemp,
    isnan(sd.humidity)?0.0f:humidityAir(),
    isnan(sd.pressure)?0.0f:sd.pressure,
    isnan(sd.gasRes)  ?0.0f:sd.gasRes,
    millis()/1000UL,
    skStatusStr(),
    canBusOk?"true":"false", (unsigned)canN2kAddr, canTxPkts, canErrPkts, canRxPkts,
    (unsigned long)canTxErr, (unsigned long)canRxErr,
    (unsigned long)canRecoveries,
    WiFi.localIP().toString().c_str(),
    (WiFi.status() == WL_CONNECTED) ? "true" : "false",
    (unsigned long)ESP.getFreeHeap()
  );
  return String(buf);
}

// ════════════════════════════════════════════════════════════
//  CUSTOM HTTP-ROUTES auf SensESP's Port-80-Server
//  Wir holen den HTTPServer aus dem ConfigItem-Registry und
//  registrieren unsere Handler direkt dort. Kein 2. httpd!
// ════════════════════════════════════════════════════════════

// Trick um an die protected-Member von ConfigItemT<T> zu kommen:
// Subklasse mit identischem Layout, dann static_cast.
template<typename T>
struct ConfigItemPeek : public ConfigItemT<T> {
  static std::shared_ptr<T> grab(ConfigItemT<T>& it) {
    return static_cast<ConfigItemPeek<T>&>(it).config_object_;
  }
};

// Globale Handler – müssen leben solange Server lebt.
static std::shared_ptr<HTTPRequestHandler> g_h_data;
static std::shared_ptr<HTTPRequestHandler> g_h_diag;
static std::shared_ptr<HTTPRequestHandler> g_h_can;
static std::shared_ptr<HTTPRequestHandler> g_h_restart;
static std::shared_ptr<HTTPRequestHandler> g_h_dash;
static std::shared_ptr<HTTPRequestHandler> g_h_wifi;

// Forward decls (HTML-Strings stehen weiter unten)
extern const char DASH_HTML[];
extern const char WIFICONFIG_HTML[];

static void registerCustomRoutes() {
  auto base = ConfigItemBase::get_config_item("/system/httpserver");
  if (!base) {
    Serial.println(F("Custom routes: SensESP HTTPServer NICHT gefunden"));
    return;
  }
  auto cit = std::static_pointer_cast<ConfigItemT<HTTPServer>>(base);
  std::shared_ptr<HTTPServer> srv = ConfigItemPeek<HTTPServer>::grab(*cit);
  if (!srv) {
    Serial.println(F("Custom routes: HTTPServer nullptr"));
    return;
  }

  g_h_data = std::make_shared<HTTPRequestHandler>(
      1u << HTTP_GET, "/api/data",
      [](httpd_req_t* req) -> esp_err_t {
        String data = buildJsonData();
        httpd_resp_set_type(req, "application/json");
        httpd_resp_set_hdr(req, "Cache-Control", "no-cache");
        httpd_resp_send(req, data.c_str(), data.length());
        return ESP_OK;
      });
  srv->add_handler(g_h_data);

  g_h_diag = std::make_shared<HTTPRequestHandler>(
      1u << HTTP_GET, "/api/diag",
      [](httpd_req_t* req) -> esp_err_t {
        size_t total = SPIFFS.totalBytes();
        size_t used  = SPIFFS.usedBytes();
        String body = "{\"spiffs_total\":" + String((unsigned long)total) +
                      ",\"spiffs_used\":"  + String((unsigned long)used)  +
                      ",\"spiffs_free\":"  + String((unsigned long)(total - used)) +
                      ",\"files\":[";
        File root = SPIFFS.open("/");
        bool first = true;
        if (root && root.isDirectory()) {
          File f = root.openNextFile();
          while (f) {
            if (!first) body += ",";
            first = false;
            body += "{\"name\":\"" + String(f.name()) +
                    "\",\"size\":" + String((unsigned long)f.size()) + "}";
            f = root.openNextFile();
          }
        }
        body += "]}";
        httpd_resp_set_type(req, "application/json");
        httpd_resp_send(req, body.c_str(), body.length());
        return ESP_OK;
      });
  srv->add_handler(g_h_diag);

  g_h_can = std::make_shared<HTTPRequestHandler>(
      1u << HTTP_GET, "/api/can",
      [](httpd_req_t* req) -> esp_err_t {
        // SJA1000-Register direkt lesen (NMEA2000_esp32 nutzt nicht den IDF-
        // TWAI-Treiber, daher kein twai_get_status_info verfuegbar).
        uint32_t sr_u   = MODULE_CAN->SR.U;
        uint32_t txerr  = MODULE_CAN->TXERR.B.TXERR;
        uint32_t rxerr  = MODULE_CAN->RXERR.B.RXERR;
        uint32_t ecc    = MODULE_CAN->ECC.B.ECC;
        uint32_t alc    = MODULE_CAN->ALC.B.ALC;
        bool bus_off    = (sr_u >> 7) & 1;
        bool err_status = (sr_u >> 6) & 1;
        bool tx_complete= (sr_u >> 3) & 1;
        bool tx_buf_idle= (sr_u >> 2) & 1;
        bool rx_buf_full= (sr_u >> 0) & 1;
        const char* state =
          bus_off    ? "BUS_OFF" :
          err_status ? "ERROR_PASSIVE_OR_WARN" :
                       "ACTIVE";
        char buf[420];
        snprintf(buf, sizeof(buf),
          "{\"state\":\"%s\",\"bus_off\":%s,\"error_status\":%s,"
          "\"tx_complete\":%s,\"tx_buf_idle\":%s,\"rx_buf_full\":%s,"
          "\"tx_err_cnt\":%lu,\"rx_err_cnt\":%lu,"
          "\"ecc\":%lu,\"alc\":%lu,"
          "\"sr_raw\":\"0x%02lx\","
          "\"recoveries\":%lu,"
          "\"app_tx\":%lu,\"app_err\":%lu,\"app_rx\":%lu}",
          state,
          bus_off?"true":"false", err_status?"true":"false",
          tx_complete?"true":"false", tx_buf_idle?"true":"false",
          rx_buf_full?"true":"false",
          (unsigned long)txerr, (unsigned long)rxerr,
          (unsigned long)ecc,   (unsigned long)alc,
          (unsigned long)(sr_u & 0xFF),
          canRecoveries,
          canTxPkts, canErrPkts, canRxPkts);
        httpd_resp_set_type(req, "application/json");
        httpd_resp_set_hdr(req, "Cache-Control", "no-cache");
        httpd_resp_send(req, buf, HTTPD_RESP_USE_STRLEN);
        return ESP_OK;
      });
  srv->add_handler(g_h_can);

  g_h_restart = std::make_shared<HTTPRequestHandler>(
      1u << HTTP_POST, "/api/restart",
      [](httpd_req_t* req) -> esp_err_t {
        httpd_resp_set_type(req, "application/json");
        httpd_resp_send(req, "{\"status\":\"restarting\"}", HTTPD_RESP_USE_STRLEN);
        event_loop()->onDelay(500, []() { ESP.restart(); });
        return ESP_OK;
      });
  srv->add_handler(g_h_restart);

  g_h_dash = std::make_shared<HTTPRequestHandler>(
      1u << HTTP_GET, "/dash",
      [](httpd_req_t* req) -> esp_err_t {
        httpd_resp_set_type(req, "text/html");
        httpd_resp_send(req, DASH_HTML, strlen(DASH_HTML));
        return ESP_OK;
      });
  srv->add_handler(g_h_dash);

  g_h_wifi = std::make_shared<HTTPRequestHandler>(
      1u << HTTP_GET, "/wificonfig",
      [](httpd_req_t* req) -> esp_err_t {
        httpd_resp_set_type(req, "text/html");
        httpd_resp_send(req, WIFICONFIG_HTML, strlen(WIFICONFIG_HTML));
        return ESP_OK;
      });
  srv->add_handler(g_h_wifi);

  Serial.println(F("Custom routes :80/{dash,wificonfig,api/data,api/diag,api/can,api/restart} OK"));
}

// HTML im Flash (PROGMEM) – spart Heap
const char DASH_HTML[] PROGMEM = R"rawhtml(<!DOCTYPE html>
<html lang="de"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>AchternSensorik</title><style>
:root{--bg:#0b1620;--card:#13202c;--fg:#e7eef5;--mut:#7f97a8;--acc:#00ff7f;--w:#fa0;--b:#f44}
*{box-sizing:border-box}body{margin:0;font-family:system-ui,Arial,sans-serif;background:var(--bg);color:var(--fg)}
header{padding:14px 18px;background:#0e1c28;display:flex;justify-content:space-between;align-items:center}
header h1{font-size:18px;margin:0;letter-spacing:.04em}#conn{font-size:13px;color:var(--mut)}
.brand{display:flex;align-items:center;gap:12px}
.seslogo{display:inline-flex;align-items:center;transition:opacity .15s}
.seslogo img{height:30px;width:auto;display:block}
.seslogo:hover{opacity:.75}
.grid{display:grid;gap:12px;grid-template-columns:repeat(auto-fill,minmax(240px,1fr));padding:14px}
.card{background:var(--card);border-radius:10px;padding:14px 16px}
.card h2{font-size:12px;text-transform:uppercase;letter-spacing:.06em;color:var(--mut);margin:0 0 10px}
.row{display:flex;justify-content:space-between;align-items:baseline;padding:4px 0}
.row .l{color:var(--mut);font-size:14px}
.row .v{font-variant-numeric:tabular-nums;font-weight:600;color:var(--acc)}
.v.w{color:var(--w)}.v.b{color:var(--b)}
.plain .v{color:var(--fg)}
.big{font-size:34px;font-weight:700;color:var(--acc)}.unit{font-size:14px;color:var(--mut);font-weight:400;margin-left:4px}
</style></head><body>
<header><div class="brand"><a class="seslogo" href="/" title="SensESP Konfiguration"><img src="/SensESP_logo_symbol.svg" alt="SensESP"></a><h1 id="hn">AchternSensorik</h1></div><span id="conn">verbinde…</span></header>
<div class="grid">
<div class="card"><h2>Welle</h2>
<div class="big"><span id="rpm">--</span><span class="unit">U/min</span></div>
<div class="row"><span class="l">Drehrichtung</span><span class="v" id="dir">--</span></div></div>
<div class="card"><h2>Motor &amp; Ruder</h2>
<div class="row"><span class="l">Öldruck</span><span class="v" id="oil">--</span></div>
<div class="row"><span class="l">Ruderwinkel</span><span class="v" id="rud">--</span></div></div>
<div class="card"><h2>Temperaturen</h2>
<div class="row"><span class="l" id="t0l">T0</span><span class="v" id="t0">--</span></div>
<div class="row"><span class="l" id="t1l">T1</span><span class="v" id="t1">--</span></div>
<div class="row"><span class="l" id="t2l">T2</span><span class="v" id="t2">--</span></div>
<div class="row"><span class="l" id="t3l">T3</span><span class="v" id="t3">--</span></div></div>
<div class="card"><h2>Umgebung</h2>
<div class="row"><span class="l">SensorTemperatur</span><span class="v" id="at">--</span></div>
<div class="row"><span class="l">Luftfeuchte</span><span class="v" id="hum">--</span></div>
<div class="row"><span class="l">Luftdruck</span><span class="v" id="pres">--</span></div>
<div class="row"><span class="l">Gas-Widerstand</span><span class="v" id="gas">--</span></div></div>
<div class="card plain"><h2>NMEA 2000</h2>
<div class="row"><span class="l">Status</span><span class="v" id="cbst">--</span></div>
<div class="row"><span class="l">Geräteadresse</span><span class="v" id="cbaddr">--</span></div>
<div class="row"><span class="l">TX / RX Pakete</span><span class="v"><span id="cbtx">--</span> / <span id="cbrx">--</span></span></div>
<div class="row"><span class="l">TX / RX Fehler</span><span class="v"><span id="cbte">--</span> / <span id="cbre">--</span></span></div>
<div class="row"><span class="l">Recoveries</span><span class="v" id="cbrec">--</span></div></div>
<div class="card plain"><h2>System</h2>
<div class="row"><span class="l">Hostname</span><span class="v" id="host">--</span></div>
<div class="row"><span class="l">IP</span><span class="v" id="ip">--</span></div>
<div class="row"><span class="l">Signal K</span><span class="v" id="sk">--</span></div>
<div class="row"><span class="l">Laufzeit</span><span class="v" id="up">--</span></div>
<div class="row"><span class="l">Freier Speicher</span><span class="v" id="heap">--</span></div></div>
</div>
<script>
var $=function(i){return document.getElementById(i)};
function f(v,d){return (v==null)?'--':(typeof v==='number'?v.toFixed(d):v)}
function upt(s){if(s==null)return'--';var d=Math.floor(s/86400),h=Math.floor(s%86400/3600),m=Math.floor(s%3600/60);return (d?d+'d ':'')+h+'h '+m+'m'}
function cls(id,c){var e=$(id);if(e)e.className='v'+(c?' '+c:'')}
function setConn(ok){$('conn').textContent=ok?'● live':'○ offline';$('conn').style.color=ok?'#00ff7f':'#f44'}
function render(d){
if(d.hostname){document.title=d.hostname;$('hn').textContent=d.hostname}
$('rpm').textContent=f(d.rpm,0);
$('dir').textContent=d.dirNum>0?'Vorwärts':d.dirNum<0?'Rückwärts':'Stillstand';
$('oil').textContent=f(d.oil_bar,2)+' bar';cls('oil',(d.oil_bar!=null&&d.oil_bar<0.5)?'w':'');
$('rud').textContent=f(d.rudder_deg,1)+' °';
['t0','t1','t2','t3'].forEach(function(id,i){
var v=d['temp'+i];
$(id).textContent=(v==null?'--':v.toFixed(1)+' °C');cls(id,(v!=null&&v>95)?'b':'');
var l=$(id+'l');if(l)l.textContent=(d[id+'_name']||('T'+i))});
$('at').textContent=f(d.air_temp,1)+' °C';
$('hum').textContent=f(d.humidity,0)+' %';
$('pres').textContent=f(d.pressure_hpa,0)+' hPa';
$('gas').textContent=f(d.gas_kohm,0)+' kΩ';
$('cbst').textContent=d.can_ok?'Online':'Fehler';
$('cbaddr').textContent=d.n2k_addr!=null?(d.n2k_addr===255?'claiming…':String(d.n2k_addr)):'--';
$('cbtx').textContent=f(d.can_tx);$('cbrx').textContent=f(d.can_rx);
$('cbte').textContent=f(d.can_txerr);$('cbre').textContent=f(d.can_rxerr);
$('cbrec').textContent=f(d.can_recoveries);
$('host').textContent=f(d.hostname);
$('ip').textContent=f(d.ip);
$('sk').textContent=d.sk||'--';
$('up').textContent=upt(d.uptime_s);
$('heap').textContent=d.free_heap!=null?Math.round(d.free_heap/1024)+' kB':'--'}
var fails=0;
function schedule(){setTimeout(tick,1000)}
function tick(){
var ac=new AbortController();var to=setTimeout(function(){ac.abort()},5000);
fetch('/api/data',{cache:'no-store',signal:ac.signal})
.then(function(r){if(!r.ok)throw 0;return r.json()})
.then(function(d){clearTimeout(to);fails=0;setConn(true);render(d);schedule()})
.catch(function(){clearTimeout(to);if(++fails>=3)setConn(false);schedule()})}
tick();
</script>
</body></html>)rawhtml";

// ── WLAN-Konfiguration: iframe-Wrapper mit Bootstrap-Spinner ────────────────
const char WIFICONFIG_HTML[] PROGMEM = R"rawhtml(<!DOCTYPE html>
<html lang="de">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>Konfiguration</title>
<style>
*{box-sizing:border-box;margin:0;padding:0}
html,body{height:100%;background:#0a1520;font-family:monospace}
.topbar{display:flex;align-items:center;justify-content:space-between;
  padding:8px 14px;background:#0a1520;border-bottom:1px solid #1e2d45}
.logo{color:#00ff7f;text-decoration:none;font-size:.8rem;
  letter-spacing:.06em;font-weight:600}
.logo:hover{filter:brightness(1.2)}
.page{color:#555;font-size:.62rem;text-transform:uppercase;letter-spacing:.14em}
.frame-wrap{position:relative;height:calc(100vh - 37px)}
iframe{width:100%;height:100%;border:none}
.loading{position:absolute;inset:0;display:flex;align-items:center;
  justify-content:center;background:#212529;transition:opacity .3s}
.loading.done{opacity:0;pointer-events:none}
.spinner-border{display:inline-block;width:2rem;height:2rem;
  vertical-align:-.125em;border-radius:50%;color:#fff;
  border:.25em solid currentcolor;border-right-color:transparent;
  animation:spinner-border .75s linear infinite}
@keyframes spinner-border{to{transform:rotate(360deg)}}
</style>
</head>
<body>
<header class="topbar">
  <a class="logo" href="/dash" title="Zum Dashboard">⚓ <span id="hn">AchternSensorik</span></a>
  <span class="page" id="hdr">Konfiguration</span>
</header>
<script>
fetch('/api/data').then(r=>r.json()).then(d=>{
  if(d.hostname){
    document.title=d.hostname+' Konfiguration';
    var hn=document.getElementById('hn'); if(hn) hn.textContent=d.hostname;
  }
}).catch(function(){});
</script>
<div class="frame-wrap">
  <div class="loading" id="ld">
    <div class="spinner-border" role="status"></div>
  </div>
  <iframe src="/" onload="document.getElementById('ld').className='loading done'"></iframe>
</div>
<script>
// Wenn AP-Auto-Abschaltung gesetzt ist: nach Ablauf zur Dashboard-Seite springen.
Promise.all([
  fetch('/api/data').then(function(r){return r.json();}),
  fetch('/api/config/ap/config').then(function(r){return r.json();})
]).then(function(arr){
  var d = arr[0], cfg = arr[1].config || {};
  var shutoff_min = cfg.shutoff_min || 0;
  if (shutoff_min <= 0) return;
  var remain_s = (shutoff_min * 60) - (d.uptime_s || 0);
  var hdr = document.getElementById('hdr');
  if (remain_s <= 0) {
    if (hdr) hdr.textContent = 'Wechsel zum Dashboard...';
    location.replace('/dash');
  } else {
    var mins = Math.ceil(remain_s / 60);
    if (hdr) hdr.textContent = 'Konfig (Auto -> Dash in ' + mins + ' min)';
    setTimeout(function(){ location.replace('/dash'); }, remain_s * 1000);
  }
}).catch(function(){});
</script>
</body></html>)rawhtml";

// ════════════════════════════════════════════════════════════
//  SETUP
// ════════════════════════════════════════════════════════════

void setup() {
  Serial.begin(115200);
  delay(100);
  Serial.println(F("\n=== AchternSensorik v2.01 – SensESP ==="));

  // ── I2C ─────────────────────────────────────────────────
  Wire.begin(BME_SDA, BME_SCL);

  // ── OLED ────────────────────────────────────────────────
  if (display.begin(SSD1306_SWITCHCAPVCC, OLED_ADDRESS)) {
    display.clearDisplay();
    display.setTextColor(SSD1306_WHITE);
    display.setTextSize(1);
    display.setCursor(14,18); display.print(F("AchternSensorik"));
    display.setCursor(22,30); display.print(F("SensESP v2.01"));
    display.setCursor(10,44); display.print(F("AP: " AP_SSID));
    display.display();
    Serial.println(F("OLED: OK"));
  } else {
    Serial.println(F("OLED: nicht gefunden (optional)"));
  }

  // ── BME680 ──────────────────────────────────────────────
  if (bme.begin()) {
    bme.setTemperatureOversampling(BME680_OS_8X);
    bme.setHumidityOversampling(BME680_OS_2X);
    bme.setPressureOversampling(BME680_OS_4X);
    bme.setIIRFilterSize(BME680_FILTER_SIZE_3);
    bme.setGasHeater(320, 150);
    sd.bmeOk = true;
    Serial.println(F("BME680: OK"));
  } else {
    Serial.println(F("BME680: nicht gefunden (optional)"));
  }

  // ── DS18B20 (SensESP OneWire) ───────────────────────────
  // Bus manager; individual sensors are created below and assigned by address
  // in the web UI.
  dts = new DallasTemperatureSensors(ONE_WIRE_BUS);

  // ── ADC ─────────────────────────────────────────────────
  analogReadResolution(12);
  analogSetPinAttenuation(ADC_RUDDER_PIN,   ADC_11db);
  analogSetPinAttenuation(ADC_OILPRESS_PIN, ADC_11db);

  // ── Hall-Sensor ─────────────────────────────────────────
  pinMode(ENGINE_RPM_PIN, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(ENGINE_RPM_PIN), hallISR, FALLING);
  Serial.printf("Hall: GPIO %d Interrupt aktiv\n", ENGINE_RPM_PIN);

  // ════════════════════════════════════════════════════════
  //  SENSESP APP
  //  Verwaltet: WiFi-AP, mDNS, OTA, AsyncWebServer, Signal K
  // ════════════════════════════════════════════════════════
  SensESPAppBuilder builder;
  // Wichtig: set_hostname() NICHT in der Builder-Chain aufrufen –
  // PersistingObservableValue::set() schreibt sofort in SPIFFS und
  // ueberschreibt jeden vom User geaenderten Hostnamen bei jedem Boot.
  sensesp_app = (&builder)
    ->set_wifi_access_point(AP_SSID, AP_PASS)
    ->get_app();

  // Neustart, wenn der Signal-K-WebSocket dauerhaft tot bleibt — auch dann,
  // wenn der WLAN-Stack "verbunden" behauptet. Siehe ws_reboot_watchdog.h.
  start_ws_reboot_watchdog();
  // Netz unter dem WS-Wachhund: ist der Heap zerstueckelt, bekommt der
  // WebSocket-Client keinen Puffer mehr und bleibt tot, ohne dass etwas nach
  // Fehler aussieht. Siehe heap_watchdog.h. Die Wellendrehzahl geht als
  // Zeiger mit, damit unter Fahrt nicht neu gestartet wird - an diesem Geraet
  // haengt auch die Motorraum-Gasueberwachung.
  start_heap_watchdog(&sd.rpm);

  // Den freien Heap mitschreiben, sonst bleibt jedes Speicherproblem eine
  // Vermutung. Alle 30 s reicht - ein Leck zeigt sich ueber Tage.
  auto* heap_sensor = new RepeatSensor<float>(30000, []() -> float {
    return (float)ESP.getFreeHeap();
  });
  heap_sensor->connect_to(new SKOutputFloat(
      "diagnostics.achtern.freeHeap", "/diagnostics/achtern/freeHeap"));

  // Warum das Geraet zuletzt neu startete, nach Signal K melden - damit
  // "N mal neu gestartet" nicht mehr forensisch aus dem Heap-CSV geraten
  // werden muss. Siehe reboot_reason.h.
  start_reboot_reason_report("diagnostics.achtern.lastReset",
                             "/diagnostics/achtern/lastReset");

  // Erstboot-Default: nur setzen, wenn noch der SensESP-Default ("SensESP")
  // greift – dann wird unser Wunsch-Default einmalig persistiert.
  if (SensESPBaseApp::get_hostname() == "SensESP") {
    SensESPBaseApp::get()->get_hostname_observable()->set(DEVICE_HOSTNAME);
    Serial.println(F("Hostname Default gesetzt: " DEVICE_HOSTNAME));
  } else {
    Serial.printf("Hostname (gespeichert): %s\n",
                  SensESPBaseApp::get_hostname().c_str());
  }

  // SensESP::OTA ruft ArduinoOTA.begin() ohne setHostname() auf, daher
  // landet mDNS sonst auf "esp32-<MAC>". Hier den richtigen Namen vorgeben,
  // bevor der Event-Loop die OTA-Initialisierung anstoesst.
  ArduinoOTA.setHostname(SensESPBaseApp::get_hostname().c_str());

  // In Signal K unter fester, sprechender clientId auftreten. Siehe sk_client_id.h.
  pin_sk_client_id("AchternS-eeac5ae3");

  // ── Schaltflaeche auf der Control-Seite (SensESP 3.6.0) ─────────────────
  //
  // "Ruder-Nullpunkt setzen": uebernimmt den gerade gemessenen Ruderwinkel
  // als Null. Der Versatz landet in ADCConfig.off_rudder und wird beim Messen
  // abgezogen; div_rudder (Verstaerkung) bleibt unberuehrt.
  //
  // MIT Rueckfrage, und das ist kein Formalismus: Gedrueckt, waehrend das
  // Ruder nicht mittschiffs steht, verstellt sie die Referenz und die Anzeige
  // stimmt danach nicht mehr. Der alte Wert wird deshalb vorher ins Log
  // geschrieben -- damit laesst er sich von Hand wieder eintragen.
  UIButton::add("ruder_null", "Ruder-Nullpunkt setzen (Ruder mittschiffs!)",
                true)
      ->attach([]() {
        if (!g_adc_cfg) return;
        const float alt_off = g_adc_cfg->off_rudder;
        // sd.rudderAngle ist bereits um den alten Versatz bereinigt, der
        // Rohwinkel ist also Anzeige + alter Versatz.
        const float roh = sd.rudderAngle + alt_off;
        g_adc_cfg->off_rudder = roh;
        g_adc_cfg->save();
        ESP_LOGW("Ruder",
                 "Nullpunkt neu gesetzt: %.2f -> %.2f Grad "
                 "(Rohwinkel %.2f). Alten Wert bei Bedarf von Hand "
                 "zuruecksetzen.",
                 alt_off, g_adc_cfg->off_rudder, roh);
      });

  // ── NMEA2000 Adresse von MAC ableiten ────────────────────
  uint8_t mac[6];
  WiFi.macAddress(mac);
  uint16_t mac_suffix = (mac[4] << 8) | mac[5];
  n2k_addr = mac_suffix % 128;  // 0-127 für Geräteadressen
  Serial.printf("MAC-Adresse: %02X:%02X:%02X:%02X:%02X:%02X\n",
                mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
  Serial.printf("Abgeleitete N2K-Adresse: %d\n", n2k_addr);

  // ── NMEA2000 ─────────────────────────────────────────────
  nmea2000 = new tNMEA2000_esp32(ESP32_CAN_TX_PIN, ESP32_CAN_RX_PIN);
  nmea2000->SetProductInformation("00000002", 2100,
    "AchternSensorik", "2.0.2", "2.0.3");
  nmea2000->SetDeviceInformation(100002, 130, 50, 2041);
  nmea2000->SetMode(tNMEA2000::N2km_NodeOnly, n2k_addr);
  nmea2000->EnableForward(false);
  nmea2000->ExtendTransmitMessages(TransmitMessages);
  nmea2000->SetMsgHandler(onN2kRx);
  bool n2k_open = nmea2000->Open();
  Serial.printf("NMEA2000: CAN geöffnet TX=5 RX=4, Open()=%s\n", n2k_open ? "OK" : "FAIL");
  Serial.printf("NMEA2000: requested address=%u, current address=%u\n",
                n2k_addr, nmea2000->GetN2kSource());
  if (nmea2000->ReadResetAddressChanged()) {
    Serial.printf("NMEA2000: address changed after open -> %u\n",
                  nmea2000->GetN2kSource());
  }

  // ── N2K-Adresse Status Item ──────────────────────────────
  g_st_n2k_addr = new StatusPageItem<uint8_t>("N2K-Adresse", n2k_addr, "Canbus", 110);

  // ── ADC Konfiguration laden (SPIFFS jetzt bereit) ────────
  g_adc_cfg = std::make_shared<ADCConfig>();   // load() intern
  ConfigItem(g_adc_cfg)
    ->set_title("ADC Kalibrierung")
    ->set_description(
      "Spannungsteiler-Faktoren fuer Ruder- und Oeldruck-Geber.<br>"
      "Formel: V_in = V_adc &times; Faktor")
    ->set_sort_order(500);   // Gruppe: Analog (Ruder/Oeldruck)
  readADC();   // erste Messung mit geladenen Werten

  // ── Temperatursensor-Konfiguration (Namen + Offsets) ─────
  g_temp_cfg = std::make_shared<TempConfig>();
  ConfigItem(g_temp_cfg)
    ->set_title("Temperatursensoren")
    ->set_description(
      "Anzeigenamen und Offset-Korrektur fuer die 4 DS18B20-Sensoren.<br>"
      "Reihenfolge ergibt sich aus dem 1-Wire Bus.")
    ->set_sort_order(340);   // direkt nach den 4 DS18B20-Bloecken (300..332)

  // ── AP-Konfiguration (Auto-Abschaltung) ──────────────────
  g_ap_cfg = std::make_shared<APConfig>();
  ConfigItem(g_ap_cfg)
    ->set_title("WLAN Access-Point")
    ->set_description(
      "Auto-Abschaltung des Access-Points nach N Minuten Laufzeit.<br>"
      "0 = nie abschalten. Aenderung wirkt nach Neustart.")
    ->set_sort_order(220);

  if (g_ap_cfg->shutoff_min > 0) {
    uint32_t ms = g_ap_cfg->shutoff_min * 60000UL;
    Serial.printf("AP Auto-Off in %lu min\n", g_ap_cfg->shutoff_min);
    event_loop()->onDelay(ms, []() {
      Serial.println(F("AP Auto-Off: stopping soft-AP"));
      WiFi.softAPdisconnect(true);
    });
  }

  // ── Drehrichtungs-Konfiguration (Vorwaerts/Rueckwaerts) ──
  g_dir_cfg = std::make_shared<DirConfig>();
  ConfigItem(g_dir_cfg)
    ->set_title("Wellendrehrichtung")
    ->set_description(
      "Vorwaerts/Rueckwaerts (CW/CCW) der Drehrichtungserkennung vertauschen, "
      "falls der Hallsensor andersherum eingebaut ist.")
    ->set_sort_order(210);

  // ── Device-Status Items: Canbus + Dashboard-Link ─────────
  g_st_can_state = new StatusPageItem<String>  ("Status",     "unbekannt", "Canbus", 100);
  g_st_can_tx    = new StatusPageItem<uint32_t>("TX Pakete",  0,           "Canbus", 120);
  g_st_can_rx    = new StatusPageItem<uint32_t>("RX Pakete",  0,           "Canbus", 130);
  g_st_can_err   = new StatusPageItem<uint32_t>("TX Fehler",  0,           "Canbus", 140);
  g_st_can_rxerr = new StatusPageItem<uint32_t>("RX Fehler",  0,           "Canbus", 150);
  g_st_can_recov = new StatusPageItem<uint32_t>("Recoveries", 0,           "Canbus", 160);

  // ── Sensor-Werte auf der Status-Seite (Gruppe "Sensoren") ──

  // Eine Statuszeile nur setzen, wenn sich ihr Text wirklich geaendert hat.
  // set() legt intern ein String-Objekt an; bei fuenfzehn Zeilen im
  // Sekundentakt waren das rund 1,3 Millionen kurze Allokationen am Tag. Der
  // ESP32 kompaktiert seinen Heap nicht - er zerstueckelt, bis kein
  // zusammenhaengender WebSocket-Puffer mehr hineinpasst. Genau daran ist die
  // Signal-K-Verbindung des Perkins am 02.11.2026 erstickt; dieses Geraet hat
  // dasselbe Muster, und an ihm haengt die Motorraum-Gasueberwachung.
#define SETZE(item, wert)                                   \
  do {                                                      \
    static char _letzter[28] = "";                          \
    const char* _neu = (wert);                              \
    if (strncmp(_letzter, _neu, sizeof(_letzter)) != 0) {    \
      strncpy(_letzter, _neu, sizeof(_letzter) - 1);        \
      _letzter[sizeof(_letzter) - 1] = '\0';                \
      (item)->set(_neu);                                    \
    }                                                       \
  } while (0)
  auto* st_rpm    = new StatusPageItem<String>("Drehzahl",  "--", "Sensoren", 10);
  auto* st_dir    = new StatusPageItem<String>("Richtung",  "--", "Sensoren", 20);
  auto* st_rudder = new StatusPageItem<String>("Ruder",     "--", "Sensoren", 30);
  auto* st_oil    = new StatusPageItem<String>("Oeldruck",  "--", "Sensoren", 40);
  auto* st_t0     = new StatusPageItem<String>(g_temp_cfg->names[0], "--", "Sensoren", 50);
  auto* st_t1     = new StatusPageItem<String>(g_temp_cfg->names[1], "--", "Sensoren", 55);
  auto* st_t2     = new StatusPageItem<String>(g_temp_cfg->names[2], "--", "Sensoren", 60);
  auto* st_t3     = new StatusPageItem<String>(g_temp_cfg->names[3], "--", "Sensoren", 65);
  auto* st_air    = new StatusPageItem<String>("SensorTemperatur", "--", "Sensoren", 70);
  auto* st_hum    = new StatusPageItem<String>("Luftfeuchte",    "--", "Sensoren", 75);
  auto* st_pres   = new StatusPageItem<String>("Luftdruck",      "--", "Sensoren", 80);
  auto* st_gas    = new StatusPageItem<String>("Gas-Widerstand", "--", "Sensoren", 85);

  event_loop()->onRepeat(5000, [st_rpm, st_dir, st_rudder, st_oil, st_t0, st_t1,
                                st_t2, st_t3, st_air, st_hum, st_pres, st_gas]() {
    char v[28];
    snprintf(v, sizeof(v), "%.0f RPM", sd.rpm);
    SETZE(st_rpm, v);
    SETZE(st_dir, sd.direction > 0 ? "Vorwärts"
              : sd.direction < 0 ? "Rückwärts" : "Stillstand");
    snprintf(v, sizeof(v), "%+.1f °", sd.rudderAngle);
    SETZE(st_rudder, v);
    snprintf(v, sizeof(v), "%.2f bar", sd.oilPressure / 100000.0f);
    SETZE(st_oil, v);
    StatusPageItem<String>* ts[4] = {st_t0, st_t1, st_t2, st_t3};
    // Je Fuehler ein eigener Vergleichspuffer. Das SETZE-Makro unten taugt
    // hier NICHT: sein static liegt an der Code-Stelle, nicht je Durchlauf -
    // die vier Fuehler wuerden sich gegenseitig den Vergleichswert
    // ueberschreiben und dauernd neu setzen.
    static char letzte_temp[4][28] = {{0}, {0}, {0}, {0}};
    for (int i = 0; i < 4; i++) {
      if (isnan(sd.temp[i])) {
        snprintf(v, sizeof(v), "--");
      } else {
        snprintf(v, sizeof(v), "%.1f °C", sd.temp[i]);
      }
      if (strncmp(letzte_temp[i], v, sizeof(letzte_temp[i])) != 0) {
        strncpy(letzte_temp[i], v, sizeof(letzte_temp[i]) - 1);
        letzte_temp[i][sizeof(letzte_temp[i]) - 1] = '\0';
        ts[i]->set(v);
      }
    }
    if (isnan(sd.airTemp)) SETZE(st_air, "--");
    else { snprintf(v, sizeof(v), "%.1f °C", sd.airTemp); SETZE(st_air, v); }
    if (isnan(sd.humidity)) SETZE(st_hum, "--");
    else { snprintf(v, sizeof(v), "%.0f %%", humidityAir()); SETZE(st_hum, v); }
    if (isnan(sd.pressure)) SETZE(st_pres, "--");
    else { snprintf(v, sizeof(v), "%.0f hPa", sd.pressure); SETZE(st_pres, v); }
    if (isnan(sd.gasRes)) SETZE(st_gas, "--");
    else { snprintf(v, sizeof(v), "%.0f kOhm", sd.gasRes); SETZE(st_gas, v); }
  });

  // ── OTA Passwort (SensESP-Wrapper) ───────────────────────
  new OTA(OTA_PASSWORD);

  // ════════════════════════════════════════════════════════
  //  REAKTIVE SENSOR-PIPELINE
  //  RepeatSensor<T> → [LambdaTransform] → SKOutput<T>
  //                  → LambdaConsumer (Nebenwirkungen)
  // ════════════════════════════════════════════════════════

  // ── RPM → Signal K (propulsion.1.revolutions in Hz) ─────
  // Instanz 1 ist die Welle — wie schon bei N2K (N2K_ENGINE_INST). Instanz 0
  // gehoert dem Perkins-Motor; die SK-Pfade lagen dort nur historisch mit
  // drin und haben die Welle als Motordrehzahl erscheinen lassen.
  auto* rpmSensor = new RepeatSensor<float>(INTERVAL_RPM_MS, []() -> float {
    calcRPMandDirection();   // aktualisiert sd.rpm + sd.direction
    return sd.rpm;
  });

  rpmSensor
    ->connect_to(new LambdaTransform<float,float>(
        [](float rpm) { return rpm / 60.0f; },   // RPM → Hz (SI)
        "/propulsion/rpm/hz_transform"
    ))
    ->connect_to(new SKOutput<float>(
        "propulsion.1.revolutions",
        "/propulsion/revolutions"
    ));

  // NMEA2000 parallel (alle PGNs auf einmal)
  rpmSensor->connect_to(new LambdaConsumer<float>([](float) {
    sendNMEA2000();
  }));

  // ── Drehrichtung → Signal K (propulsion.1.state) ─────────
  auto* dirSensor = new RepeatSensor<float>(INTERVAL_RPM_MS, []() -> float {
    return (float)sd.direction;   // sd.direction wurde bei rpm bereits gesetzt
  });

  dirSensor
    ->connect_to(new LambdaTransform<float,String>(
        [](float d) -> String {
          return String(dirWord(d > 0.5f ? 1 : d < -0.5f ? -1 : 0));
        },
        "/propulsion/direction/transform"
    ))
    ->connect_to(new SKOutput<String>(
        "propulsion.1.state",
        "/propulsion/state"
    ));

  // ── Ruderwinkel → Signal K (steering.rudderAngle in rad) ──
  auto* rudSensor = new RepeatSensor<float>(INTERVAL_ADC_MS, []() -> float {
    return sd.rudderAngle * DEG_TO_RAD;
  });
  rudSensor->connect_to(new SKOutput<float>(
      "steering.rudderAngle", "/steering/rudderAngle"));

  // ── Öldruck → Signal K (Pa) ──────────────────────────────
  auto* oilSensor = new RepeatSensor<float>(INTERVAL_ADC_MS, []() -> float {
    return sd.oilPressure;
  });
  oilSensor->connect_to(new SKOutput<float>(
      "propulsion.0.oilPressure", "/propulsion/oilPressure"));

  // ── DS18B20 Temperaturen (SensESP OneWireTemperature) ─────────────────────
  // Each sensor is assigned by its 1-Wire address in the web UI, with a Linear
  // calibration and SK path (like SH-firmware-Perkins). OneWireTemperature emits
  // Kelvin; we mirror °C into sd.temp[idx] for the dash / OLED / NMEA 2000.
  auto addTemp = [](const String& base, const String& title, const char* sk_path,
                    int order, int idx) {
    auto* t = new OneWireTemperature(dts, INTERVAL_TEMP_MS, base + "/oneWire");
    ConfigItem(t)->set_title(title)
        ->set_description("DS18B20 1-Wire Sensor: " + title)
        ->set_sort_order(order);
    auto* cal = new Linear(1.0, 0.0, base + "/linear");
    ConfigItem(cal)->set_title(title + " Kalibrierung")
        ->set_description("Linear-Kalibrierung (Faktor/Offset) fuer " + title)
        ->set_sort_order(order + 1);
    auto* sk = new SKOutputFloat(sk_path, base + "/skPath");
    ConfigItem(sk)->set_title(title + " Signal K Pfad")
        ->set_description("Signal K Pfad fuer " + title)
        ->set_sort_order(order + 2);
    t->connect_to(cal);
    cal->connect_to(sk);
    cal->connect_to(new LambdaConsumer<float>(
        [idx](float kelvin) { sd.temp[idx] = kelvin - 273.15f; }));
  };
  addTemp("/Temp/Kuehlwasser",   "Kuehlwasser Temperatur",   "propulsion.0.coolantTemperature",           300, 0);
  addTemp("/Temp/Oel",           "Oel Temperatur",           "propulsion.0.oilTemperature",               310, 1);
  addTemp("/Temp/Maschinenraum", "Maschinenraum Temperatur", "environment.inside.wellenlager.temperature", 320, 2);
  addTemp("/Temp/Abgas",         "Abgas Temperatur",         "propulsion.0.exhaustTemperature",           330, 3);

  // ── BME680 Motorraum-Sensor (web-konfigurierbar) ─────────────────────────
  // Alle drei Ausgaben sind in der Configuration konfigurierbar (SK-Pfad); die
  // SensorTemperatur zusätzlich mit Linear-Offset — der BME680 misst durch
  // Eigenerwärmung typisch 1–3 °C zu hoch. Der Offset wirkt auf den Rohwert
  // (sd.airTempRaw) und wird als sd.airTemp (°C) für Dash/OLED/NMEA2000
  // gespiegelt, damit alle Anzeigen UND der SK-Wert konsistent kalibriert sind.
  auto* airTempSensor = new RepeatSensor<float>(INTERVAL_BME_MS, []() -> float {
    return isnan(sd.airTempRaw) ? NAN : sd.airTempRaw + 273.15f;   // roh in K
  });
  auto* airCal = new Linear(1.0, 0.0, "/BME680/SensorTemp/offset");
  ConfigItem(airCal)->set_title("SensorTemperatur Kalibrierung")
      ->set_description("Linear-Kalibrierung (Faktor/Offset in K) der BME680-Sensortemperatur. "
                        "Offset z.B. -2 gegen die Sensor-Eigenerwärmung.")
      ->set_sort_order(400);
  // Kein Standard-SK-Pfad (endet nicht auf ".temperature") -> ohne explizite
  // Metadaten kennt der SK-Server weder Einheit noch Anzeigetyp und zeigt den
  // Rohwert (Kelvin) statt einer Temperatur an.
  auto* airSk = new SKOutputFloat("environment.inside.engineRoom.airSensorTemp",
                                  "/BME680/SensorTemp/skPath",
                                  new SKMetadata("K", "Motorraum Sensortemperatur"));
  ConfigItem(airSk)->set_title("SensorTemperatur Signal K Pfad")
      ->set_description("Signal K Pfad der BME680-Sensortemperatur (K)")
      ->set_sort_order(401);
  airTempSensor->connect_to(airCal);
  airCal->connect_to(airSk);
  airCal->connect_to(new LambdaConsumer<float>(
      [](float kelvin) { sd.airTemp = kelvin - 273.15f; }));   // kalibriert für Dash/OLED

  // ── BME680: Motorraum-Luftfeuchtigkeit (0.0–1.0) ─────────
  auto* humSensor = new RepeatSensor<float>(INTERVAL_BME_MS, []() -> float {
    return isnan(sd.humidity) ? NAN : humidityAir() / 100.0f;   // auf Lufttemperatur umgerechnet
  });
  auto* humSk = new SKOutputFloat("environment.inside.engineRoom.relativeHumidity",
                                  "/BME680/Humidity/skPath");
  ConfigItem(humSk)->set_title("Luftfeuchte Signal K Pfad")
      ->set_description("Signal K Pfad der BME680-Luftfeuchtigkeit (0–1)")
      ->set_sort_order(410);
  humSensor->connect_to(humSk);

  // ── BME680: Luftdruck — ENTFÄLLT ─────────────────────────
  // Der Pi hat einen eigenen Baro-Chip (OpenPlotter.I2C.BME280) → der liefert
  // environment.outside.pressure. achtern hier NICHT mehr publizieren, sonst zwei
  // Quellen auf einem Pfad (Konflikt). Druck wird lokal weiter gemessen/angezeigt.

  // ── BME680: Gas-Widerstand (Ω) → Motorraum-Luftgüte ──────
  auto* gasSensor = new RepeatSensor<float>(INTERVAL_BME_MS, []() -> float {
    return isnan(sd.gasRes) ? NAN : sd.gasRes * 1000.0f;  // kΩ → Ω
  });
  auto* gasSk = new SKOutputFloat("environment.inside.engineRoom.gasResistance",
                                  "/BME680/Gas/skPath");
  ConfigItem(gasSk)->set_title("Gas-Widerstand Signal K Pfad")
      ->set_description("Signal K Pfad des BME680-Gas-Widerstands (Ω, Luftgüte)")
      ->set_sort_order(420);
  gasSensor->connect_to(gasSk);

  // ════════════════════════════════════════════════════════
  //  EVENT-LOOP TIMER (periodische Hintergrundaufgaben)
  //  event_loop()->onRepeat(ms, lambda) – SensESP Scheduler
  // ════════════════════════════════════════════════════════

  // ADC lesen (Ruder + Öldruck)
  event_loop()->onRepeat(INTERVAL_ADC_MS,  []() { readADC(); });

  // BME680 lesen (DS18B20 werden von OneWireTemperature selbst gelesen)
  event_loop()->onRepeat(INTERVAL_TEMP_MS, []() {
    readBME680();
  });

  // OLED aktualisieren (3-Seiten-Rotation)
  event_loop()->onRepeat(INTERVAL_OLED_MS, []() { updateDisplay(); });

  // Serielle Ausgabe
  event_loop()->onRepeat(INTERVAL_SERIAL_MS, []() { printSerial(); });

  // NMEA2000 Bus-Kommunikation (ParseMessages muss regelmäßig aufgerufen werden)
  event_loop()->onRepeat(INTERVAL_N2K_MS, []() { nmea2000->ParseMessages(); });

  // BUS_OFF Auto-Recovery: SJA1000 setzt MOD.RM=1 automatisch bei BUS_OFF;
  // Software muss MOD.RM=0 schreiben, damit der Controller die Recovery-Sequenz
  // (128 * 11 rezessive Bits) startet und wieder am Bus teilnimmt.
  event_loop()->onRepeat(5000, []() {
    if (MODULE_CAN->SR.B.BS) {
      uint32_t now = millis();
      if (now - canLastRecoveryMs < 5000) return;
      canLastRecoveryMs = now;
      canRecoveries++;
      Serial.printf("CAN BUS_OFF erkannt (TEC=%lu REC=%lu) – Recovery #%lu\n",
                    (unsigned long)MODULE_CAN->TXERR.B.TXERR,
                    (unsigned long)MODULE_CAN->RXERR.B.RXERR,
                    (unsigned long)canRecoveries);
      MODULE_CAN->MOD.B.RM = 1;
      MODULE_CAN->TXERR.U  = 0;
      MODULE_CAN->RXERR.U  = 0;
      (void)MODULE_CAN->ECC;
      (void)MODULE_CAN->IR.U;
      MODULE_CAN->MOD.B.RM = 0;
    }
  });

  // WLAN-Watchdog: Nach einem Router-Aussetzer bleibt der Arduino-WiFi-Stack
  // gern haengen (z.B. AP-Kanalwechsel nach Router-Neustart); SensESPs
  // AutoReconnect heilt das nicht (beobachtet 21.07.2026, 21 h offline).
  // Sanft vor hart, dreistufig:
  //  SK-Stufe: WLAN da, aber SK-WebSocket getrennt → ws->restart()+connect().
  //    Raeumt einen in "Connecting" haengenden Client ab und umgeht SensESPs
  //    Backoff (2s→60s). KEIN Reboot – haette bei Server-seitigem Ausfall keinen
  //    Sinn, und restart() loest einen ESP-seitigen Haenger ohnehin auf.
  //    (Beobachtet 25.07.2026: bei der Rueckfahrt brach der WLAN-Delta-Weg ab,
  //     waehrend CAN weiterlief – diese Stufe faengt genau das ab.)
  //  WLAN-Stufe 1: ab 2 min ohne WLAN Stack hart neu ansetzen (frischer Scan).
  //  WLAN-Stufe 2: ab 15 min ohne WLAN Neustart – nur wenn die Welle steht
  //    (keine N2K-Luecke unter Fahrt) und WLAN seit Boot schon mal verbunden war.
  event_loop()->onRepeat(30000, []() {
    static uint32_t downSinceMs   = 0;   // WLAN weg seit
    static uint32_t skDownSinceMs = 0;   // SK-WS getrennt (WLAN aber da) seit
    static bool     everConnected = false;

    bool wifiUp = (WiFi.status() == WL_CONNECTED);
    auto ws = sensesp_app ? sensesp_app->get_ws_client() : nullptr;
    bool skUp = ws && ws->is_connected();

    if (wifiUp && skUp) {                 // alles gesund
      if (!everConnected) {
        WiFi.setAutoReconnect(true);
        WiFi.persistent(false);           // Reconnects nicht ins NVS schreiben
      }
      everConnected = true;
      downSinceMs = 0; skDownSinceMs = 0;
      return;
    }

    if (!wifiUp) {                        // --- WLAN weg ---
      skDownSinceMs = 0;
      if (downSinceMs == 0) { downSinceMs = millis(); return; }
      uint32_t downMin = (millis() - downSinceMs) / 60000UL;
      if (downMin >= 15 && everConnected && sd.rpm < 1.0f) {
        Serial.println(F("WLAN-Watchdog: >=15 min offline – Neustart"));
        ESP.restart();
      } else if (downMin >= 2) {
        Serial.printf("WLAN-Watchdog: %lu min offline – erzwinge Reconnect\n",
                      (unsigned long)downMin);
        WiFi.disconnect();
        WiFi.reconnect();
      }
      return;
    }

    // --- WLAN da, aber SK-WebSocket getrennt: sanft neu aufbauen (kein Reboot) ---
    downSinceMs = 0;
    if (!everConnected) { skDownSinceMs = 0; return; }  // Erstverbindung nicht stoeren
    if (skDownSinceMs == 0) { skDownSinceMs = millis(); return; }  // 1 Zyklus Gnade
    if (ws) {
      Serial.printf("SK-Watchdog: WS %lus getrennt (WLAN ok) – SK-Reconnect\n",
                    (unsigned long)((millis() - skDownSinceMs) / 1000UL));
      ws->restart();     // haengenden Client abreissen → State Disconnected
      ws->connect();     // sofortiger Neuversuch, umgeht Backoff-Wartezeit
    }
  });

  // ════════════════════════════════════════════════════════
  //  EIGENE WEB-ROUTES auf SensESP's Port-80-Server
  //    http://<ip>/dash         → Dashboard
  //    http://<ip>/wificonfig   → Konfig-Wrapper (iframe)
  //    http://<ip>/api/data     → JSON
  //    http://<ip>/api/diag     → SPIFFS Info
  //    http://<ip>/api/restart  → Geraet neu starten
  // ════════════════════════════════════════════════════════
  registerCustomRoutes();

  // ── SensESP starten ──────────────────────────────────────
  sensesp_app->start();

  // ── Startmeldung ─────────────────────────────────────────
  Serial.println(F("\n──── Bereit ────────────────────────────────"));
  Serial.printf("  WiFi-AP:    %-20s Pass: %s\n", AP_SSID, AP_PASS);
  Serial.println(F("  Konfig-UI:  http://192.168.4.1"));
  Serial.println(F("  Dashboard:  http://192.168.4.1/dash"));
  Serial.println(F("  JSON-API:   http://192.168.4.1/api/data"));
  Serial.printf("  mDNS:       http://%s.local\n", DEVICE_HOSTNAME);
  Serial.println(F("  Signal K:   über Konfig-UI eintragen (optional)"));
  Serial.println(F("  OTA:        " DEVICE_HOSTNAME ".local  Pass: " OTA_PASSWORD));
  Serial.println(F("──────────────────────────────────────────────\n"));
}

// ════════════════════════════════════════════════════════════
//  LOOP
//  SensESP / ReactESP übernimmt den kompletten Event-Loop.
//  Alle Timing-Logik läuft über event_loop()->onRepeat().
//  Hier nur app.tick() aufrufen – kein eigenes millis() nötig.
// ════════════════════════════════════════════════════════════

void loop() {
  event_loop()->tick();
}

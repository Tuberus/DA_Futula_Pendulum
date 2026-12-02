#pragma once

#include "RTEnvHL.h"
#include "TimerHL.h"
#include "FloatFilt.h"
#include "Features.h"
#include "driver/pulse_cnt.h" // ESP-IDF v5
#include <cmath>

// Encoder mit ESP32-PCNT-Hardware, x4-Quadraturauswertung.
// Die frueheren GPIO-Interrupt-Teile stehen zur Dokumentation in "#if 0"-Bloecken.

#if 0 // ALT (GPIO-ISR): Hilfsfunktionen fuer die Pulsweitenmessung
inline int AbsDiff(uint32_t a, uint32_t b)
{
  int diff = a - b;
  return (diff < 0) ? -diff : diff;
}

inline bool IsFrequLow(uint32_t aPw)
{
  return aPw > 5000;
}

inline bool Is_F_gt_500(uint32_t aPw)
{
  return aPw < 2000;
}

inline int frequDiff(uint32_t pw1, uint32_t pw2)
{
  const uint32_t FREQU_FACT_I = 1E6;
  int diff = (int)(FREQU_FACT_I / pw1) - (int)(FREQU_FACT_I / pw2);
  return (diff < 0) ? -diff : diff;
}
#endif

// Filter fuer die Geschwindigkeit (Butterworth 2. Ordnung, CalcSpeed() mit 1 kHz)
// 1 = Grenzfrequenzen wie frueher bei 300 Hz Abtastung (staerker geglaettet, mehr Verzoegerung)
// 0 = TP_COE_* unveraendert bei 1 kHz (Grenzfrequenz 3,33x hoeher)
#define SPEED_FILT_LIKE_300HZ 1

#if SPEED_FILT_LIKE_300HZ
// Umrechnung: fc = r_alt * 300 Hz, neues Verhaeltnis r = fc / 1000 Hz = r_alt * 0,3
// k = tan(pi*r), n = 1/(1+sqrt(2)*k+k*k), b0 = b2 = k*k*n, b1 = 2*b0,
// a1 = 2*(k*k-1)*n, a2 = (1-sqrt(2)*k+k*k)*n
// Stufe 1: TP_COE_p010 -> r=0,003  (3 Hz)
// Stufe 2: TP_COE_p025 -> r=0,0075 (7,5 Hz)
// Stufe 3: TP_COE_p04  -> r=0,012  (12 Hz)
// Stufe 4: TP_COE_p05  -> r=0,015  (15 Hz)
// Stufe 5: TP_COE_p100 -> r=0,03   (30 Hz)
#define SPD_COE_1 0.00008765554875,0.00017531109751,0.00008765554875,-1.97334424978130,0.97369487197632
#define SPD_COE_2 0.00053716977481,0.00107433954962,0.00053716977481,-1.93338022587993,0.93552890497918
#define SPD_COE_3 0.00134871194836,0.00269742389671,0.00134871194836,-1.89346414636183,0.89885899415525
#define SPD_COE_4 0.00208056713549,0.00416113427098,0.00208056713549,-1.86689227971171,0.87521454825368
#define SPD_COE_5 0.00782020803350,0.01564041606699,0.00782020803350,-1.73472576880928,0.76600660094326
#else
// 10 / 25 / 40 / 50 / 100 Hz
#define SPD_COE_1 TP_COE_p010
#define SPD_COE_2 TP_COE_p025
#define SPD_COE_3 TP_COE_p04
#define SPD_COE_4 TP_COE_p05
#define SPD_COE_5 TP_COE_p100
#endif

// PCNT-Zaehlungen pro Positions-Tick (x4-Auswertung -> alte Skala)
// Bei Aenderung der Encoder-Skala neu einstellen:
//   KI  (wirkt auf Position in Ticks), ausserdem MAX/MIN_ENC_TICKS, Totzone +-20, demPos
//   KS  (wirkt auf getSpeed() in Ticks/s)
// Bei Aenderung der Speed-Filterung (SPEED_WIN, SPD_COE_*, setBW) neu einstellen: KS
constexpr int ENC_SCALE = 4;

class Encoder2
{
  static const int PCNT_LIMIT = 30000;
  static const int GLITCH_NS = 1000;

#if 0 // ALT (GPIO-ISR)
  const float FREQU_FACT = 1E6;
  const float DT_FACT = 150.0;

  static void IRAM_ATTR encoder_isr(void* arg)
  {
    ((Encoder2*)arg)->ISRFunction();
  }
#endif

public:
  Encoder2(int aInt, int aDir)
  {
    _intrPin = aInt;
    _dirPin = aDir;
    inv = false;
    filtOn = true;
    _unit = nullptr;
    clearHist();
    _raw = 0.0f;
    _filt = new Tp2OrdF();
    _filt->Init(SPD_COE_1);
  }

  void Init()
  {
    ChkFeature2(FEAT_SEM);
    GpIoInit(1ULL << _intrPin, true); // A, Eingang mit Pull-up
    GpIoInit(1ULL << _dirPin, true);  // B, Eingang mit Pull-up
    // ALT (GPIO-ISR):
    // GpIoInitInterrupt(_intrPin, encoder_isr, this, GPIO_INTR_POSEDGE);
  }

  // nach Init() aufrufen
  void InitPcnt()
  {
    pcnt_unit_config_t unitConf = {};
    unitConf.high_limit = PCNT_LIMIT;
    unitConf.low_limit = -PCNT_LIMIT;
    unitConf.flags.accum_count = 1; // Ueberlaeufe in Software mitzaehlen
    ESP_ERROR_CHECK(pcnt_new_unit(&unitConf, &_unit));

    pcnt_glitch_filter_config_t filterConf = {};
    filterConf.max_glitch_ns = GLITCH_NS;
    ESP_ERROR_CHECK(pcnt_unit_set_glitch_filter(_unit, &filterConf));

    pcnt_chan_config_t confA = {};
    confA.edge_gpio_num = _intrPin;
    confA.level_gpio_num = _dirPin;
    pcnt_channel_handle_t chanA = nullptr;
    ESP_ERROR_CHECK(pcnt_new_channel(_unit, &confA, &chanA));

    pcnt_chan_config_t confB = {};
    confB.edge_gpio_num = _dirPin;
    confB.level_gpio_num = _intrPin;
    pcnt_channel_handle_t chanB = nullptr;
    ESP_ERROR_CHECK(pcnt_new_channel(_unit, &confB, &chanB));

    // Wie Beispiel "rotary_encoder", Flankenaktionen aber vertauscht, damit die
    // Zaehlrichtung der alten ISR entspricht (steigende A-Flanke bei B=1 -> +)
    ESP_ERROR_CHECK(pcnt_channel_set_edge_action(chanA,
      PCNT_CHANNEL_EDGE_ACTION_INCREASE, PCNT_CHANNEL_EDGE_ACTION_DECREASE));
    ESP_ERROR_CHECK(pcnt_channel_set_level_action(chanA,
      PCNT_CHANNEL_LEVEL_ACTION_KEEP, PCNT_CHANNEL_LEVEL_ACTION_INVERSE));
    ESP_ERROR_CHECK(pcnt_channel_set_edge_action(chanB,
      PCNT_CHANNEL_EDGE_ACTION_DECREASE, PCNT_CHANNEL_EDGE_ACTION_INCREASE));
    ESP_ERROR_CHECK(pcnt_channel_set_level_action(chanB,
      PCNT_CHANNEL_LEVEL_ACTION_KEEP, PCNT_CHANNEL_LEVEL_ACTION_INVERSE));

    // Pull-ups sicherstellen
    ESP_ERROR_CHECK(gpio_set_pull_mode((gpio_num_t)_intrPin, GPIO_PULLUP_ONLY));
    ESP_ERROR_CHECK(gpio_set_pull_mode((gpio_num_t)_dirPin, GPIO_PULLUP_ONLY));

    // Watchpoints auf den Limits sind fuer accum_count noetig
    ESP_ERROR_CHECK(pcnt_unit_add_watch_point(_unit, PCNT_LIMIT));
    ESP_ERROR_CHECK(pcnt_unit_add_watch_point(_unit, -PCNT_LIMIT));

    ESP_ERROR_CHECK(pcnt_unit_enable(_unit));
    ESP_ERROR_CHECK(pcnt_unit_clear_count(_unit));
    ESP_ERROR_CHECK(pcnt_unit_start(_unit));
  }

  // Rohwert x4
  int getCnt4()
  {
    int val = 0;
    pcnt_unit_get_count(_unit, &val);
    return inv ? -val : val;
  }

  // gleiche Skala wie die alte Zaehlung (eine Zaehlung pro A-Periode)
  int getCnt()
  {
    return getCnt4() / ENC_SCALE; // Rundung zur Null, symmetrisch
  }

  void resetCnt()
  {
    portENTER_CRITICAL(&_mux); // nicht zwischen Lesen und Speichern in CalcSpeed()
    pcnt_unit_clear_count(_unit);
    clearHist();
    portEXIT_CRITICAL(&_mux);
  }

  // im 1-kHz-Regeltakt aufrufen, Einheit: A-Flanken/s
  void CalcSpeed()
  {
    portENTER_CRITICAL(&_mux);
    int c = getCnt4();
    int delta = c - _hist[_histIdx]; // aeltester Wert = vor SPEED_WIN Takten
    _hist[_histIdx] = c;
    _histIdx = (_histIdx + 1) % SPEED_WIN;
    portEXIT_CRITICAL(&_mux);

    _raw = delta * 1000.0f / SPEED_WIN / ENC_SCALE;
    _filt->CalcOneStep(_raw);
  }

  float getSpeed()
  {
    return filtOn ? _filt->yn : _raw;
  }

  void setBW(int aFiltNum)
  {
    filtOn = true;
    if (aFiltNum < 1 || aFiltNum > 5) {
      filtOn = false;
      return;
    }
    switch (aFiltNum) {
    case 1:
      _filt->Init(SPD_COE_1); break;
    case 2:
      _filt->Init(SPD_COE_2); break;
    case 3:
      _filt->Init(SPD_COE_3); break;
    case 4:
      _filt->Init(SPD_COE_4); break;
    case 5:
      _filt->Init(SPD_COE_5); break;
    default:
      _filt->Init(SPD_COE_1);
    }
  }

#if 0 // ALT (GPIO-ISR): Zaehlen nur auf der steigenden Flanke von A
  void ISRFunction()
  {
    checkDir();
    _runFlag = 1;
    int64_t t2 = esp_timer_get_time();
    int64_t actPw = t2 - _t1;
    _t1 = t2;

    info = 0;
    if (IsFrequLow(pw)) {
      info = 200;
      if (Is_F_gt_500(actPw))
        return;
    }

    if (actPw < 600)
      return;
    pw = actPw;
  }

  void CalcFilt2()
  {
    int64_t actPw = esp_timer_get_time() - _t1;
    if (actPw > 50000 && _runFlag != 0) {
      _runFlag = 0;
      pw = 0x0FFFFFF;
    }
    if (actDir > 0)
      _filt->CalcOneStep((1.0 / (float)pw) * FREQU_FACT);
    else
      _filt->CalcOneStep((-1.0 / (float)pw) * FREQU_FACT);
  }

  void CalcDiff(float aVal)
  {
    diff = aVal - z3;
    z3 = z2;
    z2 = z1;
    z1 = aVal;
  }

  float getFrequUS()
  {
    return (1.0 / (float)pw) * FREQU_FACT;
  }

  float getFrequ()
  {
    if (actDir > 0)
      return (1.0 / (float)pw) * FREQU_FACT;
    else if (actDir < 0)
      return (-1.0 / (float)pw) * FREQU_FACT;
    else
      return 0.0;
  }

  float getFrequF()
  {
    if (!filtOn)
      return getFrequ();
    return _filt->yn;
  }

  float getDiff()
  {
    return diff * DT_FACT;
  }

  int getPW()
  {
    return (pw > 32000) ? 32000 : pw;
  }

  int getDir()
  {
    return actDir;
  }

  void checkDir()
  {
    if (!inv) {
      if (gpio_get_level((gpio_num_t)_dirPin)) {
        cnt++;
        actDir = 1;
      } else {
        cnt--;
        actDir = -1;
      }
    } else {
      if (gpio_get_level((gpio_num_t)_dirPin)) {
        cnt--;
        actDir = -1;
      } else {
        cnt++;
        actDir = 1;
      }
    }
  }

  int absCnt()
  {
    return ((int)cnt < 0) ? -(int)cnt : cnt;
  }
#endif

private:
  static const int SPEED_WIN = 3; // Differenz ueber 3 Abtastwerte (3 ms)

  void clearHist()
  {
    for (int i = 0; i < SPEED_WIN; i++)
      _hist[i] = 0;
    _histIdx = 0;
  }

  int _dirPin, _intrPin;
  bool filtOn;
  Tp2OrdF *_filt;
  pcnt_unit_handle_t _unit;
  int _hist[SPEED_WIN];
  int _histIdx;
  float _raw;
  portMUX_TYPE _mux = portMUX_INITIALIZER_UNLOCKED;

public:
  bool inv;

#if 0 // ALT (GPIO-ISR)
  float actDir;
  int64_t _t1;
  uint32_t _runFlag;
  int igCnt;
  float z1, z2, z3;
  int cnt;
  uint32_t pw;
  float diff;
  int info;
#endif
};

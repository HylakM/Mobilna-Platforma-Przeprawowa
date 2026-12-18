#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>
#include <math.h>
#include <Preferences.h>
#include <Bluepad32.h>

Preferences pamiec;                 // trwaly zapis offsetow w NVS

#define LOG(...)  do { Serial.printf(__VA_ARGS__); } while(0)

// ---------------- STRUKTURY ----------------
struct SerwoKalib    { uint8_t kanal; uint16_t min, mid, max; bool odwroc; };
struct SilownikKalib { uint8_t kanal; uint16_t min, max; };
struct WynikKO       { float katBiodro, katKolano, dlugoscNogi; bool ok; };

// ---------------- I2C / PCA ----------------
#define I2C_SDA        21
#define I2C_SCL        22
#define ADR_SERWA      0x40
#define ADR_SILOWNIKI  0x43
#define PWM_FREQ       50

Adafruit_PWMServoDriver pwmSerwa(ADR_SERWA);
Adafruit_PWMServoDriver pwmSilownik(ADR_SILOWNIKI);

// ---------------- BEZPIECZNE GRANICE IMPULSU ----------------
const uint16_t IMPULS_MIN_US = 440;    // ponizej tego serwa gasna
const uint16_t IMPULS_MAX_US = 2720;   // powyzej tego czesc serw ignoruje ramke

// Przeliczenie mikrosekund na jednostki PCA przy obecnym PWM_FREQ
static inline uint16_t usNaJednostki(uint16_t us){
  return (uint16_t)lroundf(us * 4096.0f * (float)PWM_FREQ / 1000000.0f);
}

// Kazda wartosc trafiajaca na wyjscie przechodzi przez ten filtr
static inline uint16_t limitPWM(uint16_t v){
  return constrain(v, usNaJednostki(IMPULS_MIN_US), usNaJednostki(IMPULS_MAX_US));
}

// ---------------- INDEKSY NOG ----------------
enum { NOGA_FL = 0, NOGA_FR = 1, NOGA_BL = 2, NOGA_BR = 3 };
const char* nazwaNogi[4] = {"FL", "FR", "BL", "BR"};

// Pary po przekatnej - uzywane wszedzie tam, gdzie nie wolno ruszyc
// czterema silownikami naraz (chowanie, zmiana wysokosci).
#define MASKA_PARA_A  ((1 << NOGA_FL) | (1 << NOGA_BR))
#define MASKA_PARA_B  ((1 << NOGA_FR) | (1 << NOGA_BL))

// ---------------- KALIBRACJA SERW (PCA 0x40) ----------------
SerwoKalib serwoKalib[4][2] = {
  /* FL */ { {2, 76, 330, 569, false}, {3, 76, 325, 571, false} },
  /* FR */ { {0, 76, 335, 573, true }, {1, 76, 310, 570, true } },
  /* BL */ { {6, 76, 330, 573, false}, {7, 76, 327, 573, false} },
  /* BR */ { {4, 77, 329, 576, true }, {5, 76, 323, 573, true } }
};

// ---------------- KALIBRACJA SILOWNIKOW (PCA 0x43) ----------------
SilownikKalib silownikKalib[4] = {
  /* FL */ {1, 208, 407},
  /* FR */ {0, 208, 407},
  /* BL */ {3, 208, 407},
  /* BR */ {2, 208, 407}
};

// Zakres samego silownika (bez stopy)
const float skokSilownikaMin = 90.0f;
const float skokSilownikaMax = 132.0f;

// ---------------- OFFSET (TRYM) SILOWNIKOW ----------------
// Dodatni = noga dluzsza (robot wyzej na tej nodze).
float offsetGlobalny = 0.0f;                        // wspolny dla 4 nog [mm]
float offsetNogi[4]  = {-1.0f, 3.0f, -3.0f, -3.0f};   // FL, FR, BL, BR [mm]
float krokOffsetu    = 1.0f;
const float OFFSET_LIMIT = 25.0f;
int  wybranaNoga = -1;                    // -1 = wszystkie (offset globalny), 0..3 = konkretna

// FALSE = zawsze startujemy z wartosciami wpisanymi wyzej w kodzie.
// Ustaw na true, jesli chcesz, zeby offsety zapisane komenda 'z' nadpisywaly kod.
const bool UZYJ_PAMIECI = false;

// Strona nogi (do obrotu w miejscu): +1 = lewa, -1 = prawa
const float pozPoprzek[4] = { +1.0f, -1.0f, +1.0f, -1.0f };

// ---------------- ZEBATKI (PCA 0x40, kan. 8-9) ----------------
const uint8_t  KANAL_ZEBATKA_L = 8;
const uint8_t  KANAL_ZEBATKA_P = 9;
const uint16_t ZEBATKA_MIN = 92;    // 77 dawalo 376 us - ponizej progu serwa
const uint16_t ZEBATKA_MAX = 578;
uint16_t zebatkaL = (ZEBATKA_MIN + ZEBATKA_MAX) / 2;
uint16_t zebatkaP = (ZEBATKA_MIN + ZEBATKA_MAX) / 2;
// Oba serwa jada w TE SAMA strone (bez odwracania kierunku).
const int KROK_ZEBATKI = 5;               // ile jednostek PWM na jeden takt (20 ms)

// ---------------- GEOMETRIA ----------------
const float L1 = 25.85f;
const float L2 = 28.45f;
const float L3 = 20.15f;

const float wysokoscStopy  = 24.5f;
const float dlugoscNogiMin = skokSilownikaMin + wysokoscStopy;   // 116.5 mm
const float dlugoscNogiMax = skokSilownikaMax + wysokoscStopy;   // 158.5 mm

float dlugoscNogiStojaca = 145.0f;        // i tak nadpisane w setup() na maksimum
const float xStojaca = L2;
const float yStojaca = L3;
float zStojaca = L1 + dlugoscNogiStojaca;

// Po wlaczeniu robot wykonuje dokladnie te sama sekwencje co przycisk X:
// zjazd silownikow do konca (parami) + obrot nog do poziomu. Dzieki temu
// po kazdym starcie stan jest znany, niezaleznie od tego, jak robot lezal.
// Silowniki NIE sa wysuwane - robota podnosi sie potem recznie spustem RT.
const bool SCHOWAJ_PRZY_STARCIE = true;

// ---------------- SKLADANIE SILOWNIKOW ----------------
const float KAT_KOLANA_PIONOWO = 90.0f;
const float KAT_KOLANA_ZLOZONE = 10.0f;
#define DLUGOSC_ZLOZONA  dlugoscNogiMin

// Kolejnosc ruszania silownikow przy chowaniu/rozkladaniu.
// Cztery silowniki startujace jednoczesnie daja poczwórny prad rozruchowy
// i wybijaja bezpiecznik - dlatego domyslnie idziemy parami po przekatnej.
//   0 = wszystkie naraz (jak wczesniej, wymaga mocnego zasilania)
//   1 = pary po przekatnej: FL+BR, potem FR+BL   <- domyslne
//   2 = po jednej nodze: FL, BR, FR, BL (najmniejszy prad, najwolniej)
const uint8_t  SEKWENCJA_SKLADANIA   = 1;
// Przerwa miedzy grupami - czas na opadniecie pradu i uspokojenie zasilacza.
const uint16_t PRZERWA_MIEDZY_GRUPAMI = 500;   // [ms]

bool silownikiSchowane = false;

// ============================================================
//     TRAJEKTORIA - GOTOWE PUNKTY (ZNORMALIZOWANE)
// ============================================================
#define N_PKT 200

const float zPunkty[N_PKT] = {
  0.0, 0.064, 0.128, 0.191, 0.254, 0.315, 0.375, 0.434, 0.491, 0.546,
  0.598, 0.648, 0.696, 0.74, 0.782, 0.82, 0.855, 0.887, 0.914, 0.938,
  0.959, 0.975, 0.987, 0.995, 0.999, 0.999, 0.995, 0.987, 0.975, 0.959,
  0.938, 0.914, 0.887, 0.855, 0.82, 0.782, 0.74, 0.696, 0.648, 0.598,
  0.546, 0.491, 0.434, 0.375, 0.315, 0.254, 0.191, 0.128, 0.064, 0.0,
  0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
  0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
  0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
  0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
  0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
  0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
  0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
  0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
  0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
  0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
  0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
  0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
  0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
  0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
  0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0
};

const float xPunkty[N_PKT] = {
  -1.0, -0.959, -0.918, -0.878, -0.837, -0.796, -0.755, -0.714, -0.673, -0.633,
  -0.592, -0.551, -0.51, -0.469, -0.429, -0.388, -0.347, -0.306, -0.265, -0.224,
  -0.184, -0.143, -0.102, -0.061, -0.02, 0.02, 0.061, 0.102, 0.143, 0.184,
  0.224, 0.265, 0.306, 0.347, 0.388, 0.429, 0.469, 0.51, 0.551, 0.592,
  0.633, 0.673, 0.714, 0.755, 0.796, 0.837, 0.878, 0.918, 0.959, 1.0,
  1.0, 0.987, 0.973, 0.96, 0.946, 0.933, 0.919, 0.906, 0.893, 0.879,
  0.866, 0.852, 0.839, 0.826, 0.812, 0.799, 0.785, 0.772, 0.758, 0.745,
  0.732, 0.718, 0.705, 0.691, 0.678, 0.664, 0.651, 0.638, 0.624, 0.611,
  0.597, 0.584, 0.57, 0.557, 0.544, 0.53, 0.517, 0.503, 0.49, 0.477,
  0.463, 0.45, 0.436, 0.423, 0.409, 0.396, 0.383, 0.369, 0.356, 0.342,
  0.329, 0.315, 0.302, 0.289, 0.275, 0.262, 0.248, 0.235, 0.221, 0.208,
  0.195, 0.181, 0.168, 0.154, 0.141, 0.128, 0.114, 0.101, 0.087, 0.074,
  0.06, 0.047, 0.034, 0.02, 0.007, -0.007, -0.02, -0.034, -0.047, -0.06,
  -0.074, -0.087, -0.101, -0.114, -0.128, -0.141, -0.154, -0.168, -0.181, -0.195,
  -0.208, -0.221, -0.235, -0.248, -0.262, -0.275, -0.289, -0.302, -0.315, -0.329,
  -0.342, -0.356, -0.369, -0.383, -0.396, -0.409, -0.423, -0.436, -0.45, -0.463,
  -0.477, -0.49, -0.503, -0.517, -0.53, -0.544, -0.557, -0.57, -0.584, -0.597,
  -0.611, -0.624, -0.638, -0.651, -0.664, -0.678, -0.691, -0.705, -0.718, -0.732,
  -0.745, -0.758, -0.772, -0.785, -0.799, -0.812, -0.826, -0.839, -0.852, -0.866,
  -0.879, -0.893, -0.906, -0.919, -0.933, -0.946, -0.96, -0.973, -0.987, -1.0
};

// PRZESUNIECIE FAZOWE DLA KLUSU (Trot)
const int przesuniecieFazy[4] = { 0, 100, 100, 0 };   // FL, FR, BL, BR

// Skalowanie tablic na milimetry
float dlugoscKroku  = 40.0f;   // pelny zakres przod-tyl [mm]
float wysokoscKroku = 35.0f;   // maks. uniesienie stopy [mm]   <-- WARTOSC STARTOWA

// Czas jednej klatki. 40000 us * (200/4) = 2.00 s na cykl.   <-- WARTOSC STARTOWA
uint32_t okresKroku = 40000;   // [us] - nie schodzic ponizej 20000 przy PWM_FREQ 50
int krokTabeli = 4;            // musi dzielic 200 i 100: 1, 2, 4, 5, 10

bool chodzenie = false;
int aktualnyPunktGait = 0;

// ---------------- KIERUNEK JAZDY (z pada) ----------------
// skalaKroku[n]: -1 = ta noga popycha robota do tylu, +1 = do przodu, 0 = dreptanie.
// Jazda prosto  -> wszystkie takie same.
// Obrot w miejscu -> lewa strona +, prawa strona - (albo odwrotnie).
float skalaKroku[4] = {0.0f, 0.0f, 0.0f, 0.0f};
float celSkali[4]   = {0.0f, 0.0f, 0.0f, 0.0f};
const float SLEW_SKALI = 0.06f;    // maks. zmiana skali na klatke (plynny start/stop)

// Jesli robot jedzie w druga strone niz wychylenie galki - zmien na -1.0f
const float ZNAK_PRZODU = +1.0f;

// Odczyt trajektorii przeskalowanej do mm
static inline float trajX(int i){ return xPunkty[i] * (dlugoscKroku * 0.5f); }
static inline float trajZ(int i){ return zPunkty[i] * wysokoscKroku; }

// ============================================================
//     PAD - BLUEPAD32
// ============================================================
ControllerPtr kontroler = nullptr;

// Maski przyciskow Bluepad32.
// UWAGA: 8BitDo w trybie Switch/Nintendo ma zamienione A<->B i X<->Y.
// Jesli przyciski dzialaja "na krzyz", ustaw UKLAD_NINTENDO na true.
const bool UKLAD_NINTENDO = false;

#define BTN_POLUDNIE  0x0001   // A (Xbox)
#define BTN_WSCHOD    0x0002   // B (Xbox)
#define BTN_ZACHOD    0x0004   // X (Xbox)
#define BTN_POLNOC    0x0008   // Y (Xbox)
#define BTN_L1        0x0010
#define BTN_R1        0x0020
#define BTN_L2        0x0040
#define BTN_R2        0x0080

#define DP_GORA       0x01
#define DP_DOL        0x02
#define DP_PRAWO      0x04
#define DP_LEWO       0x08

float padGaz   = 0.0f;    // -1..1, lewa galka gora/dol
float padObrot = 0.0f;    // -1..1, prawa galka lewo/prawo (+ = w prawo)

const float MARTWA_STREFA_OSI = 0.15f;   // ulamek zakresu galki
const float PROG_RUCHU        = 0.18f;   // powyzej tego robot zaczyna chodzic
const int   PROG_SPUSTU       = 300;     // 0..1023, powyzej tego spust liczy sie jako wcisniety
// ---- PREDKOSC ZMIANY WYSOKOSCI ----
// Cztery silowniki ruszajace w tym samym takcie = poczworny prad rozruchowy
// i wybity bezpiecznik. Dwa srodki zaradcze, dzialajace razem:
//   1) mniejszy przyrost + dluzszy takt -> wolniejszy ruch, mniejszy prad,
//   2) naprzemienne pary po przekatnej  -> w danym takcie jedzie polowa nog.
// Rozjazd miedzy parami to jeden krok (0.25 mm), wiec korpus zostaje rowno.
const float    KROK_WYSOKOSCI    = 0.25f;  // mm na jeden takt
const uint16_t TAKT_WYSOKOSCI_MS = 40;     // ms miedzy taktami -> ok. 6 mm/s
const bool     NAPRZEMIENNE_PARY = true;   // false = wszystkie nogi naraz

uint16_t poprzednieBtn  = 0;
uint8_t  poprzedniDpad  = 0;
uint32_t ostatniTaktPada = 0;   // do akcji "trzymanych" (zebatki, wysokosc)
uint32_t ostatniTaktWysokosci = 0;  // wolniejszy takt dla spustow LT/RT
uint8_t  fazaWysokosci = 0;         // przelacznik par przy zmianie wysokosci
bool     wysokoscRuszala = false;   // czy trzeba wyrownac nogi po puszczeniu spustu

// ============================================================
//     FUNKCJE POMOCNICZE (PWM)
// ============================================================
uint16_t katNaPWM(const SerwoKalib &s, float kat){
  kat = constrain(kat, 0.0f, 180.0f);
  float pwm;
  if (kat <= 90.0f) pwm = s.min + (s.mid - s.min) * (kat / 90.0f);
  else              pwm = s.mid + (s.max - s.mid) * ((kat - 90.0f) / 90.0f);
  return limitPWM((uint16_t)lroundf(pwm));
}

uint16_t dlugoscNaPWM(const SilownikKalib &sil, float dl){
  dl = constrain(dl, dlugoscNogiMin, dlugoscNogiMax);
  float pwm = (float)sil.min + ((float)sil.max - (float)sil.min) *
              (dl - dlugoscNogiMin) / (dlugoscNogiMax - dlugoscNogiMin);
  return limitPWM((uint16_t)lroundf(pwm));
}

void ustawSerwoKat(uint8_t noga, uint8_t staw, float kat){
  const SerwoKalib &s = serwoKalib[noga][staw];
  float k = s.odwroc ? (180.0f - kat) : kat;
  pwmSerwa.setPWM(s.kanal, 0, katNaPWM(s, k));
}

// Offset reczny dokladany tutaj
void ustawSilownik(uint8_t noga, float dlugosc){
  const SilownikKalib &s = silownikKalib[noga];
  float dl = dlugosc + offsetGlobalny + offsetNogi[noga];
  pwmSilownik.setPWM(s.kanal, 0, dlugoscNaPWM(s, dl));
}

// Bez offsetow - uzywane przy skladaniu, zeby silownik naprawde dojechal do konca
void ustawSilownikSurowy(uint8_t noga, float dlugosc){
  const SilownikKalib &s = silownikKalib[noga];
  pwmSilownik.setPWM(s.kanal, 0, dlugoscNaPWM(s, dlugosc));
}

void ustawZebatki(){
  pwmSerwa.setPWM(KANAL_ZEBATKA_L, 0, limitPWM(zebatkaL));
  pwmSerwa.setPWM(KANAL_ZEBATKA_P, 0, limitPWM(zebatkaP));
}

// ============================================================
//     KINEMATYKA ODWROTNA (biodro liczone)
// ------------------------------------------------------------
//  Oznaczenia jak w pracy (rys. 3.2):
//  Widok z boku (x, z):   l4 = x - L2
//  Widok z przodu (y, z): l7 = y,       l6 = z - L1
//                         l5 = sqrt(l7^2 + l6^2) = sqrt(L3^2 + dxRzut^2)
//  dxRzut (d_r) - silownik rzutowany na plaszczyzne biodra
//  theta1 = alfa1 + alfa2 - 90,  alfa1 = atan(dxRzut/L3), alfa2 = atan(l7/l6)
//  theta2 = atan(l4 / dxRzut)
//  dx     = sqrt(l4^2 + dxRzut^2)
//  Dla y = yStojaca (= L3) wychodzi dokladnie: theta1 = 0, dxRzut = z - L1,
//  theta2 = atan(l4/dxRzut), dx = sqrt(l4^2 + dxRzut^2).
// ============================================================
bool obliczKO(float x, float y, float z, WynikKO &w){
  // --- widok z boku (x, z) ---
  float l4 = x - L2;                    // przod / tyl

  // --- widok z przodu (y, z) ---
  float l7 = y;
  float l6 = z - L1;
  float l5 = sqrtf(l7 * l7 + l6 * l6);  // od osi biodra do stopy

  if (l5 <= L3 + 0.5f){                 // stopa za blisko osi biodra - nieosiagalne
    w.katBiodro = 90.0f; w.katKolano = 90.0f;
    w.dlugoscNogi = dlugoscNogiMin; w.ok = false;
    return false;
  }

  float dxRzut = sqrtf(l5 * l5 - L3 * L3);

  float alfa1 = atan2f(dxRzut, L3);
  float alfa2 = atan2f(l7, l6);
  float theta1 = (alfa1 + alfa2) * RAD_TO_DEG - 90.0f;   // biodro
  float theta2 = atan2f(l4, dxRzut) * RAD_TO_DEG;        // kolano

  w.katBiodro   = 90.0f + theta1;
  w.katKolano   = 90.0f + theta2;
  w.dlugoscNogi = sqrtf(l4 * l4 + dxRzut * dxRzut);      // pelne dx silownika

  w.ok = (w.dlugoscNogi >= dlugoscNogiMin && w.dlugoscNogi <= dlugoscNogiMax &&
          w.katBiodro >= 0.0f && w.katBiodro <= 180.0f &&
          w.katKolano >= 0.0f && w.katKolano <= 180.0f);
  return w.ok;
}

void ruchNoga(uint8_t noga, float x, float y, float z){
  WynikKO w;
  obliczKO(x, y, z, w);
  ustawSerwoKat(noga, 0, w.katBiodro);
  ustawSerwoKat(noga, 1, w.katKolano);
  ustawSilownik(noga, w.dlugoscNogi);
}

// Skala kierunku wchodzi tutaj - to ona robi jazde w tyl i obrot w miejscu
void nogaNaPunkcie(uint8_t noga, int punkt){
  int i = punkt % N_PKT;
  ruchNoga(noga, xStojaca + trajX(i) * skalaKroku[noga], yStojaca, zStojaca - trajZ(i));
}

// ============================================================
//     POZYCJE I ANIMACJE STARTOWE
// ============================================================
void pozycjaStartowa(bool plynnie = false){
  if (silownikiSchowane) return;      // ze zlozonymi nogami nie stajemy

  if(!plynnie) {
    for (uint8_t n = 0; n < 4; n++) ruchNoga(n, xStojaca, yStojaca, zStojaca);
    return;
  }

  for (int k = 1; k <= 20; k++){
    float t = k / 20.0f;
    for (uint8_t n = 0; n < 4; n++){
      int i = (aktualnyPunktGait + przesuniecieFazy[n]) % N_PKT;
      float startX = xStojaca + trajX(i) * skalaKroku[n];
      float startZ = zStojaca - trajZ(i);

      float aktX = startX + (xStojaca - startX) * t;
      float aktZ = startZ + (zStojaca - startZ) * t;
      ruchNoga(n, aktX, yStojaca, aktZ);
    }
    delay(20);
  }
  for (uint8_t n = 0; n < 4; n++) skalaKroku[n] = 0.0f;
}

void przygotujDoChodu(){
  aktualnyPunktGait = 0;
  for (int k = 1; k <= 20; k++){
    float t = k / 20.0f;
    for (uint8_t n = 0; n < 4; n++){
      int i = przesuniecieFazy[n] % N_PKT;
      float celX = xStojaca + trajX(i) * skalaKroku[n];
      float celZ = zStojaca - trajZ(i);

      float aktX = xStojaca + (celX - xStojaca) * t;
      float aktZ = zStojaca + (celZ - zStojaca) * t;
      ruchNoga(n, aktX, yStojaca, aktZ);
    }
    delay(20);
  }
}

// ---- DWA ZESTAWY LIMITOW WYSOKOSCI ----
// Fizyczne: pelny skok silownika. Tyle wolno w postoju - robot moze polozyc
// sie do konca na ziemi albo wyprostowac na maksa.
float minWysokoscFiz(){ return dlugoscNogiMin; }
float maxWysokoscFiz(){ return dlugoscNogiMax; }

// Robocze: w chodzie noga potrzebuje zapasu w gore na uniesienie stopy
// (wysokoscKroku) i w dol na wydluzenie przy wykroku (dlugoscKroku/2).
float minWysokoscChodu(){ return dlugoscNogiMin + wysokoscKroku; }
float maxWysokoscChodu(){
  return sqrtf(dlugoscNogiMax * dlugoscNogiMax - powf(dlugoscKroku * 0.5f, 2.0f));
}

bool wysokoscNadajeSieDoChodu(){
  return (dlugoscNogiStojaca >= minWysokoscChodu() - 0.01f &&
          dlugoscNogiStojaca <= maxWysokoscChodu() + 0.01f);
}

// Ustawia wysokosc tylko wybranym nogom - reszta trzyma ostatnia wartosc PWM.
// Ze zlozonymi nogami nie ruszamy niczym: ruchNoga() ustawia kolano na 90 st.,
// wiec kazde wywolanie wyprostowaloby nogi bez ostrzezenia.
void ustawWysokoscNog(uint8_t maska, float z){
  if (silownikiSchowane) return;
  for (uint8_t n = 0; n < 4; n++)
    if (maska & (1 << n)) ruchNoga(n, xStojaca, yStojaca, z);
}

// Wolny, blokujacy przejazd do zadanej wysokosci. W kazdym takcie rusza
// tylko jedna para po przekatnej, wiec prad rozruchowy jest o polowe mniejszy.
void przejazdWysokosci(float cel){
  if (silownikiSchowane){ LOG("Nogi zlozone - najpierw rozloz je przyciskiem B.\n"); return; }
  cel = constrain(cel, minWysokoscFiz(), maxWysokoscFiz());
  float start = dlugoscNogiStojaca;
  float dystans = fabsf(cel - start);
  if (dystans < 0.01f){ dlugoscNogiStojaca = cel; zStojaca = L1 + cel; return; }

  int krokow = (int)ceilf(dystans / KROK_WYSOKOSCI);
  for (int k = 1; k <= krokow; k++){
    float dl = start + (cel - start) * (k / (float)krokow);
    zStojaca = L1 + dl;
    if (NAPRZEMIENNE_PARY) ustawWysokoscNog((k & 1) ? MASKA_PARA_A : MASKA_PARA_B, zStojaca);
    else                   ustawWysokoscNog(0b1111, zStojaca);
    delay(TAKT_WYSOKOSCI_MS);
  }
  dlugoscNogiStojaca = cel;
  zStojaca = L1 + cel;
  ustawWysokoscNog(0b1111, zStojaca);   // wyrownanie - ruch najwyzej o jeden krok
}

// Wjezdza plynnie w okno robocze tuz przed startem chodu.
// Bez tego przy niskiej pozie PWM byloby po cichu obcinane i noga
// "gubilaby" czesc trajektorii.
void dopasujWysokoscDoChodu(){
  float dol = minWysokoscChodu(), gora = maxWysokoscChodu();
  if (dol > gora){
    LOG("BLAD: krok %.1f mm i wysokosc kroku %.1f mm nie mieszcza sie w skoku silownika.\n",
        dlugoscKroku, wysokoscKroku);
    return;
  }
  if (wysokoscNadajeSieDoChodu()) return;

  float cel = constrain(dlugoscNogiStojaca, dol, gora);
  LOG("Wysokosc %.1f mm poza oknem chodu (%.1f-%.1f) - podjezdzam na %.1f mm\n",
      dlugoscNogiStojaca, dol, gora, cel);
  przejazdWysokosci(cel);
}

void ustawWysokosc(float nowa){
  chodzenie = false;
  przejazdWysokosci(nowa);
  LOG("Nowa wysokosc: %.1f mm\n", dlugoscNogiStojaca);
}

// Wersja nieblokujaca - do spustow LT/RT. Wolana raz na TAKT_WYSOKOSCI_MS,
// za kazdym razem rusza tylko jedna para po przekatnej.
// Zakres pelny: od calkowicie schowanego do calkowicie wysunietego silownika.
void wysokoscKrokowo(float delta){
  if (silownikiSchowane || chodzenie) return;
  float nowa = constrain(dlugoscNogiStojaca + delta, minWysokoscFiz(), maxWysokoscFiz());
  if (fabsf(nowa - dlugoscNogiStojaca) < 0.001f) return;
  dlugoscNogiStojaca = nowa;
  zStojaca = L1 + dlugoscNogiStojaca;

  if (NAPRZEMIENNE_PARY)
    ustawWysokoscNog((fazaWysokosci++ & 1) ? MASKA_PARA_A : MASKA_PARA_B, zStojaca);
  else
    ustawWysokoscNog(0b1111, zStojaca);
  wysokoscRuszala = true;
}

// ============================================================
//     SKLADANIE / ROZKLADANIE SILOWNIKOW
// ============================================================
// Ruszanie czterema silownikami naraz to poczwórny prad rozruchowy - stad
// przepalone bezpieczniki. Dlatego skladamy grupami, z przerwa na ostygniecie.
// Zwraca liczbe grup i wypelnia maski nog (bit 0 = FL, 1 = FR, 2 = BL, 3 = BR).
int grupySkladania(uint8_t *maski, const char **opisy){
  switch (SEKWENCJA_SKLADANIA){
    case 0:   // wszystkie naraz - stara wersja, tylko dla mocnego zasilania
      maski[0] = 0b1111;  opisy[0] = "wszystkie";
      return 1;
    case 2:   // po jednej nodze - najmniejszy prad, najdluzej trwa
      maski[0] = 1 << NOGA_FL;  opisy[0] = "FL";
      maski[1] = 1 << NOGA_BR;  opisy[1] = "BR";
      maski[2] = 1 << NOGA_FR;  opisy[2] = "FR";
      maski[3] = 1 << NOGA_BL;  opisy[3] = "BL";
      return 4;
    default:  // pary po przekatnej - kompromis: 2 silowniki naraz, robot stabilny
      maski[0] = (1 << NOGA_FL) | (1 << NOGA_BR);  opisy[0] = "FL + BR";
      maski[1] = (1 << NOGA_FR) | (1 << NOGA_BL);  opisy[1] = "FR + BL";
      return 2;
  }
}

// Przejazd silownikow wybranych nog z dl0 do dl1. Nogi spoza maski nie
// dostaja zadnej ramki - PCA9685 trzyma ich ostatnia wartosc, wiec stoja.
void przejazdSilownikow(uint8_t maska, float dl0, float dl1, int krokow, uint16_t opoznienie){
  for (int k = 0; k <= krokow; k++){
    float dl = dl0 + (dl1 - dl0) * (k / (float)krokow);
    for (uint8_t n = 0; n < 4; n++)
      if (maska & (1 << n)) ustawSilownikSurowy(n, dl);
    delay(opoznienie);
  }
}

// To samo dla serw kolan (obrot nogi z pionu do poziomu i z powrotem).
void przejazdKolan(uint8_t maska, float kat0, float kat1, int krokow, uint16_t opoznienie){
  for (int k = 0; k <= krokow; k++){
    float kat = kat0 + (kat1 - kat0) * (k / (float)krokow);
    for (uint8_t n = 0; n < 4; n++)
      if (maska & (1 << n)) ustawSerwoKat(n, 1, kat);
    delay(opoznienie);
  }
}

// wymus     = pomija sprawdzenie flagi (start: nie wiadomo, jak robot lezal)
// przezPion = nogi najpierw ida do pionu, potem kladzione. Przy starcie dajemy
//             false - nogi maja sie NIE otwierac, ida od razu w pozycje zlozona.
void schowajSilowniki(bool wymus = false, bool przezPion = true){
  if (silownikiSchowane && !wymus){ LOG("Silowniki juz schowane.\n"); return; }
  chodzenie = false;
  padGaz = padObrot = 0.0f;
  for (uint8_t n = 0; n < 4; n++) skalaKroku[n] = 0.0f;

  uint8_t maski[4]; const char *opisy[4];
  int ile = grupySkladania(maski, opisy);

  // Biodra zawsze na wprost. Kolana do pionu tylko wtedy, gdy chowamy
  // z pozycji roboczej - przy starcie nogi maja sie nie otwierac.
  for (uint8_t n = 0; n < 4; n++) ustawSerwoKat(n, 0, 90.0f);
  if (przezPion){
    for (uint8_t n = 0; n < 4; n++) ustawSerwoKat(n, 1, KAT_KOLANA_PIONOWO);
    delay(200);
  }

  LOG("Chowanie: 1) zjazd silownikow do konca (%d grup)...\n", ile);
  for (int g = 0; g < ile; g++){
    LOG("   grupa %d/%d: %s\n", g + 1, ile, opisy[g]);
    przejazdSilownikow(maski[g], dlugoscNogiStojaca, DLUGOSC_ZLOZONA, 40, 25);
    delay(PRZERWA_MIEDZY_GRUPAMI);
  }

  LOG("Chowanie: 2) ulozenie nog poziomo (%.0f st.)...\n", KAT_KOLANA_ZLOZONE);
  for (int g = 0; g < ile; g++){
    LOG("   grupa %d/%d: %s\n", g + 1, ile, opisy[g]);
    if (przezPion)
      przejazdKolan(maski[g], KAT_KOLANA_PIONOWO, KAT_KOLANA_ZLOZONE, 60, 20);
    else
      for (uint8_t n = 0; n < 4; n++)      // start: bez przelotu przez pion
        if (maski[g] & (1 << n)) ustawSerwoKat(n, 1, KAT_KOLANA_ZLOZONE);
    delay(PRZERWA_MIEDZY_GRUPAMI);
  }

  silownikiSchowane = true;
  LOG("Silowniki schowane (rownolegle do ziemi).\n");
}

// Sam obrot nog do pionu. Silowniki ZOSTAJA schowane - wysuwa sie je
// recznie spustami LT/RT, zeby nie ruszaly czterema naraz po rozlozeniu.
void przygotujSilowniki(){
  if (!silownikiSchowane){
    LOG("Silowniki juz w pozycji roboczej - tylko poprawiam poze.\n");
    pozycjaStartowa(false);
    return;
  }
  chodzenie = false;

  uint8_t maski[4]; const char *opisy[4];
  int ile = grupySkladania(maski, opisy);

  LOG("Przygotowanie: obrot nog do pionu (%d grup)...\n", ile);
  for (uint8_t n = 0; n < 4; n++) ustawSerwoKat(n, 0, 90.0f);
  for (int g = 0; g < ile; g++){
    LOG("   grupa %d/%d: %s\n", g + 1, ile, opisy[g]);
    przejazdKolan(maski[g], KAT_KOLANA_ZLOZONE, KAT_KOLANA_PIONOWO, 60, 20);
    delay(PRZERWA_MIEDZY_GRUPAMI);
  }

  silownikiSchowane = false;

  // Model wysokosci musi zgadzac sie z rzeczywistoscia: silowniki sa
  // nadal calkiem schowane, wiec od tej dlugosci startuje regulacja LT/RT.
  dlugoscNogiStojaca = DLUGOSC_ZLOZONA;
  zStojaca = L1 + dlugoscNogiStojaca;
  for (uint8_t n = 0; n < 4; n++) ustawSilownikSurowy(n, DLUGOSC_ZLOZONA);

  LOG("Nogi w pionie, silowniki schowane (%.1f mm). Podnies robota spustem RT.\n",
      dlugoscNogiStojaca);
}

// ============================================================
//     OBSLUGA OFFSETU SILOWNIKOW
// ============================================================
void pokazOffsety(){
  LOG("Offset globalny: %+.1f mm | FL %+.1f  FR %+.1f  BL %+.1f  BR %+.1f | krok %.1f mm\n",
      offsetGlobalny, offsetNogi[0], offsetNogi[1], offsetNogi[2], offsetNogi[3], krokOffsetu);
  LOG("Wybrany cel offsetu: %s\n", (wybranaNoga < 0) ? "WSZYSTKIE (globalny)" : nazwaNogi[wybranaNoga]);
}

void zmienOffset(float delta){
  if (wybranaNoga < 0)
    offsetGlobalny = constrain(offsetGlobalny + delta, -OFFSET_LIMIT, OFFSET_LIMIT);
  else
    offsetNogi[wybranaNoga] = constrain(offsetNogi[wybranaNoga] + delta, -OFFSET_LIMIT, OFFSET_LIMIT);

  for (uint8_t n = 0; n < 4; n++){
    float sum = offsetGlobalny + offsetNogi[n];
    float wPodporze = sqrtf(powf(dlugoscKroku * 0.5f, 2.0f) +
                            powf(dlugoscNogiStojaca, 2.0f)) + sum;
    float wLuku     = (dlugoscNogiStojaca - wysokoscKroku) + sum;
    if (wPodporze > dlugoscNogiMax)
      LOG("UWAGA %s: w podporze %.1f mm > max %.1f - PWM zostanie obciety\n",
          nazwaNogi[n], wPodporze, dlugoscNogiMax);
    if (wLuku < dlugoscNogiMin)
      LOG("UWAGA %s: na szczycie luku %.1f mm < min %.1f - PWM zostanie obciety\n",
          nazwaNogi[n], wLuku, dlugoscNogiMin);
  }

  if (!chodzenie) pozycjaStartowa(false);
  pokazOffsety();
}

void zapiszOffsety(){
  pamiec.begin("robot", false);
  pamiec.putBytes("offNogi", offsetNogi, sizeof(offsetNogi));
  pamiec.putFloat("offGlob", offsetGlobalny);
  pamiec.end();
  LOG("Offsety zapisane w pamieci.\n");
  LOG("Do wklejenia w kod: float offsetNogi[4] = {%.1ff, %.1ff, %.1ff, %.1ff};\n",
      offsetNogi[0], offsetNogi[1], offsetNogi[2], offsetNogi[3]);
}

void wczytajOffsety(){
  if (!UZYJ_PAMIECI){
    LOG("Offsety: wartosci wpisane w kodzie (pamiec pominieta).\n");
    return;
  }
  pamiec.begin("robot", true);
  bool sa = (pamiec.getBytesLength("offNogi") == sizeof(offsetNogi));
  if (sa){
    pamiec.getBytes("offNogi", offsetNogi, sizeof(offsetNogi));
    offsetGlobalny = pamiec.getFloat("offGlob", 0.0f);
  }
  pamiec.end();
  LOG("Offsety: %s\n", sa ? "wczytane z pamieci (nadpisaly kod)"
                          : "wartosci wpisane w kodzie");
}

void resetOffsetow(){
  offsetGlobalny = 0.0f;
  for (uint8_t n = 0; n < 4; n++) offsetNogi[n] = 0.0f;
  zapiszOffsety();
  if (!chodzenie) pozycjaStartowa(false);
  LOG("Offsety wyzerowane.\n");
}

// ============================================================
//     KONTROLA ZAKRESOW
// ============================================================
void sprawdzZakresy(bool cicho = false){
  float dol  = minWysokoscChodu();
  float gora = maxWysokoscChodu();

  if (!cicho)
    LOG("Noga: %.1f-%.1f mm | okno chodu: %.1f-%.1f mm (teraz %.1f)\n",
        dlugoscNogiMin, dlugoscNogiMax, dol, gora, dlugoscNogiStojaca);

  // Twardy limit - poza skok silownika nie wyjdziemy nigdy
  if (dlugoscNogiStojaca < minWysokoscFiz() || dlugoscNogiStojaca > maxWysokoscFiz()){
    dlugoscNogiStojaca = constrain(dlugoscNogiStojaca, minWysokoscFiz(), maxWysokoscFiz());
    zStojaca = L1 + dlugoscNogiStojaca;
    if (!chodzenie) pozycjaStartowa(false);
  }

  if (dol > gora){
    LOG("BLAD: krok %.1f mm i wysokosc kroku %.1f mm nie mieszcza sie w skoku silownika.\n",
        dlugoscKroku, wysokoscKroku);
    return;
  }

  // W postoju wolno stac poza oknem chodu - tylko informujemy.
  // Wjazd w okno nastapi automatycznie przy starcie chodu.
  if (!wysokoscNadajeSieDoChodu()){
    if (chodzenie) dopasujWysokoscDoChodu();
    else if (!cicho)
      LOG("Info: %.1f mm to poza oknem chodu - przy starcie chodu podjade na %.1f mm\n",
          dlugoscNogiStojaca, constrain(dlugoscNogiStojaca, dol, gora));
  }
}

// ============================================================
//     DIAGNOSTYKA
// ============================================================
float czasCyklu(){ return (okresKroku * (float)(N_PKT / krokTabeli)) / 1e6f; }

void przebiegTrajektorii(uint8_t maskaNog, const char* opis){
  LOG("Przebieg: %s\n", opis);
  for (uint8_t n = 0; n < 4; n++) skalaKroku[n] = 1.0f;   // testy zawsze "do przodu"
  for (int i = 0; i < N_PKT; i += krokTabeli){
    for (uint8_t n = 0; n < 4; n++){
      if (maskaNog & (1 << n)) nogaNaPunkcie(n, i);
      else                     ruchNoga(n, xStojaca, yStojaca, zStojaca);
    }
    delay(okresKroku / 1000);
  }
  for (uint8_t n = 0; n < 4; n++) skalaKroku[n] = 0.0f;
  pozycjaStartowa(false);
  delay(400);
}

void testPar(){
  if (silownikiSchowane){ LOG("Nogi zlozone - najpierw rozloz je przyciskiem B.\n"); return; }
  chodzenie = false;
  przebiegTrajektorii((1 << NOGA_FL) | (1 << NOGA_BR), "para A: FL + BR");
  delay(600);
  przebiegTrajektorii((1 << NOGA_FR) | (1 << NOGA_BL), "para B: FR + BL");
  LOG("Koniec testu par.\n");
}

void testNogi(){
  if (silownikiSchowane){ LOG("Nogi zlozone - najpierw rozloz je przyciskiem B.\n"); return; }
  chodzenie = false;
  if (wybranaNoga >= 0){
    przebiegTrajektorii(1 << wybranaNoga, nazwaNogi[wybranaNoga]);
  } else {
    for (uint8_t n = 0; n < 4; n++){
      przebiegTrajektorii(1 << n, nazwaNogi[n]);
      delay(500);
    }
  }
  LOG("Koniec testu nog.\n");
}

void testSilownikow(){
  if (silownikiSchowane){ LOG("Nogi zlozone - najpierw rozloz je przyciskiem B.\n"); return; }
  chodzenie = false;
  pozycjaStartowa(false);
  for (uint8_t n = 0; n < 4; n++){
    LOG("Silownik %s (kanal %u) - min -> max\n", nazwaNogi[n], silownikKalib[n].kanal);
    for (int k = 0; k <= 20; k++){
      float dl = dlugoscNogiMin + (dlugoscNogiMax - dlugoscNogiMin) * (k / 20.0f);
      ustawSilownik(n, dl);
      delay(60);
    }
    delay(400);
    ustawSilownik(n, dlugoscNogiStojaca);
    delay(600);
  }
  pozycjaStartowa(false);
  LOG("Koniec testu silownikow.\n");
}

// ============================================================
//     KOMENDY Z TERMINALA (USB)
// ============================================================
void pomoc(){
  LOG("\nKomendy (Klus, trajektoria tablicowa 200 pkt):\n");
  LOG("  s   = start/stop chodu (do przodu)\n");
  LOG("  p   = powrot do pozycji pionowej\n");
  LOG("  b   = rozlozenie nog do pionu (silowniki zostaja schowane)\n");
  LOG("  x   = schowanie silownikow (poziomo)\n");
  LOG("  k/K = dlugosc kroku (+/-)\n");
  LOG("  w/W = wysokosc kroku (+/-)\n");
  LOG("  h/H = wysokosc robota (+/-)\n");
  LOG("  +/- = czas klatki (min 20000 us przy PWM 50 Hz)\n");
  LOG("  f/F = krok tabeli 1/2/4/5/10 pkt na klatke (predkosc chodu)\n");
  LOG("  --- diagnostyka ---\n");
  LOG("  d   = test par po przekatnej (FL+BR, potem FR+BL)\n");
  LOG("  t   = test pojedynczej nogi (wg wyboru 'n')\n");
  LOG("  m   = test mapowania kanalow silownikow\n");
  LOG("  --- offset silownikow (reczny trym) ---\n");
  LOG("  n   = zmien cel offsetu (WSZYSTKIE -> FL -> FR -> BL -> BR)\n");
  LOG("  o/O = offset wybranego celu (+/-)\n");
  LOG("  j/J = krok offsetu (+/- 0.5 mm)\n");
  LOG("  r   = zeruj wszystkie offsety\n");
  LOG("  z   = zapisz offsety w pamieci\n");
  LOG("  i   = pokaz offsety\n");
  LOG("  ?   = ta lista\n");
  LOG("\nPad (8BitDo / Bluepad32):\n");
  LOG("  Lewa galka gora/dol   = jazda przod / tyl\n");
  LOG("  Prawa galka lewo/prawo= obrot w miejscu\n");
  LOG("  B = rozlozenie nog (potem podnies robota RT)  X = schowanie silownikow\n");
  LOG("  Dpad lewo/prawo = krotszy/dluzszy cykl\n");
  LOG("  Dpad gora/dol   = wieksza/mniejsza wysokosc kroku\n");
  LOG("  LB/RB = zebatki (kan. 8 i 9), oba serwa w te sama strone\n");
  LOG("  LT/RT = nizej / wyzej (wysokosc podstawowa)\n");
}

void obsluzKomendy(){
  int c = -1;
  if (Serial.available()) c = Serial.read();
  if (c < 0) return;

  switch (c){
    case 's':
      if (silownikiSchowane){ LOG("Nogi zlozone - najpierw rozloz je przyciskiem B ('b').\n"); break; }
      chodzenie = !chodzenie;
      if (chodzenie) {
        LOG("Chod START\n");
        for (uint8_t n = 0; n < 4; n++) skalaKroku[n] = celSkali[n] = ZNAK_PRZODU;
        dopasujWysokoscDoChodu();
        przygotujDoChodu();
      } else { LOG("Chod STOP\n"); pozycjaStartowa(true); }
      break;

    case 'p':
      chodzenie = false;
      LOG("Pozycja pionowa.\n");
      pozycjaStartowa(true);
      break;

    case 'b': przygotujSilowniki(); break;
    case 'x': schowajSilowniki();   break;

    case '?': pomoc(); break;

    case 'k': dlugoscKroku += 5.0f; LOG("Krok = %.1f mm\n", dlugoscKroku); sprawdzZakresy(); break;
    case 'K': if(dlugoscKroku > 5.0f) dlugoscKroku -= 5.0f; LOG("Krok = %.1f mm\n", dlugoscKroku); sprawdzZakresy(); break;

    case 'w': wysokoscKroku += 5.0f; LOG("Wysokosc kroku = %.1f mm\n", wysokoscKroku); sprawdzZakresy(); break;
    case 'W': if(wysokoscKroku > 5.0f) wysokoscKroku -= 5.0f; LOG("Wysokosc kroku = %.1f mm\n", wysokoscKroku); sprawdzZakresy(); break;

    case 'h': ustawWysokosc(dlugoscNogiStojaca + 5.0f); break;   // blokowane przy zlozonych nogach
    case 'H': ustawWysokosc(dlugoscNogiStojaca - 5.0f); break;

    case '+':
      okresKroku += 5000;
      LOG("Klatka = %lu us, cykl = %.2f s\n", okresKroku, czasCyklu());
      break;
    case '-':
      if (okresKroku > 20000) okresKroku -= 5000;
      else LOG("Uwaga: 20000 us to minimum przy PWM_FREQ = 50 Hz.\n");
      LOG("Klatka = %lu us, cykl = %.2f s\n", okresKroku, czasCyklu());
      break;

    case 'f': {
      const int dozwolone[5] = {1, 2, 4, 5, 10};
      for (int j = 0; j < 5; j++) if (dozwolone[j] > krokTabeli) { krokTabeli = dozwolone[j]; break; }
      aktualnyPunktGait -= aktualnyPunktGait % krokTabeli;
      LOG("Krok tabeli = %d pkt, cykl = %.2f s\n", krokTabeli, czasCyklu());
      break;
    }
    case 'F': {
      const int dozwolone[5] = {10, 5, 4, 2, 1};
      for (int j = 0; j < 5; j++) if (dozwolone[j] < krokTabeli) { krokTabeli = dozwolone[j]; break; }
      aktualnyPunktGait -= aktualnyPunktGait % krokTabeli;
      LOG("Krok tabeli = %d pkt, cykl = %.2f s\n", krokTabeli, czasCyklu());
      break;
    }

    case 'd': testPar(); break;
    case 't': testNogi(); break;
    case 'm': testSilownikow(); break;

    case 'n':
      wybranaNoga++;
      if (wybranaNoga > 3) wybranaNoga = -1;
      pokazOffsety();
      break;

    case 'o': zmienOffset(+krokOffsetu); break;
    case 'O': zmienOffset(-krokOffsetu); break;

    case 'j': krokOffsetu = constrain(krokOffsetu + 0.5f, 0.5f, 10.0f); LOG("Krok offsetu = %.1f mm\n", krokOffsetu); break;
    case 'J': krokOffsetu = constrain(krokOffsetu - 0.5f, 0.5f, 10.0f); LOG("Krok offsetu = %.1f mm\n", krokOffsetu); break;

    case 'r': resetOffsetow(); break;
    case 'z': zapiszOffsety(); break;

    case 'i': pokazOffsety(); break;
  }
}

// ============================================================
//     PAD - CALLBACKI I OBSLUGA
// ============================================================
void padPodlaczony(ControllerPtr ctl){
  if (kontroler == nullptr){
    kontroler = ctl;
    ControllerProperties p = ctl->getProperties();
    LOG("Pad podlaczony: model %s, VID/PID %04x:%04x\n",
        ctl->getModelName().c_str(), p.vendor_id, p.product_id);
    ctl->setColorLED(0, 0, 64);     // ignorowane przez pady bez LED
  } else {
    LOG("Drugi pad odrzucony - obslugujemy tylko jeden.\n");
  }
}

void padOdlaczony(ControllerPtr ctl){
  if (kontroler == ctl){
    kontroler = nullptr;
    padGaz = padObrot = 0.0f;
    for (uint8_t n = 0; n < 4; n++) celSkali[n] = 0.0f;
    LOG("Pad odlaczony - zatrzymuje robota.\n");
    if (chodzenie){ chodzenie = false; pozycjaStartowa(true); }
  }
}

// Zamiana surowej osi (-512..511) na -1..1 z martwa strefa
float os(int32_t wartosc){
  float v = wartosc / 512.0f;
  if (fabsf(v) < MARTWA_STREFA_OSI) return 0.0f;
  // przeskalowanie, zeby zaraz za martwa strefa zaczynac od zera
  float znak = (v > 0) ? 1.0f : -1.0f;
  return znak * (fabsf(v) - MARTWA_STREFA_OSI) / (1.0f - MARTWA_STREFA_OSI);
}

// LB / RB: zebatki (kan. 8 i 9) - oba serwa w te sama strone.
// Jesli maja jechac przeciwnie, zmien ZNAK_ZEBATKI_P na -1.
// Dziala takze przy zlozonych nogach - zebatki nie maja z nimi nic wspolnego.
void obsluzZebatki(uint16_t btn){
  uint32_t teraz = millis();
  if ((uint32_t)(teraz - ostatniTaktPada) < 20) return;
  ostatniTaktPada = teraz;

  bool lb = btn & BTN_L1;
  bool rb = btn & BTN_R1;
  if (lb == rb) return;

  const int ZNAK_ZEBATKI_P = +1;
  int d = lb ? +KROK_ZEBATKI : -KROK_ZEBATKI;
  zebatkaL = constrain((int)zebatkaL + d, (int)ZEBATKA_MIN, (int)ZEBATKA_MAX);
  zebatkaP = constrain((int)zebatkaP + d * ZNAK_ZEBATKI_P, (int)ZEBATKA_MIN, (int)ZEBATKA_MAX);
  ustawZebatki();
}

void obsluzPada(){
  BP32.update();
  if (kontroler == nullptr || !kontroler->isConnected()) return;

  uint16_t btn  = kontroler->buttons();
  uint8_t  dpad = kontroler->dpad();

  // Ewentualna zamiana ukladu Nintendo <-> Xbox
  uint16_t bB, bX;
  if (UKLAD_NINTENDO){
    bB = BTN_POLUDNIE; bX = BTN_POLNOC;
  } else {
    bB = BTN_WSCHOD; bX = BTN_ZACHOD;
  }

  uint16_t nowe   = btn  & ~poprzednieBtn;    // zbocze narastajace
  uint8_t  noweDp = dpad & ~poprzedniDpad;
  poprzednieBtn = btn;
  poprzedniDpad = dpad;

  // ---------- NOGI ZLOZONE: dziala tylko B oraz LB/RB ----------
  // Wszystko inne jest zablokowane, bo kazda proba ruchu przeszlaby przez
  // ruchNoga(), ktore ustawia kolano na 90 st. i wyprostowaloby nogi.
  if (silownikiSchowane){
    padGaz = padObrot = 0.0f;
    for (uint8_t n = 0; n < 4; n++) celSkali[n] = skalaKroku[n] = 0.0f;
    if (nowe & bB) przygotujSilowniki();
    else if (nowe & bX)
      LOG("Nogi zlozone - najpierw rozloz je przyciskiem B.\n");
    obsluzZebatki(btn);
    return;
  }

  // ---------- GALKI: jazda i obrot ----------
  padGaz   = -os(kontroler->axisY());     // galka w gore = do przodu
  padObrot =  os(kontroler->axisRX());    // w prawo = obrot w prawo


  // ---------- B / X: przygotowanie / schowanie silownikow ----------
  if (nowe & bB) przygotujSilowniki();
  if (nowe & bX) schowajSilowniki();

  // ---------- D-pad: cykl i wysokosc kroku ----------
  if (noweDp & DP_LEWO){
    if (okresKroku > 20000) okresKroku -= 5000;
    else LOG("Uwaga: 20000 us to minimum przy PWM_FREQ = 50 Hz.\n");
    LOG("Klatka = %lu us, cykl = %.2f s\n", okresKroku, czasCyklu());
  }
  if (noweDp & DP_PRAWO){
    okresKroku += 5000;
    LOG("Klatka = %lu us, cykl = %.2f s\n", okresKroku, czasCyklu());
  }
  if (noweDp & DP_GORA){
    wysokoscKroku += 5.0f;
    LOG("Wysokosc kroku = %.1f mm\n", wysokoscKroku);
    sprawdzZakresy(true);
  }
  if (noweDp & DP_DOL){
    if (wysokoscKroku > 5.0f) wysokoscKroku -= 5.0f;
    LOG("Wysokosc kroku = %.1f mm\n", wysokoscKroku);
    sprawdzZakresy(true);
  }

  // ---------- Akcje trzymane ----------
  obsluzZebatki(btn);
  uint32_t teraz = millis();

  // LT / RT: wysokosc podstawowa robota (spusty analogowe lub cyfrowe).
  // Wlasny, wolniejszy takt - zmiana wysokosci rusza silownikami, wiec
  // musi byc duzo wolniejsza niz obrot zebatek.
  // Pelny zakres: RT do konca = silownik calkiem wysuniety,
  //               LT do konca = silownik calkiem schowany (robot na ziemi).
  int lt = kontroler->brake();      // 0..1023
  int rt = kontroler->throttle();   // 0..1023
  if (lt == 0 && (btn & BTN_L2)) lt = 1023;
  if (rt == 0 && (btn & BTN_R2)) rt = 1023;

  bool wGore = (rt > PROG_SPUSTU && lt <= PROG_SPUSTU);
  bool wDol  = (lt > PROG_SPUSTU && rt <= PROG_SPUSTU);

  if (wGore || wDol){
    if ((uint32_t)(teraz - ostatniTaktWysokosci) >= TAKT_WYSOKOSCI_MS){
      ostatniTaktWysokosci = teraz;
      wysokoscKrokowo(wGore ? +KROK_WYSOKOSCI : -KROK_WYSOKOSCI);
    }
  } else if (wysokoscRuszala){
    // Spust puszczony - para, ktora zostala krok w tyle, dostaje wyrownanie
    wysokoscRuszala = false;
    if (!chodzenie) ustawWysokoscNog(0b1111, zStojaca);
    LOG("Wysokosc = %.1f mm\n", dlugoscNogiStojaca);
  }
}

// Zbiorcza obsluga wejsc - wolana takze w petli oczekiwania na klatke
void obsluzWejscia(){
  obsluzKomendy();
  obsluzPada();
}

// Zamiana gazu i obrotu na docelowe skale poszczegolnych nog
void policzSkaleKierunku(){
  for (uint8_t n = 0; n < 4; n++){
    float s = padGaz + padObrot * pozPoprzek[n];
    celSkali[n] = ZNAK_PRZODU * constrain(s, -1.0f, 1.0f);
  }
}

void wygladzSkale(){
  for (uint8_t n = 0; n < 4; n++){
    float d = celSkali[n] - skalaKroku[n];
    skalaKroku[n] += constrain(d, -SLEW_SKALI, SLEW_SKALI);
  }
}

// ============================================================
//     SETUP
// ============================================================
void setup(){
  Serial.begin(115200);
  delay(2000);
  LOG("\n--- START ROBOTA (Klus + pad Bluepad32) ---\n");

  Wire.begin(I2C_SDA, I2C_SCL);
  Wire.setClock(400000);

  pwmSerwa.begin();    pwmSerwa.setPWMFreq(PWM_FREQ);
  pwmSilownik.begin(); pwmSilownik.setPWMFreq(PWM_FREQ);
  delay(100);

  LOG("Limit impulsu: %u-%u us => jednostki PCA %u-%u (przy %d Hz)\n",
      IMPULS_MIN_US, IMPULS_MAX_US,
      usNaJednostki(IMPULS_MIN_US), usNaJednostki(IMPULS_MAX_US), PWM_FREQ);

  ustawZebatki();

  // ---- Bluepad32 ----
  LOG("Bluepad32 firmware: %s\n", BP32.firmwareVersion());
  BP32.setup(&padPodlaczony, &padOdlaczony);
  BP32.enableVirtualDevice(false);
  // Odkomentuj JEDNORAZOWO, jesli pad nie chce sie polaczyc i trzeba
  // wyczyscic zapamietane klucze parowania:
  // BP32.forgetBluetoothKeys();

  wczytajOffsety();
  pokazOffsety();

  // ---- STAN STARTOWY ----
  // Model wysokosci ustawiamy na "calkiem schowane" ZANIM ruszymy silownikami.
  // Dzieki temu rampa w schowajSilowniki() nie zaczyna od wysunietej dlugosci,
  // tylko od razu celuje w minimum - zaden silownik nie jedzie w gore.
  dlugoscNogiStojaca = DLUGOSC_ZLOZONA;
  zStojaca = L1 + dlugoscNogiStojaca;

  if (SCHOWAJ_PRZY_STARCIE){
    LOG("Start: sekwencja chowania (jak przycisk X)...\n");
    silownikiSchowane = false;      // zeby sekwencja na pewno sie wykonala
    schowajSilowniki(true, false);   // false = bez przelotu przez pion
  } else {
    silownikiSchowane = true;
    for (uint8_t n = 0; n < 4; n++){
      ustawSerwoKat(n, 0, 90.0f);
      ustawSerwoKat(n, 1, KAT_KOLANA_ZLOZONE);
      ustawSilownikSurowy(n, DLUGOSC_ZLOZONA);
    }
  }

  sprawdzZakresy();

  LOG("Gotowy. Nogi zlozone, silowniki schowane (%.1f mm).\n", dlugoscNogiStojaca);
  LOG("Rozloz nogi przyciskiem B, potem podnies robota spustem RT.\n");
  LOG("Cykl = %.2f s, wysokosc kroku = %.1f mm\n", czasCyklu(), wysokoscKroku);
  pomoc();
}

// ============================================================
//     LOOP
// ============================================================
void loop(){
  obsluzWejscia();

  policzSkaleKierunku();

  // Czy pad zada ruchu?
  float zadanie = max(fabsf(padGaz), fabsf(padObrot));
  bool chceIsc = (zadanie > PROG_RUCHU) && !silownikiSchowane;

  if (chceIsc && !chodzenie){
    LOG("Chod START (gaz %.2f, obrot %.2f)\n", padGaz, padObrot);
    wygladzSkale();
    chodzenie = true;
    dopasujWysokoscDoChodu();
    przygotujDoChodu();
  } else if (!chceIsc && chodzenie && kontroler != nullptr){
    // Stop tylko wtedy, gdy chod byl wywolany padem; komenda 's' dziala niezaleznie
    bool zPada = false;
    for (uint8_t n = 0; n < 4; n++) if (fabsf(celSkali[n]) > 0.001f) zPada = true;
    if (!zPada){
      LOG("Chod STOP (galki w spoczynku)\n");
      chodzenie = false;
      pozycjaStartowa(true);
    }
  }

  if (silownikiSchowane) return;   // ze zlozonymi nogami nic wiecej nie robimy

  if (!chodzenie) return;

  uint32_t start = micros();

  wygladzSkale();

  for (uint8_t n = 0; n < 4; n++) {
    nogaNaPunkcie(n, aktualnyPunktGait + przesuniecieFazy[n]);
  }

  aktualnyPunktGait = (aktualnyPunktGait + krokTabeli) % N_PKT;

  while ((uint32_t)(micros() - start) < okresKroku) {
    obsluzWejscia();
    if (!chodzenie) break;
  }
}
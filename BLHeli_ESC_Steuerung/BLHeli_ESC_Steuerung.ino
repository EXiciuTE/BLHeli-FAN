/*
 * BLHeli_S ESC-Steuerung mit Arduino Uno
 * ---------------------------------------
 * Protokoll: Standard-PWM ("PPM"/Servo-Signal), 1000..2000 µs Pulsbreite.
 * BLHeli_S erkennt dieses Signal automatisch (genau wie Oneshot125/DShot).
 *
 * Ablauf im ESC (BLHeli_S):
 *   1. Nach dem Einschalten: Signal-Erkennung -> 3 Pieptöne (Power-up)
 *   2. Der ESC "armt" erst, wenn er eine Weile ein NULL-Gas-Signal
 *      (Puls <= Min-Throttle, hier 1000 µs) empfängt -> 1 tiefer + 1 hoher Piepton
 *   3. Danach folgt der Motor dem Gas-Signal.
 *   Kommt KEIN Signal, piept der ESC nur periodisch und bleibt gesperrt.
 *
 * Verdrahtung:
 *   Pin 9  -> ESC Signal (weißes/gelbes Kabel)
 *   GND    -> ESC GND (Masse MUSS verbunden sein!)
 *   A0     -> Schleifer des Potentiometers (Enden an 5V und GND)
 *   Pin 2  -> Schalter gegen GND (interner Pull-up, geschlossen = SCHARF)
 *   Das ESC wird separat aus dem Akku/Netzteil versorgt.
 *
 * Sicherheit:
 *   - Schalter AUS          -> immer 1000 µs (Motor steht, ESC bleibt aber "armed")
 *   - Schalter EIN          -> Motor läuft erst, wenn das Poti vorher einmal
 *                              auf Null stand (kein Hochdrehen beim Einschalten!)
 *   PROPELLER BEIM TESTEN ABNEHMEN!
 */

// ---------------- Konfiguration ----------------
const uint8_t  PIN_ESC        = 9;     // Timer1 OC1A – nicht ändern (Hardware-PWM)
const uint8_t  PIN_POTI       = A0;
const uint8_t  PIN_SCHALTER   = 2;

const uint16_t PULS_MIN_US    = 1000;  // Null-Gas / Stopp
const uint16_t PULS_MAX_US    = 2000;  // Vollgas
const uint16_t PULS_START_US  = 1060;  // kleinste Laufwert-Pulsbreite (unterhalb steht der Motor)
const uint16_t PWM_FREQ_HZ    = 400;   // Update-Rate (BLHeli_S verträgt bis ~500 Hz bei 2 ms Pulsen)

const uint16_t POTI_NULL_SCHWELLE = 20;   // ADC-Wert, ab dem "Poti auf Null" gilt
const uint16_t ARM_ZEIT_MS        = 3000; // Null-Signal nach Power-up, damit der ESC armt
const uint8_t  ENTPRELL_MS        = 30;

// ---------------- Zustand ----------------
enum Zustand { ESC_INIT, GESPERRT, WARTE_AUF_NULL, SCHARF };
Zustand zustand = ESC_INIT;

unsigned long startZeit = 0;
bool schalterStabil = false;
bool schalterLetzt  = false;
unsigned long schalterWechsel = 0;

// ---------------- Timer1 Hardware-PWM ----------------
// Prescaler 8 -> 16 MHz / 8 = 2 MHz -> 0,5 µs Auflösung
void pwmInit() {
  pinMode(PIN_ESC, OUTPUT);
  TCCR1A = 0;
  TCCR1B = 0;
  TCNT1  = 0;
  ICR1   = (uint16_t)(2000000UL / PWM_FREQ_HZ) - 1;   // Periode
  OCR1A  = PULS_MIN_US * 2;                           // Start mit Null-Gas
  // Fast PWM, TOP = ICR1 (Mode 14), nicht-invertierend auf OC1A (Pin 9)
  TCCR1A = _BV(COM1A1) | _BV(WGM11);
  TCCR1B = _BV(WGM13)  | _BV(WGM12) | _BV(CS11);
}

void setzePuls(uint16_t us) {
  us = constrain(us, PULS_MIN_US, PULS_MAX_US);
  uint16_t ticks = us * 2;
  noInterrupts();          // 16-Bit-Register atomar schreiben
  OCR1A = ticks;
  interrupts();
}

// ---------------- Eingänge ----------------
bool leseSchalter() {
  bool roh = (digitalRead(PIN_SCHALTER) == LOW);   // geschlossen = LOW = EIN
  if (roh != schalterLetzt) {
    schalterLetzt = roh;
    schalterWechsel = millis();
  }
  if (millis() - schalterWechsel > ENTPRELL_MS) {
    schalterStabil = roh;
  }
  return schalterStabil;
}

uint16_t lesePoti() {
  // leicht glätten
  static uint16_t gefiltert = 0;
  uint16_t roh = analogRead(PIN_POTI);
  gefiltert = (gefiltert * 3 + roh) / 4;
  return gefiltert;
}

uint16_t potiZuPuls(uint16_t adc) {
  if (adc < POTI_NULL_SCHWELLE) return PULS_MIN_US;   // Totzone -> Stopp
  return map(adc, POTI_NULL_SCHWELLE, 1023, PULS_START_US, PULS_MAX_US);
}

// ---------------- Setup / Loop ----------------
void setup() {
  pinMode(PIN_SCHALTER, INPUT_PULLUP);
  pinMode(LED_BUILTIN, OUTPUT);
  Serial.begin(115200);

  pwmInit();               // sofort Null-Gas ausgeben, damit der ESC das Signal erkennt
  startZeit = millis();
  Serial.println(F("BLHeli_S Steuerung gestartet - sende Null-Gas zum Armen..."));
}

void loop() {
  bool     schalter = leseSchalter();
  uint16_t poti     = lesePoti();
  uint16_t puls     = PULS_MIN_US;

  switch (zustand) {
    case ESC_INIT:
      // ESC benötigt nach dem Einschalten einige Sekunden konstantes Null-Signal
      if (millis() - startZeit >= ARM_ZEIT_MS) {
        zustand = GESPERRT;
        Serial.println(F("ESC initialisiert (Arming-Töne sollten erklungen sein)."));
      }
      break;

    case GESPERRT:
      if (schalter) {
        zustand = WARTE_AUF_NULL;
        Serial.println(F("Schalter EIN - Poti bitte auf Null drehen."));
      }
      break;

    case WARTE_AUF_NULL:
      if (!schalter) {
        zustand = GESPERRT;
      } else if (poti < POTI_NULL_SCHWELLE) {
        zustand = SCHARF;
        Serial.println(F("SCHARF - Motor folgt dem Poti."));
      }
      break;

    case SCHARF:
      if (!schalter) {
        zustand = GESPERRT;
        Serial.println(F("Schalter AUS - Motor gestoppt."));
      } else {
        puls = potiZuPuls(poti);
      }
      break;
  }

  setzePuls(puls);

  // LED: an = scharf, blinkend = wartet auf Poti-Null, aus = gesperrt
  if (zustand == SCHARF)               digitalWrite(LED_BUILTIN, HIGH);
  else if (zustand == WARTE_AUF_NULL)  digitalWrite(LED_BUILTIN, (millis() / 200) % 2);
  else                                 digitalWrite(LED_BUILTIN, LOW);

  // Debug-Ausgabe alle 250 ms
  static unsigned long letzteAusgabe = 0;
  if (millis() - letzteAusgabe > 250) {
    letzteAusgabe = millis();
    Serial.print(F("Zustand=")); Serial.print(zustand);
    Serial.print(F("  Poti="));  Serial.print(poti);
    Serial.print(F("  Puls="));  Serial.print(puls);
    Serial.println(F(" us"));
  }

  delay(2);
}

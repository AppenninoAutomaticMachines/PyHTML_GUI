/* LIBRARIES */
#include <SoftwareSerial.h>
#include <OneWire.h>
#include <DallasTemperature.h>
#include <Wire.h>
#include <ProfiloLibrary.h>
#include <DHT.h>
#include "HX711.h"
#include <string.h>
#include <stdlib.h>
#include <stdarg.h>
#include <math.h>
#include <stdint.h>

/* ============================================================================
   PROTEZIONE SUI PIN NON ESISTENTI SULLA SCHEDA IN USO

   Questo sketch è scritto per un Arduino MEGA e usa i pin 22..45 per relè,
   induttori, sensori e segnalazioni. Su un UNO esistono solo i pin 0..19.

   digitalWrite() del core AVR NON controlla il range: indicizza tabelle in
   PROGMEM dimensionate su NUM_DIGITAL_PINS e, con un pin fuori scala, ricava un
   puntatore casuale e ci scrive dentro. Il caso HIGH esegue *out |= bit, quindi
   ACCENDE un bit in una locazione arbitraria (registro di I/O, stack pointer,
   variabili): la scheda si corrompe e riparte. Il caso LOW esegue *out &= ~bit,
   che sulla stessa locazione il più delle volte non cambia nulla.

   È esattamente l'asimmetria osservata: @<HTR01, True># riavvia la scheda ogni
   volta, @<HTR01, False># non lo fa mai, e PWM01 (pin 13, valido anche su UNO)
   non ha mai dato problemi.

   Con questi wrapper, su una scheda piccola i pin inesistenti vengono ignorati
   invece di corrompere la memoria: la simulazione su UNO gira senza danni e sul
   Mega il comportamento resta identico a prima.
   ============================================================================ */
inline bool pinExistsOnThisBoard(uint8_t pin) {
  return pin < NUM_DIGITAL_PINS;
}

inline void safePinMode(uint8_t pin, uint8_t mode) {
  if (!pinExistsOnThisBoard(pin)) return;
  pinMode(pin, mode);
}

inline void safeDigitalWrite(uint8_t pin, uint8_t val) {
  if (!pinExistsOnThisBoard(pin)) return;
  digitalWrite(pin, val);
}

inline int safeDigitalRead(uint8_t pin) {
  if (!pinExistsOnThisBoard(pin)) return LOW;
  return digitalRead(pin);
}

inline void safeAnalogWrite(uint8_t pin, int val) {
  if (!pinExistsOnThisBoard(pin)) return;
  analogWrite(pin, val);
}

/* Da qui in poi le chiamate del resto dello sketch passano dai wrapper.
   Le macro sono definite DOPO le funzioni, così i wrapper chiamano le versioni
   vere del core e non se stessi. */
#define pinMode(p, m)      safePinMode((p), (m))
#define digitalWrite(p, v) safeDigitalWrite((p), (v))
#define digitalRead(p)     safeDigitalRead((p))
#define analogWrite(p, v)  safeAnalogWrite((p), (v))

#if NUM_DIGITAL_PINS < 46
#warning "Scheda con meno di 46 pin (es. Arduino UNO): rele', induttori e segnalazioni sui pin 22..45 sono INERTI. Va bene per la simulazione, NON per la macchina reale, che richiede un Mega."
#endif

/* General CONSTANTS */
#ifndef SIMULATION
#define SIMULATION false  // Set to 'true' to run without hardware (all sensor values are simulated)
#endif
#define SERIAL_PRINT_CHECK false
#define SERIAL_SPEED 115200
#define NUMBER_OF_TEMPERATURES_SENSORS_ON_ONE_WIRE_BUS 4 //sensori di temperatura
#define DEFAULT_DEBOUNCE_TIME 25 //ms
#define ENABLE_HEATER true
#define ENABLE_HUMIDIFIER true
#define ENABLE_WATER_ELECTROVALVE true
#define TEMPERATURE_PRECISION 12 // DS18B20 digital termometer provides 9-bit to 12-bit Celsius temperature measurements
#define NUMBER_OF_MACHINE_SIGNALS 3
#if !defined(DEVICE_DISCONNECTED)
#define DEVICE_DISCONNECTED -127
#endif
#define DEVICE_ERROR 85
#define DC_MOTOR_ACTIVATED true

/* Simulation constants */
#define SIM_SENSOR_MS  500UL   // sensor-update cadence in simulation [ms]
#define SIM_TRAVEL_MS 4000UL   // simulated motor travel time to reach an end stop [ms]

/* ARDUINO MEGA PWM from 0 - 13 + 0 and 1 tx and rx in case of serial communication is needed */
/* PIN ARDUINO */
#define DHT_PIN 24   //Pin a cui è connesso il sensore
#define ONE_WIRE_BUS 26
#define STEPPER_MOTOR_DIRECTION_PIN 5
#define STEPPER_MOTOR_STEP_PIN 6
#define FAN_PWM_PIN 13 // ventole ricircolo aria: PWM 0-100% (pin libero, ex FREE_PC817_PIN, mai usato)
#define CW_INDUCTOR_PIN 45 // induttore finecorsa DESTRO (vista posteriore)
#define CCW_INDUCTOR_PIN 43 // induttore finecorsa SINISTRO (vista posteriore)
#define WATER_ELECTROVALVE_PIN 41 // relay 4
#define HUMIDIFIER_PIN 23 // relay 6
#define HEATER_PIN 37 // relay 1
#define HEATER_PWM_PIN 12

#define ONE_WIRE_BUS_EXTERNAL_TEMPERATURE 22
#define FREE_OUTPUT_RELAY_PC817_2 23
#define PIN_RED_LIGHT 25
#define PIN_ORANGE_LIGHT 27
#define PIN_GREEN_LIGHT 29
#define PIN_BUZZER 31
#define LOADCELL_DOUT_PIN 33
#define LOADCELL_SCK_PIN 35

#define DC_MOTOR_1_IN1 11 //L980N pin IN1
#define DC_MOTOR_1_IN2 10 //L980N pin IN2
#define DC_MOTOR_2_IN1 9  //L980N pin IN3
#define DC_MOTOR_2_IN2 8  //L980N pin IN4
#define MOTOR_SPEED 50    // Duty cycle: 0 (fermo) … 255 (massima velocità)

#define STEPPER_MOTOR_MS1_PIN 2
#define STEPPER_MOTOR_MS2_PIN 2
#define STEPPER_MOTOR_MS3_PIN 2


/* ALIVE su SERIALE */
bool alive_bit = false;
unsigned long last_serial_alive_time = 0;
unsigned long serial_alive_timeout_ms = 4000;
bool serial_communication_is_ok = false;
/*
   Distinto da serial_communication_is_ok: quest'ultimo parte false all'avvio e lo
   stesso false lo rappresenta sia "non ho ancora mai sentito Python" sia "lo sentivo
   e si è interrotto". commsLossAlarmActive invece segue solo se la torretta è stata
   forzata in SIG_ALARM dal failsafe, per sapere quando ripristinarla - copre anche il
   caso di avvio senza RPi collegato, non solo la perdita di un collegamento già attivo.
*/
bool commsLossAlarmActive = false;
/*
   Registro delle perdite di comunicazione, riportato a Python nei frame (CLOSS, CLDUR)
   perché possa scriverle fra i Machine Messages: durante la perdita Python non può essere
   avvisato, e a collegamento ripristinato la torretta torna verde da sola.
   Si conta solo se Python era già stato sentito almeno una volta (pythonEverAlive): il
   silenzio dei primi secondi dopo l'avvio, prima del primo ALIVE, non è una perdita.
   Contatore e durata si aggiornano insieme, al primo ALIVE dopo la perdita.
*/
bool pythonEverAlive = false;
unsigned long commsLossSilenceStartMs = 0;
unsigned int commsLossCount = 0;
unsigned long commsLossLastDurationMs = 0;


/* TEMPERATURES SECTION */
// GENERAL
bool deviceOrderingActive = true;
float marginFactor = 1.0;
unsigned long startGetTemperatures;

OneWire oneWire(ONE_WIRE_BUS);
DallasTemperature sensors(&oneWire);
DeviceAddress Thermometer[NUMBER_OF_TEMPERATURES_SENSORS_ON_ONE_WIRE_BUS];
byte numberOfDevices;
unsigned long conversionTime_DS18B20_sensors;
unsigned long lastTempRequest;

char temperatureSensor_address0[] = "28FF640E7213DCBE";
char temperatureSensor_address1[] = "28FF640E7C2E42E0";
char temperatureSensor_address2[] = "28FF640E7F7492C3";
char temperatureSensor_address3[] = "28FF640E7F489F5E";

unsigned int deviceDisconnected[NUMBER_OF_TEMPERATURES_SENSORS_ON_ONE_WIRE_BUS];
unsigned int deviceError[NUMBER_OF_TEMPERATURES_SENSORS_ON_ONE_WIRE_BUS];

float temperatures[4];
bool gotTemperatures;

DeviceAddress tempDeviceAddress;
char addressCharArray[17];

// EXTERNAL TEMPERATURE SENSOR
#define ENABLE_EXTERNAL_TEMPERATURE_READING true
OneWire oneWire_externalTemperatureSensor(ONE_WIRE_BUS_EXTERNAL_TEMPERATURE);
DallasTemperature externalTemperatureSensor(&oneWire_externalTemperatureSensor);
DeviceAddress externalTemperatureSensor_address;

unsigned int deviceDisconnected_externalTemperatureSensor;
unsigned int deviceError_externalTemperatureSensor;

float temperature_externalTemperatureSensor;
/* END TEMPERATURES SECTION */

/* HEATER SECTION */
const unsigned long WINDOW_MS = 10000;
const unsigned long FAILSAFE_MS = 30000;

float u_cmd = 0.0f;
float u_latched = 0.0f;
bool thermalLockout = true;
const float TEMP_TRIP_C = 41.5f;
const float TEMP_RESUME_C = 40.0f;
const unsigned long TEMP_MAX_AGE_MS = 5000UL;
unsigned long lastValidTempAt = 0;
bool tempMeasured = false;
bool heaterRelayRequest = false;
bool humidityRequest = false;
bool valveRequest = false;
unsigned long lastRelayCmdMs = 0;
unsigned long lastHumCmdMs = 0;
unsigned long lastValveCmdMs = 0;
const unsigned long STATE_COMMAND_LEASE_MS = 90000UL;
unsigned long lastDhtRead = 0;
unsigned long lastTelemetry = 0;
const unsigned long TELEMETRY_MS = 1000UL;
const unsigned long TEMP_SAMPLE_MS = 1000UL;
unsigned long maxLoopGapUs = 0;
unsigned long lastLoopUs = 0;
unsigned long windowStart = 0;
unsigned long lastCmdMs = 0;
/* END HEATER SECTION */

/* FAN SECTION - ventole ricircolo aria: PWM diretto (non è un SSR, niente finestra software) */
float fan_speed_cmd = 0.0f; // duty APPLICATO alle ventole: 0.0 (spente) ... 1.0 (velocità massima)
// Ultimo valore chiesto da Python. fan_speed_cmd viene azzerato dal failsafe di perdita
// comunicazione; questo resta, così al ritorno del collegamento la ventola si riaccende
// da sola senza dipendere dal fatto che Python rinvii il comando.
float fan_speed_last_cmd = 0.0f;

/* INTERBLOCCO RISCALDATORE - VENTOLA
   Il riscaldatore (relè HEATER_PIN e SSR HEATER_PWM_PIN) può essere acceso SOLO se le
   ventole di ricircolo hanno un duty applicato >= HEATER_MIN_FAN_DUTY. Senza flusso
   d'aria la resistenza si surriscalda. Vale per qualunque causa (fan spenta dal
   failsafe, comando FAN01 basso, riavvio): il controllo è rifatto a ogni giro di loop().
   Si basa sul duty comandato, non c'è un tachimetro che confermi che la ventola giri. */
#define HEATER_MIN_FAN_DUTY 0.50f
bool heaterInterlockTripped = false;   // true = un comando/uscita del riscaldatore è stato bloccato
inline bool fanAllowsHeater() {
  return fan_speed_cmd >= HEATER_MIN_FAN_DUTY;
}
/* END FAN SECTION */

/* CCW_LS */
antiDebounceInput ccw_inductor_input(CCW_INDUCTOR_PIN, DEFAULT_DEBOUNCE_TIME);

/* CW_LS */
antiDebounceInput cw_inductor_input(CW_INDUCTOR_PIN, DEFAULT_DEBOUNCE_TIME);

/*
   Fronte di salita dei finecorsa rilevato a mano (non più con
   trigger::catchRisingEdge()): vedi il commento nel loop() dove sono usate.
*/
bool _prevCCWLimit = false;
bool _prevCWLimit  = false;


/* MOTORS SECTION */
#define STEPPER_MOTOR_SPEED_DEFAULT 10

float stepper_motor_speed = STEPPER_MOTOR_SPEED_DEFAULT;

stepperMotor eggsTurnerStepperMotor(STEPPER_MOTOR_STEP_PIN, STEPPER_MOTOR_DIRECTION_PIN, STEPPER_MOTOR_MS1_PIN, STEPPER_MOTOR_MS2_PIN, STEPPER_MOTOR_MS3_PIN, 1.8);

bool move = false;
bool direction = false;
bool stepperIsMoving = false;

typedef enum {
  STOPPED_STATUS  = 0,
  CW_STATUS       = 1,
  CCW_STATUS      = 2
} MotorState;

MotorState current_DC_motorState_1 = STOPPED_STATUS;
MotorState current_DC_motorState_2 = STOPPED_STATUS;
const unsigned long MOTOR_MAX_RUN_MS = 120000UL;
unsigned long motorStartedAt = 0;
bool motorFault = false;
bool homingDone = false;

bool motor_moveCCW_automatic_var = false;
bool motor_moveCW_automatic_var = false;
bool motor_stop_automatic_var = false;

bool motor_moveCCW_cmd = false;
trigger motor_moveCCW_cmd_trigger;

bool motor_moveCW_cmd = false;
trigger motor_moveCW_cmd_trigger;

bool motor_stop_cmd = false;
trigger motor_stop_cmd_trigger;

byte eggsTurnerState = 0;
bool motorAutomaticControl_var = false;

/* END MOTORS SECTION */

/* DHT22 HUMIDITY SENSOR */
#define DHT_TYPE DHT22
DHT dht(DHT_PIN, DHT_TYPE);

int chk;
float humidity_fromDHT22;
float temp_fromDHT22;
/* END DHT22 HUMIDITY SENSOR */

/* HX711 WEIGHT CONTROL LOAD CELL */
HX711 scale;
int32_t calibration_offset = 39679;
float calibration_scale = 421.390777f;
float waterWeight;

// Acquisition at rest: 60 s; faster only while filling to avoid overflow.
const unsigned long waterWeight_timeInterval = 60000UL;
const unsigned long WATER_FILL_SAMPLE_MS = 5000UL;
const unsigned long WATER_MAX_AGE_MS = 75000UL;
const unsigned long WATER_FILL_MAX_AGE_MS = 12000UL;
const unsigned long WATER_SAMPLE_TIMEOUT_MS = 3000UL;
const unsigned long WATER_MAX_FILL_MS = 15UL * 60UL * 1000UL;
float water_max_g = 4000.0f;
bool waterFillFault = false;
unsigned long waterFillStart = 0;
bool waterSampling = false;
unsigned long waterSampleStart = 0;
float waterSampleSum = 0;
uint8_t waterSampleCount = 0;
unsigned long last_waterWeight_measurementTime;

float waterWeight_saturated = 5000.0;

/* INTERBLOCCO UMIDIFICATORE - LIVELLO ACQUA
   Se il peso dell'acqua scende sotto il minimo la pompa dell'umidificatore va fermata
   (a secco si rovina). Sta nel firmware perché è qui che si legge la cella di carico e
   perché il controllo gira a ogni loop(), anche con il PC bloccato o scollegato.
   - waterWeight può contenere il valore "saturato" (5000 g) mentre il motore gira:
     per l'interblocco si usa solo l'ultima misura REALE della cella.
   - Finché non c'è una misura reale (primi secondi dopo l'avvio) l'umidificatore è vietato.
   - Soglia minima in grammi, inviata da Python con WMIN01 (livello minimo del serbatoio);
     prima del primo WMIN01 vale WATER_MIN_DEFAULT_G.
   - Isteresi di ripartenza: si riabilita solo da minimo + WATER_RESUME_MARGIN_G. */
#define WATER_MIN_DEFAULT_G   1000.0f
#define WATER_RESUME_MARGIN_G  100.0f
float waterWeightMeasured = 0.0f;
bool  waterWeightMeasuredValid = false;
unsigned long waterWeightValidAt = 0;
float water_min_g = WATER_MIN_DEFAULT_G;
bool  waterLockout = true;             // true = umidificatore vietato
bool  waterInterlockTripped = false;   // true = un comando/uscita dell'umidificatore è stato bloccato
inline bool waterAllowsHumidifier() {
  return !waterLockout;
}
/* END HX711 WEIGHT CONTROL LOAD CELL */


/* MACHINE SINGALING DEVICE - SECTION
   Torretta luminosa a 3 luci (verde/arancione/rossa) + buzzer.

   Classi di messaggio da rpy, una luce ciascuna:
     SIG_NORMAL  (verde)     -> normal operation
     SIG_WARNING (arancione) -> warning
     SIG_ALARM   (rosso)     -> alarm, attiva anche il buzzer

   Pattern disponibili per pilotare luci e buzzer:
     PATTERN_OFF           spento
     PATTERN_SOLID         N3: fisso ON
     PATTERN_SLOW_BLINK    N1: 1s ON / 1s OFF
     PATTERN_TRIPLE_FLASH  N2: 3 lampeggi veloci in 0.5s, poi pausa di 0.8s

   Il mapping luce/buzzer -> pattern (lightPatternMap, buzzerPatternForAlarm)
   è deciso qui in inizializzazione: va rivisto a ogni flash del firmware in
   base a cosa si vuole segnalare con quale pattern.

   La torretta luminosa che ho acquistato, per come è fatta, ha già un lampeggio integrato per le luci. Quindi, con questo modello specifico, è sufficiente dare tensione per far lampeggiare la luce.
   lascio però la predisposizione per le varie modalità di flashing nel caso di altri dispositivi luminosi.
   Il buzzer, invece, va gestito a mano.
*/
typedef enum {
  SIG_NORMAL  = 0,
  SIG_WARNING = 1,
  SIG_ALARM   = 2
} MachineSignal;

typedef enum {
  PATTERN_OFF = 0,
  PATTERN_SOLID,
  PATTERN_SLOW_BLINK,
  PATTERN_TRIPLE_FLASH
} LightPattern;

struct SignalOutput {
  int pin;
  LightPattern pattern;
  unsigned long patternStartTime;
  bool currentState;
};

// Indice = MachineSignal (NORMAL, WARNING, ALARM)
SignalOutput lightOutputs[NUMBER_OF_MACHINE_SIGNALS] = {
  { PIN_GREEN_LIGHT,  PATTERN_OFF, 0, false },
  { PIN_ORANGE_LIGHT, PATTERN_OFF, 0, false },
  { PIN_RED_LIGHT,    PATTERN_OFF, 0, false },
};
SignalOutput buzzerOutput = { PIN_BUZZER, PATTERN_OFF, 0, false };

/* Alle luci dò sempre tensione fissa per costruzione. Hanno lampeggio integrato. */
LightPattern lightPatternMap[NUMBER_OF_MACHINE_SIGNALS] = {
  PATTERN_SOLID,        // SIG_NORMAL  (verde)
  PATTERN_SOLID,   // SIG_WARNING (arancione)
  PATTERN_SOLID, // SIG_ALARM   (rosso)
};

/* Il buzzer invece deve essere comandato da noi con slow blink. Il triple flash non lavora bene, non è abbastanza rapido il cicalino. */
LightPattern buzzerPatternForAlarm = PATTERN_SLOW_BLINK;

MachineSignal currentMachineSignal = SIG_NORMAL;

/*
   Ultimo stato commandato da Python via SIG01, distinto da currentMachineSignal:
   durante una perdita di comunicazione (ALIVE assente oltre serial_alive_timeout_ms)
   la torretta viene forzata in SIG_ALARM in autonomia, ma senza perdere di vista cosa
   avesse deciso Python. Al ritorno dell'ALIVE si ripristina questo valore, invece di
   restare in allarme o tornare ciecamente a SIG_NORMAL.
*/
MachineSignal lastCommandedMachineSignal = SIG_NORMAL;

/* END MACHINE SINGALING DEVICE - SECTION */

// SENDING TO RPY
/*
   Niente più String qui: su un UNO (2 KB di RAM) l'allocazione/deallocazione
   continua di String per ogni tag in uscita e ogni comando in ingresso
   frammentava l'heap. Sintomo osservato: il primo carattere di uno dei tag
   in uscita arrivava sistematicamente sovrascritto con il primo carattere di
   un tag diverso già transitato (es. "WGT01" -> "SGT01", "S" da "STPR01") -
   classico effetto di un blocco di heap riciclato senza essere riscritto per
   intero. Con buffer char a dimensione fissa non c'è più heap da frammentare.
*/
#define MAX_NUMBER_OF_COMMANDS_TO_BOARD 36
#define OUTGOING_ITEM_LEN 24   // un token "<TAG,valore>" in uscita, incluso il terminatore
#define INCOMING_CMD_LEN  32   // il contenuto fra < e > di un comando in ingresso
#define TAG_LEN   10
#define VALUE_LEN 16
#define UID_LEN   12
#define ACK_LEN   48   // "<" + tag + ", " + value + ", " + uid + ">" (vedi TAG/VALUE/UID_LEN)

bool receivingDataFromBoard = false;
char listofDataToSend[MAX_NUMBER_OF_COMMANDS_TO_BOARD][OUTGOING_ITEM_LEN];
byte listofDataToSend_numberOfData = 0;

char fbuffChar[16];   // scratch per dtostrf(), prima di comporre il token con queueOutgoing()

// CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF), over payload only.
// Frame: @<TAG,value,UID>*HHHH#; heartbeat has 2 fields.
char rxFrame[80];
uint8_t rxLen = 0;
bool rxActive = false;
unsigned long rxLastByte = 0;
unsigned long crcErrors = 0;
char lastAckUid[UID_LEN] = "";
char lastAckTag[TAG_LEN] = "";
char lastAckValue[VALUE_LEN] = "";

unsigned long last_cycle_time, cycle_time;

/* ============================================================
   SIMULATION MODE – state variables
   ============================================================ */
#if SIMULATION
static float         _sim_wgt_g    = 1500.0f;  // initial water weight [g]
static bool          _sim_ccw      = true;       // start at CCW (home) limit
static bool          _sim_cw       = false;
static bool          _sim_moving   = false;
static bool          _sim_dir_cw   = false;
static unsigned long _sim_move_t0  = 0UL;
static unsigned long _sim_last_upd = 0UL;
#endif


// ============================================================
// Forward declarations
// ============================================================
int  freeRam();
void byteToHex(uint8_t byteValue, char *hexValue);
void addressToCharArray(DeviceAddress deviceAddress, char *charArray);
void readSerialFrames();
void processCommand(char *payload);
void sendFrame(const char *payload);
void sendTelemetry();
uint16_t crc16Update(uint16_t crc, uint8_t c);
void stopMotion();
void startMotion(bool cw);
void serviceMotion();
void serviceWater();
void updateThermalSafety();
void serviceOutputs();
void serviceCommunication();
bool parseNumber(const char *s, float &value);
bool parseBool(const char *s, bool &value);
bool computePatternState(LightPattern pattern, unsigned long elapsed);
void updateSignalOutput(SignalOutput &out);
void setMachineSignal(MachineSignal sig);
void updateWaterLockout();
void queueOutgoing(const char *fmt, ...);
void trimInPlace(char *s);
bool splitCommand(const char *input,
                   char *tag, size_t tagSize,
                   char *value, size_t valueSize,
                   char *uid, size_t uidSize);
void motorCW(int pin_in1, int pin_in2);
void motorCCW(int pin_in1, int pin_in2);
void motorStop(int pin_in1, int pin_in2);
bool getCCW();
bool getCW();
#if SIMULATION
void sim_motor_tick();
void sim_generateSensors();
bool sim_getCCW();
bool sim_getCW();
void sim_startCW();
void sim_startCCW();
#endif


void setup() {
  pinMode(HEATER_PWM_PIN, OUTPUT);
  digitalWrite(HEATER_PWM_PIN, LOW);

  pinMode(FAN_PWM_PIN, OUTPUT);
  digitalWrite(FAN_PWM_PIN, LOW);

  pinMode(HEATER_PIN, OUTPUT);
  digitalWrite(HEATER_PIN, LOW);

  pinMode(HUMIDIFIER_PIN, OUTPUT);
  digitalWrite(HUMIDIFIER_PIN, LOW);

  pinMode(WATER_ELECTROVALVE_PIN, OUTPUT);
  digitalWrite(WATER_ELECTROVALVE_PIN, LOW);

  pinMode(FREE_OUTPUT_RELAY_PC817_2, OUTPUT);
  digitalWrite(FREE_OUTPUT_RELAY_PC817_2, LOW);

  pinMode(STEPPER_MOTOR_STEP_PIN, OUTPUT);
  digitalWrite(STEPPER_MOTOR_STEP_PIN, LOW);

  pinMode(STEPPER_MOTOR_DIRECTION_PIN, OUTPUT);
  digitalWrite(STEPPER_MOTOR_DIRECTION_PIN, LOW);

  pinMode(STEPPER_MOTOR_MS1_PIN, OUTPUT);
  digitalWrite(STEPPER_MOTOR_MS1_PIN, LOW);

  pinMode(STEPPER_MOTOR_MS2_PIN, OUTPUT);
  digitalWrite(STEPPER_MOTOR_MS2_PIN, LOW);

  pinMode(STEPPER_MOTOR_MS3_PIN, OUTPUT);
  digitalWrite(STEPPER_MOTOR_MS3_PIN, LOW);

  // DC MOTOR
  pinMode(DC_MOTOR_1_IN1, OUTPUT);
  digitalWrite(DC_MOTOR_1_IN1, LOW);

  pinMode(DC_MOTOR_1_IN2, OUTPUT);
  digitalWrite(DC_MOTOR_1_IN2, LOW);

  pinMode(DC_MOTOR_2_IN1, OUTPUT);
  digitalWrite(DC_MOTOR_2_IN1, LOW);

  pinMode(DC_MOTOR_2_IN2, OUTPUT);
  digitalWrite(DC_MOTOR_2_IN2, LOW);

  motorStop(DC_MOTOR_1_IN1, DC_MOTOR_1_IN2);

  pinMode(CCW_INDUCTOR_PIN, INPUT);
  pinMode(CW_INDUCTOR_PIN, INPUT);

  /* MACHINE SINGALING DEVICE - SECTION */
  for (int i = 0; i < NUMBER_OF_MACHINE_SIGNALS; i++) {
    pinMode(lightOutputs[i].pin, OUTPUT);
    digitalWrite(lightOutputs[i].pin, LOW);
  }
  pinMode(buzzerOutput.pin, OUTPUT);
  digitalWrite(buzzerOutput.pin, LOW);
  setMachineSignal(SIG_NORMAL); // stato di default all'accensione, in attesa del primo comando SIG01 da rpy

  Serial.begin(SERIAL_SPEED);

#if SIMULATION
  /* ---- Simulation init: skip all sensor hardware ---- */
  randomSeed(analogRead(A0));
  conversionTime_DS18B20_sensors = 0;
  lastTempRequest   = millis();
  _sim_last_upd     = millis();
  last_waterWeight_measurementTime = millis();
  waterWeight       = _sim_wgt_g;
  gotTemperatures   = false;
  sim_generateSensors();
  gotTemperatures   = true;
#else
  /* HX 711 initializing water scale */
  scale.begin(LOADCELL_DOUT_PIN, LOADCELL_SCK_PIN);
  scale.set_offset(calibration_offset);
  scale.set_scale(calibration_scale);

  sensors.begin();
  numberOfDevices = min((int)sensors.getDeviceCount(), NUMBER_OF_TEMPERATURES_SENSORS_ON_ONE_WIRE_BUS);
  sensors.setResolution(TEMPERATURE_PRECISION);
  for (uint8_t i=0; i<4; ++i) temperatures[i] = NAN;
  temperature_externalTemperatureSensor = NAN;
  humidity_fromDHT22 = NAN;
  temp_fromDHT22 = NAN;

  sensors.setWaitForConversion(false);
  sensors.requestTemperatures();

  if (ENABLE_EXTERNAL_TEMPERATURE_READING){
    externalTemperatureSensor.begin();
    externalTemperatureSensor.setResolution(TEMPERATURE_PRECISION);
    externalTemperatureSensor.setWaitForConversion(false);
    externalTemperatureSensor.requestTemperatures();
  }

  lastTempRequest = millis();
  conversionTime_DS18B20_sensors = 750 / (1 << (12 - TEMPERATURE_PRECISION));

  for(uint8_t index = 0; index < numberOfDevices; index++){
    if(sensors.getAddress(tempDeviceAddress, index)){
      addressToCharArray(tempDeviceAddress, addressCharArray);

      if(strcmp(addressCharArray, temperatureSensor_address0) == 0){
        sensors.getAddress(Thermometer[0], index);
      }
      else if(strcmp(addressCharArray, temperatureSensor_address1) == 0){
        sensors.getAddress(Thermometer[1], index);
      }
      else if(strcmp(addressCharArray, temperatureSensor_address2) == 0){
        sensors.getAddress(Thermometer[2], index);
      }
      else if(strcmp(addressCharArray, temperatureSensor_address3) == 0){
        sensors.getAddress(Thermometer[3], index);
      }
      else{
        deviceOrderingActive = false;
      }

      deviceDisconnected[index] = 0;
      deviceError[index] = 0;
      delay(5);
    }
  }

  if(!deviceOrderingActive || numberOfDevices != 4){
    memset(Thermometer, 0, sizeof(Thermometer));
    for(uint8_t index = 0; index < numberOfDevices; index++){
      sensors.getAddress(Thermometer[index], index);
      deviceDisconnected[index] = 0;
      deviceError[index] = 0;
    }
  }

  if (ENABLE_EXTERNAL_TEMPERATURE_READING){
    if(externalTemperatureSensor.getAddress(tempDeviceAddress, 0)){
      addressToCharArray(tempDeviceAddress, addressCharArray);
      externalTemperatureSensor.getAddress(externalTemperatureSensor_address, 0);
      deviceDisconnected_externalTemperatureSensor = 0;
      deviceError_externalTemperatureSensor = 0;
    }
  }

  dht.begin();
  last_waterWeight_measurementTime = millis();
  waterWeight = NAN;
  // First acquisition immediately after setup; no power cycling of HX711.
  last_waterWeight_measurementTime = millis() - waterWeight_timeInterval;
#endif // SIMULATION

  last_serial_alive_time = millis();
  cycle_time = millis();
  last_cycle_time = cycle_time;
  windowStart = millis();
  lastCmdMs = millis();

  /*
     Marker di riavvio.
     A questo punto tutte le uscite sono a riposo (relè LOW, u_cmd = 0.0) e il PC
     non lo sa: se non gli si dice nulla continua a credere che gli attuatori siano
     nello stato di prima e, non rinviando comandi a valore invariato, non li
     ripristina mai. Va stampato fuori dalla guardia serial_communication_is_ok,
     che a questo punto è ancora false.
  */
  sendFrame("<BOOT,1>");
}

// ---- Control loop: no wait for incoming bytes or HX711 sample conversion. ----
void loop() {
  unsigned long nowUs = micros();
  if (lastLoopUs) {
    unsigned long gap = nowUs - lastLoopUs;
    if (gap > maxLoopGapUs) maxLoopGapUs = gap;
  }
  lastLoopUs = nowUs;
  serviceCommunication();
  readSerialFrames();
  serviceCommunication();

#if SIMULATION
  if (millis() - _sim_last_upd >= SIM_SENSOR_MS) {
    sim_generateSensors();
    gotTemperatures = true;
    _sim_last_upd = millis();
    waterWeightMeasured = waterWeight;
    waterWeightMeasuredValid = true;
    waterWeightValidAt = millis();
  }
  sim_motor_tick();
#else
  ccw_inductor_input.periodicRun();
  cw_inductor_input.periodicRun();
  if (millis() - lastTempRequest >= TEMP_SAMPLE_MS) {
    // At 12-bit a conversion is complete before the 1 s read.
    for (uint8_t i=0; i<4; ++i) {
      temperatures[i] = (i < numberOfDevices) ? sensors.getTempC(Thermometer[i]) : NAN;
    }
    temperature_externalTemperatureSensor = ENABLE_EXTERNAL_TEMPERATURE_READING
        ? externalTemperatureSensor.getTempC(externalTemperatureSensor_address) : NAN;
    sensors.requestTemperatures();
    if (ENABLE_EXTERNAL_TEMPERATURE_READING) externalTemperatureSensor.requestTemperatures();
    lastTempRequest = millis();
    gotTemperatures = true;
  }
  if (millis() - lastDhtRead >= 2500UL) {
    lastDhtRead = millis();
    humidity_fromDHT22 = dht.readHumidity();
    temp_fromDHT22 = dht.readTemperature();
  }
  serviceWater();
#endif
  if (gotTemperatures) {
    updateThermalSafety();
    gotTemperatures = false;
  }
  serviceMotion();
  serviceOutputs();

  // 1 Hz telemetry keeps the HMI fluid; asynchronous limit events are sent too.
  if (serial_communication_is_ok && (millis() - lastTelemetry >= TELEMETRY_MS)) {
    lastTelemetry = millis();
    sendTelemetry();
  } else if (serial_communication_is_ok && listofDataToSend_numberOfData > 0) {
    sendTelemetry();
  }
  for (int i=0; i<NUMBER_OF_MACHINE_SIGNALS; ++i) updateSignalOutput(lightOutputs[i]);
  updateSignalOutput(buzzerOutput);
  delay(1);
}

uint16_t crc16Update(uint16_t crc, uint8_t c) {
  crc ^= (uint16_t)c << 8;
  for (uint8_t i=0; i<8; ++i)
    crc = (crc & 0x8000) ? (uint16_t)((crc << 1) ^ 0x1021) : (uint16_t)(crc << 1);
  return crc;
}

void sendCrcSuffix(uint16_t crc) {
  char suffix[7];
  snprintf(suffix, sizeof(suffix), "*%04X#", (unsigned int)crc);
  Serial.println(suffix);
}

void sendFrame(const char *payload) {
  uint16_t crc = 0xFFFF;
  for (const char *q=payload; *q; ++q) crc=crc16Update(crc,(uint8_t)*q);
  Serial.print('@'); Serial.print(payload); sendCrcSuffix(crc);
}

void readSerialFrames() {
  if (rxActive && millis()-rxLastByte > 200UL) { rxActive=false; rxLen=0; ++crcErrors; }
  // bounded input budget per loop; never wait for missing bytes.
  for (uint8_t n=0; n<96 && Serial.available()>0; ++n) {
    char c = (char)Serial.read();
    rxLastByte=millis();
    if (c=='@') { rxActive=true; rxLen=0; continue; }
    if (!rxActive) continue;
    if (c=='#') {
      rxActive=false;
      rxFrame[rxLen]='\0';
      char *star=strrchr(rxFrame,'*');
      if (!star || strlen(star+1)!=4) { ++crcErrors; continue; }
      bool hex=true;
      for(char *q=star+1; *q; ++q)
        if (!((*q>='0' && *q<='9') || (*q>='A' && *q<='F') || (*q>='a' && *q<='f'))) hex=false;
      if (!hex) { ++crcErrors; continue; }
      unsigned long received=strtoul(star+1,NULL,16);
      *star='\0';
      uint16_t crc=0xFFFF;
      for(const char *q=rxFrame; *q; ++q) crc=crc16Update(crc,(uint8_t)*q);
      if (crc!=received) { ++crcErrors; continue; }
      processCommand(rxFrame);
    } else if (rxLen < sizeof(rxFrame)-1 && c>=32 && c<=126) {
      rxFrame[rxLen++]=c;
    } else { rxActive=false; rxLen=0; ++crcErrors; }
  }
}

bool parseNumber(const char *s, float &value) {
  char *end;
  if (!*s) return false;
  value = (float)strtod(s, &end);
  return end!=s && *end=='\0' && isfinite(value);
}
bool parseBool(const char *s, bool &value) {
  if (!strcmp(s,"True")) {value=true; return true;}
  if (!strcmp(s,"False")) {value=false; return true;}
  return false;
}

void processCommand(char *payload) {
  size_t len=strlen(payload);
  if (len<3 || payload[0]!='<' || payload[len-1]!='>') {++crcErrors; return;}
  payload[len-1]='\0';
  if (strchr(payload+1,'<') || strchr(payload+1,'>')) {++crcErrors; return;}
  char tag[TAG_LEN], value[VALUE_LEN], uid[UID_LEN];
  if (!splitCommand(payload+1,tag,sizeof(tag),value,sizeof(value),uid,sizeof(uid))) {++crcErrors;return;}
  bool flag=false; float f=0;
  if (!strcmp(tag,"ALIVE")) {
    if (*uid || !parseBool(value,flag)) return;
    if (commsLossAlarmActive && pythonEverAlive) {
      commsLossLastDurationMs=millis()-commsLossSilenceStartMs; ++commsLossCount;
    }
    if (!serial_communication_is_ok) {
      // State leases must be refreshed by Python after recovery; no latent outputs.
      lastAckUid[0]='\0';
    }
    serial_communication_is_ok=true; pythonEverAlive=true;
    commsLossAlarmActive=false; last_serial_alive_time=millis(); alive_bit=flag;
    return;
  }
  if (!serial_communication_is_ok || millis()-last_serial_alive_time>serial_alive_timeout_ms) return;
  if (strlen(uid)!=8 || strspn(uid,"0123456789ABCDEF")!=8) return;
  bool duplicate=!strcmp(uid,lastAckUid);
  if (duplicate) {
    if (strcmp(tag,lastAckTag) || strcmp(value,lastAckValue)) return;
  } else {
    unsigned long now=millis();
    if (!strcmp(tag,"FAN01") && parseNumber(value,f) && f>=0 && f<=1) {
      fan_speed_cmd=f; fan_speed_last_cmd=f; analogWrite(FAN_PWM_PIN,(int)(f*255.0f+0.5f));
    } else if (!strcmp(tag,"PWM01") && parseNumber(value,f) && f>=0 && f<=1) {
      u_cmd=f; lastCmdMs=now;
      if (f>0) heaterRelayRequest=false;
      if (f==0) u_latched=0;  // stop immediately, not at next window
      // At start after safety lock, only a new command can restore power.
      if (f>0 && (!fanAllowsHeater() || thermalLockout)) {u_cmd=0; u_latched=0;}
    } else if (!strcmp(tag,"HTR01") && parseBool(value,flag)) {
      heaterRelayRequest=flag; lastRelayCmdMs=now;
      if (flag) {u_cmd=0;u_latched=0;}
    } else if (!strcmp(tag,"HUMER01") && parseBool(value,flag)) {
      humidityRequest=flag; lastHumCmdMs=now;
    } else if (!strcmp(tag,"ELV01") && parseBool(value,flag)) {
      valveRequest=flag; lastValveCmdMs=now;
      if (!flag) waterFillStart=0;
    } else if (!strcmp(tag,"VRESET") && parseBool(value,flag) && flag) {
      if (!valveRequest) {waterFillFault=false; waterFillStart=0;}
    } else if (!strcmp(tag,"MRESET") && parseBool(value,flag) && flag) {
      if (current_DC_motorState_1==STOPPED_STATUS && !(getCW() && getCCW())) motorFault=false;
    } else if (!strcmp(tag,"WMIN01") && parseNumber(value,f) && f>=0 && f<=5000) {
      water_min_g=f;
    } else if (!strcmp(tag,"WMAX01") && parseNumber(value,f) && f>=0 && f<=5000) {
      water_max_g=f;
    } else if (!strcmp(tag,"STPR01")) {
      if (!strcmp(value,"STOP")) {stopMotion();}
      else if (!strcmp(value,"MCW")) {if (!motorFault) startMotion(true);}
      else if (!strcmp(value,"MCCW")) {if (!motorFault) startMotion(false);}
      else return;
    } else if (!strcmp(tag,"SIG01")) {
      if (!strcmp(value,"NORMAL")) lastCommandedMachineSignal=SIG_NORMAL;
      else if (!strcmp(value,"WARNING")) lastCommandedMachineSignal=SIG_WARNING;
      else if (!strcmp(value,"ALARM")) lastCommandedMachineSignal=SIG_ALARM;
      else return;
    } else return;
    strcpy(lastAckTag,tag); strcpy(lastAckValue,value); strcpy(lastAckUid,uid);
  }
  char ack[ACK_LEN];
  snprintf(ack,sizeof(ack),"<%s,%s,%s>",tag,value,uid);
  sendFrame(ack);
}

void serviceCommunication() {
  if (millis()-last_serial_alive_time>serial_alive_timeout_ms) {
    if (!commsLossAlarmActive) {
      commsLossAlarmActive=true; commsLossSilenceStartMs=last_serial_alive_time;
      stopMotion();
    }
    serial_communication_is_ok=false;
    u_cmd=0; u_latched=0; heaterRelayRequest=false; humidityRequest=false; valveRequest=false;
    fan_speed_cmd=0; waterFillStart=0; analogWrite(FAN_PWM_PIN,0);
    digitalWrite(HEATER_PIN,LOW); digitalWrite(HEATER_PWM_PIN,LOW);
    digitalWrite(HUMIDIFIER_PIN,LOW); digitalWrite(WATER_ELECTROVALVE_PIN,LOW);
  }
}

void updateThermalSafety() {
  uint8_t valid=0;
  float highest=-100;
  for (uint8_t i=0;i<4;i++) {
    float t=temperatures[i];
    if (isfinite(t) && t>=5 && t<=80) {++valid; if(t>highest) highest=t;}
    else if (isfinite(t) && t>80 && t!=85.0f) highest=t;
  }
  tempMeasured=valid>=2;
  if (tempMeasured) lastValidTempAt=millis();
  if (!tempMeasured || highest>=TEMP_TRIP_C) thermalLockout=true;
  else if (highest<=TEMP_RESUME_C) thermalLockout=false;
}

void serviceWater() {
#if !SIMULATION
  unsigned long now=millis();
  unsigned long interval = valveRequest && !waterFillFault ? WATER_FILL_SAMPLE_MS : waterWeight_timeInterval;
  // Do not sample while the egg tray moves; retain last valid value until stale.
  bool moving = current_DC_motorState_1 != STOPPED_STATUS;
  if (!waterSampling && !moving && now-last_waterWeight_measurementTime>=interval) {
    waterSampling=true; waterSampleStart=now; waterSampleSum=0; waterSampleCount=0;
  }
  if (waterSampling) {
    if (moving) {waterSampling=false; return;}
    if (now-waterSampleStart>=WATER_SAMPLE_TIMEOUT_MS) {
      waterSampling=false; waterWeightMeasuredValid=false; waterWeight=NAN;
      last_waterWeight_measurementTime=now;
    } else if (scale.is_ready()) {
      // Only a ready single sample, no wait for five conversions; leave HX711 powered.
      float g=scale.get_units(1);
      if (!isfinite(g) || g < -50 || g > 5500) {
        waterSampling=false; waterWeightMeasuredValid=false; waterWeight=NAN;
        last_waterWeight_measurementTime=now;
      } else {
        waterSampleSum+=g;
        if (++waterSampleCount>=5) {
          waterWeightMeasured=waterSampleSum/waterSampleCount;
          if (waterWeightMeasured<0) waterWeightMeasured=0;
          waterWeight=waterWeightMeasured;
          waterWeightMeasuredValid=true; waterWeightValidAt=now;
          last_waterWeight_measurementTime=now; waterSampling=false;
        }
      }
    }
  }
#endif
}

void serviceOutputs() {
  unsigned long now=millis();
  if (!tempMeasured || now-lastValidTempAt>TEMP_MAX_AGE_MS) thermalLockout=true;
  if (!serial_communication_is_ok || now-lastCmdMs>FAILSAFE_MS) {u_cmd=0;u_latched=0;}
  if (now-lastRelayCmdMs>STATE_COMMAND_LEASE_MS) heaterRelayRequest=false;
  if (now-lastHumCmdMs>STATE_COMMAND_LEASE_MS) humidityRequest=false;
  if (now-lastValveCmdMs>STATE_COMMAND_LEASE_MS) valveRequest=false;
  bool heatAllowed=serial_communication_is_ok && !thermalLockout && fanAllowsHeater() && ENABLE_HEATER;
  heaterInterlockTripped=!fanAllowsHeater();
  if (!heatAllowed) {u_latched=0;u_cmd=0;heaterRelayRequest=false;}
  if (now-windowStart>=WINDOW_MS) {
    windowStart+=((now-windowStart)/WINDOW_MS)*WINDOW_MS;
    u_latched=u_cmd;
  }
  digitalWrite(HEATER_PIN,heatAllowed && heaterRelayRequest ? HIGH : LOW);
  digitalWrite(HEATER_PWM_PIN, heatAllowed && !heaterRelayRequest &&
    (now-windowStart < (unsigned long)(u_latched*WINDOW_MS)) ? HIGH:LOW);
  bool validWater=waterWeightMeasuredValid && now-waterWeightValidAt<=WATER_MAX_AGE_MS;

  if (!validWater || water_min_g>=water_max_g || waterWeightMeasured<water_min_g) waterLockout=true;
  else if (waterWeightMeasured>=water_min_g+WATER_RESUME_MARGIN_G) waterLockout=false;
  bool validHum=isfinite(humidity_fromDHT22) && humidity_fromDHT22>=0 && humidity_fromDHT22<=100;
  waterInterlockTripped=waterLockout;
  digitalWrite(HUMIDIFIER_PIN,serial_communication_is_ok && ENABLE_HUMIDIFIER &&
    humidityRequest && !waterLockout && validHum ? HIGH:LOW);
  bool valveAllowed=serial_communication_is_ok && ENABLE_WATER_ELECTROVALVE &&
    valveRequest && validWater && now-waterWeightValidAt<=WATER_FILL_MAX_AGE_MS && water_min_g<water_max_g &&
    waterWeightMeasured<water_max_g && !waterFillFault;
  if (valveAllowed && !waterFillStart) waterFillStart=now ? now : 1;
  if (valveRequest && waterFillStart && now-waterFillStart>=WATER_MAX_FILL_MS) {
    waterFillFault=true; valveAllowed=false;
  }
  if (!valveRequest) waterFillStart=0;
  // The maximum level is enforced locally even if PC requests force ON.
  digitalWrite(WATER_ELECTROVALVE_PIN,valveAllowed ? HIGH:LOW);
  MachineSignal wanted=(commsLossAlarmActive || thermalLockout || motorFault || waterFillFault)
    ? SIG_ALARM : (waterLockout || !fanAllowsHeater() ?
      (lastCommandedMachineSignal==SIG_ALARM ? SIG_ALARM:SIG_WARNING) : lastCommandedMachineSignal);
  if (wanted!=currentMachineSignal) setMachineSignal(wanted);
}

void stopMotion() {
  motorStop(DC_MOTOR_1_IN1,DC_MOTOR_1_IN2);
  if (!DC_MOTOR_ACTIVATED) eggsTurnerStepperMotor.stopMotor();
  current_DC_motorState_1=STOPPED_STATUS;
#if SIMULATION
  _sim_moving=false;
#endif
}
void startMotion(bool cw) {
  if (!serial_communication_is_ok || motorFault || (getCW() && getCCW())) return;
  homingDone=true;
  if ((cw && getCW()) || (!cw && getCCW())) {
    stopMotion(); queueOutgoing(cw ? "<IND_CW,1>" : "<IND_CCW,1>"); return;
  }
  MotorState dir=cw ? CW_STATUS:CCW_STATUS;
  if (current_DC_motorState_1==dir) return; // retry does not extend timeout
  stopMotion();
  if (DC_MOTOR_ACTIVATED) {
    if(cw) motorCW(DC_MOTOR_1_IN1,DC_MOTOR_1_IN2);
    else motorCCW(DC_MOTOR_1_IN1,DC_MOTOR_1_IN2);
  } else {
    if(cw) eggsTurnerStepperMotor.moveForward(STEPPER_MOTOR_SPEED_DEFAULT);
    else eggsTurnerStepperMotor.moveBackward(STEPPER_MOTOR_SPEED_DEFAULT);
  }
  current_DC_motorState_1=dir; motorStartedAt=millis();
#if SIMULATION
  if(cw) sim_startCW(); else sim_startCCW();
#endif
}
void serviceMotion() {
  if (!DC_MOTOR_ACTIVATED) eggsTurnerStepperMotor.periodicRun();
  bool cw=getCW(), ccw=getCCW();
  if (!serial_communication_is_ok) {stopMotion(); return;}
  if (cw && ccw) {motorFault=true; stopMotion(); return;}
  if (!homingDone && millis()>=5000UL && !motorFault) {
    homingDone=true;
    if(cw || ccw) queueOutgoing(cw ? "<IND_CW,1>" : "<IND_CCW,1>");
    else startMotion(false);
  }
  if ((current_DC_motorState_1==CW_STATUS && cw) ||
      (current_DC_motorState_1==CCW_STATUS && ccw)) {
    stopMotion(); queueOutgoing(cw ? "<IND_CW,1>" : "<IND_CCW,1>");
  }
  if (current_DC_motorState_1!=STOPPED_STATUS && millis()-motorStartedAt>=MOTOR_MAX_RUN_MS) {
    motorFault=true; stopMotion();
  }
}

void sendTelemetry() {
  // All process values and actual output states share one CRC-protected frame.
  bool validWater=waterWeightMeasuredValid && millis()-waterWeightValidAt<=WATER_MAX_AGE_MS;
  for (uint8_t i=0;i<4;i++) {
    dtostrf(temperatures[i],1,2,fbuffChar); queueOutgoing("<TMP%02u,%s>",(unsigned int)i+1,fbuffChar);
  }
  dtostrf(humidity_fromDHT22,1,1,fbuffChar); queueOutgoing("<HUM01,%s>",fbuffChar);
  dtostrf(temp_fromDHT22,1,1,fbuffChar); queueOutgoing("<HTP01,%s>",fbuffChar);
  dtostrf(temperature_externalTemperatureSensor,1,2,fbuffChar); queueOutgoing("<EXTT,%s>",fbuffChar);
  dtostrf(validWater ? waterWeightMeasured : NAN,1,1,fbuffChar); queueOutgoing("<WGT01,%s>",fbuffChar);
  queueOutgoing("<WOK,%d>",validWater ? 1:0);
  queueOutgoing("<WAGE,%lu>",waterWeightMeasuredValid ? (millis()-waterWeightValidAt)/1000UL:999UL);
  queueOutgoing("<MEM,%d>",freeRam()); queueOutgoing("<UPT,%lu>",millis());
  queueOutgoing("<CLDUR,%lu>",commsLossLastDurationMs); queueOutgoing("<CLOSS,%u>",commsLossCount);
  queueOutgoing("<HINT,%d>",heaterInterlockTripped ? 1:0);
  queueOutgoing("<WINT,%d>",waterInterlockTripped ? 1:0);
  queueOutgoing("<TINT,%d>",thermalLockout ? 1:0);
  queueOutgoing("<VFLT,%d>",waterFillFault ? 1:0);
  queueOutgoing("<MFLT,%d>",motorFault ? 1:0);
  queueOutgoing("<MST,%d>",(int)current_DC_motorState_1);
  queueOutgoing("<ILCW,%d>",getCW()?1:0);
  queueOutgoing("<ILCCW,%d>",getCCW()?1:0);
  queueOutgoing("<HOUT,%d>",(digitalRead(HEATER_PIN)||digitalRead(HEATER_PWM_PIN))?1:0);
  queueOutgoing("<UOUT,%d>",(int)(u_latched*1000.0f+0.5f));
  queueOutgoing("<FOUT,%d>",(int)(fan_speed_cmd*1000.0f+0.5f));
  queueOutgoing("<HUMOUT,%d>",digitalRead(HUMIDIFIER_PIN)?1:0);
  queueOutgoing("<VOUT,%d>",digitalRead(WATER_ELECTROVALVE_PIN)?1:0);
  queueOutgoing("<CRCERR,%lu>",crcErrors);
  queueOutgoing("<LOOPUS,%lu>",maxLoopGapUs);
  maxLoopGapUs=0;
  uint16_t crc=0xFFFF;
  Serial.print('@');
  for(uint8_t i=0;i<listofDataToSend_numberOfData;i++) {
    const char *q=listofDataToSend[i];
    for(const char *r=q;*r;r++) crc=crc16Update(crc,(uint8_t)*r);
    Serial.print(q);
  }
  sendCrcSuffix(crc);
  listofDataToSend_numberOfData=0;
}

// ============================================================
//  Inductor read helpers – single call point for sim vs hardware
// ============================================================
bool getCCW() {
#if SIMULATION
  return sim_getCCW();
#else
  return ccw_inductor_input.getInputState();
#endif
}

bool getCW() {
#if SIMULATION
  return sim_getCW();
#else
  return cw_inductor_input.getInputState();
#endif
}


// ============================================================
//  SIMULATION MODE – implementation
// ============================================================
#if SIMULATION

bool sim_getCCW() { return _sim_ccw; }
bool sim_getCW()  { return _sim_cw;  }

void sim_startCCW() {
  _sim_moving  = true;
  _sim_dir_cw  = false;
  _sim_move_t0 = millis();
  _sim_ccw     = false;
  _sim_cw      = false;
}

void sim_startCW() {
  _sim_moving  = true;
  _sim_dir_cw  = true;
  _sim_move_t0 = millis();
  _sim_ccw     = false;
  _sim_cw      = false;
}

// Advance the virtual motor: set the appropriate limit flag when travel time elapses
void sim_motor_tick() {
  if (_sim_moving && (millis() - _sim_move_t0 >= SIM_TRAVEL_MS)) {
    _sim_moving = false;
    if (_sim_dir_cw) { _sim_cw  = true;  _sim_ccw = false; }
    else             { _sim_ccw = true;   _sim_cw  = false; }
  }
}

/*
  sim_generateSensors() – called every SIM_SENSOR_MS from loop().
  Fills all the same global variables that real sensor reads would fill:
    temperatures[0..3]                 – 4 internal DS18B20  (35-39 °C)
    humidity_fromDHT22                 – DHT22 humidity       (50-60 %)
    temp_fromDHT22                     – DHT22 temperature    (~36.5 °C)
    temperature_externalTemperatureSensor – external DS18B20  (~20 °C)
    waterWeight                        – HX711 load cell      (g)
*/
void sim_generateSensors() {
  float t = millis() / 1000.0f;  // seconds since boot

  // ── Internal DS18B20 temperatures ──────────────────────────────────────
  // Centre 37 °C, slow sine ±1 °C (period 60 s), per-sensor placement
  // offset, gaussian-ish noise ±0.1 °C.
  float tBase = 37.0f + sinf(2.0f * PI * t / 60.0f);
  const float kOff[4] = { 0.3f, 0.0f, -0.3f, 0.1f };
  for (int i = 0; i < 4; i++)
    temperatures[i] = tBase + kOff[i] + (random(-10, 11) / 100.0f);

  // ── DHT22 humidity ──────────────────────────────────────────────────────
  // Centre 55 %, ±3 % sine (period 90 s), ±0.3 % noise.
  humidity_fromDHT22 = 55.0f
      + 3.0f * sinf(2.0f * PI * t / 90.0f + 1.0f)
      + (random(-30, 31) / 100.0f);

  // ── DHT22 co-located temperature ───────────────────────────────────────
  // Centre 36.5 °C (slightly lower than DS18B20 due to sensor placement),
  // ±0.5 °C (period 70 s).
  temp_fromDHT22 = 36.5f
      + 0.5f * sinf(2.0f * PI * t / 70.0f + 0.5f)
      + (random(-15, 16) / 100.0f);

  // ── External DS18B20 ───────────────────────────────────────────────────
  // Centre 20 °C, ±2 °C slow drift (period 300 s, simulates ambient
  // day/night variation), ±0.1 °C noise.
  temperature_externalTemperatureSensor = 20.0f
      + 2.0f * sinf(2.0f * PI * t / 300.0f + 2.0f)
      + (random(-10, 11) / 100.0f);

  // ── Water weight (load cell) ────────────────────────────────────────────
  // Slow evaporation: −0.1 g per SIM_SENSOR_MS interval (~12 g/hr).
  // When electrovalve is open: +10 g per interval (~72 g/min fill rate).
  // Clamped to [100 g … 3000 g].
  bool valveOpen = (digitalRead(WATER_ELECTROVALVE_PIN) == HIGH);
  _sim_wgt_g += valveOpen ? 10.0f : -0.1f;
  _sim_wgt_g   = constrain(_sim_wgt_g, 100.0f, 3000.0f);
  waterWeight  = round(_sim_wgt_g * 10.0f) / 10.0f;
}

#endif  // SIMULATION


// ============================================================
//  Utility functions (unchanged from original)
// ============================================================

/*
   RAM libera fra lo heap e lo stack. Il percorso comandi non usa più String
   (vedi commento su MAX_NUMBER_OF_COMMANDS_TO_BOARD), quindi qui non c'è più
   frammentazione da temere; resta comunque utile come diagnostica generale.
*/
int freeRam() {
#if defined(__AVR__)
  extern int __heap_start, *__brkval;
  int v;
  return (int)&v - (__brkval == 0 ? (int)&__heap_start : (int)__brkval);
#else
  return -1; // not available outside AVR
#endif
}

/*
   Accoda un token "<TAG,valore>" in listofDataToSend, format-string in stile
   printf. Sostituisce le vecchie sequenze strcpy/strcat su un buffer globale
   condiviso + assegnazione a String: niente più heap, e vsnprintf tronca da
   solo se il risultato supera OUTGOING_ITEM_LEN invece di scrivere fuori dal
   buffer.
*/
void queueOutgoing(const char *fmt, ...) {
  if (listofDataToSend_numberOfData >= MAX_NUMBER_OF_COMMANDS_TO_BOARD) return;
  va_list args;
  va_start(args, fmt);
  vsnprintf(listofDataToSend[listofDataToSend_numberOfData], OUTGOING_ITEM_LEN, fmt, args);
  va_end(args);
  listofDataToSend_numberOfData++;
}

// Equivalente in-place di String::trim(): toglie spazi/tab/CR/LF iniziali e finali.
void trimInPlace(char *s) {
  char *start = s;
  while (*start == ' ' || *start == '\t' || *start == '\r' || *start == '\n') start++;
  size_t len = strlen(start);
  if (start != s) memmove(s, start, len + 1);
  while (len > 0) {
    char c = s[len - 1];
    if (c != ' ' && c != '\t' && c != '\r' && c != '\n') break;
    s[--len] = '\0';
  }
}

void byteToHex(uint8_t byteValue, char *hexValue) {
  uint8_t highNibble = byteValue >> 4;
  uint8_t lowNibble = byteValue & 0x0F;
  hexValue[0] = highNibble < 10 ? '0' + highNibble : 'A' + (highNibble - 10);
  hexValue[1] = lowNibble < 10 ? '0' + lowNibble : 'A' + (lowNibble - 10);
}

void addressToCharArray(DeviceAddress deviceAddress, char *charArray) {
  for (uint8_t i = 0; i < 8; i++) {
    byteToHex(deviceAddress[i], &charArray[i * 2]);
  }
  charArray[16] = '\0';
}

/*
   Stato ON/OFF di un pattern in funzione del tempo trascorso dal suo avvio
   (patternStartTime), non di un contatore di toggle: la fase è quindi
   indipendente dalla granularità con cui updateSignalOutput() viene
   chiamata.
*/
bool computePatternState(LightPattern pattern, unsigned long elapsed) {
  switch (pattern) {
    case PATTERN_OFF:
      return false;

    case PATTERN_SOLID:
      return true;

    case PATTERN_SLOW_BLINK: {
      // N1: 1s ON, 1s OFF
      const unsigned long PERIOD_MS = 2000UL;
      return (elapsed % PERIOD_MS) < 1000UL;
    }

    case PATTERN_TRIPLE_FLASH: {
      // N2: 3 lampeggi veloci in 0.5s (6 fette ON/OFF alternate da ~83ms),
      // poi 0.8s di pausa. Periodo totale 1.3s.
      const unsigned long FLASH_WINDOW_MS = 500UL;
      const unsigned long PERIOD_MS = FLASH_WINDOW_MS + 800UL;
      const unsigned long SLICE_MS = FLASH_WINDOW_MS / 6UL;
      unsigned long phase = elapsed % PERIOD_MS;
      if (phase >= FLASH_WINDOW_MS) return false;
      return ((phase / SLICE_MS) % 2UL) == 0UL;
    }

    default:
      return false;
  }
}

void updateSignalOutput(SignalOutput &out) {
  bool newState = computePatternState(out.pattern, millis() - out.patternStartTime);
  if (newState != out.currentState) {
    out.currentState = newState;
    digitalWrite(out.pin, newState ? HIGH : LOW);
  }
}

/*
   Aggiorna waterLockout dall'ultima misura reale della cella di carico, con isteresi:
   blocca sotto il minimo, sblocca da minimo + margine. Senza misura valida resta bloccato.
*/
void updateWaterLockout() {
#if SIMULATION
  float w = waterWeight;
  bool valid = true;
#else
  float w = waterWeightMeasured;
  bool valid = waterWeightMeasuredValid;
#endif
  if (!valid) {
    waterLockout = true;
  } else if (w < water_min_g) {
    waterLockout = true;
  } else if (w >= water_min_g + WATER_RESUME_MARGIN_G) {
    waterLockout = false;
  }
}

/*
   Applica la classe di messaggio (normal operation / warning / alarm):
   accende la sola luce corrispondente col pattern mappato in
   lightPatternMap, spegne le altre due, e attiva il buzzer solo per
   SIG_ALARM.
*/
void setMachineSignal(MachineSignal sig) {
  currentMachineSignal = sig;
  unsigned long now = millis();

  for (int i = 0; i < NUMBER_OF_MACHINE_SIGNALS; i++) {
    lightOutputs[i].pattern = (i == (int)sig) ? lightPatternMap[i] : PATTERN_OFF;
    lightOutputs[i].patternStartTime = now;
    lightOutputs[i].currentState = false;
    digitalWrite(lightOutputs[i].pin, LOW);
  }

  buzzerOutput.pattern = (sig == SIG_ALARM) ? buzzerPatternForAlarm : PATTERN_OFF;
  buzzerOutput.patternStartTime = now;
  buzzerOutput.currentState = false;
  digitalWrite(buzzerOutput.pin, LOW);
}

bool splitCommand(const char *input,
                   char *tag, size_t tagSize,
                   char *value, size_t valueSize,
                   char *uid, size_t uidSize) {
  const char *firstComma = strchr(input, ',');
  if (!firstComma) return false;
  const char *secondComma = strchr(firstComma + 1, ',');

  size_t tagLen = (size_t)(firstComma - input);
  if (tagLen >= tagSize) return false;
  strncpy(tag, input, tagLen);
  tag[tagLen] = '\0';

  const char *valueStart = firstComma + 1;
  const char *valueEnd = secondComma ? secondComma : (input + strlen(input));
  size_t valueLen = (size_t)(valueEnd - valueStart);
  if (valueLen >= valueSize) return false;
  strncpy(value, valueStart, valueLen);
  value[valueLen] = '\0';

  if (secondComma) {
    size_t uidLen = strlen(secondComma + 1);
    if (uidLen >= uidSize) return false;
    strncpy(uid, secondComma + 1, uidLen);
    uid[uidLen] = '\0';
  } else {
    uid[0] = '\0';
  }

  trimInPlace(tag);
  trimInPlace(value);
  trimInPlace(uid);

  return true;
}

// ============================================================
//  DC motor control functions
// ============================================================

void motorCW(int pin_in1, int pin_in2) {
  analogWrite(pin_in1, MOTOR_SPEED);
  digitalWrite(pin_in2, LOW);
}

void motorCCW(int pin_in1, int pin_in2) {
  digitalWrite(pin_in1, LOW);
  analogWrite(pin_in2, MOTOR_SPEED);
}

void motorStop(int pin_in1, int pin_in2) {
  digitalWrite(pin_in1, LOW);
  digitalWrite(pin_in2, LOW);
}

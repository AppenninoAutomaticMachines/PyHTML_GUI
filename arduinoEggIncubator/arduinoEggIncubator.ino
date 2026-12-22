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
#define SIMULATION false  // Set to 'true' to run without hardware (all sensor values are simulated)
#define SERIAL_PRINT_CHECK false
#define SERIAL_SPEED 115200
#define NUMBER_OF_TEMPERATURES_SENSORS_ON_ONE_WIRE_BUS 4 //sensori di temperatura
#define DEFAULT_DEBOUNCE_TIME 25 //ms
#define ENABLE_HEATER true
#define ENABLE_HUMIDIFIER true
#define ENABLE_WATER_ELECTROVALVE true
#define TEMPERATURE_PRECISION 9 // DS18B20 digital termometer provides 9-bit to 12-bit Celsius temperature measurements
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
float marginFactor = 5;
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

const unsigned long waterWeight_timeInterval = 10000;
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
#define MAX_NUMBER_OF_COMMANDS_TO_BOARD 20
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

char receivedCommands[MAX_NUMBER_OF_COMMANDS_TO_BOARD][INCOMING_CMD_LEN];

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
int  readFromBoard();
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
  numberOfDevices = sensors.getDeviceCount();

  sensors.setWaitForConversion(false);
  sensors.requestTemperatures();

  if (ENABLE_EXTERNAL_TEMPERATURE_READING){
    externalTemperatureSensor.begin();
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

  if(!deviceOrderingActive){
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
  waterWeight = waterWeight_saturated;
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
  Serial.print('@');
  Serial.print("<BOOT, 1>");
  Serial.println('#');
}

void loop() {
  // RECEIVING FROM RPI
  if(Serial.available() > 0){
    int numberOfCommandsFromBoard = readFromBoard();
    last_serial_alive_time = millis();
    char pendingACK[ACK_LEN] = "";
    for (byte j = 0; j < numberOfCommandsFromBoard; j++) {
      char tag[TAG_LEN], value[VALUE_LEN], uid[UID_LEN];
      if (splitCommand(receivedCommands[j], tag, sizeof(tag), value, sizeof(value), uid, sizeof(uid))) {
        if (strcmp(tag, "ALIVE") == 0) {
          last_serial_alive_time = millis();
          if (commsLossAlarmActive && pythonEverAlive) {
            commsLossLastDurationMs = millis() - commsLossSilenceStartMs;
            commsLossCount++;
          }
          pythonEverAlive = true;
          if (commsLossAlarmActive) {
            // Primo ALIVE dopo un periodo di silenzio (incluso il caso "mai sentito
            // Python dall'avvio"): la torretta era stata forzata in SIG_ALARM in
            // autonomia, ora si riallinea a Python.
            commsLossAlarmActive = false;
            setMachineSignal(lastCommandedMachineSignal);
            // Il failsafe aveva spento le ventole: si riportano all'ultimo valore chiesto
            // da Python (Python non lo rinvia da solo: il collegamento non è un reset).
            fan_speed_cmd = fan_speed_last_cmd;
            analogWrite(FAN_PWM_PIN, (int)(fan_speed_cmd * 255.0f + 0.5f));
          }
          if (strcmp(value, "True") == 0) {
            alive_bit = true;
            serial_communication_is_ok = true;
          } else if (strcmp(value, "False") == 0) {
            alive_bit = false;
            serial_communication_is_ok = true;
          }
        }

        if (strcmp(tag, "HTR01") == 0) {
          if (strcmp(value, "True") == 0) {
            if (fanAllowsHeater()) {
              digitalWrite(HEATER_PIN, HIGH);
            } else {
              // Interblocco: ventole sotto soglia, il comando non viene eseguito.
              digitalWrite(HEATER_PIN, LOW);
              heaterInterlockTripped = true;
            }
          } else if (strcmp(value, "False") == 0) {
            digitalWrite(HEATER_PIN, LOW);
          }
          if(strlen(uid) > 0){
              snprintf(pendingACK, sizeof(pendingACK), "<%s, %s, %s>", tag, value, uid);
          }
        }

        if (strcmp(tag, "HUMER01") == 0) {
          if (strcmp(value, "True") == 0) {
            if (waterAllowsHumidifier()) {
              digitalWrite(HUMIDIFIER_PIN, HIGH);
            } else {
              // Interblocco: acqua sotto il minimo, pompa ferma.
              digitalWrite(HUMIDIFIER_PIN, LOW);
              waterInterlockTripped = true;
            }
          } else if (strcmp(value, "False") == 0) {
            digitalWrite(HUMIDIFIER_PIN, LOW);
          }
          if(strlen(uid) > 0){
              snprintf(pendingACK, sizeof(pendingACK), "<%s, %s, %s>", tag, value, uid);
          }
        }

        if (strcmp(tag, "STPR01") == 0) {
          if (strcmp(value, "MCCW") == 0) {
            motor_moveCCW_automatic_var = true;
            if (DC_MOTOR_ACTIVATED)
            motor_moveCCW_cmd = true;
          } else if (strcmp(value, "MCW") == 0) {
            motor_moveCW_automatic_var = true;
            motor_moveCW_cmd = true;
          } else if (strcmp(value, "STOP") == 0) {
            motor_stop_automatic_var = true;
            motor_stop_cmd = true;
          }
          if(strlen(uid) > 0){
              snprintf(pendingACK, sizeof(pendingACK), "<%s, %s, %s>", tag, value, uid);
          }
        }

        if (strcmp(tag, "ELV01") == 0) {
          if (strcmp(value, "True") == 0) {
            digitalWrite(WATER_ELECTROVALVE_PIN, HIGH);
          } else if (strcmp(value, "False") == 0) {
            digitalWrite(WATER_ELECTROVALVE_PIN, LOW);
          }
          if(strlen(uid) > 0){
              snprintf(pendingACK, sizeof(pendingACK), "<%s, %s, %s>", tag, value, uid);
          }
        }

        if (strcmp(tag, "PWM01") == 0) {
          float u = atof(value);
          if (u < 0.0f) u = 0.0f;
          if (u > 1.0f) u = 1.0f;
          if (u > 0.0f && !fanAllowsHeater()) {
            u = 0.0f;                       // interblocco ventola: duty riscaldatore rifiutato
            heaterInterlockTripped = true;
          }
          u_cmd = u;
          lastCmdMs = millis();   // alimenta il failsafe della sezione HEATER
          if(strlen(uid) > 0){
              snprintf(pendingACK, sizeof(pendingACK), "<%s, %s, %s>", tag, value, uid);
          }
        }

        if (strcmp(tag, "FAN01") == 0) {
          float f = atof(value);
          if (f < 0.0f) f = 0.0f;
          if (f > 1.0f) f = 1.0f;
          fan_speed_cmd = f;
          fan_speed_last_cmd = f;
          analogWrite(FAN_PWM_PIN, (int)(fan_speed_cmd * 255.0f + 0.5f));
          if(strlen(uid) > 0){
              snprintf(pendingACK, sizeof(pendingACK), "<%s, %s, %s>", tag, value, uid);
          }
        }

        if (strcmp(tag, "WMIN01") == 0) {
          // livello minimo dell'acqua in grammi (Python lo rinvia periodicamente)
          float g = atof(value);
          if (g < 0.0f) g = 0.0f;
          if (g > 10000.0f) g = 10000.0f;
          water_min_g = g;
          if(strlen(uid) > 0){
              snprintf(pendingACK, sizeof(pendingACK), "<%s, %s, %s>", tag, value, uid);
          }
        }

        if (strcmp(tag, "SIG01") == 0) {
          if (strcmp(value, "NORMAL") == 0) {
            lastCommandedMachineSignal = SIG_NORMAL;
            setMachineSignal(SIG_NORMAL);
          } else if (strcmp(value, "WARNING") == 0) {
            lastCommandedMachineSignal = SIG_WARNING;
            setMachineSignal(SIG_WARNING);
          } else if (strcmp(value, "ALARM") == 0) {
            lastCommandedMachineSignal = SIG_ALARM;
            setMachineSignal(SIG_ALARM);
          }
          if(strlen(uid) > 0){
              snprintf(pendingACK, sizeof(pendingACK), "<%s, %s, %s>", tag, value, uid);
          }
        }
      }
      else{
        continue;
      }
    }
    if(pendingACK[0] != '\0'){
        Serial.print('@');
        Serial.print(pendingACK);
        Serial.println('#');
        pendingACK[0] = '\0';
        delay(1);
    }
  }
  else{
    if(millis() - last_serial_alive_time > serial_alive_timeout_ms){
      if (!commsLossAlarmActive) {
        // Silenzio seriale prolungato (sia perché il collegamento con Python si è
        // interrotto, sia perché non è mai arrivato il primo ALIVE dall'avvio): la
        // macchina va in allarme in autonomia, senza aspettare un SIG01 da Python
        // che qui non può più arrivare.
        commsLossAlarmActive = true;
        commsLossSilenceStartMs = last_serial_alive_time;   // da quando Python taceva
        setMachineSignal(SIG_ALARM);
      }
      serial_communication_is_ok = false;
      eggsTurnerStepperMotor.stopMotor();
      digitalWrite(HEATER_PIN, LOW);
      digitalWrite(HUMIDIFIER_PIN, LOW);
      digitalWrite(WATER_ELECTROVALVE_PIN, LOW);
      analogWrite(HEATER_PWM_PIN, 0);
      u_cmd = 0.0f;   // altrimenti il duty del riscaldatore continuava fino a FAILSAFE_MS (30 s)
      analogWrite(FAN_PWM_PIN, 0);
      fan_speed_cmd = 0.0f;
    }
  }

  /* TEMPERATURES SECTION */
#if SIMULATION
  if (millis() - _sim_last_upd >= SIM_SENSOR_MS) {
    sim_generateSensors();   // updates temperatures[], humidity_fromDHT22, temp_fromDHT22,
                             //            temperature_externalTemperatureSensor, waterWeight
    gotTemperatures = true;
    _sim_last_upd = millis();
  }
#else
  if(millis() - lastTempRequest >= (conversionTime_DS18B20_sensors * marginFactor)){
    startGetTemperatures = millis();
    if (SERIAL_PRINT_CHECK){
      Serial.print("Time passed btw two T readings: ");
      Serial.print(millis()-lastTempRequest);
    }
    for(uint8_t index = 0; index < numberOfDevices; index++){
      temperatures[index] = sensors.getTempC(Thermometer[index]);

      if(temperatures[index] <= DEVICE_DISCONNECTED){
        deviceDisconnected[index] ++;
      }
      if(temperatures[index] >= DEVICE_ERROR){
        deviceError[index] ++;
      }
    }

    gotTemperatures = true;
    sensors.requestTemperatures();

    if (ENABLE_EXTERNAL_TEMPERATURE_READING){
      temperature_externalTemperatureSensor = externalTemperatureSensor.getTempC(externalTemperatureSensor_address);
      if(temperature_externalTemperatureSensor <= DEVICE_DISCONNECTED){
        deviceDisconnected_externalTemperatureSensor ++;
      }
      if(temperature_externalTemperatureSensor >= DEVICE_ERROR){
        deviceError_externalTemperatureSensor ++;
      }
      externalTemperatureSensor.requestTemperatures();
    }

    lastTempRequest = millis();

    if (SERIAL_PRINT_CHECK){
      Serial.print(" Time needed to read temperatures: ");
      Serial.println(lastTempRequest - startGetTemperatures);
    }
  }
#endif
  /* END TEMPERATURES SECTION */

  /* HEATER SECTION */
  unsigned long now = millis();

  /*
     Failsafe: se il PC smette di aggiornare il duty (crash, cavo staccato, thread
     bloccato) il riscaldatore non deve restare acceso con l'ultimo valore ricevuto.
     Il PC rinvia PWM01 ogni 5 s anche a valore invariato, quindi FAILSAFE_MS = 30 s
     è un margine ampio: scatta solo se la comunicazione è davvero interrotta.
  */
  if (now - lastCmdMs > FAILSAFE_MS) {
    u_cmd = 0.0f;
  }

  /* Interblocco ventola: applicato qui, a monte dell'uscita, a ogni giro di loop().
     Se le ventole non sono sopra soglia il riscaldatore viene tenuto spento comunque
     sia arrivato il comando o qualunque cosa sia successa dopo (es. ventola abbassata
     mentre il riscaldatore era già acceso). */
  if (!fanAllowsHeater()) {
    if (u_cmd > 0.0f) {
      u_cmd = 0.0f;
      heaterInterlockTripped = true;
    }
    if (digitalRead(HEATER_PIN)) {
      heaterInterlockTripped = true;
    }
    digitalWrite(HEATER_PIN, LOW);
  } else {
    heaterInterlockTripped = false;
  }

  if (now - windowStart >= WINDOW_MS) {
    windowStart = now;
  }
  unsigned long onTime = (unsigned long)(u_cmd * WINDOW_MS);
  bool heaterOn = ((now - windowStart) < onTime);
  digitalWrite(HEATER_PWM_PIN, heaterOn ? HIGH : LOW);


  /* HX 711 WATER WEIGHT MEASUREMENT - LOAD CELL */
  /* In simulation, waterWeight is updated by sim_generateSensors() every SIM_SENSOR_MS */
#if !SIMULATION
  if (stepperIsMoving && (!DC_MOTOR_ACTIVATED)){
    waterWeight = waterWeight_saturated;
  }
  else{
    if ((millis() - last_waterWeight_measurementTime) >= waterWeight_timeInterval){
      if (gotTemperatures){
        scale.power_up();
        waterWeight = scale.get_units(5);
        waterWeight = round(waterWeight * 10.0) / 10.0;
        waterWeightMeasured = waterWeight;      // misura reale, per l'interblocco umidificatore
        waterWeightMeasuredValid = true;
        scale.power_down();
        last_waterWeight_measurementTime = millis();
      }
    }
  }
#endif

  /* Interblocco umidificatore: applicato a ogni giro, a monte dell'uscita */
  updateWaterLockout();
  if (!waterAllowsHumidifier()) {
    if (digitalRead(HUMIDIFIER_PIN)) {
      waterInterlockTripped = true;
    }
    digitalWrite(HUMIDIFIER_PIN, LOW);
  } else {
    waterInterlockTripped = false;
  }

  /* DHT22 HUMIDITY SENSOR */
  /* In simulation, humidity_fromDHT22 and temp_fromDHT22 are updated by sim_generateSensors() */
#if !SIMULATION
  humidity_fromDHT22 = dht.readHumidity();
  temp_fromDHT22 = dht.readTemperature();
#endif
  /* END DHT22 HUMIDITY SENSOR */

  /* INDUCTOR INPUT SECTION */
#if SIMULATION
  sim_motor_tick();  // advance motor travel timer and update virtual limit flags
#else
  ccw_inductor_input.periodicRun();
  cw_inductor_input.periodicRun();
#endif
  /* END INDUCTOR INPUT SECTION */

  /*
     Notifica al PC quando un finecorsa viene raggiunto, una volta sola per
     arrivo. Prima usava trigger::catchRisingEdge() (libreria esterna,
     ProfiloLibrary, sorgente non disponibile in questo repo): una volta
     raggiunto un finecorsa getCCW()/getCW() restano "true" finché non
     riparte un movimento nella direzione opposta, e se quella libreria si
     comportasse come un rilevamento di livello invece che di fronte,
     riaccoderebbe <IND_CCW,1>/<IND_CW,1> a ogni giro di loop() invece che una
     volta sola. Sintomo osservato: flusso continuo di ACK "IND_CW"/"IND_CCW"
     pur avendo inviato un solo comando STPR01. Il confronto col valore
     precedente qui sotto è autosufficiente, non dipende da quella libreria.
  */
  bool nowCCW = getCCW();
  bool nowCW  = getCW();
  if(nowCCW && !_prevCCWLimit){
    queueOutgoing("<IND_CCW, 1>");
  }
  if(nowCW && !_prevCWLimit){
    queueOutgoing("<IND_CW, 1>");
  }
  _prevCCWLimit = nowCCW;
  _prevCWLimit  = nowCW;

  /* STEPPER MOTOR CONTROL SECTION */
  if (!DC_MOTOR_ACTIVATED){
    eggsTurnerStepperMotor.periodicRun();
    stepperIsMoving = eggsTurnerStepperMotor.isMovingBackward() || eggsTurnerStepperMotor.isMovingForward();
  }

  switch(eggsTurnerState){
    case 0:
      if(serial_communication_is_ok){
        eggsTurnerState = 1;
      }
      break;
    case 1:
      if(millis() >= 5000){
        eggsTurnerState = 9;
      }
      break;
    case 9: // ZEROING
      if(getCCW()){
        queueOutgoing("<IND_CCW, 1>");

        if (DC_MOTOR_ACTIVATED){
          motorStop(DC_MOTOR_1_IN1, DC_MOTOR_1_IN2);
        }
        else{
          eggsTurnerStepperMotor.stopMotor();
        }

        eggsTurnerState = 20;
      }
      else if(getCW()){
        queueOutgoing("<IND_CW, 1>");

        if (DC_MOTOR_ACTIVATED){
          motorStop(DC_MOTOR_1_IN1, DC_MOTOR_1_IN2);
        }
        else{
          eggsTurnerStepperMotor.stopMotor();
        }

        eggsTurnerState = 20;
      }
      else{
        if (DC_MOTOR_ACTIVATED){
          motorCCW(DC_MOTOR_1_IN1, DC_MOTOR_1_IN2);
          current_DC_motorState_1 = CCW_STATUS;
#if SIMULATION
          sim_startCCW();
#endif
        }
        else{
          eggsTurnerStepperMotor.moveBackward(STEPPER_MOTOR_SPEED_DEFAULT);
        }

        eggsTurnerState = 10;
      }
      break;
    case 10: // WAIT_TO_REACH_LEFT_SIDE_INDUCTOR
      if(getCCW()){
        if (DC_MOTOR_ACTIVATED){
          motorStop(DC_MOTOR_1_IN1, DC_MOTOR_1_IN2);
        }
        else{
          eggsTurnerStepperMotor.stopMotor();
        }
        eggsTurnerState = 20;
      }
      break;
    case 20:
      if(motorAutomaticControl_var){
        if(motor_moveCCW_automatic_var){
          if (DC_MOTOR_ACTIVATED){
            motorCCW(DC_MOTOR_1_IN1, DC_MOTOR_1_IN2);
            current_DC_motorState_1 = CCW_STATUS;
#if SIMULATION
            sim_startCCW();
#endif
          }
          else{
            eggsTurnerStepperMotor.moveBackward(STEPPER_MOTOR_SPEED_DEFAULT);
          }
          eggsTurnerState = 50;
        }
        if(motor_moveCW_automatic_var){
          if (DC_MOTOR_ACTIVATED){
            motorCW(DC_MOTOR_1_IN1, DC_MOTOR_1_IN2);
            current_DC_motorState_1 = CW_STATUS;
#if SIMULATION
            sim_startCW();
#endif
          }
          else{
            eggsTurnerStepperMotor.moveForward(STEPPER_MOTOR_SPEED_DEFAULT);
          }
          eggsTurnerState = 30;
        }
        if(motor_stop_automatic_var){
          if (DC_MOTOR_ACTIVATED){
            motorStop(DC_MOTOR_1_IN1, DC_MOTOR_1_IN2);
          }
          else{
            eggsTurnerStepperMotor.stopMotor();
          }
        }
      }
      else{
        eggsTurnerState = 100;
      }
      break;
    case 30: // WAIT_TO_REACH_RIGHT_SIDE_INDUCTOR
        if(getCW()){
          if (DC_MOTOR_ACTIVATED){
            motorStop(DC_MOTOR_1_IN1, DC_MOTOR_1_IN2);
          }
          else{
            eggsTurnerStepperMotor.stopMotor();
          }
          eggsTurnerState = 20;
        }
      break;
    case 50: // WAIT_TO_REACH_LEFT_SIDE_INDUCTOR
        if(getCCW()){
          if (DC_MOTOR_ACTIVATED){
            motorStop(DC_MOTOR_1_IN1, DC_MOTOR_1_IN2);
          }
          else{
            eggsTurnerStepperMotor.stopMotor();
          }
          eggsTurnerState = 20;
        }
      break;
    case 100:
      motor_moveCCW_cmd_trigger.periodicRun(motor_moveCCW_cmd);
      motor_moveCW_cmd_trigger.periodicRun(motor_moveCW_cmd);
      motor_stop_cmd_trigger.periodicRun(motor_stop_cmd);

      if(motor_moveCCW_cmd_trigger.catchRisingEdge()){
        if(getCCW()){
          queueOutgoing("<IND_CCW, 1>");
        }
        else{
          if (DC_MOTOR_ACTIVATED){
            motorCCW(DC_MOTOR_1_IN1, DC_MOTOR_1_IN2);
            current_DC_motorState_1 = CCW_STATUS;
#if SIMULATION
            sim_startCCW();
#endif
          }
          else{
            eggsTurnerStepperMotor.moveBackward(STEPPER_MOTOR_SPEED_DEFAULT);
          }
        }
      }
      else if(motor_moveCW_cmd_trigger.catchRisingEdge()){
        if(getCW()){
          queueOutgoing("<IND_CW, 1>");
        }
        else{
          if (DC_MOTOR_ACTIVATED){
            motorCW(DC_MOTOR_1_IN1, DC_MOTOR_1_IN2);
            current_DC_motorState_1 = CW_STATUS;
#if SIMULATION
            sim_startCW();
#endif
          }
          else{
            eggsTurnerStepperMotor.moveForward(STEPPER_MOTOR_SPEED_DEFAULT);
          }
        }
      }
      else if(motor_stop_cmd_trigger.catchRisingEdge()){
        if (DC_MOTOR_ACTIVATED){
            motorStop(DC_MOTOR_1_IN1, DC_MOTOR_1_IN2);
          }
          else{
            eggsTurnerStepperMotor.stopMotor();
          }
      }

      /* MECHANICAL SAFETY */
      if(getCCW()
          and
          (
            (
              (!DC_MOTOR_ACTIVATED)
              and
              eggsTurnerStepperMotor.isMovingBackward()
            )
            or
            (
              DC_MOTOR_ACTIVATED
              and
              current_DC_motorState_1 == CCW_STATUS
            )
          )
        ){
        if (DC_MOTOR_ACTIVATED){
          motorStop(DC_MOTOR_1_IN1, DC_MOTOR_1_IN2);
        }
        else{
          eggsTurnerStepperMotor.stopMotor();
        }
      }
      if(getCW()
          and
          (
            (
              (!DC_MOTOR_ACTIVATED)
              and
              eggsTurnerStepperMotor.isMovingForward()
            )
            or
            (
              DC_MOTOR_ACTIVATED
              and
              current_DC_motorState_1 == CW_STATUS
            )
          )
        ){
        if (DC_MOTOR_ACTIVATED){
          motorStop(DC_MOTOR_1_IN1, DC_MOTOR_1_IN2);
        }
        else{
          eggsTurnerStepperMotor.stopMotor();
        }
      }

      break;
    default:
      break;
  }
  /* END STEPPER MOTOR CONTROL SECTION */

  /* MACHINE SINGALING DEVICE - SECTION */
  for (int i = 0; i < NUMBER_OF_MACHINE_SIGNALS; i++) updateSignalOutput(lightOutputs[i]);
  updateSignalOutput(buzzerOutput);
  /* END MACHINE SINGALING DEVICE - SECTION */


  if(gotTemperatures){
    dtostrf(temperatures[0], 1, 1, fbuffChar);
    queueOutgoing("<TMP01,%s>", fbuffChar);

    dtostrf(temperatures[1], 1, 1, fbuffChar);
    queueOutgoing("<TMP02,%s>", fbuffChar);

    dtostrf(temperatures[2], 1, 1, fbuffChar);
    queueOutgoing("<TMP03,%s>", fbuffChar);

    dtostrf(temperatures[3], 1, 1, fbuffChar);
    queueOutgoing("<TMP04,%s>", fbuffChar);

    dtostrf(humidity_fromDHT22, 1, 1, fbuffChar);
    queueOutgoing("<HUM01,%s>", fbuffChar);

    dtostrf(temp_fromDHT22, 1, 1, fbuffChar);
    queueOutgoing("<HTP01,%s>", fbuffChar);

    dtostrf(temperature_externalTemperatureSensor, 1, 1, fbuffChar);
    queueOutgoing("<EXTT,%s>", fbuffChar);

    dtostrf(waterWeight, 1, 1, fbuffChar);
    queueOutgoing("<WGT01,%s>", fbuffChar);

    /*
       DIAGNOSTICA - si può togliere quando il problema dei silenzi è chiuso.
       UPT = millis() della scheda, MEM = RAM libera. Servono a distinguere tre
       cause che dal PC appaiono identiche (nessun dato per ~2.4 s):
         - uptime che riparte da ~0   -> la scheda si è riavviata
         - uptime continuo ma con un salto di ~2400 ms -> firmware bloccato
         - uptime che avanza regolare  -> la scheda non ha mai smesso di
                                          trasmettere: il problema è lato PC
       MEM basso è normale su un UNO (2 KB totali): qui non indica più
       frammentazione da String (eliminata), resta comunque utile come
       margine generale di sicurezza.
    */
    queueOutgoing("<UPT,%lu>", millis());
    queueOutgoing("<MEM,%d>", freeRam());
    queueOutgoing("<CLDUR,%lu>", commsLossLastDurationMs);        // durata (ms) dell'ultima perdita di comunicazione
    queueOutgoing("<CLOSS,%u>", commsLossCount);                  // quante perdite di comunicazione dall'avvio
    queueOutgoing("<HINT,%d>", heaterInterlockTripped ? 1 : 0);   // 1 = interblocco riscaldatore-ventola intervenuto
    queueOutgoing("<WINT,%d>", waterInterlockTripped ? 1 : 0);    // 1 = interblocco umidificatore-livello acqua intervenuto

    gotTemperatures = false;
  }

  // SENDING TO RPY
  if(listofDataToSend_numberOfData > 0 && serial_communication_is_ok){
    Serial.print('@');
    for(byte i = 0; i < listofDataToSend_numberOfData; i++){
      Serial.print(listofDataToSend[i]);
    }
    Serial.println('#');
  }
  listofDataToSend_numberOfData = 0;

  if (SERIAL_PRINT_CHECK){
    cycle_time = millis() - last_cycle_time;
    last_cycle_time = millis();
    if (cycle_time > 20){
        Serial.println(cycle_time);
    }
  }
  delay(1);

  /* reset command section */
  motor_moveCCW_automatic_var = false;
  motor_moveCW_automatic_var = false;
  motor_stop_automatic_var = false;

  motor_moveCCW_cmd = false;
  motor_moveCW_cmd = false;
  motor_stop_cmd = false;

  if(!ENABLE_HEATER){
    digitalWrite(HEATER_PIN, LOW);
  }

  if(!ENABLE_HUMIDIFIER){
    digitalWrite(HUMIDIFIER_PIN, LOW);
  }

  if(!ENABLE_WATER_ELECTROVALVE){
    digitalWrite(WATER_ELECTROVALVE_PIN, LOW);
  }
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
  extern int __heap_start, *__brkval;
  int v;
  return (int)&v - (__brkval == 0 ? (int)&__heap_start : (int)__brkval);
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

int readFromBoard(){
  receivingDataFromBoard = true;
  byte rcIndex = 0;
  bool saving = false;
  bool enableReading = false;
  byte receivedCommandsIndex = 0;

  unsigned long  startReceiving = millis();

  while(receivingDataFromBoard){
    if(Serial.available() > 0){
      startReceiving = millis();
      char rc = Serial.read();

      if(rc == '@'){
        enableReading = true;
      }

      if(enableReading){
        if(rc == '<'){
          saving = true;
          rcIndex = 0;
        }
        else if(rc == '>'){
          // Scrive direttamente nel buffer fisso del comando corrente: niente
          // più buffer di appoggio da ricopiare in una String.
          if (receivedCommandsIndex < MAX_NUMBER_OF_COMMANDS_TO_BOARD) {
            receivedCommands[receivedCommandsIndex][rcIndex] = '\0';
            receivedCommandsIndex ++;
          }
          rcIndex = 0;
          saving = false;
        }
        else if(rc == '#'){
          receivingDataFromBoard = false;
        }
        else{
          if(saving && receivedCommandsIndex < MAX_NUMBER_OF_COMMANDS_TO_BOARD
                    && rcIndex < (INCOMING_CMD_LEN - 1)){
            receivedCommands[receivedCommandsIndex][rcIndex] = rc;
            rcIndex ++;
          }
        }
      }
    }
    else{
      if((millis() - startReceiving) > 150){
        receivingDataFromBoard = false;
      }
    }
  }
  return receivedCommandsIndex;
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
  if (tagLen >= tagSize) tagLen = tagSize - 1;
  strncpy(tag, input, tagLen);
  tag[tagLen] = '\0';

  const char *valueStart = firstComma + 1;
  const char *valueEnd = secondComma ? secondComma : (input + strlen(input));
  size_t valueLen = (size_t)(valueEnd - valueStart);
  if (valueLen >= valueSize) valueLen = valueSize - 1;
  strncpy(value, valueStart, valueLen);
  value[valueLen] = '\0';

  if (secondComma) {
    size_t uidLen = strlen(secondComma + 1);
    if (uidLen >= uidSize) uidLen = uidSize - 1;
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

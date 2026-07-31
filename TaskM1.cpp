/*
  ============================================================
  SIT315 Module 1: Real-Time and Embedded Systems
  Automatic Irrigation System
  ============================================================

  SYSTEM OVERVIEW
  ------------------------------------------------------------
  The system controls two irrigation zones.

  Each zone contains:
    1. An analog moisture input represented by a potentiometer.
    2. A digital dry/wet signal represented by a switch.
    3. An LED representing the irrigation valve.

  The system also contains:
    1. A temperature sensor.
    2. A maintenance-mode pushbutton.
    3. A red LED showing maintenance mode.
    4. A Timer1 interrupt for periodic monitoring.

  SENSE:
    - Read two moisture levels.
    - Read two digital dry/wet signals.
    - Read the air temperature.
    - Detect the maintenance button.

  THINK:
    - Determine whether each zone is dry.
    - Confirm that analog moisture is below the threshold.
    - Check that maintenance mode is not active.
    - Check that the valve is not already active.
    - Check that the one-hour cooldown has completed.
    - Select watering duration according to temperature.

  ACT:
    - Turn on the corresponding zone LED.
    - Keep the LED on for the selected duration.
    - Turn it off without using delay().
    - Turn on the red LED during maintenance mode.

  INTERRUPTS USED
  ------------------------------------------------------------
  1. External interrupt:
       D2 maintenance button
       attachInterrupt()

  2. Pin Change Interrupt:
       D8 = PB0 = PCINT0
       D9 = PB1 = PCINT1
       Both are handled by PCINT0_vect.

  3. Timer1 interrupt:
       Runs once per second.
       Requests periodic monitoring and logging.

  INTERRUPT SAFETY
  ------------------------------------------------------------
  - No delay() is used.
  - No Serial.print() is used inside an ISR.
  - No analogRead() is used inside an ISR.
  - ISRs only update flags and small counters.
  - Shared ISR variables are declared volatile.
  - The 32-bit timer value is copied atomically.
*/

// ============================================================
// DEMONSTRATION OR REAL-TIME MODE
// ============================================================

/*
  Set DEMO_MODE to 1 when demonstrating the system in TinkerCad.

  Demo mode uses:
    - Logging every 20 seconds
    - Cooldown of 30 seconds
    - Short irrigation durations (10 / 15 / 20 seconds)

  Set DEMO_MODE to 0 for the intended real system.

  Real mode uses:
    - Logging every 5 minutes
    - Cooldown of 1 hour
    - Longer irrigation durations (120 / 300 / 480 seconds)
*/

#define DEMO_MODE 1

#if DEMO_MODE

const uint16_t LOG_INTERVAL_SECONDS = 20;
const uint32_t WATERING_COOLDOWN_SECONDS = 30UL;

const uint16_t COOL_WATERING_SECONDS = 10;
const uint16_t NORMAL_WATERING_SECONDS = 15;
const uint16_t HOT_WATERING_SECONDS = 20;

#else

const uint16_t LOG_INTERVAL_SECONDS = 300;
const uint32_t WATERING_COOLDOWN_SECONDS = 3600UL;

const uint16_t COOL_WATERING_SECONDS = 120;
const uint16_t NORMAL_WATERING_SECONDS = 300;
const uint16_t HOT_WATERING_SECONDS = 480;

#endif

// ============================================================
// PIN DEFINITIONS
// ============================================================

// Analog sensor pins
const uint8_t ZONE_1_MOISTURE_ANALOG_PIN = A0;
const uint8_t ZONE_2_MOISTURE_ANALOG_PIN = A1;
const uint8_t TEMPERATURE_SENSOR_PIN = A2;

// Digital moisture signals
//
// D8 belongs to Port B bit 0:
// D8 = PB0 = PCINT0
//
// D9 belongs to Port B bit 1:
// D9 = PB1 = PCINT1
const uint8_t ZONE_1_DRY_SIGNAL_PIN = 8;
const uint8_t ZONE_2_DRY_SIGNAL_PIN = 9;

// Output LEDs representing irrigation valves
const uint8_t ZONE_1_VALVE_LED_PIN = 5;
const uint8_t ZONE_2_VALVE_LED_PIN = 6;

// Maintenance controls
const uint8_t MAINTENANCE_BUTTON_PIN = 2;
const uint8_t MAINTENANCE_STATUS_LED_PIN = 4;

// ============================================================
// SYSTEM SETTINGS
// ============================================================

const uint8_t ZONE_COUNT = 2;

/*
  Moisture calibration:
  A reading close to 0 represents dry soil.
  A reading close to 1023 represents wet soil.
*/
const int MOISTURE_RAW_DRY = 0;
const int MOISTURE_RAW_WET = 1023;

/*
  Irrigation is considered only when moisture is at or below this percentage.
*/
const int DRY_MOISTURE_THRESHOLD_PERCENT = 35;

/*
  Ignore repeated pin-change events occurring within this
  period. This helps protect against switch contact bounce.
*/
const unsigned long ZONE_DEBOUNCE_MILLISECONDS = 200;

/*
  Maintenance-button debounce period.
*/
const unsigned long BUTTON_DEBOUNCE_MILLISECONDS = 250;

/*
  Bit mask representing both zones.

  Bit 0 = Zone 1
  Bit 1 = Zone 2
*/
const uint8_t ALL_ZONE_FLAGS = 0b00000011;

// ============================================================
// ZONE STATE STRUCTURE
// ============================================================

/*
  Each irrigation zone needs its own state.

  This allows each zone to independently remember:
    - Its sensor pins
    - Its valve LED
    - Whether its valve is currently active
    - Whether it has previously watered
    - When watering started
    - When its valve should turn off
    - When its most recent digital event was handled
*/

struct ZoneState
{
  uint8_t moistureAnalogPin;
  uint8_t drySignalPin;
  uint8_t valveLedPin;

  bool valveOn;
  bool hasWatered;

  uint32_t lastWateringStartTime;
  uint32_t valveOffTime;

  unsigned long lastInputHandledMilliseconds;
};

// ============================================================
// ZONE DEFINITIONS
// ============================================================

ZoneState zones[ZONE_COUNT] =
{
  {
    ZONE_1_MOISTURE_ANALOG_PIN,
    ZONE_1_DRY_SIGNAL_PIN,
    ZONE_1_VALVE_LED_PIN,

    false,  // valveOn
    false,  // hasWatered

    0,      // lastWateringStartTime
    0,      // valveOffTime

    0       // lastInputHandledMilliseconds
  },

  {
    ZONE_2_MOISTURE_ANALOG_PIN,
    ZONE_2_DRY_SIGNAL_PIN,
    ZONE_2_VALVE_LED_PIN,

    false,
    false,

    0,
    0,

    0
  }
};

// ============================================================
// VARIABLES SHARED WITH INTERRUPTS
// ============================================================

/*
  zoneChangeFlags:

  Bit 0 is set when D8 changes.
  Bit 1 is set when D9 changes.
*/
volatile uint8_t zoneChangeFlags = 0;

/*
  Set by Timer1 when a periodic task should be completed.
*/
volatile bool periodicTaskRequested = false;

/*
  Set when the maintenance button produces a falling-edge
  external interrupt.
*/
volatile bool maintenanceButtonEventRequested = false;

/*
  Total system-running time measured in seconds.

  This is increased once per second by Timer1.
*/
volatile uint32_t systemSeconds = 0;

/*
  Counts Timer1 events until it reaches the required periodic logging interval.
*/
volatile uint16_t periodicSecondCounter = 0;

/*
  Stores the previous state of Port B.

  It is used to detect whether PB0, PB1, or both pins changed.
*/
volatile uint8_t previousPortBState = 0;

// ============================================================
// MAIN PROGRAM STATE
// ============================================================

/*
  false = normal irrigation mode
  true  = maintenance mode
*/
bool maintenanceMode = false;

/*
  Used for maintenance-button debounce.
*/
unsigned long lastMaintenanceButtonTime = 0;

// ============================================================
// FUNCTION DECLARATIONS
// ============================================================

void configurePinChangeInterrupts();
void configureTimer1();

void maintenanceButtonISR();

void copyInterruptData(
  uint32_t &currentTime,
  uint8_t &changedZoneFlags,
  bool &periodicEvent,
  bool &maintenanceEvent
);

int readMoistureRaw(uint8_t analogPin);
int convertMoistureToPercent(int rawReading);
int readMoisturePercent(uint8_t analogPin);

float readTemperatureCelsius();

uint16_t determineWateringDuration(
  float temperatureCelsius
);

void processMaintenanceButton(
  bool maintenanceEvent,
  uint32_t currentTime
);

void processZoneEvents(
  uint8_t changedZoneFlags,
  bool periodicEvent,
  uint32_t currentTime
);

void evaluateZone(
  uint8_t zoneIndex,
  bool causedByPinChange,
  uint32_t currentTime
);

void startIrrigation(
  uint8_t zoneIndex,
  uint32_t currentTime,
  int moisturePercent,
  float temperatureCelsius,
  uint16_t wateringDuration
);

void updateActiveValves(uint32_t currentTime);

void stopIrrigation(
  uint8_t zoneIndex,
  uint32_t currentTime
);

void stopAllIrrigation(uint32_t currentTime);

void logSystemState(uint32_t currentTime);
void printStartupInformation();

// ============================================================
// SETUP
// ============================================================

void setup()
{
  Serial.begin(9600);

  // Configure the digital dry-signal inputs
  pinMode(ZONE_1_DRY_SIGNAL_PIN, INPUT_PULLUP);
  pinMode(ZONE_2_DRY_SIGNAL_PIN, INPUT_PULLUP);

  // Configure the maintenance button
  pinMode(MAINTENANCE_BUTTON_PIN, INPUT_PULLUP);

  // Configure ouput LED
  pinMode(ZONE_1_VALVE_LED_PIN, OUTPUT);
  pinMode(ZONE_2_VALVE_LED_PIN, OUTPUT);
  pinMode(MAINTENANCE_STATUS_LED_PIN, OUTPUT);

  // Start with every LED off.
  digitalWrite(ZONE_1_VALVE_LED_PIN, LOW);
  digitalWrite(ZONE_2_VALVE_LED_PIN, LOW);
  digitalWrite(MAINTENANCE_STATUS_LED_PIN, LOW);

  // Configure the external interrupt on MAINTENANCE BOTTON
  // FALLING is used because the pin changes from HIGH to LOW when the button is pressed.
  attachInterrupt(
    digitalPinToInterrupt(MAINTENANCE_BUTTON_PIN),
    maintenanceButtonISR,
    FALLING
  );

  // Configure PCI and Timer1
  // Interrupts are temporarily disabled while the timer and
  // pin-change interrupt registers are configured.

  noInterrupts();
  configurePinChangeInterrupts();
  configureTimer1();

  /*
    Request an initial periodic check when the program begins.
    This causes the program to:
      - Read all sensors
      - Evaluate both zones
      - Print the initial state
  */
  periodicTaskRequested = true;
  interrupts();
  printStartupInformation();
}

// ============================================================
// MAIN LOOP
// ============================================================

void loop()
{
  /*
    Local copies of ISR-shared data.

    The main program should work with local copies rather than
    repeatedly reading volatile variables.
  */
  uint32_t currentTime;
  uint8_t changedZoneFlags;
  bool periodicEvent;
  bool maintenanceEvent;

  /*
    Copy the ISR data while interrupts are temporarily disabled.
  */
  copyInterruptData(
    currentTime,
    changedZoneFlags,
    periodicEvent,
    maintenanceEvent
  );

  // Process a maintenance-button event, if one occurred.
  processMaintenanceButton(
    maintenanceEvent,
    currentTime
  );

  /*
    Process:
      - Event-based moisture changes from PCI
      - Periodic moisture checks requested by Timer1
  */
  processZoneEvents(
    changedZoneFlags,
    periodicEvent,
    currentTime
  );

  /*
    Check whether any active valve has reached its scheduled switch-off time.
  */
  updateActiveValves(currentTime);

  /*
    The timer ISR only requests the periodic task.

    Sensor reading and Serial output are completed here in the
    main program, not inside the ISR.
  */
  if (periodicEvent)
  {
    logSystemState(currentTime);
  }
}

// ============================================================
// PIN CHANGE INTERRUPT CONFIGURATION
// ============================================================

void configurePinChangeInterrupts()
{
  /*
   Arduino Uno / ATmega328P mapping:
    D8 = PB0 = individual interrupt source PCINT0
    D9 = PB1 = individual interrupt source PCINT1
   Both pins are on Port B and belong to pin-change
   interrupt group 0. Therefore, a change on either pin
   calls the shared interrupt vector: ISR(PCINT0_vect)
   The ISR must read PINB to determine which pin changed.
  */

  /*
    Store the initial Port B state before enabling PCI.
  */
  previousPortBState = PINB;

  /*
    Enable the pin-change interrupt group for Port B.
    PCIE0 is the enable bit for PCINT0-PCINT7.
  */
  PCICR |= (1 << PCIE0);

  /*
    Enable individual PCI inputs:
      PCINT0 = PB0 = D8
      PCINT1 = PB1 = D9
  */
  PCMSK0 |= (1 << PCINT0);
  PCMSK0 |= (1 << PCINT1);
}

// ============================================================
// TIMER1 CONFIGURATION
// ============================================================

void configureTimer1()
{
  /*
    Timer1 will generate one interrupt every second.
  */

  // Clear Timer1 Control Register A.
  TCCR1A = 0;

  // Clear Timer1 Control Register B.
  TCCR1B = 0;

  // Start the counter from zero.
  TCNT1 = 0;

  /*
    Set the output compare value.
    Timer1 will produce a compare-match event after counting
    from 0 to 15624.
  */
  OCR1A = 15624;

  /*
    Enable CTC mode: Clear Timer on Compare Match.
    When the timer reaches OCR1A, it automatically resets to 0.
  */
  TCCR1B |= (1 << WGM12);

  /*
    Set the Timer1 prescaler to 1024.
    CS12 = 1
    CS11 = 0
    CS10 = 1
  */
  TCCR1B |= (1 << CS12);
  TCCR1B |= (1 << CS10);

  /*
    Enable the Timer1 Output Compare A interrupt.
  */
  TIMSK1 |= (1 << OCIE1A);
}

// ============================================================
// EXTERNAL INTERRUPT SERVICE ROUTINE
// ============================================================

void maintenanceButtonISR()
{
  /*
    The ISR only informs the main program that the button was pressed.
  */
  maintenanceButtonEventRequested = true;
}

// ============================================================
// PIN CHANGE INTERRUPT SERVICE ROUTINE
// ============================================================

ISR(PCINT0_vect)
{
  /*
    Read the current state of the complete Port B register.
  */
  uint8_t currentPortBState = PINB;

  /*
    XOR compares the current and previous Port B states.
    A result bit of 1 means that the corresponding input changed.
    The mask keeps only:
      PB0 = D8
      PB1 = D9
  */
  uint8_t changedPins =
    (currentPortBState ^ previousPortBState)
    & ((1 << PB0) | (1 << PB1));

  /*
    Save the state for the next PCI event.
  */
  previousPortBState = currentPortBState;

  /*
    Set bit 0 when D8 changes.
  */
  if (changedPins & (1 << PB0))
  {
    zoneChangeFlags |= 0b00000001;
  }

  /*
    Set bit 1 when D9 changes.
  */
  if (changedPins & (1 << PB1))
  {
    zoneChangeFlags |= 0b00000010;
  }
}

// ============================================================
// TIMER1 INTERRUPT SERVICE ROUTINE
// ============================================================

ISR(TIMER1_COMPA_vect)
{
  /*
    This ISR executes once every second.
  */

  systemSeconds++;
  periodicSecondCounter++;

  /*
    When the required interval has passed, request a periodic system task.
  */
  if (periodicSecondCounter >= LOG_INTERVAL_SECONDS)
  {
    periodicSecondCounter = 0;
    periodicTaskRequested = true;
  }
}

// ============================================================
// COPY SHARED INTERRUPT DATA
// ============================================================

void copyInterruptData(
  uint32_t &currentTime,
  uint8_t &changedZoneFlags,
  bool &periodicEvent,
  bool &maintenanceEvent
)
{
  /*
    Temporarily disable interrupts so that shared values cannot
    change while they are being copied.
  */

  noInterrupts();

  currentTime = systemSeconds;

  changedZoneFlags = zoneChangeFlags;
  zoneChangeFlags = 0;

  periodicEvent = periodicTaskRequested;
  periodicTaskRequested = false;

  maintenanceEvent = maintenanceButtonEventRequested;
  maintenanceButtonEventRequested = false;

  interrupts();
}

// ============================================================
// SENSOR READING FUNCTIONS
// ============================================================

int readMoistureRaw(uint8_t analogPin)
{
  /*
    analogRead() returns a value between 0 and 1023.
  */
  return analogRead(analogPin);
}

int convertMoistureToPercent(int rawReading)
{
  /*
    Convert the raw potentiometer value into a percentage.
    Raw 0: 0% moisture
    Raw 1023: 100% moisture
  */

  long moisturePercent = map(
    rawReading,
    MOISTURE_RAW_DRY,
    MOISTURE_RAW_WET,
    0,
    100
  );

  /*
    Constrain the result to protect against values outside the
    calibration range.
  */
  moisturePercent = constrain(
    moisturePercent,
    0,
    100
  );

  return (int)moisturePercent;
}

int readMoisturePercent(uint8_t analogPin)
{
  int rawReading = readMoistureRaw(analogPin);

  return convertMoistureToPercent(rawReading);
}

float readTemperatureCelsius()
{
  /*
    Read the analog voltage.
  */
  int rawTemperature = analogRead(TEMPERATURE_SENSOR_PIN);

  /*
    Convert the 10-bit reading into voltage.
    Arduino reference voltage = 5 V
    Maximum ADC value = 1023
  */
  float voltage = rawTemperature * (5.0 / 1023.0);

  /*
    Temperature = (voltage - 0.5) × 100
  */
  float temperatureCelsius =
    (voltage - 0.5) * 100.0;

  return temperatureCelsius;
}

// ============================================================
// WATERING-DURATION DECISION
// ============================================================

uint16_t determineWateringDuration(
  float temperatureCelsius
)
{
  /*
    Cooler weather requires a shorter irrigation duration.
  */
  if (temperatureCelsius < 20.0)
  {
    return COOL_WATERING_SECONDS;
  }

  /*
    Normal temperature requires a medium duration.
  */
  if (temperatureCelsius < 30.0)
  {
    return NORMAL_WATERING_SECONDS;
  }

  /*
    Hot weather requires the longest duration.
  */
  return HOT_WATERING_SECONDS;
}

// ============================================================
// MAINTENANCE-BUTTON PROCESSING
// ============================================================

void processMaintenanceButton(
  bool maintenanceEvent,
  uint32_t currentTime
)
{
  if (!maintenanceEvent)
  {
    return;
  }

  unsigned long currentMilliseconds = millis();

  /*
    Ignore repeated events caused by button bounce.
  */
  if (currentMilliseconds - lastMaintenanceButtonTime < BUTTON_DEBOUNCE_MILLISECONDS)
  {
    return;
  }

  lastMaintenanceButtonTime = currentMilliseconds;

  /*
    Toggle maintenance mode.
    First press: false becomes true.
    Second press: true becomes false.
  */
  maintenanceMode = !maintenanceMode;

  if (maintenanceMode)
  {
    /*
      Maintenance mode is active.
      The red status LED turns on and all irrigation valves immediately turn off.
    */

    digitalWrite(
      MAINTENANCE_STATUS_LED_PIN,
      HIGH
    );

    Serial.println();
    Serial.println(
      F("[EXTERNAL INTERRUPT] Maintenance button pressed")
    );

    Serial.println(
      F("[SYSTEM] Maintenance mode ON")
    );

    Serial.println(
      F("[SYSTEM] Irrigation has been disabled")
    );

    stopAllIrrigation(currentTime);
  }
  else
  {
    /*
      Maintenance mode has ended.
      The red status LED turns off.
    */

    digitalWrite(
      MAINTENANCE_STATUS_LED_PIN,
      LOW
    );

    Serial.println();
    Serial.println(
      F("[EXTERNAL INTERRUPT] Maintenance button pressed")
    );

    Serial.println(
      F("[SYSTEM] Maintenance mode OFF")
    );

    Serial.println(
      F("[SYSTEM] Irrigation has been enabled")
    );

    Serial.println(
      F("[SYSTEM] Zones will be checked at the next event "
        "or periodic cycle")
    );
  }
}

// ============================================================
// PROCESS EVENT-BASED AND PERIODIC ZONE CHECKS
// ============================================================

void processZoneEvents(
  uint8_t changedZoneFlags,
  bool periodicEvent,
  uint32_t currentTime
)
{
  /*
    Begin with the zone flags produced by PCI.
  */
  uint8_t zonesToEvaluate = changedZoneFlags;

  /*
    During each periodic task, evaluate both zones.

    This is important because a dry switch may remain LOW after
    the one-hour cooldown expires.

    Without periodic evaluation, the system would wait for the
    switch to change before reconsidering irrigation.
  */
  if (periodicEvent)
  {
    zonesToEvaluate |= ALL_ZONE_FLAGS;
  }

  /*
    Evaluate each requested zone.
  */
  for (
    uint8_t zoneIndex = 0;
    zoneIndex < ZONE_COUNT;
    zoneIndex++
  )
  {
    uint8_t zoneMask = (1 << zoneIndex);

    if (zonesToEvaluate & zoneMask)
    {
      bool causedByPinChange = changedZoneFlags & zoneMask;

      evaluateZone(
        zoneIndex,
        causedByPinChange,
        currentTime
      );
    }
  }
}

// ============================================================
// EVALUATE ONE IRRIGATION ZONE
// ============================================================

void evaluateZone(
  uint8_t zoneIndex,
  bool causedByPinChange,
  uint32_t currentTime
)
{
  ZoneState &zone = zones[zoneIndex];

  /*
    Debounce only event-driven PCI checks.
    Periodic Timer1 checks should always be allowed.
  */
  if (causedByPinChange)
  {
    unsigned long currentMilliseconds = millis();

    if (currentMilliseconds - zone.lastInputHandledMilliseconds < ZONE_DEBOUNCE_MILLISECONDS)
    {
      return;
    }

    zone.lastInputHandledMilliseconds = currentMilliseconds;
  }

  /*
    Read the digital dry/wet signal.

    LOW:
      Switch closed
      Zone is reporting dry

    HIGH:
      Switch open
      Zone is reporting wet
  */
  bool digitalDry = digitalRead(zone.drySignalPin) == LOW;

  /*
    Read the analog moisture percentage.
  */
  int moisturePercent = readMoisturePercent(zone.moistureAnalogPin);

  // ----------------------------------------------------------
  // Print the evaluation source
  // ----------------------------------------------------------

  Serial.println();

  if (causedByPinChange)
  {
    Serial.print(F("[PCI EVENT] "));
  }
  else
  {
    Serial.print(F("[PERIODIC CHECK] "));
  }

  Serial.print(F("Zone "));
  Serial.println(zoneIndex + 1);

  // ----------------------------------------------------------
  // Print the sensor states
  // ----------------------------------------------------------

  Serial.print(F("Digital soil state: "));

  if (digitalDry)
  {
    Serial.println(F("DRY"));
  }
  else
  {
    Serial.println(F("WET"));
  }

  Serial.print(F("Analog moisture: "));
  Serial.print(moisturePercent);
  Serial.println(F("%"));

  // ----------------------------------------------------------
  // Decision 1: digital signal must report dry soil
  // ----------------------------------------------------------

  if (!digitalDry)
  {
    Serial.print(F("[DECISION] Zone "));
    Serial.print(zoneIndex + 1);
    Serial.println(F(" does not require irrigation."));

    return;
  }

  // ----------------------------------------------------------
  // Decision 2: analog reading must also be below threshold
  // ----------------------------------------------------------

  /*
    Requiring agreement between the digital and analog inputs.
    This can reduce false irrigation caused by a single noisy or incorrectly adjusted signal.
  */
  if (moisturePercent > DRY_MOISTURE_THRESHOLD_PERCENT)
  {
    Serial.print(F("[DECISION] Zone "));
    Serial.print(zoneIndex + 1);

    Serial.println(F(" digital signal reports DRY, but analog moisture is above the threshold."));

    Serial.println(F("[ACTION] Irrigation remains OFF."));

    return;
  }

  // ----------------------------------------------------------
  // Decision 3: maintenance mode must not be active
  // ----------------------------------------------------------

  if (maintenanceMode)
  {
    Serial.print(F("[BLOCKED] Zone "));
    Serial.print(zoneIndex + 1);
    Serial.println(F(" cannot irrigate during maintenance mode."));

    return;
  }

  // ----------------------------------------------------------
  // Decision 4: valve must not already be active
  // ----------------------------------------------------------

  if (zone.valveOn)
  {
    Serial.print(F("[STATE] Zone "));
    Serial.print(zoneIndex + 1);

    Serial.println(F(" valve is already active."));

    return;
  }

  // ----------------------------------------------------------
  // Decision 5: cooldown must have completed
  // ----------------------------------------------------------

  if (zone.hasWatered)
  {
    uint32_t elapsedTime = currentTime - zone.lastWateringStartTime;
    if (elapsedTime < WATERING_COOLDOWN_SECONDS)
    {
      uint32_t remainingCooldown = WATERING_COOLDOWN_SECONDS - elapsedTime;

      Serial.print(F("[BLOCKED] Zone "));
      Serial.print(zoneIndex + 1);

      Serial.print(F(" is still in cooldown. Remaining time: "));

      Serial.print(remainingCooldown);
      Serial.println(F(" seconds."));

      return;
    }
  }

  // ----------------------------------------------------------
  // Read temperature and determine watering duration
  // ----------------------------------------------------------

  float temperatureCelsius = readTemperatureCelsius();

  uint16_t wateringDuration = determineWateringDuration(temperatureCelsius);

  // ----------------------------------------------------------
  // Start irrigation
  // ----------------------------------------------------------

  startIrrigation(
    zoneIndex,
    currentTime,
    moisturePercent,
    temperatureCelsius,
    wateringDuration
  );
}

// ============================================================
// START IRRIGATION
// ============================================================

void startIrrigation(
  uint8_t zoneIndex,
  uint32_t currentTime,
  int moisturePercent,
  float temperatureCelsius,
  uint16_t wateringDuration
)
{
  ZoneState &zone = zones[zoneIndex];

  /*
    Record the new state before turning on the output.
  */
  zone.valveOn = true;
  zone.hasWatered = true;

  zone.lastWateringStartTime = currentTime;

  /*
    Store the future time at which the valve must turn off.
    The main loop checks this value continuously.
  */
  zone.valveOffTime = currentTime + wateringDuration;

  /*
    Turn on the LED representing the irrigation valve.
  */
  digitalWrite(zone.valveLedPin, HIGH);

  // ----------------------------------------------------------
  // Report the decision and action
  // ----------------------------------------------------------

  Serial.print(F("[ACTION] Zone "));
  Serial.print(zoneIndex + 1);

  Serial.println(F(" irrigation valve ON"));

  Serial.print(F("Moisture: "));
  Serial.print(moisturePercent);
  Serial.println(F("%"));

  Serial.print(F("Temperature: "));
  Serial.print(temperatureCelsius, 1);
  Serial.println(F(" degrees Celsius"));

  Serial.print(F("Watering duration: "));
  Serial.print(wateringDuration);
  Serial.println(F(" seconds"));

  if (temperatureCelsius < 20.0)
  {
    Serial.println(F("Duration category: COOL / SHORT"));
  }
  else if (temperatureCelsius < 30.0)
  {
    Serial.println(F("Duration category: NORMAL / MEDIUM"));
  }
  else
  {
    Serial.println(F("Duration category: HOT / LONG"));
  }
}

// ============================================================
// NON-BLOCKING VALVE TIMER
// ============================================================

void updateActiveValves(uint32_t currentTime)
{
  /*
    Check every zone without stopping the main program.
  */

  for (
    uint8_t zoneIndex = 0;
    zoneIndex < ZONE_COUNT;
    zoneIndex++
  )
  {
    ZoneState &zone = zones[zoneIndex];

    /*
      The signed subtraction makes the comparison safe across
      normal timer rollover for practical interval lengths.
    */
    if (zone.valveOn && (int32_t)(currentTime - zone.valveOffTime) >= 0)
    {
      stopIrrigation(zoneIndex, currentTime);
    }
  }
}

// ============================================================
// STOP ONE ZONE
// ============================================================

void stopIrrigation(
  uint8_t zoneIndex,
  uint32_t currentTime
)
{
  ZoneState &zone = zones[zoneIndex];

  /*
    Do nothing if the valve is already off.
  */
  if (!zone.valveOn)
  {
    return;
  }

  zone.valveOn = false;

  digitalWrite(zone.valveLedPin, LOW);

  Serial.println();

  Serial.print(F("[ACTION] Zone "));
  Serial.print(zoneIndex + 1);

  Serial.print(F(" irrigation valve OFF at t = "));

  Serial.print(currentTime);
  Serial.println(F(" seconds"));
}

// ============================================================
// STOP ALL ZONES
// ============================================================

void stopAllIrrigation(uint32_t currentTime)
{
  for (
    uint8_t zoneIndex = 0;
    zoneIndex < ZONE_COUNT;
    zoneIndex++
  )
  {
    stopIrrigation(zoneIndex, currentTime);
  }
}

// ============================================================
// PERIODIC SENSOR LOG
// ============================================================

void logSystemState(uint32_t currentTime)
{
  /*
    This function is called after the Timer1 ISR requests the periodic task.

    All sensor readings and Serial output occur in the main
    program rather than inside the ISR.
  */

  int zone1Raw = readMoistureRaw(zones[0].moistureAnalogPin);

  int zone2Raw = readMoistureRaw(zones[1].moistureAnalogPin);

  int zone1Moisture = convertMoistureToPercent(zone1Raw);

  int zone2Moisture = convertMoistureToPercent(zone2Raw);

  bool zone1DigitalDry = digitalRead(zones[0].drySignalPin) == LOW;

  bool zone2DigitalDry = digitalRead(zones[1].drySignalPin) == LOW;

  float temperatureCelsius = readTemperatureCelsius();

  Serial.println();
  Serial.println(F("================================================"));

  Serial.print(F("[TIMER LOG] System time: "));
  Serial.print(currentTime);
  Serial.println(F(" seconds"));

  Serial.println(F("------------------------------------------------"));

  Serial.print(F("Zone 1 raw moisture: "));
  Serial.println(zone1Raw);

  Serial.print(F("Zone 1 moisture: "));
  Serial.print(zone1Moisture);
  Serial.println(F("%"));

  Serial.print(F("Zone 1 digital state: "));
  Serial.println(zone1DigitalDry ? F("DRY") : F("WET"));

  Serial.print(F("Zone 1 valve: "));
  Serial.println(zones[0].valveOn ? F("ON") : F("OFF"));

  Serial.println(F("------------------------------------------------"));

  Serial.print(F("Zone 2 raw moisture: "));
  Serial.println(zone2Raw);

  Serial.print(F("Zone 2 moisture: "));
  Serial.print(zone2Moisture);
  Serial.println(F("%"));

  Serial.print(F("Zone 2 digital state: "));
  Serial.println(zone2DigitalDry ? F("DRY") : F("WET"));

  Serial.print(F("Zone 2 valve: "));
  Serial.println(zones[1].valveOn ? F("ON") : F("OFF"));

  Serial.println(F("------------------------------------------------"));

  Serial.print(F("Temperature: "));
  Serial.print(temperatureCelsius, 1);
  Serial.println(F(" degrees Celsius"));

  Serial.print(F("Maintenance mode: "));
  Serial.println(maintenanceMode ? F("ON") : F("OFF"));

  Serial.print(F("Irrigation availability: "));
  Serial.println(maintenanceMode ? F("DISABLED") : F("ENABLED"));

  Serial.println(F("================================================"));
}

// ============================================================
// STARTUP INFORMATION
// ============================================================

void printStartupInformation()
{
  Serial.println();
  Serial.println(F("================================================"));

  Serial.println(F("AUTOMATIC IRRIGATION SYSTEM"));

  Serial.println(F("================================================"));

  Serial.println();

  Serial.println(F("Interrupt configuration:"));

  Serial.println(F("- D2: external maintenance-button interrupt"));

  Serial.println(F("- D8 and D9: Port B pin-change interrupts"));

  Serial.println(F("- Timer1: one interrupt per second"));

  Serial.println();

  Serial.print(F("Periodic monitoring interval: "));
  Serial.print(LOG_INTERVAL_SECONDS);
  Serial.println(F(" seconds"));

  Serial.print(F("Per-zone irrigation cooldown: "));
  Serial.print(WATERING_COOLDOWN_SECONDS);
  Serial.println(F(" seconds"));

  Serial.print(F("Dry moisture threshold: "));
  Serial.print(DRY_MOISTURE_THRESHOLD_PERCENT);
  Serial.println(F("%"));

  Serial.println();

  Serial.println(F("System is ready."));

  Serial.println(F("Initial sensor evaluation will begin."));

  Serial.println(F("================================================"));
}
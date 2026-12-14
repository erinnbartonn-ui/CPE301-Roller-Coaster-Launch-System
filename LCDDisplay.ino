/*
====================================================
CPE 301 - Embedded Systems Design
Final Project Part 3

Project: Roller Coaster Electromagnetic Launch System
Microcontroller: ATmega2560 (Arduino Mega)

Group Name: Group 50
Team Members: Erin Barton, Greyson Will, Retuz Ahmed

6 Coils
6 Hall Effect Sensors
4 System States
Register-Level Programming
====================================================
*/

#include <Arduino.h>
#include <avr/io.h>
#include <avr/interrupt.h>
#include <Wire.h>
#include <RTClib.h>

// ================================================
// SYSTEM CONFIGURATION
// ================================================

#define NUM_COILS 6

const unsigned long MIN_PULSE = 20;
const unsigned long MAX_PULSE = 50;

const int ADC_ENABLE = 150;
const int ADC_DISABLE = 100;

const int ADC_MIN = 5;
const int ADC_MAX = 1018;

const unsigned long DISPLAY_INTERVAL = 60000UL;
const unsigned long LOG_INTERVAL = 1000UL;

const unsigned long ADC_FAULT_TIME = 2000UL;
const unsigned long HALL_FAULT_TIME = 5000UL;

// ================================================
// SYSTEM STATES
// ================================================

enum State {
  OFF,
  IDLE,
  ACTIVE,
  ERROR
};

State state = OFF;

volatile bool startRequested = false;

bool previousHall[NUM_COILS];
bool hallTracking[NUM_COILS];

unsigned long hallStart[NUM_COILS];

bool previousReset = true;
bool previousStart = true;
bool previousOff = true;

bool launchEnabled = false;
bool adcFaultTracking = false;

int activeCoil = -1;
int adcValue = 0;

unsigned long coilStart = 0;
unsigned long pulseTime = MIN_PULSE;

unsigned long adcFaultStart = 0;
unsigned long lastDisplay = 0;
unsigned long lastLog = 0;

// ================================================
// REAL TIME CLOCK
// ================================================

RTC_DS3231 rtc;

bool rtcReady = false;

DateTime cachedTime(2000, 1, 1, 0, 0, 0);

unsigned long cachedMillis = 0;

// ================================================
// REGISTER-LEVEL UART
// Baud Rate: 9600
// ================================================

void UART_init() {

  UCSR0A = 0;

  UBRR0H = 0;
  UBRR0L = 103;

  UCSR0B = (1 << TXEN0);

  UCSR0C = (1 << UCSZ01) |
           (1 << UCSZ00);
}

void UART_char(char character) {

  while (!(UCSR0A & (1 << UDRE0))) {
  }

  UDR0 = character;
}

void UART_print(const char* message) {

  while (*message) {
    UART_char(*message++);
  }
}

void UART_number(unsigned long number) {

  char buffer[11];
  int index = 0;

  if (number == 0) {
    UART_char('0');
    return;
  }

  while (number > 0) {

    buffer[index++] = '0' + (number % 10);

    number /= 10;
  }

  while (index > 0) {
    UART_char(buffer[--index]);
  }
}

void UART_line(const char* message) {

  UART_print(message);
  UART_print("\r\n");
}

void printTwoDigits(int number) {

  if (number < 10) {
    UART_char('0');
  }

  UART_number(number);
}

// ================================================
// RTC TIMESTAMP AND LOGGING
// ================================================

void refreshRTC() {

  if (rtcReady) {

    cachedTime = rtc.now();
    cachedMillis = millis();
  }
}

void printTimestamp(unsigned long eventTime) {

  if (!rtcReady) {

    UART_print("[RTC unavailable] ");
    return;
  }

  unsigned long elapsed =
    (eventTime - cachedMillis) / 1000UL;

  DateTime time =
    cachedTime + TimeSpan((int32_t)elapsed);

  UART_char('[');

  UART_number(time.year());
  UART_char('-');

  printTwoDigits(time.month());
  UART_char('-');

  printTwoDigits(time.day());
  UART_char(' ');

  printTwoDigits(time.hour());
  UART_char(':');

  printTwoDigits(time.minute());
  UART_char(':');

  printTwoDigits(time.second());

  UART_print("] ");
}

void logEventAt(
  const char* message,
  unsigned long eventTime
) {

  printTimestamp(eventTime);
  UART_line(message);
}

void logEvent(const char* message) {

  logEventAt(message, millis());
}

void logCoilAt(
  int coil,
  bool enabled,
  unsigned long eventTime
) {

  printTimestamp(eventTime);

  UART_print("Coil ");
  UART_number(coil + 1);

  if (enabled) {

    UART_line(" ON");

  } else {

    UART_line(" OFF");
  }
}

// ================================================
// REGISTER-LEVEL ADC
// A0 = PF0
// ================================================

void ADC_init() {

  DDRF &= ~(1 << PF0);

  PORTF &= ~(1 << PF0);

  ADMUX = (1 << REFS0);

  ADCSRB = 0;

  ADCSRA = (1 << ADEN) |
           (1 << ADPS2) |
           (1 << ADPS1) |
           (1 << ADPS0);

  DIDR0 |= (1 << ADC0D);
}

uint16_t ADC_read() {

  ADCSRA |= (1 << ADSC);

  while (ADCSRA & (1 << ADSC)) {
  }

  return ADC;
}

int readPotentiometer() {

  unsigned long total = 0;

  for (int i = 0; i < 8; i++) {

    total += ADC_read();
  }

  return total / 8;
}

// ================================================
// REGISTER-LEVEL GPIO
// ================================================

void GPIO_init() {

  // HALL SENSORS
  // D2 = PE4
  // D3 = PE5
  // D4 = PG5
  // D5 = PE3
  // D6 = PH3
  // D7 = PH4

  DDRE &= ~(
    (1 << PE4) |
    (1 << PE5) |
    (1 << PE3)
  );

  PORTE |= (
    (1 << PE4) |
    (1 << PE5) |
    (1 << PE3)
  );

  DDRG &= ~(1 << PG5);
  PORTG |= (1 << PG5);

  DDRH &= ~(
    (1 << PH3) |
    (1 << PH4)
  );

  PORTH |= (
    (1 << PH3) |
    (1 << PH4)
  );

  // MOSFET OUTPUTS
  // D9  = PH6
  // D10 = PB4
  // D11 = PB5
  // D12 = PB6
  // D13 = PB7
  // D14 = PJ1

  PORTH &= ~(1 << PH6);
  DDRH |= (1 << PH6);

  PORTB &= ~(
    (1 << PB4) |
    (1 << PB5) |
    (1 << PB6) |
    (1 << PB7)
  );

  DDRB |= (
    (1 << PB4) |
    (1 << PB5) |
    (1 << PB6) |
    (1 << PB7)
  );

  PORTJ &= ~(1 << PJ1);
  DDRJ |= (1 << PJ1);

  // Unused seventh coil

  PORTJ &= ~(1 << PJ0);
  DDRJ |= (1 << PJ0);

  // START BUTTON
  // D18 = PD3

  DDRD &= ~(1 << PD3);
  PORTD |= (1 << PD3);

  // OFF AND RESET BUTTONS
  // D22 = PA0
  // D23 = PA1

  DDRA &= ~(
    (1 << PA0) |
    (1 << PA1)
  );

  PORTA |= (
    (1 << PA0) |
    (1 << PA1)
  );

  // STATE LEDs
  // Red    D24 = PA2
  // Yellow D25 = PA3
  // Green  D26 = PA4
  // Blue   D27 = PA5

  DDRA |= (
    (1 << PA2) |
    (1 << PA3) |
    (1 << PA4) |
    (1 << PA5)
  );

  PORTA &= ~(
    (1 << PA2) |
    (1 << PA3) |
    (1 << PA4) |
    (1 << PA5)
  );
}

// ================================================
// BUTTON INPUTS
// Active LOW
// ================================================

bool offPressed() {

  return !(PINA & (1 << PA0));
}

bool resetPressed() {

  return !(PINA & (1 << PA1));
}

bool startPressed() {

  return !(PIND & (1 << PD3));
}

// ================================================
// START INTERRUPT
// D18 = INT3
// ================================================

void interrupt_init() {

  EIMSK &= ~(1 << INT3);

  EICRA &= ~(1 << ISC30);
  EICRA |= (1 << ISC31);

  EIFR = (1 << INTF3);
}

ISR(INT3_vect) {

  startRequested = true;
}

void enableStartInterrupt() {

  EIFR = (1 << INTF3);
  EIMSK |= (1 << INT3);
}

void disableStartInterrupt() {

  EIMSK &= ~(1 << INT3);
}

bool consumeStart() {

  uint8_t savedSREG = SREG;

  cli();

  bool requested = startRequested;

  startRequested = false;

  SREG = savedSREG;

  return requested;
}

// ================================================
// HALL SENSOR INPUTS
// HIGH = no magnet
// LOW = magnet detected
// ================================================

bool readHall(int sensor) {

  switch (sensor) {

    case 0:
      return (PINE & (1 << PE4)) != 0;

    case 1:
      return (PINE & (1 << PE5)) != 0;

    case 2:
      return (PING & (1 << PG5)) != 0;

    case 3:
      return (PINE & (1 << PE3)) != 0;

    case 4:
      return (PINH & (1 << PH3)) != 0;

    case 5:
      return (PINH & (1 << PH4)) != 0;
  }

  return true;
}

// ================================================
// COIL OUTPUTS
// ================================================

void coilON(int coil) {

  switch (coil) {

    case 0:
      PORTH |= (1 << PH6);
      break;

    case 1:
      PORTB |= (1 << PB4);
      break;

    case 2:
      PORTB |= (1 << PB5);
      break;

    case 3:
      PORTB |= (1 << PB6);
      break;

    case 4:
      PORTB |= (1 << PB7);
      break;

    case 5:
      PORTJ |= (1 << PJ1);
      break;
  }
}

void allCoilsOff() {

  PORTH &= ~(1 << PH6);

  PORTB &= ~(
    (1 << PB4) |
    (1 << PB5) |
    (1 << PB6) |
    (1 << PB7)
  );

  PORTJ &= ~(
    (1 << PJ1) |
    (1 << PJ0)
  );

  activeCoil = -1;
}

// ================================================
// STATE LED CONTROL
// ================================================

void updateLEDs() {

  PORTA &= ~(
    (1 << PA2) |
    (1 << PA3) |
    (1 << PA4) |
    (1 << PA5)
  );

  switch (state) {

    case OFF:
      PORTA |= (1 << PA2);
      break;

    case IDLE:
      PORTA |= (1 << PA3);
      break;

    case ACTIVE:
      PORTA |= (1 << PA4);
      break;

    case ERROR:
      PORTA |= (1 << PA5);
      break;
  }
}

// ================================================
// REGISTER-LEVEL TIMER1 WAITS (LCD timing only)
// Normal mode, prescaler 8 -> 0.5 us per tick
// ================================================

void timer1_init() {

  TCCR1A = 0;

  TCCR1B = (1 << CS11);
}

void wait_us(uint16_t us) {

  uint16_t start = TCNT1;

  uint16_t ticks = us * 2;

  while ((uint16_t)(TCNT1 - start) < ticks) {
  }
}

void wait_ms(uint16_t ms) {

  while (ms > 0) {

    wait_us(1000);

    ms--;
  }
}

// ================================================
// REGISTER-LEVEL LCD
// HD44780 16x2, 4-bit mode
//
// RS = D30 = PC7
// EN = D31 = PC6
// D4 = D32 = PC5
// D5 = D33 = PC4
// D6 = D34 = PC3
// D7 = D35 = PC2
// ================================================

void LCD_nibble(uint8_t value) {

  PORTC &= ~(
    (1 << PC5) |
    (1 << PC4) |
    (1 << PC3) |
    (1 << PC2)
  );

  if (value & 0x01)
    PORTC |= (1 << PC5);

  if (value & 0x02)
    PORTC |= (1 << PC4);

  if (value & 0x04)
    PORTC |= (1 << PC3);

  if (value & 0x08)
    PORTC |= (1 << PC2);

  PORTC |= (1 << PC6);

  wait_us(1);

  PORTC &= ~(1 << PC6);

  wait_us(50);
}

void LCD_send(uint8_t value, bool data) {

  if (data) {

    PORTC |= (1 << PC7);

  } else {

    PORTC &= ~(1 << PC7);
  }

  LCD_nibble(value >> 4);

  LCD_nibble(value & 0x0F);
}

void LCD_command(uint8_t command) {

  LCD_send(command, false);

  if (command == 0x01 ||
      command == 0x02) {

    wait_ms(2);
  }
}

void LCD_char(char character) {

  LCD_send(character, true);
}

void LCD_print(const char* message) {

  while (*message) {

    LCD_char(*message++);
  }
}

void LCD_number(unsigned int number) {

  char buffer[6];

  int index = 0;

  if (number == 0) {

    LCD_char('0');
    return;
  }

  while (number > 0) {

    buffer[index++] = '0' + (number % 10);

    number /= 10;
  }

  while (index > 0) {

    LCD_char(buffer[--index]);
  }
}

void LCD_cursor(int column, int row) {

  uint8_t address;

  if (row == 0) {

    address = column;

  } else {

    address = 0x40 + column;
  }

  LCD_command(0x80 | address);
}

void LCD_init() {

  DDRC |= 0b11111100;

  PORTC &= ~0b11111100;

  wait_ms(50);

  LCD_nibble(0x03);
  wait_ms(5);

  LCD_nibble(0x03);
  wait_us(150);

  LCD_nibble(0x03);
  LCD_nibble(0x02);

  LCD_command(0x28);
  LCD_command(0x08);
  LCD_command(0x01);
  LCD_command(0x06);
  LCD_command(0x0C);
}

// ================================================
// LCD STATE DISPLAY
// ================================================

void updateLCD() {

  LCD_command(0x01);

  switch (state) {

    case OFF:

      LCD_print("System OFF");
      break;

    case IDLE:

      LCD_print("State: IDLE");

      LCD_cursor(0, 1);

      LCD_print("ADC:");
      LCD_number(adcValue);

      if (launchEnabled) {

        LCD_print(" READY");

      } else {

        LCD_print(" WAIT");
      }

      break;

    case ACTIVE:

      LCD_print("State: ACTIVE");

      LCD_cursor(0, 1);

      LCD_print("ADC:");
      LCD_number(adcValue);

      break;

    case ERROR:

      LCD_print("State: ERROR");

      LCD_cursor(0, 1);

      LCD_print("ADC:");
      LCD_number(adcValue);

      LCD_print(" RESET");

      break;
  }
}

void showCompletedPulse(int coil) {

  LCD_command(0x01);

  LCD_print("IDLE Last C:");
  LCD_number(coil + 1);

  LCD_cursor(0, 1);

  LCD_print("ADC:");
  LCD_number(adcValue);

  if (launchEnabled) {

    LCD_print(" READY");
  }
}

// ================================================
// STATE MACHINE
// ================================================

void changeState(State newState) {

  if (state == newState) {

    return;
  }

  state = newState;

  if (state == OFF) {

    enableStartInterrupt();

  } else {

    disableStartInterrupt();
  }

  updateLEDs();

  switch (state) {

    case OFF:

      logEvent("State: OFF");
      break;

    case IDLE:

      logEvent("State: IDLE");
      break;

    case ACTIVE:

      break;

    case ERROR:

      logEvent("State: ERROR");
      break;
  }

  updateLCD();
}

// ================================================
// COMPLETE COIL PULSE
// ================================================

void finishPulse(const char* reason) {

  if (activeCoil < 0) {

    return;
  }

  int finishedCoil = activeCoil;

  unsigned long startTime = coilStart;

  // Immediately turn coils OFF

  allCoilsOff();

  unsigned long endTime = millis();

  // Logging only after coil is OFF

  logEventAt("State: ACTIVE", startTime);

  logCoilAt(
    finishedCoil,
    true,
    startTime
  );

  logCoilAt(
    finishedCoil,
    false,
    endTime
  );

  printTimestamp(endTime);

  UART_print("Pulse duration: ");

  UART_number(endTime - startTime);

  UART_line(" ms");

  if (reason != nullptr) {

    printTimestamp(endTime);

    UART_line(reason);
  }

  state = IDLE;

  updateLEDs();

  logEventAt("State: IDLE", endTime);

  showCompletedPulse(finishedCoil);
}

// ================================================
// RESET VARIABLES
// ================================================

void resetVariables() {

  allCoilsOff();

  launchEnabled = false;

  adcFaultTracking = false;

  adcFaultStart = 0;

  adcValue = 0;

  coilStart = 0;

  consumeStart();

  for (int i = 0; i < NUM_COILS; i++) {

    previousHall[i] = readHall(i);

    hallTracking[i] = false;

    hallStart[i] = 0;
  }

  lastDisplay = millis();

  lastLog = millis();
}

// ================================================
// ERROR HANDLING
// ================================================

void enterError(const char* reason) {

  if (activeCoil >= 0) {

    finishPulse("Pulse aborted");
  }

  allCoilsOff();

  launchEnabled = false;

  changeState(ERROR);

  printTimestamp(millis());

  UART_print("ERROR: ");

  UART_line(reason);
}

// ================================================
// SENSOR FAULT DETECTION
// ================================================

bool checkSensorFaults() {

  unsigned long now = millis();

  // ADC fault

  if (adcValue <= ADC_MIN ||
      adcValue >= ADC_MAX) {

    if (!adcFaultTracking) {

      adcFaultTracking = true;

      adcFaultStart = now;
    }

    if (now - adcFaultStart >=
        ADC_FAULT_TIME) {

      enterError(
        "ADC outside operating range"
      );

      return true;
    }

  } else {

    adcFaultTracking = false;
  }

  // Hall sensor fault

  for (int i = 0; i < NUM_COILS; i++) {

    if (!readHall(i)) {

      if (!hallTracking[i]) {

        hallTracking[i] = true;

        hallStart[i] = now;
      }

      if (now - hallStart[i] >=
          HALL_FAULT_TIME) {

        enterError(
          "Hall sensor blocked or stuck"
        );

        printTimestamp(millis());

        UART_print("Sensor number: ");

        UART_number(i + 1);

        UART_print("\r\n");

        return true;
      }

    } else {

      hallTracking[i] = false;
    }
  }

  return false;
}

// ================================================
// CALCULATE COIL PULSE
// ================================================

unsigned long calculatePulse(int value) {

  if (value < ADC_ENABLE) {

    value = ADC_ENABLE;
  }

  if (value > ADC_MAX) {

    value = ADC_MAX;
  }

  return MIN_PULSE +

    ((unsigned long)(value - ADC_ENABLE) *
    (MAX_PULSE - MIN_PULSE)) /

    (ADC_MAX - ADC_ENABLE);
}

// ================================================
// PERIODIC LCD AND UART UPDATE
// ================================================

void checkDisplayTimer() {

  // Do not perform slow operations
  // while a coil is energized.

  if (activeCoil >= 0) {

    return;
  }

  if (state == OFF) {

    return;
  }

  // Obtain a fresh millis() value.

  unsigned long displayNow = millis();

  if (displayNow - lastDisplay >=
      DISPLAY_INTERVAL) {

    lastDisplay = displayNow;

    refreshRTC();

    updateLCD();

    logEvent("60-second LCD update");

    printTimestamp(millis());

    UART_print("LCD Sensor Data | ADC: ");

    UART_number(adcValue);

    UART_print(" | State: ");

    if (state == IDLE) {

      UART_line("IDLE");

    } else if (state == ACTIVE) {

      UART_line("ACTIVE");

    } else if (state == ERROR) {

      UART_line("ERROR");
    }
  }
}

// ================================================
// INITIALIZATION
// ================================================

void setup() {

  GPIO_init();

  allCoilsOff();

  UART_init();

  ADC_init();

  timer1_init();

  LCD_init();

  interrupt_init();

  Wire.begin();

  #if defined(WIRE_HAS_TIMEOUT)

    Wire.setWireTimeout(3000, true);

  #endif

  rtcReady = rtc.begin(&Wire);

  if (rtcReady) {

    if (rtc.lostPower()) {

      rtc.adjust(
        DateTime(
          F(__DATE__),
          F(__TIME__)
        )
      );
    }

    refreshRTC();

    UART_line("RTC connected");

  } else {

    UART_line("WARNING: RTC not detected");
  }

  for (int i = 0; i < NUM_COILS; i++) {

    previousHall[i] = true;

    hallTracking[i] = false;

    hallStart[i] = 0;
  }

  state = OFF;

  previousStart = !startPressed();

  previousOff = !offPressed();

  previousReset = !resetPressed();

  updateLEDs();

  updateLCD();

  enableStartInterrupt();

  sei();

  UART_line("========================");

  UART_line("CPE 301 FINAL PROJECT");

  UART_line("6-Coil Launch System");

  UART_line("========================");

  logEvent("System initialized - OFF");
}

// ================================================
// MAIN PROGRAM
// ================================================

void loop() {

  // ==============================================
  // OFF BUTTON: HIGHEST PRIORITY
  // ==============================================

  bool offReading = !offPressed();

  if (!offReading) {

    if (activeCoil >= 0) {

      finishPulse("Pulse aborted by OFF");
    }

    allCoilsOff();

    launchEnabled = false;

    consumeStart();

    if (previousOff) {

      refreshRTC();

      logEvent("OFF button pressed");
    }

    changeState(OFF);

    previousOff = false;

    previousReset = !resetPressed();

    previousStart = !startPressed();

    return;
  }

  previousOff = true;

  // ==============================================
  // RESET BUTTON
  // ==============================================

  bool resetReading = !resetPressed();

  if (previousReset && !resetReading && state == OFF) {

    refreshRTC();

    logEvent("RESET ignored - System OFF");
  }

  if (previousReset && !resetReading && state != OFF) {

    if (activeCoil >= 0) {

      finishPulse("Pulse aborted by RESET");
    }

    resetVariables();

    adcValue = readPotentiometer();

    launchEnabled =
      adcValue >= ADC_ENABLE &&
      adcValue < ADC_MAX;

    changeState(IDLE);

    refreshRTC();

    logEvent("RESET pressed");

    updateLCD();

    lastDisplay = millis();

    lastLog = millis();

    previousReset = resetReading;

    previousStart = !startPressed();

    return;
  }

  previousReset = resetReading;

  if (!resetReading) {

    allCoilsOff();

    consumeStart();

    return;
  }

  // ==============================================
  // START INTERRUPT
  // Only operates in OFF
  // ==============================================

  bool startReading = !startPressed();

  if (consumeStart() && state == OFF) {

    resetVariables();

    refreshRTC();

    adcValue = readPotentiometer();

    launchEnabled =
      adcValue >= ADC_ENABLE &&
      adcValue < ADC_MAX;

    changeState(IDLE);

    logEvent("START interrupt detected");

    // Reset both timers using fresh values.

    lastDisplay = millis();

    lastLog = millis();

    previousStart = startReading;

    return;
  }

  // ==============================================
  // START BUTTON IGNORED OUTSIDE OFF
  // Polling only for diagnostic evidence.
  // The actual START interrupt remains disabled.
  // ==============================================

  if (previousStart &&
      !startReading &&
      state != OFF &&
      activeCoil < 0) {

    logEvent(
      "START ignored - System not OFF"
    );
  }

  previousStart = startReading;

  // ==============================================
  // OFF AND ERROR STATES
  // ==============================================

  if (state == OFF || state == ERROR) {

    allCoilsOff();

    // Keep the 60-second sensor update running in ERROR

    if (state == ERROR) {

      adcValue = readPotentiometer();

      checkDisplayTimer();
    }

    return;
  }

  // ==============================================
  // ACTIVE COIL TIMING
  // ==============================================

  if (activeCoil >= 0) {

    if (millis() - coilStart >= pulseTime) {

      finishPulse(nullptr);

      checkDisplayTimer();

      return;
    }
  }

  // ==============================================
  // READ ADC
  // ==============================================

  adcValue = readPotentiometer();

  // ==============================================
  // POTENTIOMETER ENABLE THRESHOLD
  // ==============================================

  if (adcValue >= ADC_ENABLE &&
      adcValue < ADC_MAX) {

    launchEnabled = true;

  } else if (adcValue <= ADC_DISABLE ||
             adcValue >= ADC_MAX) {

    launchEnabled = false;
  }

  // Stop coil if ADC becomes unsafe.

  if (!launchEnabled && activeCoil >= 0) {

    finishPulse("ADC disabled launch");

    checkDisplayTimer();

    return;
  }

  // ==============================================
  // SENSOR FAULT DETECTION
  // ==============================================

  if (checkSensorFaults()) {

    return;
  }

  // ==============================================
  // CHECK ALL SIX HALL SENSORS
  // ==============================================

  int requestedCoil = -1;

  for (int i = 0; i < NUM_COILS; i++) {

    bool currentHall = readHall(i);

    if (previousHall[i] &&
        !currentHall &&
        launchEnabled &&
        activeCoil == -1 &&
        requestedCoil == -1) {

      requestedCoil = i;
    }

    previousHall[i] = currentHall;
  }

  // ==============================================
  // ACTIVATE REQUESTED COIL
  // ==============================================

  if (requestedCoil >= 0 &&
      state == IDLE) {

    if (!rtcReady) {

      enterError("RTC unavailable");

      return;
    }

    if (offPressed() || resetPressed()) {

      return;
    }

    pulseTime = calculatePulse(adcValue);

    activeCoil = requestedCoil;

    state = ACTIVE;

    updateLEDs();

    coilStart = millis();

    coilON(activeCoil);

    return;
  }

  // ==============================================
  // NO SLOW OPERATIONS DURING COIL PULSE
  // ==============================================

  if (activeCoil >= 0) {

    return;
  }

  // ==============================================
  // ONE-MINUTE LCD UPDATE
  // ==============================================

  checkDisplayTimer();

  // ==============================================
  // IDLE SENSOR LOGGING
  // ==============================================

  unsigned long logNow = millis();

  if (state == IDLE &&
      logNow - lastLog >= LOG_INTERVAL) {

    lastLog = logNow;

    refreshRTC();

    printTimestamp(millis());

    UART_print("IDLE | ADC: ");

    UART_number(adcValue);

    UART_print(" | Launch: ");

    if (launchEnabled) {

      UART_print("Enabled");

    } else {

      UART_print("Disabled");
    }

    UART_print(" | Pulse: ");

    UART_number(
      calculatePulse(adcValue)
    );

    UART_line(" ms");
  }
}

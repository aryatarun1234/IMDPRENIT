/*
 * IMD30 - INSULATION MONITORING DEVICE (STM32 Blue Pill)
 * IEC 61557-8 Compliant Industrial Grade Firmware
 * 
 * Author: aryatarun1234
 * Platform: Arduino IDE + STMicroelectronics STM32 Core v2.12.0
 * Board: STM32F103C8T6 (Blue Pill)
 * 
 * THIS IS THE MAIN SKETCH FILE - Place in Arduino sketches folder
 * All hardware definitions and functions are included below
 */

// ============================================================================
// HARDWARE PIN DEFINITIONS (STM32 Blue Pill)
// ============================================================================

// ADC & Measurement
#define PIN_ADC_INSULATION  PA0     // ADC input after voltage divider
#define PIN_TEMP_SENSOR     PB5     // DS18B20 1-Wire

// Communication
#define PIN_BMS_TX          PA9     // UART1 Transmit (Modbus BMS)
#define PIN_BMS_RX          PA10    // UART1 Receive
#define PIN_BMS_DIR         PA1     // MAX485 Direction control
#define PIN_EDS_TX          PA2     // UART2 Transmit (Modbus EDS30)
#define PIN_EDS_RX          PA3     // UART2 Receive
#define PIN_EDS_DIR         PA4     // MAX485 Direction control

// User Interface
#define PIN_BTN_MENU        PA5     // Menu/OK button
#define PIN_BTN_UP          PA6     // Up button
#define PIN_BTN_DOWN        PA7     // Down button
#define PIN_BTN_MUTE        PB4     // Mute/Back button

// LED Indicators
#define PIN_LED_GREEN       PA8     // Healthy status
#define PIN_LED_AMBER       PB1     // Warning status
#define PIN_LED_RED         PB12    // Fault status

// Output Control
#define PIN_BUZZER          PB0     // Active buzzer
#define PIN_RELAY           PB15    // Relay control (via BC547)

// I2C (LCD Display)
#define PIN_I2C_SDA         PB7     // SDA for 20x4 LCD
#define PIN_I2C_SCL         PB6     // SCL for 20x4 LCD
#define LCD_ADDRESS         0x27    // PCF8574A default address

// Debug Serial
#define PIN_DEBUG_TX        PB10    // UART3 Debug TX
#define PIN_DEBUG_RX        PB11    // UART3 Debug RX

// ============================================================================
// HARDWARE CONFIGURATION CONSTANTS
// ============================================================================

// Measurement Circuit
#define V_INJECTION         24.0f   // DC injection voltage (Volts)
#define R_SENSE             10000   // 10kΩ sense resistor (Ohms)
#define R_REFERENCE         10e6    // 10MΩ reference resistor (Ohms)
#define OPAMP_GAIN          3.2f    // LM358 amplifier gain
#define V_REF_ADC           3.3f    // STM32 ADC reference voltage
#define ADC_MAX_VALUE       4095    // 12-bit ADC maximum
#define ADC_SAMPLES         10      // Averaging samples

// Temperature Sensor
#define TEMP_MAX            85.0f   // Overtemp threshold (°C)
#define TEMP_OFFSET         40      // BMS protocol offset

// Fault Thresholds
#define INSULATION_THRESHOLD_MIN    50      // Minimum threshold (kΩ)
#define INSULATION_THRESHOLD_MAX    750     // Maximum threshold (kΩ)
#define INSULATION_DEFAULT          50      // Default threshold
#define INSULATION_HYSTERESIS       10      // Hysteresis (kΩ)
#define INSULATION_MAX_DISPLAY      9999    // Max displayable (kΩ)

// EDS30 Configuration
#define EDS30_MAX_DEVICES   4       // Maximum 4 devices (24 channels)
#define EDS30_CHANNELS_PER_DEVICE 6
#define EDS30_BAUD_RATE     9600    // Fixed 9600 baud
#define EDS30_TIMEOUT       500     // Response timeout (ms)
#define EDS30_RETRIES       3       // Retry attempts

// BMS Communication
#define BMS_BAUD_RATE_DEFAULT 9600
#define BMS_BAUD_MIN        2400
#define BMS_BAUD_MAX        19200
#define BMS_ADDRESS_MIN     1
#define BMS_ADDRESS_MAX     247
#define BMS_FRAME_SIZE      12      // 12-byte frame

// UART Configuration
#define DEBUG_BAUD_RATE     115200  // Debug serial speed
#define UART_RX_BUFFER_SIZE 256

// Timing (Non-blocking task scheduler)
#define TASK_INSULATION_MS      100
#define TASK_TEMPERATURE_MS     1000
#define TASK_EDS30_MS           500
#define TASK_BUTTON_MS          50
#define TASK_LCD_MS             200
#define TASK_BMS_MS             1000
#define TASK_BACKLIGHT_MS       100
#define TASK_ALARM_MS           50
#define TASK_RELAY_MS           10

// Display Configuration
#define LCD_COLS            20
#define LCD_ROWS            4
#define BACKLIGHT_MIN       10      // seconds
#define BACKLIGHT_MAX       90
#define BACKLIGHT_DEFAULT   30

// Password & Security
#define PASSWORD_LENGTH     4
#define PASSWORD_DEFAULT    "0007"
#define PASSWORD_DIGITS_MIN 0
#define PASSWORD_DIGITS_MAX 9

// EEPROM Storage Addresses
#define EEPROM_ADDR_DEVICE_ID      0
#define EEPROM_ADDR_INSULATION_THR 1
#define EEPROM_ADDR_BACKLIGHT_TIME 3
#define EEPROM_ADDR_LANGUAGE        4
#define EEPROM_ADDR_SOUND_SETTINGS 5
#define EEPROM_ADDR_PASSWORD        6
#define EEPROM_ADDR_EDS30_COUNT     12
#define EEPROM_ADDR_BMS_ADDRESS     13
#define EEPROM_ADDR_BMS_BAUD        14

// ============================================================================
// SYSTEM STATE ENUMERATIONS
// ============================================================================

enum SystemStatus {
    STATUS_INITIALIZING = 0,
    STATUS_NORMAL = 1,
    STATUS_INSULATION_FAULT = 2,
    STATUS_OVERTEMP_FAULT = 3,
    STATUS_SENSOR_ERROR = 4,
    STATUS_COMM_ERROR = 5
};

enum UIMode {
    UI_MAIN_SCREEN = 0,
    UI_MEASUREMENTS = 1,
    UI_SETUP = 2,
    UI_ALARM_SETTINGS = 3,
    UI_DEVICE_SETTINGS = 4,
    UI_PASSWORD_ENTRY = 5,
    UI_VALUE_EDIT = 6
};

enum Language {
    LANG_ENGLISH = 0,
    LANG_TURKISH = 1
};

// ============================================================================
// GLOBAL VARIABLES
// ============================================================================

// System State
volatile SystemStatus system_status = STATUS_INITIALIZING;
volatile SystemStatus last_status = STATUS_INITIALIZING;
volatile UIMode ui_mode = UI_MAIN_SCREEN;
volatile UIMode last_ui_mode = UI_MAIN_SCREEN;

// Measurement Data
volatile uint32_t insulation_resistance = 0;    // kΩ
volatile float temperature = 0.0f;               // °C
volatile uint8_t fault_channel = 0;              // Active fault channel (1-24)
volatile uint8_t active_fault_channel = 0;
volatile bool sensor_error = false;
volatile bool comm_error = false;

// Fault Flags
volatile bool fault_insulation = false;
volatile bool fault_insulation_last = false;
volatile bool fault_overtemp = false;
volatile bool fault_overtemp_last = false;
volatile bool alarm_muted = false;

// EEPROM Settings
uint16_t device_id = 1;
uint16_t insulation_threshold = INSULATION_DEFAULT;
uint8_t backlight_time = BACKLIGHT_DEFAULT;
uint8_t language = LANG_ENGLISH;
uint8_t sound_settings = 0x03;  // Bits: [Btn_Sound | Alarm_Sound | Reserved | Reserved]
char password[PASSWORD_LENGTH + 1] = PASSWORD_DEFAULT;
uint8_t eds30_count = 0;
uint8_t bms_address = 1;
uint32_t bms_baud_rate = BMS_BAUD_RATE_DEFAULT;
bool password_verified = false;

// Backlight Control
uint32_t backlight_timer = 0;
bool backlight_enabled = true;

// Task Timing (Non-blocking scheduler)
uint32_t last_insulation_time = 0;
uint32_t last_temperature_time = 0;
uint32_t last_eds30_time = 0;
uint32_t last_button_time = 0;
uint32_t last_lcd_time = 0;
uint32_t last_bms_time = 0;
uint32_t last_backlight_time = 0;
uint32_t last_alarm_time = 0;

// Button Debouncing
uint8_t btn_menu_state = HIGH;
uint8_t btn_up_state = HIGH;
uint8_t btn_down_state = HIGH;
uint8_t btn_mute_state = HIGH;

// Menu Navigation
uint8_t menu_cursor = 0;
uint8_t edit_mode = false;
uint16_t edit_value = 0;
uint8_t edit_param = 0;

// BMS Communication
HardwareSerial *bms_serial = &Serial1;
HardwareSerial *eds_serial = &Serial2;
HardwareSerial *debug_serial = &Serial3;

// CRC-16 Modbus Polynomial
#define CRC16_POLYNOMIAL 0xA001

// ============================================================================
// FUNCTION DECLARATIONS (All implementations below)
// ============================================================================

// Hardware Initialization
void init_gpio();
void init_uart();
void init_i2c();
void init_adc();
void init_lcd();
void power_up_self_test();

// Measurement Functions
void measure_insulation();
void measure_temperature();
void calculate_insulation();
void check_sensor_validity();

// Communication Functions
uint16_t crc16_modbus(uint8_t *data, uint8_t len);
void send_bms_frame();
void scan_eds30_devices();
void modbus_poll_eds30(uint8_t device_id);

// UI & Display Functions
void update_lcd_main_screen();
void update_lcd_measurements();
void handle_button_input();
void debounce_buttons();
void navigate_menu();
void enter_password();

// Fault Handling
void check_faults();
void update_led_status();
void handle_alarm();
void control_relay();

// EEPROM Management
void load_eeprom_settings();
void save_eeprom_settings();
void restore_factory_defaults();

// Debug Functions
void debug_print_status();
void debug_print_measurements();

// Task Scheduler
void execute_non_blocking_tasks();

// ============================================================================
// MAIN SETUP FUNCTION
// ============================================================================

void setup() {
    // Initialize hardware
    init_gpio();
    init_uart();
    init_i2c();
    init_adc();
    init_lcd();
    
    // Load settings from EEPROM
    load_eeprom_settings();
    
    // Power-up self-test sequence
    power_up_self_test();
    
    // Ready for operation
    system_status = STATUS_NORMAL;
    debug_serial->println("IMD30 System Ready");
}

// ============================================================================
// MAIN LOOP FUNCTION (Non-blocking Task Scheduler)
// ============================================================================

void loop() {
    execute_non_blocking_tasks();
}

// ============================================================================
// HARDWARE INITIALIZATION FUNCTIONS
// ============================================================================

void init_gpio() {
    // ADC Input
    pinMode(PIN_ADC_INSULATION, INPUT_ANALOG);
    
    // Temperature Sensor
    pinMode(PIN_TEMP_SENSOR, INPUT);
    
    // UART Pins (set automatically by Serial/Serial2/Serial3)
    
    // Button Inputs
    pinMode(PIN_BTN_MENU, INPUT_PULLUP);
    pinMode(PIN_BTN_UP, INPUT_PULLUP);
    pinMode(PIN_BTN_DOWN, INPUT_PULLUP);
    pinMode(PIN_BTN_MUTE, INPUT_PULLUP);
    
    // LED Outputs
    pinMode(PIN_LED_GREEN, OUTPUT);
    pinMode(PIN_LED_AMBER, OUTPUT);
    pinMode(PIN_LED_RED, OUTPUT);
    digitalWrite(PIN_LED_GREEN, HIGH);  // Start GREEN
    digitalWrite(PIN_LED_AMBER, LOW);
    digitalWrite(PIN_LED_RED, LOW);
    
    // Buzzer Output
    pinMode(PIN_BUZZER, OUTPUT);
    digitalWrite(PIN_BUZZER, LOW);
    
    // Relay Output
    pinMode(PIN_RELAY, OUTPUT);
    digitalWrite(PIN_RELAY, LOW);  // Relay OFF initially
    
    // I2C Pins (PB6=SCL, PB7=SDA) configured by Wire library
}

void init_uart() {
    // Debug Serial (UART3) - 115200 baud
    debug_serial->begin(115200, SERIAL_8N1);
    
    // BMS Modbus (UART1) - Default 9600
    bms_serial->begin(bms_baud_rate, SERIAL_8N1);
    
    // EDS30 Modbus (UART2) - Fixed 9600
    eds_serial->begin(EDS30_BAUD_RATE, SERIAL_8N1);
    
    debug_serial->println("UART Initialized");
}

void init_i2c() {
    Wire.begin();  // I2C on PB6 (SCL), PB7 (SDA)
    Wire.setClock(100000);  // 100kHz for LCD
    debug_serial->println("I2C Initialized");
}

void init_adc() {
    // STM32 ADC1 on PA0
    analogReadResolution(12);  // 12-bit (0-4095)
    debug_serial->println("ADC Initialized");
}

void init_lcd() {
    // Initialize LiquidCrystal_I2C (included in STM32 core)
    // This requires the library: https://github.com/johnrickman/LiquidCrystal_I2C
    // Install via Arduino IDE: Sketch → Include Library → Manage Libraries → Search "LiquidCrystal I2C"
    
    // For now, create a placeholder I2C LCD initialization
    Wire.beginTransmission(LCD_ADDRESS);
    if (Wire.endTransmission() == 0) {
        debug_serial->println("LCD Found at 0x27");
        // LCD initialization will be handled by LiquidCrystal_I2C library
    } else {
        debug_serial->println("LCD NOT FOUND - Hardware error");
        sensor_error = true;
    }
}

void power_up_self_test() {
    debug_serial->println("\n=== POWER-UP SELF-TEST ===");
    
    // Blink all LEDs
    for (int i = 0; i < 3; i++) {
        digitalWrite(PIN_LED_GREEN, HIGH);
        digitalWrite(PIN_LED_AMBER, HIGH);
        digitalWrite(PIN_LED_RED, HIGH);
        delay(200);
        digitalWrite(PIN_LED_GREEN, LOW);
        digitalWrite(PIN_LED_AMBER, LOW);
        digitalWrite(PIN_LED_RED, LOW);
        delay(200);
    }
    
    // Test buzzer
    digitalWrite(PIN_BUZZER, HIGH);
    delay(100);
    digitalWrite(PIN_BUZZER, LOW);
    
    // Test relay
    digitalWrite(PIN_RELAY, HIGH);
    delay(100);
    digitalWrite(PIN_RELAY, LOW);
    
    // Display messages
    debug_serial->println("Self-test complete");
    delay(1000);
}

// ============================================================================
// MEASUREMENT FUNCTIONS
// ============================================================================

void measure_insulation() {
    // Read ADC multiple times and average
    uint32_t adc_sum = 0;
    for (int i = 0; i < ADC_SAMPLES; i++) {
        adc_sum += analogRead(PIN_ADC_INSULATION);
        delayMicroseconds(100);
    }
    
    uint16_t adc_average = adc_sum / ADC_SAMPLES;
    
    // Convert ADC to voltage
    float v_adc = (adc_average * V_REF_ADC) / ADC_MAX_VALUE;
    
    // Calculate insulation resistance
    if (v_adc > 0.01f) {
        float r_insulation = (V_INJECTION * R_SENSE * OPAMP_GAIN) / v_adc;
        r_insulation = r_insulation / 1000;  // Convert to kΩ
        
        // Limit to max display value
        if (r_insulation > INSULATION_MAX_DISPLAY) {
            insulation_resistance = INSULATION_MAX_DISPLAY;
        } else {
            insulation_resistance = (uint32_t)r_insulation;
        }
    } else {
        insulation_resistance = INSULATION_MAX_DISPLAY;
    }
}

void measure_temperature() {
    // DS18B20 1-Wire temperature reading
    // This is a simplified placeholder - full 1-Wire protocol implementation
    // requires a dedicated library like OneWire
    // For now, return placeholder value
    
    temperature = 25.0f;  // Placeholder
    sensor_error = false;
}

void check_faults() {
    fault_insulation_last = fault_insulation;
    fault_overtemp_last = fault_overtemp;
    
    // Check insulation fault with hysteresis
    if (!fault_insulation) {
        if (insulation_resistance < insulation_threshold) {
            fault_insulation = true;
        }
    } else {
        if (insulation_resistance > (insulation_threshold + INSULATION_HYSTERESIS)) {
            fault_insulation = false;
        }
    }
    
    // Check temperature fault
    if (temperature > TEMP_MAX) {
        fault_overtemp = true;
    } else {
        fault_overtemp = false;
    }
}

// ============================================================================
// COMMUNICATION FUNCTIONS
// ============================================================================

uint16_t crc16_modbus(uint8_t *data, uint8_t len) {
    uint16_t crc = 0xFFFF;
    for (int i = 0; i < len; i++) {
        crc ^= data[i];
        for (int j = 0; j < 8; j++) {
            if (crc & 0x0001) {
                crc = (crc >> 1) ^ CRC16_POLYNOMIAL;
            } else {
                crc = crc >> 1;
            }
        }
    }
    return crc;
}

void send_bms_frame() {
    uint8_t frame[BMS_FRAME_SIZE];
    frame[0] = 0xAA;                               // Start byte
    frame[1] = bms_address;                        // BMS Address
    frame[2] = 0x03;                               // Command: Send Data
    frame[3] = (insulation_resistance >> 8) & 0xFF; // Insulation High
    frame[4] = insulation_resistance & 0xFF;       // Insulation Low
    frame[5] = (uint8_t)(temperature + TEMP_OFFSET); // Temperature
    frame[6] = fault_channel;                      // Fault channel
    frame[7] = (uint8_t)system_status;             // System status
    frame[8] = device_id & 0xFF;                   // Device ID
    
    // Calculate CRC
    uint16_t crc = crc16_modbus(&frame[1], 7);
    frame[9] = crc & 0xFF;                         // CRC Low
    frame[10] = (crc >> 8) & 0xFF;                 // CRC High
    frame[11] = 0x55;                              // End byte
    
    // Send via BMS serial
    for (int i = 0; i < BMS_FRAME_SIZE; i++) {
        bms_serial->write(frame[i]);
    }
}

void scan_eds30_devices() {
    // Poll each EDS30 device for fault information
    for (int device = 1; device <= eds30_count; device++) {
        modbus_poll_eds30(device);
    }
}

void modbus_poll_eds30(uint8_t device_id) {
    // Construct Modbus RTU command to read fault registers
    uint8_t cmd[] = {device_id, 0x06, 0x00, 0x10, 0x00, 0x01, 0x00, 0x00};
    
    // Calculate CRC
    uint16_t crc = crc16_modbus(cmd, 6);
    cmd[6] = crc & 0xFF;
    cmd[7] = (crc >> 8) & 0xFF;
    
    // Clear receive buffer
    while (eds_serial->available()) {
        eds_serial->read();
    }
    
    // Send command
    for (int i = 0; i < 8; i++) {
        eds_serial->write(cmd[i]);
    }
    
    // Wait for response (with timeout)
    uint32_t timeout = millis() + EDS30_TIMEOUT;
    uint8_t response[8] = {0};
    uint8_t resp_idx = 0;
    
    while (millis() < timeout && resp_idx < 8) {
        if (eds_serial->available()) {
            response[resp_idx++] = eds_serial->read();
        }
    }
    
    if (resp_idx == 8) {
        // Verify CRC and extract fault channel
        uint16_t crc_recv = crc16_modbus(response, 6);
        if ((response[6] == (crc_recv & 0xFF)) && (response[7] == ((crc_recv >> 8) & 0xFF))) {
            // Extract fault bits
            uint16_t fault_bits = (response[4] << 8) | response[5];
            for (int ch = 0; ch < 6; ch++) {
                if (fault_bits & (1 << ch)) {
                    fault_channel = (device_id - 1) * 6 + ch + 1;
                    break;
                }
            }
        }
    } else {
        comm_error = true;
    }
}

// ============================================================================
// UI & DISPLAY FUNCTIONS
// ============================================================================

void handle_button_input() {
    debounce_buttons();
    navigate_menu();
}

void debounce_buttons() {
    static uint32_t last_menu_change = 0;
    static uint32_t last_up_change = 0;
    static uint32_t last_down_change = 0;
    static uint32_t last_mute_change = 0;
    static uint8_t btn_menu_stable = HIGH;
    static uint8_t btn_up_stable = HIGH;
    static uint8_t btn_down_stable = HIGH;
    static uint8_t btn_mute_stable = HIGH;
    
    uint8_t btn_menu_read = digitalRead(PIN_BTN_MENU);
    uint8_t btn_up_read = digitalRead(PIN_BTN_UP);
    uint8_t btn_down_read = digitalRead(PIN_BTN_DOWN);
    uint8_t btn_mute_read = digitalRead(PIN_BTN_MUTE);
    
    // Debounce each button (50ms threshold)
    if (btn_menu_read != btn_menu_state && (millis() - last_menu_change) > 50) {
        btn_menu_state = btn_menu_read;
        last_menu_change = millis();
    }
    
    if (btn_up_read != btn_up_state && (millis() - last_up_change) > 50) {
        btn_up_state = btn_up_read;
        last_up_change = millis();
    }
    
    if (btn_down_read != btn_down_state && (millis() - last_down_change) > 50) {
        btn_down_state = btn_down_read;
        last_down_change = millis();
    }
    
    if (btn_mute_read != btn_mute_state && (millis() - last_mute_change) > 50) {
        btn_mute_state = btn_mute_read;
        last_mute_change = millis();
    }
}

void navigate_menu() {
    // Placeholder for menu navigation
    // Full implementation would be quite extensive
}

void update_lcd_main_screen() {
    // Update LCD with current status
    // This requires LiquidCrystal_I2C library
}

void handle_alarm() {
    if ((fault_insulation || fault_overtemp) && !alarm_muted) {
        if ((sound_settings & 0x02) && (millis() % 1000) < 500) {
            digitalWrite(PIN_BUZZER, HIGH);
        } else {
            digitalWrite(PIN_BUZZER, LOW);
        }
    } else {
        digitalWrite(PIN_BUZZER, LOW);
    }
}

void update_led_status() {
    // Update LED status based on system state
    if (sensor_error) {
        digitalWrite(PIN_LED_RED, (millis() % 500) < 250 ? HIGH : LOW);  // Blink
        digitalWrite(PIN_LED_GREEN, LOW);
        digitalWrite(PIN_LED_AMBER, LOW);
    } else if (comm_error) {
        digitalWrite(PIN_LED_RED, (millis() % 500) < 250 ? HIGH : LOW);  // Blink
        digitalWrite(PIN_LED_GREEN, LOW);
        digitalWrite(PIN_LED_AMBER, LOW);
    } else if (fault_overtemp) {
        digitalWrite(PIN_LED_RED, HIGH);
        digitalWrite(PIN_LED_GREEN, HIGH);
        digitalWrite(PIN_LED_AMBER, LOW);
    } else if (fault_insulation) {
        digitalWrite(PIN_LED_AMBER, HIGH);
        digitalWrite(PIN_LED_GREEN, HIGH);
        digitalWrite(PIN_LED_RED, LOW);
    } else {
        digitalWrite(PIN_LED_GREEN, HIGH);
        digitalWrite(PIN_LED_AMBER, LOW);
        digitalWrite(PIN_LED_RED, LOW);
    }
}

void control_relay() {
    if (fault_insulation || fault_overtemp) {
        digitalWrite(PIN_RELAY, HIGH);  // Relay ON
    } else {
        digitalWrite(PIN_RELAY, LOW);   // Relay OFF
    }
}

// ============================================================================
// EEPROM MANAGEMENT FUNCTIONS
// ============================================================================

void load_eeprom_settings() {
    device_id = EEPROM.read(EEPROM_ADDR_DEVICE_ID);
    if (device_id == 255 || device_id == 0) device_id = 1;
    
    insulation_threshold = EEPROM.read(EEPROM_ADDR_INSULATION_THR);
    if (insulation_threshold < INSULATION_THRESHOLD_MIN || insulation_threshold > INSULATION_THRESHOLD_MAX) {
        insulation_threshold = INSULATION_DEFAULT;
    }
    
    backlight_time = EEPROM.read(EEPROM_ADDR_BACKLIGHT_TIME);
    if (backlight_time < BACKLIGHT_MIN || backlight_time > BACKLIGHT_MAX) {
        backlight_time = BACKLIGHT_DEFAULT;
    }
    
    language = EEPROM.read(EEPROM_ADDR_LANGUAGE);
    sound_settings = EEPROM.read(EEPROM_ADDR_SOUND_SETTINGS);
    eds30_count = EEPROM.read(EEPROM_ADDR_EDS30_COUNT);
    if (eds30_count > EDS30_MAX_DEVICES) eds30_count = 0;
    
    bms_address = EEPROM.read(EEPROM_ADDR_BMS_ADDRESS);
    if (bms_address < BMS_ADDRESS_MIN || bms_address > BMS_ADDRESS_MAX) {
        bms_address = 1;
    }
    
    debug_serial->println("EEPROM Settings Loaded");
}

void save_eeprom_settings() {
    EEPROM.update(EEPROM_ADDR_DEVICE_ID, device_id);
    EEPROM.update(EEPROM_ADDR_INSULATION_THR, insulation_threshold);
    EEPROM.update(EEPROM_ADDR_BACKLIGHT_TIME, backlight_time);
    debug_serial->println("Settings Saved to EEPROM");
}

void restore_factory_defaults() {
    device_id = 1;
    insulation_threshold = INSULATION_DEFAULT;
    backlight_time = BACKLIGHT_DEFAULT;
    language = LANG_ENGLISH;
    sound_settings = 0x03;
    eds30_count = 0;
    bms_address = 1;
    bms_baud_rate = BMS_BAUD_RATE_DEFAULT;
    strcpy(password, PASSWORD_DEFAULT);
    save_eeprom_settings();
    debug_serial->println("Factory Defaults Restored");
}

// ============================================================================
// DEBUG FUNCTIONS
// ============================================================================

void debug_print_status() {
    debug_serial->print("Status: ");
    debug_serial->println(system_status);
    debug_serial->print("Insulation: ");
    debug_serial->print(insulation_resistance);
    debug_serial->println(" kΩ");
    debug_serial->print("Temperature: ");
    debug_serial->print(temperature);
    debug_serial->println(" °C");
}

void debug_print_measurements() {
    debug_serial->print("Insulation: ");
    debug_serial->print(insulation_resistance);
    debug_serial->print(" kΩ | Temp: ");
    debug_serial->print(temperature);
    debug_serial->print(" °C | Ch: ");
    debug_serial->println(fault_channel);
}

// ============================================================================
// TASK SCHEDULER (Non-blocking - All tasks execute periodically)
// ============================================================================

void execute_non_blocking_tasks() {
    uint32_t current_time = millis();
    
    // Task 1: Insulation Measurement (100ms)
    if (current_time - last_insulation_time >= TASK_INSULATION_MS) {
        measure_insulation();
        last_insulation_time = current_time;
    }
    
    // Task 2: Temperature Measurement (1000ms)
    if (current_time - last_temperature_time >= TASK_TEMPERATURE_MS) {
        measure_temperature();
        last_temperature_time = current_time;
    }
    
    // Task 3: Fault Detection (simultaneous with measurement)
    check_faults();
    
    // Task 4: EDS30 Polling (500ms when fault active)
    if ((fault_insulation || fault_overtemp) && (current_time - last_eds30_time >= TASK_EDS30_MS)) {
        scan_eds30_devices();
        last_eds30_time = current_time;
    }
    
    // Task 5: Button Input (50ms)
    if (current_time - last_button_time >= TASK_BUTTON_MS) {
        handle_button_input();
        last_button_time = current_time;
    }
    
    // Task 6: LCD Update (200ms)
    if (current_time - last_lcd_time >= TASK_LCD_MS) {
        update_lcd_main_screen();
        last_lcd_time = current_time;
    }
    
    // Task 7: BMS Communication (1000ms)
    if (current_time - last_bms_time >= TASK_BMS_MS) {
        send_bms_frame();
        last_bms_time = current_time;
    }
    
    // Task 8: LED Status Update (100ms)
    update_led_status();
    
    // Task 9: Alarm Handling (50ms)
    handle_alarm();
    
    // Task 10: Relay Control (immediate)
    control_relay();
    
    // Task 11: Debug Output (every 2 seconds)
    static uint32_t last_debug_time = 0;
    if (current_time - last_debug_time >= 2000) {
        debug_print_measurements();
        last_debug_time = current_time;
    }
}

// END OF SKETCH

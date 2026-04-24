/*
╔══════════════════════════════════════════════════════════════════════════════╗
║                    INSULATION MEASUREMENT MODULE                            ║
║                         ADC & Temperature Logic                             ║
╚══════════════════════════════════════════════════════════════════════════════╝
*/

#include "measurement.h"
#include "hardware_config.h"

extern HardwareSerial Serial_debug;

// Global measurement variables (defined in main.cpp)
extern volatile uint16_t insulation_value;
extern volatile int16_t temperature_value;
extern volatile uint8_t fault_status;
extern volatile bool sensor_error;
extern uint16_t insulation_threshold;

// ============================================================================
// ADC INITIALIZATION
// ============================================================================

void init_adc() {
    // Configure PA0 as analog input
    // STM32 uses internal ADC0, channel 0
    // Blue Pill: adc.setADCPrescaler(ADC_PRESCALER_6);
    
    analogReadResolution(12);  // 12-bit resolution (0-4095)
    
    Serial_debug.println("✓ ADC initialized (12-bit, PA0)");
}

// ============================================================================
// TEMPERATURE SENSOR 1-WIRE PROTOCOL (DS18B20)
// ============================================================================

// 1-Wire timing constants (microseconds)
#define ONE_WIRE_RESET_TIME     480
#define ONE_WIRE_PRESENCE_WAIT  70
#define ONE_WIRE_WRITE_0_LOW    60
#define ONE_WIRE_WRITE_1_LOW    6
#define ONE_WIRE_WRITE_RELEASE  60
#define ONE_WIRE_READ_LOW       6
#define ONE_WIRE_READ_RELEASE   9
#define ONE_WIRE_READ_SAMPLE    14

void init_temperature_sensor() {
    pinMode(TEMP_DATA, INPUT_PULLUP);
    
    // Attempt to detect DS18B20
    bool detected = one_wire_reset();
    
    if (detected) {
        Serial_debug.println("✓ DS18B20 detected on PB5");
    } else {
        Serial_debug.println("⚠ DS18B20 not found (sensor may be disconnected)");
        sensor_error = true;
    }
}

// ============================================================================
// 1-WIRE PRIMITIVE FUNCTIONS
// ============================================================================

bool one_wire_reset() {
    // Send reset pulse: 480µs low, wait for presence pulse
    digitalWrite(TEMP_DATA, LOW);
    delayMicroseconds(ONE_WIRE_RESET_TIME);
    digitalWrite(TEMP_DATA, HIGH);
    
    // Wait for presence pulse (DS18B20 pulls low for 60-240µs)
    delayMicroseconds(ONE_WIRE_PRESENCE_WAIT);
    
    bool presence = !digitalRead(TEMP_DATA);
    
    // Wait for line to release (typically 240µs after reset)
    delayMicroseconds(250);
    
    return presence;
}

void one_wire_write_bit(uint8_t bit) {
    // Write '0': 60µs low, 15µs high
    // Write '1': 6µs low, 69µs high
    
    noInterrupts();
    
    if (bit) {
        // Write 1
        digitalWrite(TEMP_DATA, LOW);
        delayMicroseconds(ONE_WIRE_WRITE_1_LOW);
        digitalWrite(TEMP_DATA, HIGH);
        delayMicroseconds(ONE_WIRE_WRITE_RELEASE);
    } else {
        // Write 0
        digitalWrite(TEMP_DATA, LOW);
        delayMicroseconds(ONE_WIRE_WRITE_0_LOW);
        digitalWrite(TEMP_DATA, HIGH);
        delayMicroseconds(ONE_WIRE_WRITE_RELEASE);
    }
    
    interrupts();
}

uint8_t one_wire_read_bit() {
    // Read: pull low 6µs, release, sample at 14µs
    uint8_t bit = 0;
    
    noInterrupts();
    
    digitalWrite(TEMP_DATA, LOW);
    delayMicroseconds(ONE_WIRE_READ_LOW);
    digitalWrite(TEMP_DATA, HIGH);
    delayMicroseconds(ONE_WIRE_READ_SAMPLE);
    
    bit = digitalRead(TEMP_DATA);
    
    interrupts();
    
    // Complete time slot (75µs total)
    delayMicroseconds(ONE_WIRE_READ_RELEASE);
    
    return bit;
}

void one_wire_write_byte(uint8_t byte) {
    // Write LSB first
    for (uint8_t i = 0; i < 8; i++) {
        one_wire_write_bit(byte & 0x01);
        byte >>= 1;
    }
}

uint8_t one_wire_read_byte() {
    uint8_t byte = 0;
    
    // Read LSB first
    for (uint8_t i = 0; i < 8; i++) {
        byte |= (one_wire_read_bit() << i);
    }
    
    return byte;
}

// ============================================================================
// DS18B20 COMMANDS (1-Wire Protocol)
// ============================================================================

#define DS_SKIP_ROM             0xCC
#define DS_CONVERT_T            0x44
#define DS_READ_SCRATCHPAD      0xBE
#define DS_SEARCH_ROM           0xF0

bool read_temperature_sensor() {
    // Reset and detect presence
    if (!one_wire_reset()) {
        sensor_error = true;
        return false;
    }
    
    // Step 1: Skip ROM (broadcast to all devices on bus)
    one_wire_write_byte(DS_SKIP_ROM);
    
    // Step 2: Start temperature conversion (750ms)
    one_wire_write_byte(DS_CONVERT_T);
    
    // Wait for conversion to complete
    // DS18B20 pulls line low during conversion, releases when done
    uint32_t timeout = millis() + 1000;  // 1s safety timeout
    while (!digitalRead(TEMP_DATA)) {
        if (millis() > timeout) {
            Serial_debug.println("⚠ DS18B20 conversion timeout");
            sensor_error = true;
            return false;
        }
    }
    
    // Step 3: Reset and read scratchpad
    if (!one_wire_reset()) {
        sensor_error = true;
        return false;
    }
    
    one_wire_write_byte(DS_SKIP_ROM);
    one_wire_write_byte(DS_READ_SCRATCHPAD);
    
    // Read scratchpad (9 bytes total, we only need bytes 0-1)
    uint8_t temp_lsb = one_wire_read_byte();
    uint8_t temp_msb = one_wire_read_byte();
    
    // Read remaining bytes (for CRC, but not validating here)
    for (uint8_t i = 0; i < 7; i++) {
        one_wire_read_byte();
    }
    
    // Convert raw temperature to °C
    // DS18B20 stores 12-bit value: TTTTTTTTTTTTSS (T=temp, S=status)
    // Resolution: 0.0625°C per LSB
    
    int16_t raw_temp = ((int16_t)temp_msb << 8) | temp_lsb;
    
    // Handle negative temperatures (two's complement)
    if (raw_temp & 0xF800) {
        // Negative: two's complement
        raw_temp = ~raw_temp + 1;
        temperature_value = -(int16_t)((raw_temp >> 4) * 625 / 10000);
    } else {
        // Positive
        temperature_value = (raw_temp >> 4) * 625 / 10000;
    }
    
    // Sanity check
    if (temperature_value < TEMP_MIN || temperature_value > TEMP_MAX) {
        Serial_debug.printf("⚠ Temperature out of range: %d°C\n", temperature_value);
        sensor_error = true;
        return false;
    }
    
    sensor_error = false;
    return true;
}

// ============================================================================
// INSULATION MEASUREMENT (ADC + CALCULATION)
// ============================================================================

void read_insulation_measurement() {
    // Read ADC multiple times and average (noise reduction)
    uint32_t adc_sum = 0;
    for (uint8_t i = 0; i < ADC_SAMPLES; i++) {
        adc_sum += analogRead(ADC_INPUT);
        delayMicroseconds(100);  // Small delay between samples
    }
    
    uint16_t adc_avg = adc_sum / ADC_SAMPLES;
    
    // Convert ADC value to voltage at NODE D (after divider)
    // V_D = ADC_avg × (3.3V / 4095)
    float v_adc = (adc_avg * MAX_ADC_VOLTAGE) / ADC_RESOLUTION;
    
    // Back-calculate voltage at ISO124P output (NODE C)
    // V_C = V_D / DIVIDER_RATIO = V_D × (33+10)/33 = V_D × 43/33
    float v_iso_out = v_adc / DIVIDER_RATIO;
    
    // Calculate insulation resistance using measurement circuit formula:
    // R_insul = (V_INJ × R_SENSE × GAIN) / V_ISO
    // where:
    //   V_INJ = 24V DC injection
    //   R_SENSE = 10kΩ (Earth PE sense resistor)
    //   GAIN = 3.2 (LM358 amplifier + ISO124P)
    //   V_ISO = Isolated amplifier output voltage
    
    float r_insulation = 0;
    
    if (v_iso_out > 0.05f) {
        // Avoid division by very small numbers
        r_insulation = (V_INJECTION * R_SENSE * AMPLIFIER_GAIN) / v_iso_out;
    } else {
        // Low voltage → very high insulation (>9999 kΩ)
        r_insulation = MAX_INSULATION;
    }
    
    // Convert ohms to kilohms
    uint16_t r_insulation_ko = (uint16_t)(r_insulation / 1000);
    
    // Limit to display range (0-9999 kΩ)
    if (r_insulation_ko > MAX_INSULATION) {
        r_insulation_ko = MAX_INSULATION;
    }
    
    insulation_value = r_insulation_ko;
    
    // Debug output (every 10 measurements = ~1 second)
    static uint8_t debug_counter = 0;
    if (++debug_counter >= 10) {
        debug_counter = 0;
        Serial_debug.printf("Insul: %d kΩ | ADC: %d | V_iso: %.3fV\n", 
                           insulation_value, adc_avg, v_iso_out);
    }
}

// ============================================================================
// FAULT DETECTION WITH HYSTERESIS
// ============================================================================

void check_insulation_fault() {
    static uint8_t current_fault_state = 0;  // 0 = normal, 1 = faulted
    
    if (current_fault_state == 0) {
        // Normal state: Check if insulation drops below threshold
        if (insulation_value < insulation_threshold) {
            current_fault_state = 1;
            fault_status = FAULT_INSULATION;
            Serial_debug.printf("🔴 FAULT: Insulation %d kΩ < %d kΩ threshold\n", 
                              insulation_value, insulation_threshold);
        }
    } else {
        // Faulted state: Check if insulation rises above threshold + hysteresis
        if (insulation_value > (insulation_threshold + INSUL_HYSTERESIS)) {
            current_fault_state = 0;
            fault_status = FAULT_NONE;
            Serial_debug.printf("✓ FAULT CLEARED: Insulation %d kΩ > %d kΩ\n", 
                              insulation_value, 
                              (insulation_threshold + INSUL_HYSTERESIS));
        }
    }
}

// ============================================================================
// TEMPERATURE FAULT DETECTION
// ============================================================================

void check_temperature_fault() {
    static uint8_t overtemp_state = 0;  // 0 = normal, 1 = overtemp
    
    if (overtemp_state == 0) {
        // Normal: Check if temperature exceeds threshold
        if (temperature_value > OVERTEMP_THRESHOLD) {
            overtemp_state = 1;
            if (fault_status == FAULT_NONE) {
                fault_status = FAULT_OVERTEMP;
            }
            Serial_debug.printf("🔴 OVERTEMP: %d°C > %d°C\n", 
                              temperature_value, OVERTEMP_THRESHOLD);
        }
    } else {
        // Overtemp: Check if temperature drops with hysteresis (5°C margin)
        if (temperature_value < (OVERTEMP_THRESHOLD - 5)) {
            overtemp_state = 0;
            if (fault_status == FAULT_OVERTEMP) {
                fault_status = FAULT_NONE;
            }
            Serial_debug.printf("✓ OVERTEMP CLEARED: %d°C < %d°C\n", 
                              temperature_value, (OVERTEMP_THRESHOLD - 5));
        }
    }
}

// ============================================================================
// END OF FILE
// ============================================================================

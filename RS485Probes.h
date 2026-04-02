#ifndef RS485_PROBES_H
#define RS485_PROBES_H

#include <Arduino.h>
#include <RS485.h>
#include <math.h>

#define ADDR_COND 2089
#define ADDR_TEMP 2409
#define REG_COUNT 10 

union ModbusFloat {
    uint16_t b[2];
    float fval;
};

class Probe {
public:
    uint8_t id;
    float salinityCorrection;
    float conductivity; 
    float temperature;  
    double salinity;    

    Probe(uint8_t _id) : id(_id), salinityCorrection(1.0) {
        setDisconnected(); 
    }

    void setDisconnected() {
        conductivity = NAN;
        temperature = NAN;
        salinity = NAN;
    }

    double calculateSalinity(double temp, double cond) {
        if (isnan(temp) || isnan(cond)) return NAN;
        double a[] = { 0.0080, -0.1692, 25.3851, 14.0941, -7.0261, 2.7081 };
        double b[] = { 0.0005, -0.0056, -0.0066, -0.0375, 0.0636, -0.0144 };
        double c[] = { 0.6766097, 2.00564e-2, 1.104259e-4, -6.9698e-7, 1.0031e-9 };
        double k = 0.0162;
        double C_ref = 42914.0; 
        
        double R = cond / C_ref;
        double r_t = c[0] + c[1] * temp + c[2] * pow(temp, 2) +
                     c[3] * pow(temp, 3) + c[4] * pow(temp, 4);
        double R_t = R / r_t;
        
        return (
            a[0] + a[1] * pow(R_t, 0.5) + a[2] * R_t + a[3] * pow(R_t, 1.5) +
            a[4] * pow(R_t, 2) + a[5] * pow(R_t, 2.5) +
            ((temp - 15.0) / (1.0 + k * (temp - 15.0))) *
            (b[0] + b[1] * pow(R_t, 0.5) + b[2] * R_t + b[3] * pow(R_t, 1.5) +
             b[4] * pow(R_t, 2) + b[5] * pow(R_t, 2.5))
        );
    }

    void updateSalinity() {
        salinity = calculateSalinity(temperature, conductivity);
    }

    void printReport() {
        Serial.print("Probe ID: "); Serial.print(id); 
        if (isnan(conductivity)) {
            Serial.println(" | STATUS: [DISCONNECTED]");
        } else {
            Serial.print(" | Temp: "); Serial.print(temperature); 
            Serial.print(" C | Cond: "); Serial.print(conductivity); Serial.println(" uS/cm");
        }
    }

    static uint16_t calculateCRC(uint8_t *buf, int len) {
        uint16_t crc = 0xFFFF;
        for (int pos = 0; pos < len; pos++) {
            crc ^= (uint16_t)buf[pos];
            for (int i = 8; i != 0; i--) {
                if ((crc & 0x0001) != 0) {
                    crc >>= 1;
                    crc ^= 0xA001;
                } else {
                    crc >>= 1;
                }
            }
        }
        return crc;
    }

    static void sendRequest(uint8_t id, uint16_t reg) {
        uint8_t frame[8];
        frame[0] = id; frame[1] = 0x03; frame[2] = reg >> 8; frame[3] = reg & 0xFF;
        frame[4] = 0x00; frame[5] = REG_COUNT;
        uint16_t crc = calculateCRC(frame, 6);
        frame[6] = crc & 0xFF; frame[7] = crc >> 8;
        RS485.write(frame, 8);
        RS485.flush();
    }

    static bool getResponse(uint8_t expectedID, float &outVal) {
        uint8_t response[32];
        uint8_t idx = 0;
        unsigned long startTime = millis();
        ModbusFloat mConverter;

        // Increased timeout to 250ms to let the sensor process, 
        // while keeping delay(1) to prevent the ESP32 WiFi from crashing.
        while (millis() - startTime < 250) { 
            // Pull all available bytes from the buffer at once
            while (RS485.available() && idx < 32) {
                response[idx++] = RS485.read();
            }
            if (idx >= 25) break; 
            
            delay(1); // Keep WiFi alive
        }

        if (idx < 25 || response[0] != expectedID) return false;

        mConverter.b[0] = (response[7] << 8) | response[8];
        mConverter.b[1] = (response[9] << 8) | response[10];
        outVal = mConverter.fval;
        
        return true;
    }
};

#endif
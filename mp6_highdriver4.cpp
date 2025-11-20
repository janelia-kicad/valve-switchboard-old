// 
// 
// 

#include <Arduino.h>
#include <Wire.h>
#include "mp6_highdriver4.h"
// Pump control variables



highdriver4::highdriver4(uint8_t address)
    : i2cAddress(address)
{
    // Sanity check for a valid I2C address
    if ((address >> 3) != (I2C_HIGHDRIVER4_ID >> 3)) {
      Serial.println("Invalid highdriver4 address");
      i2cAddress = 0;
      return;
    }

    // Select the multiplexer port to which the flow sensor should be connected
    Wire.setClock(I2C_PUMPCLOCKFREQ);
    Wire.beginTransmission(i2cAddress);
    int ret = Wire.endTransmission();
    Wire.setClock(I2C_PCACLOCKFREQ);

    if (ret == 0) {
      Serial.print("mp6 Highdriver4 at address 0b");
      Serial.println(i2cAddress, BIN);
    }
    else {
      i2cAddress = 0;
    }
}


/**
 @brief initializes the lowdriver
**/
bool highdriver4::init(uint16_t _frequency) 
{
    Serial.println("Initializing highdriver4");

    Wire.setClock(I2C_PUMPCLOCKFREQ);
    Wire.beginTransmission(i2cAddress);
    Wire.write(I2C_POWERMODE); // Start Register 0x01
    Wire.write(0x01); // Register 0x01 = 0x01 (enable)
    Wire.write(nFrequencyByte); // Register 0x02 = 0x40 (100Hz)
    Wire.write(0x00); // Register 0x03 = 0x00 (sine wave)
    Wire.write(0x00); // Register 0x04 = 0x00 (800KHz)
    Wire.write(0x00); // Register 0x05 = 0x00 (audio off)
    Wire.write(0); // Register 0x06 = Amplitude1
    Wire.write(0); // Register 0x07 = Amplitude2
    Wire.write(0); // Register 0x08 = Amplitude3
    Wire.write(0); // Register 0x09 = Amplitude4
    Wire.write(0x01); // Register 0x0A = 0x01 (update)
    Wire.endTransmission();
    Wire.setClock(I2C_PCACLOCKFREQ);

    for (uint8_t iPump = 0; iPump < PUMPS_PER_DRIVER; ++iPump)
      nPumpVoltageByte[iPump] = 0x1F;

    for (uint8_t iPump = 0; iPump < PUMPS_PER_DRIVER; ++iPump) {
      if (!setvoltage(iPump, 0))  return false;
    }
    return setfrequency(_frequency);
}

/**
 @brief Sets voltage of micropump
 @pre    The lowdriver must be initialized
**/
bool highdriver4::setvoltage(uint8_t _pump, uint8_t _voltage) 
{
    /*
    Serial.print("setting driver 0x");
    Serial.print(i2cAddress, HEX);
    Serial.print(".pump  ");
    Serial.print(_pump);
    Serial.print(" to voltage: ");
    Serial.println(_voltage);
    */

    float temp = _voltage; temp *= 31.0f; temp /= 250.0f; //250Vpp = 0x1F
    if (_pump < PUMPS_PER_DRIVER) {
        if (_voltage > 0 && _voltage <= 250) {
            bPumpState[_pump] = true;
            nPumpVoltageByte[_pump] = constrain(temp, 0, 31);
        }
        else if (_voltage == 0) bPumpState[_pump] = false;
        else {
            Serial.println("ERROR:  Voltage out of range");
            return false;
        }
    }
    else {
        Serial.println("ERROR:  Pump number out of range");
        return false;
    }

    //Serial.print((bPumpState[0] ? nPumpVoltageByte[0] : 0));
    //Serial.print(' ');
    //Serial.print((bPumpState[1] ? nPumpVoltageByte[1] : 0));
    //Serial.print(' ');
    //Serial.print((bPumpState[2] ? nPumpVoltageByte[2] : 0));
    //Serial.print(' ');
    //Serial.println((bPumpState[3] ? nPumpVoltageByte[3] : 0));

    Wire.setClock(I2C_PUMPCLOCKFREQ);
    Wire.beginTransmission(i2cAddress);
    Wire.write(I2C_PVOLTAGE);
    for (uint8_t iPump = 0; iPump < PUMPS_PER_DRIVER; ++iPump)
      Wire.write((bPumpState[iPump] ? nPumpVoltageByte[iPump] : 0));
    Wire.write(0x01); // Accept register values
    uint8_t   retP = Wire.endTransmission();
    Wire.setClock(I2C_PCACLOCKFREQ);

    if (retP != 0) {
        Serial.println("ERROR:  Failed to set pump voltage.");
        return false;
    }
    return true;
}

/**
 @brief Sets frequency of micropump
 @pre    The lowdriver must be initialized
**/
bool highdriver4::setfrequency(uint16_t _frequency) {
    /*
    Serial.print("setting driver 0x");
    Serial.print(i2cAddress, HEX);
    Serial.print(" to frequency: ");
    Serial.println(_frequency);
    */
    
    if (_frequency >= 800) {
        nFrequencyByte = 0xFF;
    }
    else if (_frequency >= 400) { // range 400-800
        _frequency -= 400;
        _frequency *= 64;
        _frequency /= 400;
        nFrequencyByte = _frequency | 0xC0;
    }
    else if (_frequency >= 200) { // range 200-400
        _frequency -= 200;
        _frequency *= 64;
        _frequency /= 200;
        nFrequencyByte = _frequency | 0x80;
    }
    else if (_frequency >= 100) { // range 100-200
        _frequency -= 100;
        _frequency *= 64;
        _frequency /= 100;
        nFrequencyByte = _frequency | 0x40;
    }
    else if (_frequency >= 50) { // range 50-100
        _frequency -= 50;
        _frequency *= 64;
        _frequency /= 50;
        nFrequencyByte = _frequency | 0x00;
    }
    else { // outside of valid area
        nFrequencyByte = 0x00;
        Serial.println("ERROR:  Pump frequency out of range");
        return false;
    }

    Wire.setClock(I2C_PUMPCLOCKFREQ);
    Wire.beginTransmission(i2cAddress);
    Wire.write(I2C_FREQUENCY);
    Wire.write(nFrequencyByte);
    Wire.endTransmission();
    uint8_t   retP = Wire.endTransmission();
    Wire.setClock(I2C_PCACLOCKFREQ);

    if (retP != 0) {
        Serial.println("ERROR:  Failed to set pump frequency.");
        return false;
    }
    return true;
}


bool highdriver4::getPumpState(uint8_t pump) const
{
    if (pump < PUMPS_PER_DRIVER) {
        return bPumpState[pump];
    }
    else {
        Serial.println("ERROR:  Pump number out of range");
        return false;
    }
}

// 
// 
// 

#include <Arduino.h>
#include <Wire.h>
#include "mp6_lowdriver.h"
// Pump control variables



uint8_t lowdriver::i2cSelect(uint8_t controlAddress)
{
    Wire.beginTransmission(I2C_PCA_ADDRESS);
    Wire.write((1 << 3) + controlAddress);
    return Wire.endTransmission(true);
}


lowdriver::lowdriver(uint8_t port)
    : mCtrlAddress(port)
{
    i2cSelect(mCtrlAddress);
    Wire.setClock(I2C_PUMPCLOCKFREQ);
    // Select the multiplexer port to which the flow sensor should be connected
    
    Wire.beginTransmission(I2C_LOWDRIVER_ADRESS);
    int ret = Wire.endTransmission();
    if (ret == 0) {
        Serial.print("mp6 Lowdriver");
        //double init 
        init();
        init();
    }
    else {
        bPumpState = false;
    }
    Wire.setClock(I2C_PCACLOCKFREQ);

}

void lowdriver::selectPumpRegisters(bool isControl) {
    Wire.beginTransmission(I2C_LOWDRIVER_ADRESS);
    Wire.write(0xFF);
    if (isControl) { Wire.write(0x00); }
    else { Wire.write(0x01); }
    Wire.endTransmission();
}

/**
 @brief initializes the lowdriver
**/
int8_t lowdriver::init() {
    //Serial.print("initializing pump lowdriver");
        selectPumpRegisters(true); // select Control register
        Wire.beginTransmission(I2C_LOWDRIVER_ADRESS);
        Wire.write(0x01);//Select (Control) Register 0x01
        Wire.write(0x02);//Set Gain 0-3 (0x00-0x03 25v-100v)
        Wire.write(0x00);//Take device out of standby mode
        Wire.write(0x01);//Set sequencer to play WaveForm ID #1
        Wire.write(0x00);//End of sequence
        Wire.endTransmission();
        selectPumpRegisters(false); //Select memory register
        Wire.beginTransmission(I2C_LOWDRIVER_ADRESS);
        Wire.write(0x00); //Select Register 0x00
        Wire.write(0x05); //Header size ?1
        Wire.write(0x80); //Start address upper byte (page), also indicates Mode 3
        Wire.write(0x06); //Start address lower byte (in page address)
        Wire.write(0x00); //Stop address upper byte
        Wire.write(0x09); //Stop address Lower byte
        Wire.write(0x00); //Repeat count, play WaveForm once                      // 0 = infinite loop
        Wire.write(0x00); //Initial Amplitude 0V
        Wire.write(0x0C); //Initial Frequency (100Hz)
        Wire.write(100);  //cycles
        Wire.write(0x00); //envelope
        Wire.endTransmission();
        delay(10);
        selectPumpRegisters(true); // select Control register
        Wire.beginTransmission(I2C_LOWDRIVER_ADRESS);
        Wire.write(0x02); //Set page register to control space
        Wire.write(0x01); //Set GO bit (execute WaveForm sequence)ss
        Wire.endTransmission();
        bPumpState = true;
        nPumpVoltageByte = 255;
    
}

/**
 @brief Sets voltage of micropump
 @pre    The lowdriver must be initialized
**/
int8_t lowdriver::setvoltage(uint8_t _voltage) {
    Wire.setClock(I2C_PUMPCLOCKFREQ);
    if (i2cSelect(mCtrlAddress) != 0)
    {
        Serial.println("Failed to communicate with lowdriver");
        Wire.setClock(I2C_PCACLOCKFREQ);
        return -1;
    }
    Serial.print("setting pump ");
    Serial.print(pumpNum);
    Serial.print(" to voltage :");
    Serial.println(_voltage);
    float temp = _voltage; temp *= 255; temp /= 150;   //150Vpp = 0xFF
    nPumpVoltageByte = constrain(temp, 0, 255);
    //Serial.println(nPumpVoltageByte);
    Wire.beginTransmission(I2C_LOWDRIVER_ADRESS);
    Wire.write(0x02); //Stop Waveform playback
    Wire.write(0x00);
    uint8_t   retP = Wire.endTransmission();
    if (retP != 0) {
        Serial.println("Failed to Set voltage 1.");
        //stall();
    }
    selectPumpRegisters(false);
    Wire.beginTransmission(I2C_LOWDRIVER_ADRESS);
    Wire.write(0x06); //Set page register to control space
    Wire.write((bPumpState ? nPumpVoltageByte : 0));    //0-255
    retP = Wire.endTransmission();
    if (retP != 0) {
        Serial.println("Failed to Set voltage 2.");
        //stall();
    }
    
    delay(10);
    selectPumpRegisters(true);
    Wire.beginTransmission(I2C_LOWDRIVER_ADRESS);
    Wire.write(0x02); //Start Waveform playback
    Wire.write(0x01);
    retP = Wire.endTransmission();
    if (retP != 0) {
        Serial.println("Failed to Set voltage 3.");
        //stall();
    }
    Wire.setClock(I2C_PCACLOCKFREQ);
    return 0;
}
/**
 @brief Sets frequency of micropump
 @pre    The lowdriver must be initialized
**/
int8_t lowdriver::setfrequency(uint16_t _frequency) {
    Wire.setClock(I2C_PUMPCLOCKFREQ);
    if (i2cSelect(mCtrlAddress) != 0)
    {
        Serial.println("Failed to communicate with lowdriver");
        Wire.setClock(I2C_PCACLOCKFREQ);
        return -1;
    }

    Serial.print("setting pump ");
    Serial.print(pumpNum);
    Serial.print(" to frequency :");
    Serial.println(_frequency);
    float temp = _frequency; temp /= 7.8125;
    nFrequencyByte = constrain(temp, 1, 255);
    if (nFrequencyByte == 0) nFrequencyByte = 1;
    selectPumpRegisters(true);
    Wire.beginTransmission(I2C_LOWDRIVER_ADRESS);
    Wire.write(0x02); //Stop Waveform playback
    Wire.write(0x00);
    Wire.endTransmission();
    selectPumpRegisters(false);
    Wire.beginTransmission(I2C_LOWDRIVER_ADRESS);
    Wire.write(0x07); //Set page register to control space
    Wire.write(nFrequencyByte);    //0-255
    Wire.endTransmission();
    delay(10);
    selectPumpRegisters(true);
    Wire.beginTransmission(I2C_LOWDRIVER_ADRESS);
    Wire.write(0x02); //Start Waveform playback
    Wire.write(0x01);
    Wire.endTransmission();
    Wire.setClock(I2C_PCACLOCKFREQ);
}



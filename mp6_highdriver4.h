#pragma once
// mp6_highdriver4.h
/* @file   mp_highdriver4.h
  @brief  Header file to incorporate mp6 micropump control via mp6 highdriver4 into the valveSwitchboard.ino
  Largely adapted from code provided in mp6 electronics datasheet.
  Assumes to be used with pca9847pwj multiplexor operating at a higher clock frequency when not communicating with the highdriver4.

  @author Seong ha Park (parks2@janelia.hhmi.org)
  @date   September 2022
*/

#ifndef _MP6_HIGHDRIVER4_h
#define _MP6_HIGHDRIVER4_h


static const uint8_t        I2C_HIGHDRIVER4_ID = 0b1111000;

static const uint8_t        I2C_POWERMODE = 0x01;
static const uint8_t        I2C_FREQUENCY = 0x02;
static const uint8_t        I2C_SHAPE = 0x03;
static const uint8_t        I2C_BOOST = 0x04;
static const uint8_t        I2C_PVOLTAGE = 0x06;
static const uint8_t        I2C_P1VOLTAGE = 0x06;
static const uint8_t        I2C_P2VOLTAGE = 0x07;
static const uint8_t        I2C_P3VOLTAGE = 0x08;
static const uint8_t        I2C_P4VOLTAGE = 0x09;
static const uint8_t        I2C_UPDATEVOLTAGE = 0x0A;
static const uint8_t        I2C_AUDIO = 0x05;

static const uint32_t       I2C_PCACLOCKFREQ = 1000000;
static const uint32_t       I2C_PUMPCLOCKFREQ = 400000;

static const uint8_t        PUMPS_PER_DRIVER = 4;
static const uint16_t       PUMP_MIN_FREQUENCY = 50;


class highdriver4
{
protected:

    // pump state of each pump. true for on false for off
    boolean bPumpState[PUMPS_PER_DRIVER];
    uint8_t nPumpVoltageByte[PUMPS_PER_DRIVER];
    uint8_t nFrequencyByte;
    uint8_t mCtrlAddress;
  
    /**
      @brief programmable I2C address. Could be 0b1111000,0b1111001,0b1111010,0b1111011 
    **/
    uint8_t       i2cAddress;   // highdriver I2C address (7-bit)
    
public:
    /**
      @brief Constructs a highdriver4 object by attempting to locate a valid driver connected at
      the given I2C address.
      @param address - The I2C address of this highdriver4.
    **/
    highdriver4(uint8_t address);

    /**
     @brief initializes the highdriver4
    **/
    bool init(uint16_t _frequency = PUMP_MIN_FREQUENCY);

    operator bool() const { return i2cAddress > 0; }

    /**
     @brief Sets frequency of micropump.
     @pre    The highdriver4 must be initialized
     @return True on success, false if something went wrong
    **/
    bool setfrequency(uint16_t _frequency);

    /**
     @brief Sets voltage of micropump.
     @pre    The highdriver4 must be initialized
     @return True on success, false if something went wrong
    **/
    bool setvoltage(uint8_t _pump, uint8_t _voltage);

    uint8_t getAddress() const { return i2cAddress;   }
    uint8_t getPort()    const { return mCtrlAddress; }

    //! Returns the state of the given micropump.
    bool getPumpState(uint8_t pump) const;
};


#endif


// mp6_lowdriver.h
/* @file   mp_lowdriver.h
  @brief  Header file to incorporate mp6 micropump control via mp6 lowdriver into the valveSwitchboard.ino 
  Largely adapted from code provided in mp6 electronics datasheet.
  Assumes to be used with pca9847pwj multiplexor operating at a higher clock frequency when not communicating with the lowdriver.

  @author Seong ha Park (parks2@janelia.hhmi.org)
  @date   September 2022
*/

#ifndef _MP6_LOWDRIVER_h
#define _MP6_LOWDRIVER_h

static const uint8_t       I2C_LOWDRIVER_ADRESS = 0x59;   // lowdriver I2C address (7-bit)
static const uint8_t       I2C_PCA_ADDRESS = 0b1110101;  // PCA9847 I2C multiplexer address (7-bit)

static const uint32_t       I2C_PCACLOCKFREQ = 1000000;
static const uint32_t       I2C_PUMPCLOCKFREQ = 400000;



class lowdriver
{
protected:


public:

    /**
    @brief Select a multiplexed I2C device at the given port.
    @param controlAddress - Control register address for the multiplexed I2C device to be
    communicated with; see the PCA9847 manual.
  **/
    static uint8_t i2cSelect(uint8_t controlAddress);


    /**
      @brief Constructs a lowdriver object by attempting to locate a valid sensor connected to the
      given PCA9847 multiplexer port.
      @param port      - Port number from 0 to 7 that the sensor is connected to.
    **/
    lowdriver(uint8_t port);

    /**
     @brief initializes the lowdriver
    **/
    int8_t init();

    operator bool() const { return bPumpState; }
    /**
     @brief Sets voltage of micropump
     @pre    The lowdriver must be initialized
    **/
    int8_t setvoltage(uint8_t _voltage);
    /**
     @brief Sets frequency of micropump
     @pre    The lowdriver must be initialized
    **/
    int8_t setfrequency(uint16_t _frequency);

    uint8_t getPort() const { return mCtrlAddress; }

    uint8_t pumpNum;

private:

    uint8_t nPumpVoltageByte;
    uint8_t nFrequencyByte;
    boolean bPumpState;
    uint8_t mCtrlAddress;
    void selectPumpRegisters(bool isControl);
};



/**
 @brief selects the register for pump control, if isControl True then selects the control register, else selects memory register
**/


#endif


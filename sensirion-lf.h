/*
 * Copyright (c) 2019, Sensirion AG
 * All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions are met:
 *
 * * Redistributions of source code must retain the above copyright notice, this
 *   list of conditions and the following disclaimer.
 *
 * * Redistributions in binary form must reproduce the above copyright notice,
 *   this list of conditions and the following disclaimer in the documentation
 *   and/or other materials provided with the distribution.
 *
 * * Neither the name of Sensirion AG nor the names of its
 *   contributors may be used to endorse or promote products derived from
 *   this software without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
 * AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
 * IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
 * DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE
 * FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
 * DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
 * SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
 * CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY,
 * OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
 * OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 */

/*
 * This is an early stage prototype; use at your own risk!
 */

#ifndef SENSIRION_LF_H
#define SENSIRION_LF_H

static const unsigned long  CHIP_MEASUREMENT_INTERVAL = 600;        // microseconds
//static const uint8_t        TCA_I2C_ADDRESS           = 0x70;       // TCA9548A I2C multiplexer address
static const uint8_t        PCA_I2C_ADDRESS           = 0b1110101;  // PCA9847 I2C multiplexer address (7-bit)
static const uint8_t        SLF3X_I2C_ADDRESS         = 0x08;


class SensirionLF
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
    @brief Constructs a SensirionLF object by attempting to locate a valid sensor connected to the
    given PCA9847 multiplexer port.
    @param i2cAddress- I2C address of the sensor to locate.
    @param port      - Port number from 0 to 7 that the sensor is connected to.
  **/
  SensirionLF(uint8_t i2cAddress, uint8_t port);

  operator bool() const { return mFlowScaleFactor > 0; }
  int8_t start_measurement();
  int8_t stop_measurement();

  /**
    @brief  Sends a read request to the sensor and stores the response, which can then be accessed
    via the getFlow(), getTemperature(), isAirInLineDetected(), and isHighFlowDetected() functions.

    @param  firstSample   If true, treats this as the first sample for the purposes of history-
    dependent computations.
    @param  retries       If positive, will retry this many times to obtain a response from the 
    sensor, in case the sensor does not respond to previous read requests.
    
    @retval If successful, a positive integer indicating the number of bytes sent by the sensor.
    If the sensor responded but did not pass the CRC test, a negative integer is returned indicating 
    the number of bytes sent by the sensor. Zero indicates no reply from the sensor in the allowable
    number of retries.
    
    @pre    start_measurement() must have been called before in order to put the sensor into
    continuous measurement mode.
  **/
  int8_t readSample(uint8_t retries = 0, unsigned long retryDelay = 1);
  bool initializeSampling(uint8_t retries = 0, uint8_t resets = 0, unsigned long retryDelay = 10);

  uint8_t getAddress() const { return mI2cAddress; }
  uint8_t getPort() const { return mCtrlAddress; }
  bool isLowSensing() const { return mLowSensing; }

  float getReadInterval() const { return mReadInterval; }
  float getFlowRate() const { return mFlowRate; }
  float getFlowAcceleration() const { return mFlowAccel; }
  float getTemperature() const { return mTemp; }
  float getVolume() const { return mVolume; }

  bool isInMeasurementMode() const { return mInMeasurementMode; }
  bool isAirInLineDetected() const { return mAirInLineDetected; }
  bool isHighFlowDetected()  const { return mHighFlowDetected;  }

  /**
    @brief  Computes the amount of time in microseconds to delay between successive readSample()
    requests, such that reading is as fast as possible (limited only by sensor electronics).
    @param  readInterval Number of microseconds to wait between successive available measurements.
    e.g. for the SLF3X chip, this should be the nominal interval of 500 microseconds (0.5 ms).
    Since I2C communications with the chip takes a significant amount of time, this should always
    be safe in that the read interval is no less than the chip nominal time.
  **/
  unsigned long calculate_measurement_delay(unsigned long readDelay = CHIP_MEASUREMENT_INTERVAL, uint8_t retries = 0);

private:
  uint8_t crc8(const uint8_t* data, uint8_t len);

  /**
    @brief  Sends a read command to the sensor and stores the reply in data.
    @param  addr      I2C address to read from
    @param  data      Output variable for the sensor's reply message
    @param  count     Number of bytes to read
    @param  verbose   If non-null, prints warning/error messages upon a failed read with this label
    @retval If successful, returns a positive integer indicating the number of bytes read. Zero 
    indicates no response from the sensor, or less bytes sent than requested. -1 indicates 
    that the I2C multiplexer failed to respond to a port change command.
  **/
  int8_t  i2c_read(uint8_t addr, uint8_t* data, uint16_t count, const char* verbose = 0);

  /**
    @brief  Sends a write command to the sensor and transmits the specified data.
    @param  addr - I2C address to write to
    @param  data - Input variable for the data to write
    @param  count- Number of bytes to write
    @retval      - If successful, returns zero. A positive integer indicates corresponds to a
    Wire.endTransmission() error code (see
    https://www.arduino.cc/reference/en/language/functions/communication/wire/endtransmission/). -1
    indicates that the I2C multiplexer failed to respond to a port change command, and -2 indicates
    that only a subset of count bytes was written successfully.
  **/
  int8_t  i2c_write(uint8_t addr, const uint8_t* data, uint16_t count);

  /**
    @brief  Sends a RESET software command to the sensor.
    @retval - Returns 0 if successful, otherwise returns the i2c_write() error code.
  **/
  int8_t trigger_soft_reset();

  int8_t validate_crc(uint8_t* data, uint8_t word_count);

  inline float convert_and_scale(uint8_t b1, uint8_t b2, float scale_factor);

  float   mFlowScaleFactor;
  float   mTempScaleFactor;
  uint8_t mI2cAddress;
  uint8_t mCtrlAddress;
  unsigned long mLastRead;
  bool    mLowSensing;

  float   mReadInterval;
  float   mFlowRate;
  float   mFlowAccel;
  float   mTemp;
  float   mPrevFlow;
  float   mVolume;

  bool mInMeasurementMode;
  bool mAirInLineDetected;
  bool mHighFlowDetected;
};

#endif /* SENSIRION_LF_H */

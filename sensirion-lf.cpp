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

// Adapted from https://github.com/Sensirion/arduino-liquid-flow-snippets/blob/master/example_00_measurement_LD20/example_00_measurement_LD20.ino

#include <Arduino.h>
#include <Wire.h>
#include "sensirion-lf.h"


static const uint8_t  CMD_START_MEASUREMENT_LENGTH = 2;
static const uint8_t  CMD_START_MEASUREMENT[CMD_START_MEASUREMENT_LENGTH] = { 0x36, 0x08 };
static const uint8_t  CMD_STOP_MEASUREMENT_LENGTH = 2;
static const uint8_t  CMD_STOP_MEASUREMENT[CMD_STOP_MEASUREMENT_LENGTH] = { 0x3F, 0xF9 };
static const uint8_t  DATA_WORDS  = 3;
static const uint8_t  INFO_WORDS  = 6;

static const uint8_t  SOFT_RESET_I2C_ADDRESS = 0x0;
static const uint8_t  CMD_SOFT_RESET_LENGTH = 1;
static const uint8_t  CMD_SOFT_RESET[CMD_SOFT_RESET_LENGTH] = { 0x06 };

static const uint8_t  CMD_PRODUCT_INFO_LENGTH = 2;
static const uint8_t  CMD_PRODUCT_INFO1[CMD_PRODUCT_INFO_LENGTH] = { 0x36, 0x7C };
static const uint8_t  CMD_PRODUCT_INFO2[CMD_PRODUCT_INFO_LENGTH] = { 0xE1, 0x02 };

static const uint8_t  CHIP_RESET_DELAY = 100;
static const uint16_t CHIP_RESET_RETRY_DELAY = 500;
static const unsigned long CHIP_STOP_DELAY = 500;         // microseconds

static const uint8_t  INITIAL_MEASURE_DELAY = 60;         // LD20: 120ms; SLF3X: 50ms


uint8_t SensirionLF::i2cSelect(uint8_t controlAddress) 
{
  Wire.beginTransmission(PCA_I2C_ADDRESS);
  Wire.write((1 << 3) + controlAddress);
  return Wire.endTransmission(true);  
}


SensirionLF::SensirionLF(uint8_t i2cAddress, uint8_t port)
    : mFlowScaleFactor(0),
      mTempScaleFactor(0),
      mI2cAddress(i2cAddress),
      mCtrlAddress(port),
      mLastRead(0),
      mLowSensing(false),
      mFlowRate(0),
      mFlowAccel(0),
      mTemp(0),
      mPrevFlow(0),
      mVolume(0),
      mInMeasurementMode(false),
      mAirInLineDetected(false),
      mHighFlowDetected(false)
{
  // Select the multiplexer port to which the flow sensor should be connected
  if (i2cSelect(mCtrlAddress) != 0) {
    return;
  }

  // Transmit a reset command, which should reset both the multiplexer and the sensor
  trigger_soft_reset();

  // Transmit two write headers for requesting product identifier and serial number
  if (i2c_write(SLF3X_I2C_ADDRESS, CMD_PRODUCT_INFO1, CMD_PRODUCT_INFO_LENGTH) != 0) {
    return;
  }
  if (i2c_write(SLF3X_I2C_ADDRESS, CMD_PRODUCT_INFO2, CMD_PRODUCT_INFO_LENGTH) != 0) {
    return;
  }

  // Read product info and validate CRC
  static const uint8_t  INFO_LENGTH       = INFO_WORDS * 2 + INFO_WORDS;
  uint8_t               info[INFO_LENGTH] = { 0 };

  if (i2c_read(mI2cAddress, info, INFO_LENGTH) <= 0) {
    return;
  }
  if (validate_crc(info, INFO_WORDS) != 0) {
    return;
  }

  // The raw integer readout from the sensor is _divided_ by a scale factor (first argument) in
  // order to convert it to physical units. We apply additional conversion factors for uL/ms units,
  // differently for all sensor types.

  // Setup scale factors according to the sensor type
  if (info[0] == 7 && info[1] == 3 && info[3] == 2) {
    Serial.print("SLF3S-1300Fv");
    Serial.print(info[4]);
    mFlowScaleFactor    = 500.0 * 60;     // mL/min (in manual) -> uL/ms
    mTempScaleFactor    = 200.0;          // \degC^{-1}
    mLowSensing         = false;
  }
  else if (info[0] == 7 && info[1] == 3 && info[3] == 3) {
    Serial.print("SLF3S-0600Fv");
    Serial.print(info[4]);
    mFlowScaleFactor    = 10.0 * 60000;   // uL/min (in manual) -> uL/ms
    mTempScaleFactor    = 200.0;          // \degC^{-1}
    mLowSensing         = true;
  }
  else {
    Serial.print("SensirionLF:  Unknown sensor type ");
    Serial.print(info[0], OCT);
    Serial.print(info[1], OCT);
    Serial.print(info[3], OCT);
    Serial.print(info[4], OCT);
    Serial.println();
  }
}

int8_t SensirionLF::readSample(uint8_t retries, unsigned long retryDelay)
{
  static const uint8_t  DATA_LENGTH       = DATA_WORDS * 2 + DATA_WORDS;
  uint8_t               data[DATA_LENGTH] = { 0 };

  int8_t                bytesRecv = 0;
  for (uint8_t iTry = 0; iTry <= retries; ++iTry) {
    //bytesRecv           = i2c_read(mI2cAddress, data, DATA_LENGTH, "readSample");
    bytesRecv           = i2c_read(mI2cAddress, data, DATA_LENGTH);
    if (bytesRecv > 0)  break;
    if (retryDelay)     delayMicroseconds(retryDelay);
  }
  if (bytesRecv <= 0)   return 0;
  if (validate_crc(data, DATA_WORDS) != 0) {
    return -bytesRecv;
  }

  // Duration since last read, converted to ms
  unsigned long         readTime  = micros();
  mReadInterval         = (readTime - mLastRead) / 1000.;
  mLastRead             = readTime;

  // Flow rate and status
  mPrevFlow = mFlowRate;
  mFlowRate = convert_and_scale(data[0], data[1], mFlowScaleFactor);
  mTemp = convert_and_scale(data[3], data[4], mTempScaleFactor);
  mAirInLineDetected = data[7]       & 1U;
  mHighFlowDetected = (data[7] >> 1) & 1U;

  // Flow rate acceleration (first-order divided difference)
  mFlowAccel = (mFlowRate - mPrevFlow) / mReadInterval;
  
  // Accumulate volume -- N.B. data with high flow can correspond to 
  // spurious readings just before/after an air bubble passage, or 
  // at the very least incorrect/saturated readouts
  // N.B. This assumes that the flow scale factor is such that the
  // flow rate is in uL/ms
  mVolume += mFlowRate * mReadInterval;

  return bytesRecv;
}

bool SensirionLF::initializeSampling(uint8_t retries, uint8_t resets, unsigned long retryDelay)
{
  static const uint8_t        DATA_LENGTH       = DATA_WORDS * 2 + DATA_WORDS;
  uint8_t                     data[DATA_LENGTH] = { 0 };

  int8_t                      bytesRecv = 0;
  for (uint8_t iReset = 0; iReset <= resets; ++iReset) {
    for (uint8_t iTry = 0; iTry <= retries; ++iTry) {
      bytesRecv               = i2c_read(mI2cAddress, data, DATA_LENGTH, "initializeSampling");
      if (bytesRecv > 0)      break;
      if (retryDelay)         delayMicroseconds(retryDelay);
    }
    if (bytesRecv > 0)        break;

    Serial.print("WARNING:  Resetting sensor 0x");
    Serial.print(getPort(), HEX);
    Serial.println(" as it is not responding to sample requests.");

    if (trigger_soft_reset()) {
      Serial.print("ERROR:  Failed to reset sensor 0x");
      Serial.println(getPort(), HEX);
      break;
    }

    if (start_measurement())  {
      Serial.print("ERROR:  Failed to start measurement mode on sensor 0x");
      Serial.println(getPort(), HEX);
      break;
    }
  }

  if (bytesRecv <= 0)         return 0;
  if (validate_crc(data, DATA_WORDS) != 0) {
    return -bytesRecv;
  }

  // Duration since last read, converted to ms
  mReadInterval               = 0.;
  mLastRead                   = micros();

  // Flow rate and status
  mPrevFlow                   = 0.;
  mFlowRate                   = convert_and_scale(data[0], data[1], mFlowScaleFactor);
  mTemp                       = convert_and_scale(data[3], data[4], mTempScaleFactor);
  mAirInLineDetected          = data[7]       & 1U;
  mHighFlowDetected           = (data[7] >> 1) & 1U;

  // Flow rate acceleration (first-order divided difference)
  mFlowAccel                  = 0.;
  mVolume                     = 0;

  return bytesRecv;
}

int8_t SensirionLF::validate_crc(uint8_t* data, uint8_t word_count)
{
  // the data coming from the sensor is in the following format:
  // [MSB0][LSB0][CRC0][MSB1][LSB1][CRC1]...[MSBx][LSBx][CRCx]
  // in this function, we verify 'word_count' MSB+LSB pairs

  static const uint8_t DATA_SIZE = 2; //
  static const uint8_t STEP_SIZE = DATA_SIZE + 1; // 2 data bytes + crc

  for (int i = 0; i < word_count; ++i) {
    uint8_t pos = i * STEP_SIZE;
    if (crc8(data + pos, DATA_SIZE) != data[pos + DATA_SIZE]) {
      return 1;
    }
  }
  return 0;
}

int8_t SensirionLF::start_measurement()
{
  if (i2c_write(mI2cAddress, CMD_START_MEASUREMENT, CMD_START_MEASUREMENT_LENGTH) != 0) {
    return 1;
  }

  mInMeasurementMode  = true;
  delay(INITIAL_MEASURE_DELAY); // Theoretically, the first measurement is available after 12ms

  return 0;
}

int8_t SensirionLF::stop_measurement()
{
  if (i2c_write(mI2cAddress, CMD_STOP_MEASUREMENT, CMD_STOP_MEASUREMENT_LENGTH) != 0) {
    return 1;
  }

  mInMeasurementMode  = false;
  mLastRead = 0;

  delayMicroseconds(CHIP_STOP_DELAY);   // wait for sensor to power down and enter idle mode
  return 0;
}

int8_t SensirionLF::trigger_soft_reset()
{
  int8_t    exitCode  = i2c_write(SOFT_RESET_I2C_ADDRESS, CMD_SOFT_RESET, CMD_SOFT_RESET_LENGTH);
  if (exitCode != 0)
    return exitCode;

  mInMeasurementMode  = false;
  delay(CHIP_RESET_DELAY); // wait long enough for chip reset to complete

  return 0;
}

inline float SensirionLF::convert_and_scale(uint8_t b1, uint8_t b2, float scale_factor)
{
  // the data read from I2C for flow and temperature is a signed 16 bit
  // value, split into two bytes b1 and b2 (MSB and LSB). To obtain
  // actual flow and temperature data, we first merge the two bytes, then
  // convert to a signed int16_t, and finally scale by scale_factor that's
  // provided in the datasheet

  return (float)((int16_t)((b1 << 8) | b2)) / scale_factor;
}

uint8_t SensirionLF::crc8(const uint8_t* data, uint8_t len)
{
  // adapted from SHT21 sample code from http://www.sensirion.com/en/products/humidity-temperature/download-center/
  uint8_t crc = 0xff;
  uint8_t byteCtr;
  for (byteCtr = 0; byteCtr < len; ++byteCtr) {
    crc ^= (data[byteCtr]);
    for (uint8_t bit = 8; bit > 0; --bit) {
      if (crc & 0x80) {
        crc = (crc << 1) ^ 0x31;
      } else {
        crc = (crc << 1);
      }
    }
  }
  return crc;
}

int8_t SensirionLF::i2c_read(uint8_t addr, uint8_t* data, uint16_t count, const char* verbose)
{
  if (i2cSelect(mCtrlAddress) != 0)
    return -1;

  unsigned long   startTime = micros();
  int             bytesRecv = Wire.requestFrom(addr, count);
  unsigned long   reqTime   = micros() - startTime;

  //Serial.println(reqTime);

  if (bytesRecv > count) {
    if (verbose) {
      Serial.print("WARNING:  ");
      Serial.print(verbose);
      Serial.print(" -> SensirionLF.i2c_read(port 0x");
      Serial.print(getPort(), HEX);
      Serial.print(") expected ");
      Serial.print(count);
      Serial.print(" bytes, received ");
      Serial.print(bytesRecv);
      Serial.print(" bytes instead in ");
      Serial.print(reqTime / 1000.);
      Serial.println("ms");
    }
  } 
  else if (bytesRecv < count) {
    if (verbose) {
      Serial.print("ERROR:  ");
      Serial.print(verbose);
      Serial.print(" -> SensirionLF.i2c_read(port 0x");
      Serial.print(getPort(), HEX);
      Serial.print(") expected ");
      Serial.print(count);
      Serial.print(" bytes, received ");
      Serial.print(bytesRecv);
      Serial.print(" bytes instead in ");
      Serial.print(reqTime / 1000.);
      Serial.println("ms");
    }
    return 0;
  }

  for (int i = 0; i < count; ++i) {
      data[i] = Wire.read();
  }

  //return iTry;
  return bytesRecv;
}

int8_t SensirionLF::i2c_write(uint8_t addr, const uint8_t* data, uint16_t count)
{
  if (i2cSelect(mCtrlAddress) != 0)
    return -1;

  Wire.beginTransmission(addr);
  for (int i = 0; i < count; ++i) {
    if (Wire.write(data[i]) != 1) {
      return -2;
    }
  }

  return Wire.endTransmission();
}


unsigned long SensirionLF::calculate_measurement_delay(unsigned long readDelay, uint8_t retries)
{
  static const size_t     EVAL_STEPS  = 500;    // Number of steps used to evaluate measurement delay

  // Perform a first read to set a reference time
  delayMicroseconds(readDelay);
  readSample(retries);
  unsigned long           lastRead    = micros();

  // Perform successive measurements with nominal chip-based delay
  unsigned long           minDuration = -1;     // HACK to use conversion to unisgned for creating a very large number
  unsigned long           maxDuration = 0;
  for (size_t iStep = 1; iStep < EVAL_STEPS; ++iStep)
  {
    delayMicroseconds(readDelay);
    if (readSample(retries) < 1)  continue;

    unsigned long         now         = micros();
    unsigned long         duration    = now - lastRead;
    if (duration < minDuration)
      minDuration         = duration;
    if (duration > maxDuration)
      maxDuration         = duration;
    lastRead              = now;
  }

  // Use the difference between minimum and maximum durations as a safety buffer
  unsigned long           leeway      = maxDuration - minDuration;
  if (leeway > 100) {
    Serial.print("WARNING:  Large variation in sensor readout durations encountered, between ");
    Serial.print(minDuration);
    Serial.print(" us and ");
    Serial.print(maxDuration);
    Serial.println(" us.");
  }

  /*
    The total measurement time is `readDelay + overhead`, where `readDelay` is a user-provided
    delay between reads and `overhead` is the time taken to perform I2C communications per read. We
    want to return a modified read delay `minDelay` such that `minDelay + overhead > chipInterval`,
    `chipInterval` being the chip-specific measurement interval below which a second readSample()
    request will fail (because the chip is not ready). Since the desired condition is  
      `minDelay > chipInterval - overhead`  
    we want to set minDelay to the largest possible value on the right-hand-side of the equation,
    `chipInterval - overhead`. We thus want the smallest value of `overhead`, which is given by the
    minimum duration of all the readSample() calls above.
  */
  return CHIP_MEASUREMENT_INTERVAL - (minDuration - readDelay) + leeway;
}


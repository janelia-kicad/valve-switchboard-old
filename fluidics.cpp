#include <cmath>
#include <Arduino.h>
#include <Arduino_MachineControl.h>

#include "fluidics.h"


using namespace machinecontrol;


void printStatus(FlowStatus status)
{
#define PRINT_VALUE(p) case(FlowStatus::p): Serial.print(#p); break;

  switch (status)
  {
  PRINT_VALUE(Undetermined);
  PRINT_VALUE(Unresponsive);
  PRINT_VALUE(NoFlow);
  PRINT_VALUE(AbnormallyLow);
  PRINT_VALUE(AirInLine);
  PRINT_VALUE(HighVariance);
  PRINT_VALUE(HighFlow);
  PRINT_VALUE(SteadyFlow);
  //PRINT_VALUE(InsufficientFlow);
  PRINT_VALUE(DegradedReadout);
  default:
    Serial.print("\nERROR:  Unsupported FlowStatus = ");
    Serial.println(status);
  }

#undef PRINT_VALUE
}

//double average(const std::vector<float>& values)
//{
//  if (values.empty())
//    return 0.;
//
//  double  sumValues = 0;
//  for (size_t iValue = 0; iValue < values.size(); ++iValue) {
//    sumValues      += values[iValue];
//  }
//  return sumValues / values.size();
//}

template<typename T>
double average(const std::vector<T>& values, double (T::*fcn)() const)
{
  if (values.empty())
    return 0.0;

  double sum = 0.0;
  for (const auto& value : values) {
    sum += static_cast<double>((value.*fcn)());
  }

  return sum / values.size();
}


//=================================================================================================
// SensorSet
//=================================================================================================


void SensorSet::print(bool verbose) const 
{
  for (size_t iSensor = 0; iSensor < sensors.size(); ++iSensor) {
    if (iSensor)  Serial.print(", ");
    Serial.print("0x");
    Serial.print(sensors[iSensor]->getPort(), HEX);
  }
}

bool SensorSet::add(SensirionLF* sensor) {
  sensors.push_back(sensor); 
  sensorStatus.push_back(FlowStatus::Undetermined);
  if (sensor->isLowSensing()) {
    hasLowRange  = true;
  } else {
    hasHighRange = true;
  }
}

bool SensorSet::initializeSampling(uint8_t retries, uint8_t resets, unsigned long retryDelay)
{
  bool  allGood = true;

  for (size_t iSensor = 0; iSensor < sensors.size(); ++iSensor) {
    if (!sensors[iSensor]->initializeSampling(retries, resets, retryDelay)) {
      Serial.print("ERROR:  Failed to read initial sample from flow sensor 0x");
      Serial.println(sensors[iSensor]->getPort(), HEX);
      allGood = false;
    }
  }

  return allGood;
}

bool SensorSet::startFlowMeasurement(bool checkRead)
{
  bool  allGood = true;
  for (size_t iSensor = 0; iSensor < sensors.size(); ++iSensor) {
    if (!sensors[iSensor]->isInMeasurementMode() && sensors[iSensor]->start_measurement()) {
      Serial.print("ERROR:  Failed to set flow sensor 0x");
      Serial.print(sensors[iSensor]->getPort(), HEX);
      Serial.println(" to continuous measurement mode.");
      allGood = false;
    }
  }

  if (allGood && checkRead) {
    allGood     = initializeSampling(READ_RETRIES, RESET_RETRIES);
  }

  return allGood;
}

bool SensorSet::stopFlowMeasurement()
{
  bool  allGood = true;
  for (size_t iSensor = 0; iSensor < sensors.size(); ++iSensor) {
    if (sensors[iSensor]->stop_measurement()) {
      Serial.print("ERROR:  Failed to stop flow sensor ");
      Serial.print(sensors[iSensor]->getPort(), HEX);
      Serial.println(" continuous measurement mode.");
      allGood = false;
    }
  }
  return allGood;
}

void SensorSet::printMeasurementIssues()
{
  // Report measurement gaps
  for (size_t iSensor = 0; iSensor < sensors.size(); ++iSensor) {
    //if (!numSkips[iSensor]) continue;
    if (numSkips[iSensor] <= WARN_SKIPS_FRAC * numSteps)  continue;

    Serial.print("WARNING:  sensor 0x");
    Serial.print(sensors[iSensor]->getPort(), HEX);
    Serial.print(" did not provide a measurement in ");
    Serial.print(numSkips[iSensor]);
    Serial.print(" of ");
    Serial.print(numSteps);
    Serial.print(" steps. Min (max) interval between measurements is ");
    Serial.print(minInterval[iSensor]);
    Serial.print("ms (");
    Serial.print(maxInterval[iSensor]);
    Serial.println("ms)");
  }
}

void SensorSet::resetFlowState()
{
  sensorStatus.assign(sensors.size(), FlowStatus::Undetermined);
  flowAverage.assign(sensors.size(), 0);
  flowStdDev.assign(sensors.size(), 0);
  setStatus = FlowStatus::Undetermined;
}

FlowStatus SensorSet::calculateFlowState(FlowStatus statusOverride)
{
  resetFlowState();

  float       maxVolumeLow  = 0;
  float       maxVolumeHigh = 0;
  FlowStatus  lowStatus     = FlowStatus::Undetermined;
  FlowStatus  highStatus    = FlowStatus::Undetermined;

  // Decide flow status for each sensor
  for (size_t iSensor = 0; iSensor < sensors.size(); ++iSensor)
  {
    flowAverage[iSensor]    = flowRate[iSensor].average();
    flowStdDev[iSensor]     = flowRate[iSensor].stdDev();

    if (numSkips[iSensor] > MAX_SKIPS_FRAC * numSteps) {
      sensorStatus[iSensor] = FlowStatus::Unresponsive;
    }
    else if (flowAverage[iSensor] < FLOW_THRESHOLD) {
      sensorStatus[iSensor] = FlowStatus::NoFlow;
    }
    else if (airInLine[iSensor].average() > AVG_NEGLIGIBLE) {
      sensorStatus[iSensor] = FlowStatus::AirInLine;
    }
    else if (highFlow[iSensor].average() > AVG_NEGLIGIBLE) {
      sensorStatus[iSensor] = FlowStatus::HighFlow;
    }
    else if (flowStdDev[iSensor] > VAR_NEGLIGIBLE * flowAverage[iSensor]) {
      sensorStatus[iSensor] = FlowStatus::HighVariance;
    }
    else {
      sensorStatus[iSensor] = FlowStatus::SteadyFlow;
    }

    // Maximum reported volume (sensor problems tend to result in low volumes)
    float&    volume        = (sensors[iSensor]->isLowSensing() ? maxVolumeLow : maxVolumeHigh);
    volume    = max(volume, sensors[iSensor]->getVolume());
    
    // Best state of sensors of the same type
    FlowStatus&    status   = (sensors[iSensor]->isLowSensing() ? lowStatus: highStatus);
    status    = max(status, sensorStatus[iSensor]);
  }

  // Flag sensors as having abnormally low flow by comparing to other sensors
  for (size_t iSensor = 0; iSensor < sensors.size(); ++iSensor)
  {
    const float&  refVolume = (sensors[iSensor]->isLowSensing() ? maxVolumeLow : maxVolumeHigh);
    if (sensors[iSensor]->getVolume() < GOOD_ENOUGH_FRAC * refVolume) {
      sensorStatus[iSensor] = FlowStatus::AbnormallyLow;
    }
  }

  //Serial.print(hasHighRange ? "hasHighRange" : "");
  //Serial.print(hasLowRange ? "hasLowRange" : "");
  //Serial.print(" statusOverride = ");
  //Serial.print(statusOverride);
  //Serial.print(" lowStatus = ");
  //Serial.print(lowStatus);
  //Serial.print(" highStatus = ");
  //Serial.println(highStatus);

  // Decide overall status of the set according to individual sensor conditions
  if (statusOverride != FlowStatus::Undetermined) {
    // Optional user override
    setStatus = statusOverride;
  }
  else if (hasLowRange) {
    // If there are low-range sensors connected, assume that this is for measurements under
    // high flow conditions. In this case all's well if at least one high-range sensor 
    // reports steady or high flow and at least one low-range sensor reports high flow
    setStatus = hasHighRange && highStatus < FlowStatus::HighFlow   // high-range problem
              ? min(highStatus, lowStatus)
              : lowStatus == FlowStatus::HighFlow 
              ? FlowStatus::SteadyFlow 
              : lowStatus == FlowStatus::SteadyFlow
              ? FlowStatus::DegradedReadout
              : lowStatus
              ;
  }
  else {
    setStatus = highStatus;
  }

  ////print(lowStatus);
  //Serial.print(lowStatus);
  //Serial.print(" & ");
  ////print(highStatus);
  //Serial.print(highStatus);
  //Serial.print(" -> ");
  ////print(setStatus);
  //Serial.print(setStatus);
  //Serial.println("");

  return setStatus;
}

void SensorSet::resetFlowStatistics()
{
  numSteps  = 0;
  numSkips.assign(sensors.size(), 0);
  startNoFlow.assign(sensors.size(), 0);
  minInterval.assign(sensors.size(), 3e38);
  maxInterval.assign(sensors.size(), 0.);

  for (size_t iSensor = 0; iSensor < sensors.size(); ++iSensor) 
  {
    if (iSensor < flowRate.size())  { flowRate[iSensor].clear(); }
    else                            { flowRate.push_back(ExpWeightedMovingStats(FLOW_AVG_ALPHA)); }
    if (iSensor < highFlow.size())  { highFlow[iSensor].clear(); }
    else                            { highFlow.push_back(ExpWeightedMovingStats(FLOW_AVG_ALPHA)); }
    if (iSensor < airInLine.size()) { airInLine[iSensor].clear(); }
    else                            { airInLine.push_back(ExpWeightedMovingStats(FLOW_AVG_ALPHA)); }
  }
}

float SensorSet::accumulateFlowStatistics(bool& allBad, float targetVolume, unsigned long maxNoFlowDur, const char* label)
{
  ++numSteps;
  //Serial.print(numSteps);
  //Serial.print(" -- ");

  float                       maxVolume   = 0.;
  size_t                      numNoFlow   = 0;
  std::vector<float>          selVolume;
  for (size_t iSensor = 0; iSensor < sensors.size(); ++iSensor)
  {
    SensirionLF*  sensor      = sensors[iSensor];
    bool          readFailed  = sensor->readSample(READ_RETRIES) < 1;

    // Check for successful sample acquisition
    if (readFailed) {
      ++(numSkips[iSensor]);
      if (numSkips[iSensor] > MAX_SKIPS_FRAC * numSteps) {
        ++numNoFlow;
      }
      continue;
    }

    // Include low-range sensors in volume calculation only if not saturated
    if (!hasHighRange || !sensor->isLowSensing() || !sensor->isHighFlowDetected()) {
      // Average accumulated volume across selected sensors in this set
      selVolume.push_back(sensor->getVolume());
      maxVolume               = max(maxVolume, sensor->getVolume());
    }

    // Compute moving average readings
    flowRate[iSensor].add(sensor->getFlowRate());
    highFlow[iSensor].add(sensor->isHighFlowDetected());
    airInLine[iSensor].add(sensor->isAirInLineDetected());

    // Keep track of range of read intervals
    minInterval[iSensor]      = min(minInterval[iSensor], sensor->getReadInterval());
    maxInterval[iSensor]      = max(maxInterval[iSensor], sensor->getReadInterval());

    // Check for fluid flow
    if (!sensor->isAirInLineDetected() /*&& sensor->getVolume()*/) {
      startNoFlow[iSensor]    = 0;
    }
    else if (startNoFlow[iSensor] == 0) {
      startNoFlow[iSensor]    = micros();
    }
    else if (maxNoFlowDur && micros() > startNoFlow[iSensor] + maxNoFlowDur) {
      Serial.print("ERROR:  sensor 0x");
      Serial.print(sensors[iSensor]->getPort(), HEX);
      Serial.print(" reported no flow for a consecutive ");
      Serial.print((micros() - startNoFlow[iSensor]) / 1000000., DISPLAY_DIGITS);
      Serial.println(" seconds.");

      startNoFlow[iSensor]    = micros();
      ++numNoFlow;
    }

    //Serial.print("(");
    //Serial.print(sensor->isLowSensing());
    //Serial.print(") ");
    //Serial.print(sensor->getVolume());
    //Serial.print(" ");
    //Serial.print(numSkips[iSensor]);
    //Serial.print(" ");
    //Serial.print(sensor->isAirInLineDetected());
    //Serial.print(" ");
    //Serial.print(startNoFlow[iSensor]);
    //Serial.print("; ");
  }
  //Serial.print(" -> ");
  //Serial.println(selVolume.size());

  // Set all-bad flag if all sensors have had no flow for some time
  allBad                      = numNoFlow == sensors.size();

  float                       volume      = 0;
  int                         count       = 0;
  for (size_t iSensor = 0; iSensor < selVolume.size(); ++iSensor) {
    if (selVolume[iSensor] >= GOOD_ENOUGH_FRAC * maxVolume) {
      volume                 += selVolume[iSensor];
      ++count;
    }
    //Serial.print(selVolume[iSensor]);
    //Serial.print(" ? ");
    //Serial.print(maxVolume);
    //Serial.print(" -> ");
    //Serial.println(count);
  }
  if (count > 1)              volume     /= count;

  if (label && targetVolume && numSteps % REPORT_INTERVAL == 0) {
    Serial.print("     ");
    Serial.print(label);
    Serial.print(" = ");
    Serial.print(100 * volume / targetVolume, DISPLAY_DIGITS);
    Serial.print("% [");
    Serial.print(count);
    Serial.println(" sensor(s)]");
  }

  return volume;
}

void SensorSet::printFlowStatistics(const char* label, float flushedVolume)
{
  Serial.print("     ");
  Serial.print(label);
  Serial.print(" -> ");
  printStatus(setStatus);
  Serial.print(" after flushing ");
  Serial.print(flushedVolume / 1000., DISPLAY_DIGITS);
  Serial.print("mL with rate = ");
  Serial.print(average(flowRate, &ExpWeightedMovingStats::average), DISPLAY_DIGITS);
  Serial.print(" +/- ");
  Serial.print(std::sqrt(average(flowRate, &ExpWeightedMovingStats::variance)), DISPLAY_DIGITS);
  Serial.println("uL/s");
}

float SensorSet::readFlow(float& projectedVolume, uint8_t retries)
{
  int             numSensors  = 0;
  float           volume      = 0;
  projectedVolume = 0;

  for (size_t iSensor = 0; iSensor < sensors.size(); ++iSensor)
  {
    SensirionLF*  sensor      = sensors[iSensor];

    if (sensor->readSample(retries) < 1) {
      //Serial.print("SKIP 0x");
      //Serial.println(sensor->getPort());
      continue;
    }

    // Skip saturated low-range sensors if there are high-range sensors
    if (hasHighRange && sensor->isLowSensing() && sensor->isHighFlowDetected()) {
      //Serial.print("BAD  0x");
      //Serial.print(sensor->getPort());
      //Serial.print(" : ");
      //print(sensorStatus[iSensor]);
      //Serial.println(" : ");
      continue;
    }

    //Serial.print("READ 0x");
    //Serial.print(sensor->getPort());
    //Serial.print(" = ");
    //Serial.println(sensor->getVolume());

    volume                   += sensor->getVolume();
    projectedVolume          += (sensor->getFlowRate() + sensor->getFlowAcceleration() * sensor->getReadInterval()) * sensor->getReadInterval();
    ++numSensors;
  }

  if (numSensors < 1) {
    //Serial.print("ERROR:  No sensors with valid status in set [");
    //print();
    //Serial.println("]");
    return volume;
  }

  projectedVolume            /= numSensors;
  return volume / numSensors;
}


//=================================================================================================
// FluidicPump
//=================================================================================================


void FluidicPump::print(bool verbose) const 
{
  Serial.print("pump 0x");
  Serial.print(driver->getAddress(), HEX);
  Serial.print(".");
  Serial.print(pump);

  if (sensors.size()) {
    Serial.print(" (sensor ");
    for (size_t iSensor = 0; iSensor < sensors.size(); ++iSensor) {
      if (iSensor)  Serial.print(", ");
      Serial.print("0x");
      Serial.print(sensors[iSensor]->getPort(), HEX);
    }
    Serial.print(")");
  }

  if (verbose && channels.size()) {
    Serial.print(" -> fluidics");
    for (uint8_t iChannel = 0; iChannel < numberOfChannels(); ++iChannel) {
      Serial.print(" ");
      Serial.print(channels[iChannel]->well());
      Serial.print(channels[iChannel]->supply().fluid());
    }
  }
}

FluidicChannel* FluidicPump::channel(uint8_t channel) 
{
  if (channel < numberOfChannels())
    return channels[channel];

  Serial.print("ERROR:  Channel index ");
  Serial.print(channel);
  Serial.print(" out of range [0,");
  Serial.print(numberOfChannels());
  Serial.println("].");
  return 0;
}

void FluidicPump::setChannels(bool state) {
  for (uint8_t iChannel = 0; iChannel < numberOfChannels(); ++iChannel) {
    channels[iChannel]->set(state);
  }
}

bool FluidicPump::on(uint8_t voltage, bool verbose) {
  bool  success = driver->setvoltage(pump, voltage) && driver->setfrequency(PUMP_FREQUENCY);

  if (verbose && !success) {
    Serial.print("ERROR:  Failed to turn on ");
    print();
    Serial.println();
  }

  return success;
}

bool FluidicPump::on(bool verbose) {
  return on(onVoltage, verbose);
}

bool FluidicPump::off(bool verbose) {
  bool  success = driver->setvoltage(pump, 0) && driver->setfrequency(PUMP_MIN_FREQUENCY);

  if (verbose && !success) {
    Serial.print("ERROR:  Failed to turn off ");
    print();
    Serial.println();
  }

  return success;
}


//=================================================================================================
// FluidicChannel
//=================================================================================================


FluidicChannel::FluidicChannel( FluidicPump*    supplyPump
                              , FluidicPump*    drainPump
                              , int8_t          digitalChannel
                              , uint8_t         wellIndex
                              )
  : supplyPump(supplyPump)
  , drainPump(drainPump)
  , lastState(false)
  , wellIndex(wellIndex)
  , execTime(0)
  , trailVolume(0)
{
  // Use digital output pins for small channel numbers, or digital I/O for the remaining
  if (digitalChannel < NUM_DOUT) {
    programmable  = false;
    digitalPin    = digitalChannel;
  }
  else {
    int8_t index  = digitalChannel - NUM_DOUT;
    if (index >= NUM_DIO) {
      Serial.print("ERROR:  digitalChannel index ");
      Serial.print(digitalChannel);
      Serial.print(" exceeds the number of digital output (");
      Serial.print(NUM_DOUT);
      Serial.print(") + digital I/O (");
      Serial.print(NUM_DIO);
      Serial.println(") lines. DO NOT CONTINUE.");
      index       = 0;
    }

    programmable  = true;
    digitalPin    = IO_WRITE_PINS[index];    // N.B. need to reorder pins
  }

  // Fluidic label in the format (wellIndex)(fluid)
  snprintf(channelLabel, sizeof(channelLabel), "%d%c", wellIndex, supply().fluid());

  // Add all supply sensors 
  const std::vector<SensirionLF*>&  supplySensors = supplyPump->flowSensors();
  for (size_t iSensor = 0; iSensor < supplySensors.size(); ++iSensor) {
    flowSensor.add(supplySensors[iSensor]);
  }
}

void FluidicChannel::print() const 
{
  if (programmable)   Serial.print("digital I/O #");
  else                Serial.print("digital output #");
  Serial.print(digitalPin);
  Serial.print(", supply ");
  supplyPump->print(false);
  Serial.print(", drain ");
  drainPump->print(false);
}

const char* FluidicChannel::pinType() const
{
  if (programmable) {
    static const char TYPE[]  = "dio";
    return TYPE;
  }
  else {
    static const char TYPE[]  = "do";
    return TYPE;
  }
}

void FluidicChannel::reset() {
  if (programmable) {
    digital_programmables.pinMode(digitalPin, PinMode::OUTPUT);
    digital_programmables.set(digitalPin, LOW);
  }
  else {
    digital_outputs.set(digitalPin, LOW);
  }
  lastState  = false;
}

void FluidicChannel::set(bool state) {
  if (programmable) {
    digital_programmables.set(digitalPin, state);
    //Serial.println(digital_programmables.read(digitalPin));
  }
  else {
    digital_outputs.set(digitalPin, state);
    //Serial.println(digital_outputs[digitalPin].read());
  }
  lastState  = state;
}

bool FluidicChannel::measured_open(bool verbose) 
{
  if (verbose) {
    Serial.print(" ... [");
    Serial.print(label());
    Serial.print("] opening valve with ");
    print();
    Serial.println();
  }

  unsigned long     refTime     = micros();
  bool              success     = open();
  execTime = micros() - refTime;

  return success;
}

bool FluidicChannel::measured_close(bool verbose) 
{
  bool success = close();

  if (verbose) {
    Serial.print(" ... fluidic ");
    Serial.print(well());
    Serial.print(supply().fluid());
    Serial.print(": ");

    Serial.print("digital set time = ");
    Serial.print(executionTime());
    Serial.print(" us, trailing volume = ");
    Serial.print(trailingVolume(), DISPLAY_DIGITS);
    Serial.println(" uL");
  }
 
  return success;
}

int FluidicChannel::get() const {
  if (programmable) {
    // N.B. We can't read from this pin since it is set to OUTPUT mode, so have to keep track of
    // its state according to this object. This can be wrong!!
    //Serial.println(digital_programmables.read(digitalPin));
		//return digital_programmables.read(digitalPin);
    return lastState;
  }
  return digital_outputs[digitalPin].read();
}

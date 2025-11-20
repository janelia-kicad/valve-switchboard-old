#define SKETCH_NAME "ValveSwitchboard.ino" 
#define SKETCH_VERSION "1.4.3" 

/***************************************************************************************************
  @file   ValveSwitchboard.ino
  @brief  Arduino Portenta program for handling fluid dispensation using flow feedback control.

  @author Sue Ann Koay (koays@janelia.hhmi.org)
  @date   June 2022


  ======================
    Device connections
  ======================

  This program controls a set of valves, flow sensors, and pumps, in order to deliver a desired
  amount of fluid to a given well in the arena. Each well is specified by its index (`1`, `2`,
  etc.) and is fed by one or more aqueducts labeled by the fluid type in that aqueduct (`a`, `b`,
  etc.). A single aqueduct leading to a particular well is called a "channel", and is specified as
  `1a`, `1b` and so forth in commands issued to this program.

  In the current kaleidoscope rig design, there are two fluid types per well, and aqueducts
  terminate at connector ports in a linear array at the border of a given sextant. In this linear
  array, the supply channels (ignoring drains) are ordered as 1a, 1b, 2a, 2b, ..., 10a, 10b. The
  total number of fluid types is hardcoded in this program as the constant NUM_FLUIDS, and for
  brevity in the following documentation is assumed to have value NUM_FLUIDS = 2 (but can be
  generalized in future designs).

  The following is assumed of the devices connected to the aqueduct system:
  * Each valve controls flow into exactly one fluidic channel.
  * One or more flow sensors are connected to the source (reservoir) of a particular fluid type. 
    These will be referred to as the supply sensors.
  * One pump is connected to all aqueducts carrying a particular fluid type, i.e. in 1-1
    correspondence with the supply sensors.
  * Exactly one pump is connected to each of the drain aqueducts, of which there is one drain per
    well. These will be referred as the drain pumps.
  * There is a set of vibrations motors connected to the sextants .

  The following is assumed of devices connected to this Arduino:
  * The valves corresponding to channels 0a, 1a, ..., 9a, 0b, 1b, ..., 9b, ... are connected in 
    this order to digital output ports 0,...,NUM_DOUT and then digital I/O ports 0,...,NUM_DIO 
    (using as many lines as necessary). The program will deduce which fluidic channels correspond 
    to which digital lines assuming this order. 
  * The flow sensors are all connected to a PCA9847 multiplexer. The first NUM_FLUIDS ports of the
    multiplexer must be connected to the supply sensors, and the remaining ports are assumed to be
    connected to drain sensors.
  * Each drain sensor is assumed to be connected to the same number of drain pumps. e.g. If there
    are 10 drain pumps, then each drain sensor should be connected to 2 consecutive drains. The
    order in which the drain sensors are connected to the PCA9847 multiplexer ports must be the
    same as the order in which they are connected to drain channels.
  * The pumps are all connected to highdriver4 chips with consequtive I2C addresses. These drivers
    will be indexed by this program in order of their I2C address numbers. The first NUM_FLUIDS
    pumps connected to the first highdriver4 must be the supply pumps, in the same order as the
    supply sensors. The remaining pumps must be drain pumps that are connected in the same order as
    the wells that they are draining from (e.g. 1,2,...,10).
  * The vibration motors is assumed to be connected to a transistor switch which is controlled by 
    analog out port 0. 


  ======================
    Program usage
  ======================

  The user can send the following commands to the Arduino via a serial port connection in order to
  perform various functions:
  * `version`
    Prints the currently running software version (git branch and commit number).
    
  * `hello`
    Prints the sketch name and sextant ID for this Arduino.

  * `sextant _id_`
    Sets the sextant ID corresponding to this Arduino to _id_, and stores it in nonvolatile (flash)
    memory.

  * `config [max_dispense_time=_dur_] [max_flush_time=_dur_] [max_no_flow_time=_dur_] [flow_check_time=_dur_] [pre_check_time=_dur_]`
    Sets the following time constants for flow detection:
      max_dispense_time : Maximum amount of time for which a single dispense operation can take before giving up
      max_flush_time    : Maximum amount of time for which flushing can be performed before giving up.
      max_no_flow_time  : Maximum amount of time during flushing that the flow can be consistently zero before giving up.
      flow_check_time   : Duration over which to monitor flow for flow state reports.
      pre_measure_time  : Duration to flow channels before starting a flow measurement
    The duration _dur_ can be specified in units of us, ms, s, or min.

  * `start` Puts all sensors into continuous measurement mode, after which dispensation commands
    (see `give` below) can be issued.

  * `give _channel1_=_volume1_ [_channel2_=_volume2_ ...]`
    Dispense _volume1_ microliters of fluid via _channel1_, _volume2_ of fluid via _channel2_,
    and so forth (terminated by end of command string). When complete, notifies the user of
    actual volumes delivered, and errors if any. The channel specification must have the format
    `nx` where `n` is an integer in the range [0,9] specifying the desired aqueduct well, and
    `x` is a character 'a' or 'b' specifying the fluid type to deliver. For example, `give 1a=5uL`
    will deliver 5uL of fluid a to well 1, and `give 1b=10uL` will deliver 10uL of fluid b to the 
    same well 1.

  * `stop`
    Stops continuous measurement mode on all sensors, in order to power them down.
  
  * `valve _channel_=_state_`
    Sets the valve associated with _channel_ to _state_.

  * `supply _channel_=_state_`
    Sets the supply pump associated with _channel_ to _state_.

  * `drain _channel_=_state_`
    Sets the drain pump associated with _channel_ to _state_.

  * `fluidic _channel_=_state_`
    Sets all components (pumps and valve) associated with _channel_ to _state_.

  * `flush _volume_ [_fluid_]`
    Flush system by opening all valves, letting fluid flow out until a certain integrated volume is
    achieved per fluidic channel. When done, reports whether steady fluid is achieved and remains 
    steady for a specified amount of time. A fluid type ('a', 'b', ...) can be specified to restrict
    flushing to only one source pump for that fluid.

  * `prime _volume_ _duration_ [_fluid_]`
    Primes the system by turning on fluidic channels until a certain integrated volume is achieved 
    per channel. Then only the drains are turned on for the requested duration per channel. A fluid
    type ('a', 'b', ...) can be specified to restrict to only one source pump for that fluid.

  * `purge _duration_ [_fluid_]`
    Purges liquid from the system by opening all valves, letting fluid flow out for the requested
    duration. The user is responsible for disconnecting the source pumps from the fluid reservoirs
    in order for this to make sense. A fluid type ('a', 'b', ...) can be specified to restrict
    flushing to only one source pump for that fluid.

  * `measure _fluid_`
    Measures the flow status of each channel and stores them as will be reported by `describe`.

  * `buzz_on`
    Starts the vibration motor.

  * `buzz_off`
    Stops the vibration motor.

    * `buzz _num_buzz_ _duration_ _pause_duration_`
    Runs the vibration motor _num_buzz_ times for _duration_ (ms) with _pause_duration_ (ms) 
    interval between buzzes

  * `abort`
    Stops an ongoing `flush` operation, or otherwise turns off all attached devices.

  * `next`
    Skips the current channel in an ongoing `flush` operation.

  * `describe`
    Prints the list of fluidic channels and their calibration constants, as measured by `flush` and
    `measure`.

  Each command must be sent as a linefeed-terminated string. The Arduino will send an
  acknowledgement of the given command before executing it, which can either be "ok" if the command
  was a valid instruction, or an informative error message if an invalid format was received. A
  correctly specified command will then be executed right after the acknowledgement is sent. When
  the task has finished executing, a completion message will be sent with the format
  "_command_:[done|fail]", where _command_ is the name of the executed command. Depending on the
  command, this can be followed by additional information as explained in the documentation for the
  individual commands.

  IMPORTANT
  =========
  In order to prevent unnecessary powering on of the flow sensors, the `start` and `stop` commands
  should be used before and after a series of dispensation (`give`) commands to set/stop continuous
  measurement mode on the sensors. This is so that multiple high-speed dispensations can be
  performed after issuing a single `start` command, i.e. without incurring additional wait times
  for the sensor to power on. All other commands (e.g. `flush`, `purge` etc.) will turn measurement
  modes _off_ upon completion.

  A typical usage scenario could be:
    start
    give 1a=4ul 2b=5ul
    give 2a=5ul
    ...
    stop
 **************************************************************************************************/

#include <Servo.h>
#include <cstring>
#include <cctype>
#include <vector>
#include <cmath>
#include <Arduino.h>
#include <Arduino_MachineControl.h>
#include <RPC.h>

#include "FlashIAPLimits.h"
#include "fluidics.h"
//#include "code_version.h"

using namespace machinecontrol;


static const double         MAX_DEVIATION       = 0.1;                  //!< Maximum relative deviation from target volume to deliver, before considering the operation as failed
static unsigned long        MAX_DISPENSE_TIME   = 10000000;             //!< Maximum microseconds a single dispense operation can take before giving up
static unsigned long        MAX_FLUSH_TIME      = 600000000;            //!< Maximum microseconds for which flushing can be performed before giving up
static unsigned long        MAX_NO_FLOW_TIME    = 30000000;             //!< Maximum microseconds during flushing that the flow can be consistently zero before giving up
static unsigned long        FLOW_CHECK_TIME     = 50000;                //!< Duration in microseconds over which to monitor flow for flow state reports
static unsigned long        PRE_MEASURE_TIME    = 100000;               //!< Duration in microseconds to flow channels before starting a flow measurement
//static float                PRE_FLUSH_VOLUME    = 2000;                  //!< Additional volume in uL for flushing the first channel for each fluid type
static float                PRE_FLUSH_VOLUME    = 20;                   //!< Additional volume in uL for flushing the first channel for each fluid type
static float                DONE_FLUSH_FACTOR   = 5;                    //!< Factor of target flush volume above which all channels should have finished flushing
static float                MAX_FLUSH_DISCREPANCY = 0.05;                //!< Fractional flushed volume below which to consider a channel as not flowing, relative to the highest-volume channel

//static const size_t         MAX_RECORD          = 2000;                       //!< Maximum number of sensor readings to store, e.g. 0.5 seconds' worth given a read interval of 0.5ms
//static const size_t         MAX_TRAIL           = 100;                        //!< Maximum number of sensor readings to store after valve closing, e.g. 50ms given a read interval of 0.5ms

static int8_t               NUM_FLUIDS          = 2;                    //!< Number of fluid types, adjusted based on the flowSensor count
static int8_t               SENSORS_PER_FLUID   = 0;                    //!< Number of sensors assigned to each fluid type, calculated at startup

static std::vector<SensirionLF>                 flowSensor;             //!< List of flow sensors, in ascending order of PCA9847 multiplexer ports to which they are connected to
static std::vector<highdriver4>                 pumpDriver;             //!< List of pump drivers, in ascending order of I2C address
static std::vector<FluidicPump>                 supplyPumps;            //!< List of supply pumps, no more than NUM_FLUIDS and deduced from the flowSensor count
static std::vector<FluidicPump>                 wellDrains;             //!< List of drain pumps, deduced as the pumpDriver count minus the supplyPumps
static std::vector<FluidicChannel>              fluidics;               //!< List of fluidic channels, each defined by a supply and drain pump and valve control for a single fluid

static const double       PERIOD_MS             = 4;                    // PWM period for analog out set to 4 ms (or 250 Hz)
static const double       BUZZ_VOLTAGE          = 5;                    // Analog output voltage for buzz commands

FlashIAPLimits              flashAIPParams;
int8_t                      sextantID           = -1;

//=================================================================================================


/**
* @brief  Initiate readout mode for all sensors
*/
bool startFlowMeasurement()
{
  bool  allGood = true;
  for (size_t iSensor = 0; iSensor < flowSensor.size(); ++iSensor) {
    if (!flowSensor[iSensor].isInMeasurementMode() && flowSensor[iSensor].start_measurement()) {
      Serial.print("ERROR:  Failed to set flow sensor 0x");
      Serial.print(flowSensor[iSensor].getPort(), HEX);
      Serial.println(" to continuous measurement mode.");
      stopFlowMeasurement();
      allGood = false;
    }
  }
  return allGood;
}

/**
* @brief  Terminate readout mode for all sensors
*/
bool stopFlowMeasurement()
{
  bool  allGood = true;
  for (size_t iSensor = 0; iSensor < flowSensor.size(); ++iSensor) {
    if (flowSensor[iSensor].isInMeasurementMode() && flowSensor[iSensor].stop_measurement()) {
      Serial.print("ERROR:  Failed to stop flow sensor 0x");
      Serial.print(flowSensor[iSensor].getPort(), HEX);
      Serial.println(" continuous measurement mode.");
      allGood = false;
    }
  }
  return allGood;
}


//=================================================================================================


/**
* @brief  Check if the user has issued an `abort` or `next` command.
* @retval 1 if the user issued `abort`, -1 if the user issued `next`, or 0 otherwise.
*/
int8_t checkUserAbort()
{
  if (!Serial.available())
    return 0;

  static const size_t   MAX_COMMAND = 10;
  char                  command[MAX_COMMAND + 1];
  if (!readWord(command, MAX_COMMAND))  
    return false;
  while (Serial.available() && Serial.read() != '\n')
    ;

  if (std::strcmp(command, "abort") == 0) {
    Serial.println("WARNING:  Abort by user.");
    return 1;
  }
  if (std::strcmp(command, "next") == 0) {
    Serial.println("WARNING:  User requested to skip to next set.");
    return -1;
  }

  Serial.print("WARNING:  Ignoring unexpected command '");
  Serial.print(command);
  Serial.println("' during flushing.");
  return 0;
}

/**
  @brief  Computes flow characteristics for the given sensors.
  @pre    The flow sensors must have been put into continuous measurement mode before calling this
  function.
  @param  sensors         - A list of flow sensors to read.
  @param  duration        - Number of microseconds for which to measure flow.
  @param  flowAverage     - Output: exponentially weighted moving average flow rate for each sensor.
  @param  flowStdDev      - Output: exponentially weighted moving standard deviation of flow for each sensor.
  @param  status          - Output: flow statuses for each sensor.
  @retval 1 if the user issued `abort`, -1 if the user issued `next`, or 0 otherwise.
**/
int8_t checkFlowState(const std::vector<FluidicChannel*>& channels, unsigned long duration, 
                      const std::vector<float>& flushedVolume)
{
  for (size_t iChannel = 0; iChannel < channels.size(); ++iChannel) {
    FluidicChannel*   fluidic     = channels[iChannel];
    SensorSet&        sensor      = fluidic->sensor();
    sensor.printMeasurementIssues();
    sensor.resetFlowStatistics();
  }

  std::vector<float>  channelVolume;
  unsigned long       startTime     = micros();
  float               maxVolume     = 0.;
  do {
    // Read out flow at an approximately saturated rate from all sensors
    delayMicroseconds(CHIP_MEASUREMENT_INTERVAL);

    channelVolume.clear();
    for (size_t iChannel = 0; iChannel < channels.size(); ++iChannel) {
      FluidicChannel* fluidic     = channels[iChannel];
      bool            allBad;
      channelVolume.push_back(fluidic->sensor().accumulateFlowStatistics(allBad));
      maxVolume       = max(maxVolume, channelVolume.back());
    }

    int8_t            abortState  = checkUserAbort();
    if (abortState)   return abortState;
  } while (micros() - startTime < duration);

  // Decide flow status for each sensor
  for (size_t iChannel = 0; iChannel < channels.size(); ++iChannel) {
    FluidicChannel*   fluidic     = channels[iChannel];
    SensorSet&        sensor      = fluidic->sensor();
    sensor.calculateFlowState(
      channelVolume[iChannel] < MAX_FLUSH_DISCREPANCY * maxVolume 
      ? FlowStatus::AbnormallyLow : FlowStatus::Undetermined
    );

    sensor.printFlowStatistics(fluidic->label(), flushedVolume[iChannel]);
  }

  return 0;
}

/**
@brief  Sequentially turn on each fluidic channel in a given set until either a given volume of liquid 
has flowed through each of the channels, or a given duration of time has been reached. The channels 
are then turned off, and the function proceeds to the next set of channels.
@param  name            - A short identifier for the type of operation performed, to be printed at the
start of this function.
@param  channelSets     - A list of sets of channels to flow. The sets are processed sequentially in
the order in which they are listed. Each set specifies channels to be turned on/off together in order
to parallelize the flushing process.
@param  targetVolume    - The volume in mL to flow through each channel. If zero, does not check for 
volume, and targetDuration should be provided instead.
@param  preFlowVolume  - An additional volume in mL on top of targetVolume for the flow volume
check of the first channel of each fluid type. This is used to account for any stale liquids that
may be present for the first flush.
@param  targetDuration  - Duration in microseconds for which to each fluidic set.
@param  measureFlow     - If true, checkFlowState() will be called to update the fluid flow states
of each channel.
@retval                 - True if steady liquid flow is achieved at the end of flushing each channel,
and no device/state errors were encountered. False otherwise.
**/
bool sequentiallyFlowChannels(const char* name, std::vector<std::vector<FluidicChannel*> > channelSets,
                              float targetVolume, float preFlowVolume, unsigned long targetDuration, 
                              unsigned long drainDuration = 0, bool measureFlow = false)
{
  size_t                totalChannels = 0;
  for (size_t iSet = 0; iSet < channelSets.size(); ++iSet) {
    totalChannels      += channelSets[iSet].size();
  }

  Serial.print(name);
  Serial.print(" ");
  Serial.print(totalChannels);
  Serial.print(" channel(s) in ");
  Serial.print(channelSets.size());
  Serial.println(" sets...");

  // Require that all sensors are responding to measurement requests
  if (!startFlowMeasurement()) {
    return false;
  }

  std::vector<float>    channelVolume;
  bool                  allSetsGood = true;
  for (size_t iSet = 0; iSet < channelSets.size(); ++iSet) 
  {
    int8_t              abortState  = checkUserAbort();
    if (abortState > 0)             break;
    else if (abortState < 0)        continue;

    // Open fluidic channels in this set
    Serial.print("\nSet ");
    Serial.print(iSet);
    Serial.println(":");
    std::vector<FluidicChannel*>&   channels  = channelSets[iSet];
    bool                canMeasure  = true;
    for (size_t iChannel = 0; iChannel < channels.size(); ++iChannel) {
      FluidicChannel*   fluidic     = channels[iChannel];
      SensorSet&        sensor      = fluidic->sensor();
      sensor.resetFlowStatistics();

      // Start flowing channel
      if (   ! sensor.initializeSampling()
          // Open valve, keeping track of the time taken for this operation
          || ! fluidic->measured_open()
          // Turn on pumps
          || ! fluidic->supply().on()
          || ! fluidic->drain().on()
         ) {
        canMeasure      = false;
        allSetsGood     = false;
      }
    }

    if (canMeasure) 
    {
      // Wait for a specified volume of fluid to flow through all supply sensors
      Serial.print(" ... waiting for ");
      float             targetVolumeThisChannel = 0;
      if (targetVolume) {
        targetVolumeThisChannel     = targetVolume + (iSet ? 0. : preFlowVolume);
        Serial.print(targetVolumeThisChannel / 1000.);
        Serial.println("mL");
      } else {
        Serial.print(targetDuration / 1000000., 1);
        Serial.println(" seconds");
      }

      unsigned long     startTime   = micros();
      unsigned long     duration    = 0;
      unsigned int      numSteps    = 0;
      do {
        // Read out flow at an approximately saturated rate from all sensors
        ++numSteps;
        delayMicroseconds(CHIP_MEASUREMENT_INTERVAL);

        bool            allDone     = targetVolumeThisChannel > 0;
        bool            allBad      = false;
        float           maxVolume   = 0;
        channelVolume.clear();

        for (size_t iChannel = 0; !allBad && iChannel < channels.size(); ++iChannel) {
          FluidicChannel* fluidic   = channels[iChannel];
          channelVolume.push_back(fluidic->sensor().accumulateFlowStatistics(
            allBad, targetVolumeThisChannel, MAX_NO_FLOW_TIME, fluidic->label()
          ));

          maxVolume     = max(maxVolume, channelVolume.back());
          if (channelVolume.back() < targetVolumeThisChannel) {
            allDone     = false;
          }
        }

        if (!targetVolumeThisChannel) {
          // Display duration progress if not stopping based on volume
          if (numSteps % REPORT_INTERVAL == 0) {
            for (size_t iChannel = 0; iChannel < channels.size(); ++iChannel) {
              Serial.print("     ");
              Serial.print(channels[iChannel]->label());
              Serial.print(" = ");
              Serial.print(100 * duration / targetDuration);
              Serial.println("%");
            }
          }
        }
        else if (maxVolume > targetVolumeThisChannel * DONE_FLUSH_FACTOR) {
          // Stop if there are non-flowing channels in this set
          for (size_t iChannel = 0; iChannel < channels.size(); ++iChannel) {
            if (channelVolume[iChannel] < MAX_FLUSH_DISCREPANCY * maxVolume) {
              allBad    = true;
              Serial.print("ERROR:  Very low volume (");
              Serial.print(channelVolume[iChannel] / 1000.);
              Serial.print("mL) from channel ");
              Serial.print(channels[iChannel]->label());
              Serial.print(" compared to reference (");
              Serial.print(maxVolume / 1000.);
              Serial.println("mL)");
            }
          }
        }
        if (allBad) {
          allSetsGood   = false;
          break;
        }

        // Check if all sensors have accumulated the desired volume, or if the user aborted
        duration        = micros() - startTime;
        if (allDone)    break;
        abortState      = checkUserAbort();
      } while (duration < targetDuration && abortState == 0);

      for (size_t iChannel = 0; iChannel < channels.size(); ++iChannel) {
        Serial.print("     ");
        Serial.print(channels[iChannel]->label());
        Serial.print(" = ");
        if (targetVolumeThisChannel) {
          Serial.print(100 * channelVolume[iChannel] / targetVolumeThisChannel);
        }
        else {
          Serial.print(100 * duration / targetDuration);
        }
        Serial.println("%");
      }

      // Check flow status while the channels are still open
      Serial.print(" ... flushed for ");
      Serial.print(duration / 1000000., 1);
      Serial.println("s");

      if (measureFlow) {
        Serial.println(" ... checking flow status");
        bool    abort     = checkFlowState(channels, FLOW_CHECK_TIME, channelVolume);
        abortState        = abortState ? abortState : abort;
        if (abortState > 0)           break;
        else if (abortState < 0)      continue;
      }
    }
    else if (measureFlow) {
      // Flag status as undetermined if no measurement could be made
      for (size_t iChannel = 0; iChannel < channels.size(); ++iChannel) {
        FluidicChannel*   fluidic     = channels[iChannel];
        fluidic->sensor().resetFlowState();
      }
    }

    // Close fluidic channels
    for (int8_t fluid = 0; fluid < static_cast<int8_t>(channels.size()); ++fluid) {
      FluidicChannel*   fluidic     = channels[fluid];
      if (!fluidic)     continue;

      // Turn off source pump
      fluidic->supply().off();

      // Close valve
      fluidic->measured_close();

      // Optionally leave drain on for a given duration
      if (abortState == 0 && canMeasure && drainDuration) {
        // Wait for a specified amount of time 
        Serial.print(" ... draining for ");
        Serial.print(drainDuration / 1000000.);
        Serial.println("s");

        unsigned long       targetTime  = micros() + drainDuration;
        while (abortState == 0 && micros() < targetTime) {
          abortState        = checkUserAbort();
        }
      }

      // Turn off drain pump
      fluidic->drain().off();
    }

    if (abortState > 0)       break;
    else if (abortState < 0)  continue;
  }

  stopAllDevices();
  return stopFlowMeasurement() && allSetsGood;
}


//=================================================================================================


/**
  @brief Read from flash memory the sextant ID associated with this Arduino.
**/
int8_t readSextantID()
{
  // Get limits of the the internal flash of the microcontroller
  flashAIPParams  = getFlashIAPLimits();

  Serial.print("Flash Size: ");
  Serial.print(flashAIPParams.flashSize / 1024.0 / 1024.0);
  Serial.println(" MB");
  Serial.print("FlashIAP Start Address: 0x");
  Serial.println(flashAIPParams.startAddress, HEX);
  Serial.print("FlashIAP Size: ");
  Serial.print(flashAIPParams.availableSize / 1024.0 / 1024.0);
  Serial.println(" MB");

  // Create a block device on the available space of the flash
  FlashIAPBlockDevice blockDevice(flashAIPParams.startAddress, flashAIPParams.availableSize);

  // Initialize the Flash IAP block device and print the memory layout
  blockDevice.init();
  
  flashAIPParams.eraseBlockSize = blockDevice.get_erase_size();
  flashAIPParams.programBlockSize = blockDevice.get_program_size();
  
  Serial.println("Block device size: " + String((unsigned int) blockDevice.size() / 1024.0 / 1024.0) + " MB");
  Serial.println("Readable block size: " + String((unsigned int) blockDevice.get_read_size())  + " bytes");
  Serial.println("Programmable block size: " + String((unsigned int) flashAIPParams.programBlockSize) + " bytes");
  Serial.println("Erasable block size: " + String((unsigned int) flashAIPParams.eraseBlockSize / 1024) + " KB");
     
  // Calculate the amount of bytes needed to store the message
  // This has to be a multiple of the program block size
  static const mbed::bd_size_t          FLASH_STORE_SIZE  = 1;
  flashAIPParams.requiredEraseBlocks    = ceil(FLASH_STORE_SIZE / (float)  flashAIPParams.eraseBlockSize);
  flashAIPParams.requiredProgramBlocks  = ceil(FLASH_STORE_SIZE / (float)  flashAIPParams.programBlockSize);
  flashAIPParams.dataSize               = flashAIPParams.requiredProgramBlocks * flashAIPParams.programBlockSize;  

  // Read back what was stored at previous execution
  char buffer[flashAIPParams.dataSize]  = {0};
  blockDevice.read(buffer, 0, flashAIPParams.dataSize);

  /*
  Serial.print("buffer[");
  Serial.print(flashAIPParams.dataSize);
  Serial.print("] =");
  for (size_t i = 0; i < flashAIPParams.dataSize; ++i) {
    Serial.print(" ");
    Serial.print(int(buffer[i]));
  }
  Serial.println();
  */

  // Deinitialize the device
  blockDevice.deinit();

  return buffer[0];
}

/**
  @brief Write to flash memory the sextant ID to be associated with this Arduino.
**/
bool writeSextantID(int8_t id)
{
  // Create a block device on the available space of the flash
  FlashIAPBlockDevice blockDevice(flashAIPParams.startAddress, flashAIPParams.availableSize);

  // Initialize the Flash IAP block device and print the memory layout
  blockDevice.init();

  //// Erase a block starting at the offset 0 relative
  //// to the block device start address
  blockDevice.erase(0, flashAIPParams.requiredEraseBlocks * flashAIPParams.eraseBlockSize);

  //// Write an updated message to the first block
  char  buffer[flashAIPParams.dataSize] = {0};
  buffer[0]     = id;

  /*
  Serial.print("buffer[");
  Serial.print(flashAIPParams.dataSize);
  Serial.print("] =");
  for (size_t i = 0; i < flashAIPParams.dataSize; ++i) {
    Serial.print(" ");
    Serial.print(int(buffer[i]));
  }
  Serial.println();
  */

  Serial.print("Writing sextant ID = ");
  Serial.println(id);
  int   ret     = blockDevice.program(buffer, 0, flashAIPParams.dataSize);
  bool  success = true;
  if (ret) {
    success     = false;
    Serial.print("ERROR:  code ");
    Serial.print(ret);
    Serial.println(" writing to flash block.");
  }
  else {
    sextantID   = id;
  }

  // Deinitialize the device
  return blockDevice.deinit() == 0 && success;
}


/**
  @brief  Initialize sensor, outputs, and begin serial communications.
**/
void setup()
{
  // Set the PWM period for channel 0 to 4 ms (or 250 Hz)
  analog_out.period_ms(0, PERIOD_MS);

  // Start serial communications and wait until the user has initiated serial messaging
  while (!Serial);
  Serial.begin(115200);

  delay(10);          // for some reason the serial monitor in Visual Micro requires a delay, or else it doesn't display any of the output


  sextantID           = readSextantID();

  Serial.print("\n" SKETCH_NAME ":  Hello from sextant ");
  Serial.print(sextantID);
  Serial.println(" Arduino");

  // IMPORTANT : Initialize I2C communications at the beginning before anything else, since many
  // functions rely on it (and will freeze if called before)
  Wire.begin();
  Wire.setClock(I2C_PCACLOCKFREQ);

  // Initiate communications with PCA9847 multiplexer
  Wire.beginTransmission(PCA_I2C_ADDRESS);
  uint8_t   ret = Wire.endTransmission();
  if (ret != 0) {
    Serial.println("ERROR:  Failed to communicate with PCA9847 multiplexer.");
  }
  else {
    Serial.print("PCA9847 multiplexer at address 0x");
    Serial.print(PCA_I2C_ADDRESS, HEX);
    Serial.println(".");
  }


  //-- Physical devices ---------------------------------------------------------------------------

  // Search for all connected flow sensors
  for (uint8_t iI2C = 0; iI2C < 8; ++iI2C)
  {
    SensirionLF sensor(SLF3X_I2C_ADDRESS, iI2C);
    if (sensor) {
      // Success, register a sensor in the list
      flowSensor.push_back(sensor);
      Serial.print(" at PCA port 0x");
      Serial.print(sensor.getPort(), HEX);
      Serial.println(".");
    }
  }
  Serial.print(flowSensor.size());
  Serial.println(" flow sensors found.\n");

  // If number of sensors is divisible by number of fluids, assign the same number of sensors to each fluid type
  // Otherwise assume only one fluid type with all sensors assigned
  if (flowSensor.size() > 1 && flowSensor.size() % NUM_FLUIDS) {
    NUM_FLUIDS = 1;
  }
  SENSORS_PER_FLUID = static_cast<uint8_t>(flowSensor.size()) / NUM_FLUIDS;
  Serial.print("Assigning ");
  Serial.print(SENSORS_PER_FLUID);
  Serial.print(" flow sensors per fluid type for ");
  Serial.print(NUM_FLUIDS);
  Serial.println(" fluids.\n");

  // Search for all connected pump drivers
  for (uint8_t iDriver = 0; iDriver < PUMPS_PER_DRIVER; ++iDriver) {
    highdriver4 driver(I2C_HIGHDRIVER4_ID + iDriver);
    if (driver) {
      // Success, register a pump driver in the list
      pumpDriver.push_back(driver);
      pumpDriver.back().init();
    }
  }
  Serial.print(pumpDriver.size());
  Serial.println(" pump drivers found.\n");


  //-- Logical devices ----------------------------------------------------------------------------
  
  // Keep track of pumps in linear order of highdriver4 chip ports and across highdriver4 chips
  uint8_t pumpIndex   = 0;
  uint8_t driverIndex = 0;
#define NEXT_PUMP     { if ((pumpIndex = (pumpIndex+1) % PUMPS_PER_DRIVER) == 0) ++driverIndex; }

  // Add as many supply pumps as there are fluid types, and assign supply sensors equally to each pump
  for (uint8_t iFluid = 0, iSensor = 0; iFluid < NUM_FLUIDS && driverIndex < pumpDriver.size(); ++iFluid) 
  {
    supplyPumps.push_back(FluidicPump(&(pumpDriver[driverIndex]), pumpIndex, SUPPLY_PUMP_VOLTAGE, 'a' + iFluid));
    FluidicPump&      pump      = supplyPumps.back();
    for (uint8_t count = 0; count < SENSORS_PER_FLUID; ++count, ++iSensor) {
      pump.addSensor(&(flowSensor[iSensor]));
    }

    Serial.print("Supply ");
    pump.print();
    Serial.println();

    NEXT_PUMP
  }

  // Add as many drain lines as there are wells a.k.a. digital control sets
  for (int8_t iDrain = 0; driverIndex < pumpDriver.size(); ++iDrain) 
  {
    wellDrains.push_back(FluidicPump(&(pumpDriver[driverIndex]), pumpIndex, DRAIN_PUMP_VOLTAGE));

    Serial.print("Drain ");
    wellDrains.back().print();
    Serial.println();

    NEXT_PUMP
  }

#undef NEXT_PUMP


  // Initialize I/O pins -- N.B. this must be done *after* Wire.begin() because the digital
  // programmable I/O uses an I2C-based port expander module.
  if (digital_programmables.init()) {
    Serial.println();
  } else {
    Serial.println("ERROR:  Failed to initialize digital I/O pins.");
  }

  // Set latch mode for all outputs for current overprotection
  digital_programmables.setLatch();
  digital_outputs.setLatch();

  // Setup digital output for all fluidic channels
  fluidics.reserve(NUM_DOUT + NUM_DIO);
  for (uint8_t iSupply = 0, channel = 0; iSupply < NUM_FLUIDS && iSupply < supplyPumps.size(); ++iSupply) {
    for (uint8_t iDrain = 0; iDrain < wellDrains.size(); ++iDrain, ++channel) 
    {
      fluidics.push_back(FluidicChannel(&(supplyPumps[iSupply]), &(wellDrains[iDrain]), channel, iDrain));
      fluidics.back().reset();

      Serial.print("Fluidic ");
      Serial.print(channel);
      Serial.print(": ");
      fluidics.back().print();
      Serial.println();
    }
  }
  Serial.print(fluidics.size());
  Serial.println(" valves expected.\n");
  
  // Add fluidic channels to the list served by their associated pumps and drains
  for (size_t channel = 0; channel < fluidics.size(); ++channel) {
    fluidics[channel].supply().addChannel(&( fluidics[channel] ));
    fluidics[channel].drain() .addChannel(&( fluidics[channel] ));
  }
   
  analog_out.write(0, 0.0);

  Serial.println(SKETCH_NAME ":  Ready.");
  Serial.println();
}


/**
  @brief  Convert well:fluid indexing to an effective channel number out of all available digital 
  lines.
  @retval - A pointer to a FluidicChannel in the fluidics vector if vaild, or null otherwise.
**/
FluidicChannel* getFluidics( int8_t   well      //!< Well index in the range of 0 to wellDrains.size() - 1
                           , int8_t   fluid     //!< Liquid type selector, starting from 'a' for the first type and up to 'a' + NUM_FLUIDS
                           ) 
{
  int8_t            channelIndex  = well + static_cast<int8_t>(wellDrains.size()) * (fluid - 'a');
  if (channelIndex < 0 || static_cast<size_t>(channelIndex) >= fluidics.size()
    || well >= wellDrains.size())
  {
    Serial.print("ERROR:  Invalid well number and/or fluid type combination ");
    Serial.print(well);
    Serial.println(static_cast<char>(fluid));
    return (FluidicChannel*) 0;
  }

  FluidicChannel&   fluidic       = fluidics[channelIndex];
  if (fluidic.well() != well || fluidic.supply().fluid() != fluid) 
  {
    Serial.print("ERROR:  Invalid well number and/or fluid type combination ");
    Serial.print(well);
    Serial.print(static_cast<char>(fluid));
    Serial.print(" -- channel ");
    Serial.print(channelIndex);
    Serial.print(" corresponds to ");
    Serial.print(fluidic.well());
    Serial.println(fluidic.supply().fluid());

    return (FluidicChannel*) 0;
  }

  return &fluidic;
}


/**
  @brief Print the list of connected devices and any associated calibration constants.
**/
bool describe()
{
  Serial.print(SKETCH_NAME);
  Serial.print(": sextant ");
  Serial.print(sextantID);
  Serial.println(" Arduino");

  Serial.print(SENSORS_PER_FLUID);
  Serial.println(" sensor(s) per fluid type");

  for (size_t iChannel = 0; iChannel < fluidics.size(); ++iChannel) 
  {
    const FluidicChannel&   channel = fluidics[iChannel];

    Serial.print("Fluidic ");
    Serial.print(channel.label());
    Serial.print(": flow_status=");
    printStatus(channel.flowStatus());
    //Serial.print(", exec_time_us=");
    //Serial.print(channel.executionTime(), DISPLAY_DIGITS);
    //Serial.print(", trail_volume_ul=");
    //Serial.print(channel.trailingVolume(), DISPLAY_DIGITS);

    Serial.println();
  }

  return true;
}

//! Turns off all devices.
void stopAllDevices()
{
  for (size_t channel = 0; channel < fluidics.size(); ++channel) {
    fluidics[channel].close();
  }

  for (size_t pump = 0; pump < supplyPumps.size(); ++pump) {
    supplyPumps[pump].off();
  }

  for (size_t pump = 0; pump < wellDrains.size(); ++pump) {
    wellDrains[pump].off();
  }
}


//=================================================================================================


/**
 Configure order of channels to flow, given that we can turn on all pumps simultaneously but want
 to avoid competition of flow between channels that share the same drain. This means that in each
 round we can flow a certain set of channels and the number of rounds is the number of drains.
 @param  selectedFluid  - If provided (nonzero), restricts the considered fluidic channels to those 
 matching this fluid type.
 */
std::vector<std::vector<FluidicChannel*> > allChannels(int8_t selectedFluid)
{
  std::vector<std::vector<FluidicChannel*> >  channelSets(wellDrains.size());

  // Loop through supply pumps and assign their channels to a set without a conflicting drain use
  for (size_t fluid = 0, setOffset = 0; fluid < supplyPumps.size(); ++fluid) {
    if (selectedFluid >= 0 && fluid != selectedFluid)
      continue;

    FluidicPump&      pump        = supplyPumps[fluid];
    for (size_t iSet = setOffset, iChannel = 0; iChannel < pump.numberOfChannels(); ++iChannel, ++iSet) {
      channelSets[iSet % channelSets.size()].push_back(pump.channel(iChannel));
    }
    // Offset the next assignments by one drain so that no set has multiple channels with the same drain
    ++setOffset;
  }

  return channelSets;
}

/**
  @brief  Flush a given volume of liquid through each fluidic channel. Fluidic set are sequentially
  turned on and off for flushing, restricted to one fluid type per set.
  @param  targetVolume  - The volume in mL to flush through each channel.
  @param  selectedFluid - If provided (nonzero), restricts the considered fluidic channels to those 
  matching this fluid type.
  @retval               - True if steady liquid flow is achieved at the end of flushing each channel,
  and no device/state errors were encountered. False otherwise.
**/
bool flush(float targetVolume, int8_t selectedFluid)
{
  return sequentiallyFlowChannels("Flushing", allChannels(selectedFluid), targetVolume,
                                  PRE_FLUSH_VOLUME, MAX_FLUSH_TIME, 0, true);
}

/**
  @brief  Flush a given volume of liquid through each fluidic channel, and then turns on the drain
  only for a given duration. Fluidic set are sequentially turned on and off for flushing, restricted 
  to one fluid type per set.
  @param  targetVolume  - The volume in mL to flush through each channel.
  @param  duration      - Duration in microseconds for which to drain each fluidic set.
  @param  selectedFluid - If provided (nonzero), restricts the considered fluidic channels to those 
  matching this fluid type.
  @retval               - True if steady liquid flow is achieved at the end of flushing each channel,
  and no device/state errors were encountered. False otherwise.
**/
bool prime(float targetVolume, unsigned long duration, int8_t selectedFluid)
{
  return sequentiallyFlowChannels("Priming", allChannels(selectedFluid), targetVolume, 0., 
                                  MAX_FLUSH_TIME, duration);
}

/**
  @brief  Drains all fluidic channels by opening all fluid valves and turning on pumps, for a given
  duration of time.
  @param  duration      - Duration in microseconds for which to drain each fluidic set.
  @param  selectedFluid - If provided (nonzero), restricts the considered fluidic channels to those 
  matching this fluid type.
  @retval               - True if all channels were completed in the clearing procedure, false otherwise.
**/
bool purge(unsigned long duration, int8_t selectedFluid)
{
  return sequentiallyFlowChannels("Purging", allChannels(selectedFluid), 0., 0., duration, false);
}

/**
  @brief  Measures the flow status of each channel and stores them as will be reported by describe().
  @param  selectedFluid - If provided (nonzero), restricts the considered fluidic channels to those 
  matching this fluid type.
  @retval               - True if each channel has steady liquid flow, and no device/state errors were 
  encountered. False otherwise.
**/
bool measure(int8_t selectedFluid)
{
  // Require that all sensors are responding to measurement requests
  if (!startFlowMeasurement()) {
    return false;
  }

  // Loop through all selected fluidic channels
  bool                allSetsGood = true;
  for (size_t iChannel = 0; iChannel < fluidics.size(); ++iChannel) {
    FluidicChannel&   fluidic     = fluidics[iChannel];
    if (selectedFluid >= 0 && fluidic.supply().fluid() != 'a' + selectedFluid)
      continue;
    
    // Start flowing channel
    if ( ! fluidic.sensor().initializeSampling()
      || ! fluidic.open()
      || ! fluidic.supply().on()
      || ! fluidic.drain().on()
      ) {
      allSetsGood     = false;
      break;
    }
    delayMicroseconds(PRE_MEASURE_TIME);

    // Check if sensors corresponding for other fluids have flow, which may indicate incorrect assignment
    for (size_t iSupply = 0; iSupply < supplyPumps.size(); ++iSupply) {
      FluidicPump&    supply        = supplyPumps[iSupply];
      if (supply.fluid() == fluidic.supply().fluid()) continue;

      const std::vector<SensirionLF*>&  sensors = supply.flowSensors();
      for (size_t iSensor = 0; iSensor < sensors.size(); ++iSensor) {
        if (sensors[iSensor]->initializeSampling(READ_RETRIES) < 1) {
          Serial.print("WARNING:  Failed to read sample from flow sensor 0x");
          Serial.println(sensors[iSensor]->getPort(), HEX);
        }
        else if (sensors[iSensor]->getFlowRate() > FLOW_THRESHOLD) {
          Serial.print("ERROR:  Flow sensor 0x");
          Serial.print(sensors[iSensor]->getPort(), HEX);
          Serial.print(" for supply pump 0x");
          Serial.print(supply.port(), HEX);
          Serial.print(" has nonzero flow ");
          Serial.print(sensors[iSensor]->getFlowRate(), DISPLAY_DIGITS);
          Serial.print("uL/s while measuring flow for supply pump 0x");
          Serial.println(fluidic.supply().port(), HEX);
        }
        //else {
        //  Serial.print("Flow sensor 0x");
        //  Serial.print(sensors[iSensor]->getPort(), HEX);
        //  Serial.print(" for supply pump 0x");
        //  Serial.print(supply.port(), HEX);
        //  Serial.print(" has flow ");
        //  Serial.print(sensors[iSensor]->getFlowRate(), DISPLAY_DIGITS);
        //  Serial.print("uL/s while measuring flow for supply pump 0x");
        //  Serial.println(fluidic.supply().port(), HEX);
        //}
      }
    }
    
    // Reset statistics and measure flow for a fixed duration
    fluidic.sensor().resetFlowStatistics();

    float             channelVolume = 0;
    unsigned long     startTime     = micros();
    float             maxVolume     = 0.;
    do {
      // Read out flow at an approximately saturated rate from all sensors
      delayMicroseconds(CHIP_MEASUREMENT_INTERVAL);

      bool            allBad;
      float           channelVolume   = fluidic.sensor().accumulateFlowStatistics(allBad);
      maxVolume       = max(maxVolume, channelVolume);

      int8_t          abortState  = checkUserAbort();
      if (abortState) return abortState;
    } while (micros() - startTime < FLOW_CHECK_TIME);

    // Close channel
    fluidic.close();
    fluidic.supply().off();
    fluidic.drain().off();

    // Decide flow status this fluidic channel
    fluidic.sensor().calculateFlowState();
    fluidic.sensor().printMeasurementIssues();

    Serial.print("Fluidic ");
    Serial.print(fluidic.label());
    Serial.print(": flow_status=");
    printStatus(fluidic.flowStatus());
    Serial.println();
  }

  return stopFlowMeasurement() && allSetsGood;
}

/**
  @brief Dispense the requested amount of fluid from the correspondingly indicated fluidic channel.
**/
bool dispense(std::vector<Dispensation>& request)
{
  for (size_t iSensor = 0; iSensor < flowSensor.size(); ++iSensor) {
    if (!flowSensor[iSensor].isInMeasurementMode()) {
      Serial.println("Flow sensors must be in continuous measurement mode -- issue the `start` command first.");
      return false;
    }
  }

  //Serial.print(request.size());
  //Serial.println(" delivery request(s).");
  //Serial.println("");

  //float                 flowRate[MAX_RECORD];       // uL/ms
  //unsigned long         duration[MAX_RECORD];       // microseconds
  bool                  success     = true;

  // Loop over dispensation requests
  for (size_t iReq = 0; iReq < request.size(); ++iReq)
  {
    SensorSet&          sensor      = request[iReq]->sensor();
    //if (sensor.status() != FlowStatus::SteadyFlow && sensor.status() != FlowStatus::Undetermined) {
    //  Serial.print("ERROR:  Cannot dispense when sensor set [");
    //  sensor.print();
    //  Serial.print("] has problematic status = ");
    //  print(sensor.status());
    //  Serial.println("");
    //  return false;
    //}

    Serial.print("Dispensing ");
    Serial.print(request[iReq].requested, DISPLAY_DIGITS);
    Serial.print("uL via valve at digital ");
    if (request[iReq]->isInputOutput())   Serial.print("I/O ");
    else                                  Serial.print("output ");
    Serial.print(request[iReq]->pinNumber());
    Serial.println("...");

    // Start pump and open valve 
    if (!request[iReq]->supply().on()) {
      Serial.print("ERROR:  Failed to turn on ");
      request[iReq]->supply().print();
      Serial.println();
      return false;
    }
    request[iReq]->open();

    // Reset volume tracking
    sensor.initializeSampling();
    
    // Accumulate flow volume until target is achieved
    unsigned long       startTime   = micros();
    unsigned long       totalTime   = 0;
    float               projVolume, volume;
    do {
      // Read out flow at an approximately saturated rate
      delayMicroseconds(CHIP_MEASUREMENT_INTERVAL);

      volume            = sensor.readFlow(projVolume);
      totalTime         = micros() - startTime;
      if (totalTime > MAX_DISPENSE_TIME) {
        Serial.print("ERROR:  Accumulated flow is only ");
        Serial.print(volume, DISPLAY_DIGITS);
        Serial.print(" uL after a maximal duration of ");
        Serial.print(totalTime / 1000000.);
        Serial.println("s");
        break;
      }
    } while (volume + projVolume / 2 < request[iReq].requested);

    // Store the accumulated volume
    request[iReq].delivered = volume;

    // Close valve and turn off pump
    request[iReq]->close();
    if (!request[iReq]->supply().off()) {
      Serial.print("ERROR:  Failed to turn off ");
      request[iReq]->supply().print();
      Serial.println();
      return false;
    }

    // Report amount delivered
    if (fabs(request[iReq].delivered - request[iReq].requested) > MAX_DEVIATION * request[iReq].requested) {
      success         = false;
      Serial.print("ERROR:  Delivered volume ");
      Serial.print(request[iReq].delivered, DISPLAY_DIGITS);
      Serial.print("uL too different from requested volume ");
      Serial.print(request[iReq].requested, DISPLAY_DIGITS);
    }
    else {
      Serial.print("SUCCESS:  Requested ");
      Serial.print(request[iReq].requested, DISPLAY_DIGITS);
      Serial.print("uL, delivered ");
      Serial.print(request[iReq].delivered, DISPLAY_DIGITS);
    }
    Serial.print("uL in ");
    Serial.print(totalTime / 1000.);
    Serial.println("ms");
  } // end loop over dispensation requests

  return success;
}


//=================================================================================================

bool endsWith(const char* str, const char* suffix) {
  size_t len_str = std::strlen(str);
  size_t len_suffix = std::strlen(suffix);

  if (len_str < len_suffix) return false;
  return std::strcmp(str + len_str - len_suffix, suffix) == 0;
}

/**
  @brief  Read characters from the serial port and store in the command output variable, until
  whitespace or end of input is encountered.
  @param  command     - Output array where the read characters will be stored, as a null-terminated
  string.
  @param  maxLength   - Maximum number of characters to read. The command output array must have at
  least maxLength + 1 length (1 additional null character for string termination).
  @retval             - The number of characters read.
**/
int readWord(char* command, const size_t maxLength)
{
  size_t                numRead = 0;
  for (; Serial.available() > 0 && numRead < maxLength && Serial.peek() != '='; ++numRead)
  {
    int                 input = Serial.read();
    if (input == 0 || std::isspace(input)) {
      while (Serial.available() && std::isspace(Serial.peek()))
        Serial.read();
      break;
    }
    command[numRead]    = static_cast<char>(input);
  }

  command[numRead]      = 0;
  return numRead;
}

int readState() 
{
  static const size_t   MAX_STATE = 10;
  char                  state[MAX_STATE + 1];
  if (!readWord(state, MAX_STATE))
    return -1;

  if (std::strcmp(state, "on") == 0)
    return 1;
  if (std::strcmp(state, "off") == 0)
    return 0;

  Serial.print("ERROR:  Invalid state specifier '");
  Serial.print(state);
  Serial.println("', should be 'on' or 'off'.");
  return -1;
}

/**
  @brief  Read a volume specification in the format x[uL|mL] where x is a positive number.
  @retval  - The specified volume converted to uL, or a nonpositive number if invalid.
**/
float readVolume()
{
  float     volume      = Serial.parseFloat(LookaheadMode::SKIP_WHITESPACE, '_');

  if (volume <= 0) {
    Serial.print("ERROR:  Invalid volume ");
    Serial.print(volume);
    Serial.println(". Should be a positive number.");
    while (Serial.available() && Serial.read() != '\n')
      ;
    return -1;
  }

  static const size_t   MAX_UNITS = 10;
  char      units[MAX_UNITS + 1];
  if (!readWord(units, MAX_UNITS)) {
    Serial.println("ERROR:  Missing unit specifier for volume. Should be uL or mL.");
    while (Serial.available() && Serial.read() != '\n')
      ;
    return -2;
  }

  if (std::strcmp(units, "uL") == 0 || std::strcmp(units, "ul") == 0) {
    // Already in uL
  }
  else if (std::strcmp(units, "mL") == 0 || std::strcmp(units, "ml") == 0) {
    volume *= 1000;
  }
  else {
    Serial.print("ERROR:  Invalid unit specifier '");
    Serial.print(units);
    Serial.println("' for volume. Should be uL or mL instead.");
    while (Serial.available() && Serial.read() != '\n')
      ;
    return -3;
  }

  return volume;
}

/**
@brief  Read a positive floating point number.
@retval  - The specified volume converted to uL, or a nonpositive number if invalid.
**/
float readNumber()
{
  float     number      = Serial.parseFloat(LookaheadMode::SKIP_WHITESPACE, '_');

  if (number <= 0) {
    Serial.print("ERROR:  Invalid number ");
    Serial.print(number);
    Serial.println(". Should be positive.");
    while (Serial.available() && Serial.read() != '\n')
      ;
    return -1;
  }

  return number;
}

/**
  @brief  Read an optional fluid type specification in the format of a single character ('a', 'b', ...).
  @retval  - The specified fluid type converted to an integer index, -1 if no fluid was specified, or -2 if the fluid specification was invalid.
**/
int8_t readFluidType()
{
  while (Serial.available() && std::isspace(Serial.peek()))
    Serial.read();
  
  if (!Serial.available())
    return -1;

  int       fluid       = Serial.read() - 'a';
  if (fluid < 0 || fluid >= static_cast<int>(fluidics.size())) {
    Serial.print("ERROR:  Invalid fluid type specifier '");
    Serial.print(char('a' + fluid));
    Serial.print("'. Should be in the range 'a' to '");
    Serial.print(char('a' + fluidics.size()));
    Serial.println(".");
    while (Serial.available() && Serial.read() != '\n')
      ;
    return -2;
  }

  return fluid;
}

/**
  @brief  Read a duration specification in the format x[us|ms|sec|min] where x is a positive number.
  @retval  - The specified volume converted to us, or zero if invalid.
**/
unsigned long readDuration()
{
  double    duration      = Serial.parseFloat(LookaheadMode::SKIP_WHITESPACE, '_');

  if (duration <= 0) {
    Serial.print("ERROR:  Invalid duration ");
    Serial.print(duration);
    Serial.println(". Should be a positive number.");
    while (Serial.available() && Serial.read() != '\n')
      ;
    return 0;
  }

  static const size_t     MAX_UNITS = 10;
  char      units[MAX_UNITS + 1];
  if (!readWord(units, MAX_UNITS)) {
    Serial.println("ERROR:  Missing unit specifier for duration. Should be us, ms, sec, or min.");
    while (Serial.available() && Serial.read() != '\n')
      ;
    return 0;
  }

  if (std::strcmp(units, "us") == 0) {
    // Already in us
  }
  else if (std::strcmp(units, "ms") == 0) {
    duration             *= 1e3;
  }
  else if (std::strcmp(units, "sec") == 0) {
    duration             *= 1e6;
  }
  else if (std::strcmp(units, "min") == 0) {
    duration             *= 60e6;
  }
  else {
    Serial.print("ERROR:  Invalid unit specifier '");
    Serial.print(units);
    Serial.println("' for duration. Should be us, ms, sec, or min.");
    while (Serial.available() && Serial.read() != '\n')
      ;
    return 0;
  }

  return static_cast<unsigned long>(duration);
}

/**
  @brief  Print the value of a given setting in Python 3 format where an underscore can be used to
  indicate digit groupings.
**/
void printPythonNumber(const char* name, unsigned long value, const char* units, const char* description)
{
  String            duration(value);
  Serial.print("  ");
  Serial.print(name);
  Serial.print("=");

  unsigned int      prefix      = duration.length() % 3;
  for (unsigned int index = 0; index < prefix; ++index) {
    Serial.print(duration[index]);
  }

  unsigned int      num_groups  = duration.length() / 3;
  for (unsigned int group = 0, index = prefix; group < num_groups; ++group) {
    if (index)      Serial.print("_");
    for (unsigned int digit = 0; digit < 3; ++digit, ++index) {
      Serial.print(duration[index]);
    }
  }

  Serial.print(units);
  Serial.print("   # ");
  Serial.println(description);
}

void printPythonNumber(const char* name, float value, const char* units, const char* description)
{
  Serial.print("  ");
  Serial.print(name);
  Serial.print("=");
  Serial.print(value, 2);
  Serial.print(units);
  Serial.print("   # ");
  Serial.println(description);
}

/**
  @brief  Read a fluidic channel specification in the format nx=y where n is the well number, x
  is the fluid type, and y is a configurable quantity.
  @retval  - The located fluidic channel, if valid. Null otherwise.
**/
FluidicChannel* readFluidic(const char* quantity, const char* description, bool require_setting = true)
{
  while (Serial.available() && std::isspace(Serial.peek()))
    Serial.read();

  long              well        = Serial.available() ? Serial.parseInt(LookaheadMode::SKIP_NONE) : -1;
  int               fluid       = Serial.available() ? Serial.read() : -1;

  // Parse channel specification
  if (well < 0 || fluid < 0 || (require_setting && Serial.read() != '=')) 
  {
    Serial.print("ERROR:  Invalid format for fluidic channel. Should be nx=");
    Serial.print(quantity);
    Serial.print(" where n is the well number, x is the fluid type, and ");
    Serial.print(quantity);
    Serial.print(" is ");
    Serial.println(description);
    return 0;
  }

  return getFluidics(well, fluid);
}

/**
  @brief turns on vibration motor num_buzz times for duration(ms) with pause(ms)
**/
bool buzz_state(bool on)
{
  if (on) { analog_out.write(0, BUZZ_VOLTAGE); }
  else    { analog_out.write(0, 0.0); }

  return true;
}

/**
  @brief turns on vibration motor num_buzz times for duration(ms) with pause(ms)
**/
bool buzz(long num_buzz, long duration, long pause)
{
  // Basic validation checks
  if (num_buzz <= 0 || duration <= 0 || pause < 0) {
    Serial.println("ERROR: Invalid buzz command format or parameters. Should be 'buzz num_buzz duration pause' where num_buzz > 0, duration > 0, and pause >= 0.");
    return false;
  }

  for (long i = 0; i < num_buzz; ++i)
  {
    // Pause in between pulses
    if (i)  delay(pause);

    analog_out.write(0, BUZZ_VOLTAGE);
    delay(duration);
    analog_out.write(0, 0.0);
  }
  
  Serial.print("Buzzed ");
  Serial.print(num_buzz);
  Serial.print(" times for ");
  Serial.print(duration);
  Serial.print(" ms at ");
  Serial.print(pause);
  Serial.println(" ms intervals.");

  return true;
}

/**
  @brief  Parse user commands and set task state for execution.

 Automatically called at the end of loop() when there is serial data available in the buffer.
 See https://www.arduino.cc/reference/en/language/functions/communication/serial/serialevent/
**/
void loop()
{
  // Read the next command, up to a space or null character
  static const size_t   MAX_COMMAND = 10;
  char                  command[MAX_COMMAND + 1];
  if (!readWord(command, MAX_COMMAND))  return;
  Serial.print(command);
  Serial.println(":ok");


  // Parse commands and any required arguments
  bool                  success     = true;
  if (std::strcmp(command, "config") == 0)
  {
    while (Serial.available() && std::isspace(Serial.peek()))
        Serial.read();

    if (!Serial.available()) {
      printPythonNumber("max_dispense_time", MAX_DISPENSE_TIME, "us", "Maximum amount of time a single dispense operation can take before giving up.");
      printPythonNumber("max_flush_time", MAX_FLUSH_TIME, "us", "Maximum amount of time for which flushing can be performed before giving up.");
      printPythonNumber("max_no_flow_time", MAX_NO_FLOW_TIME, "us", "Maximum amount of time during flushing that the flow can be consistently zero before giving up.");
      printPythonNumber("flow_check_time", FLOW_CHECK_TIME, "us", "Duration over which to monitor flow for flow state reports.");
      printPythonNumber("pre_measure_time", PRE_MEASURE_TIME, "us", "Duration to flow channels before starting a flow measurement.");
      printPythonNumber("pre_flush_volume", PRE_FLUSH_VOLUME / 1000, "mL", "Additional volume in mL for flushing the first channel for each fluid type");
      printPythonNumber("done_flush_factor", DONE_FLUSH_FACTOR, "", "Factor of target flush volume above which all channels should have finished flushing");
      printPythonNumber("max_flush_discrepancy", MAX_FLUSH_DISCREPANCY, "", "Fractional flushed volume below which to consider a channel as not flowing, relative to the highest-volume channel");

    }

    while (success && Serial.available())
    {
      // Parse setting name and value
      static const size_t   MAX_SETTING = 50;
      char              setting[MAX_SETTING + 1];
      if (!readWord(setting, MAX_SETTING)) {
        success         = false;
        break;
      }
      if (Serial.read() != '=') {
        Serial.print("ERROR:  Invalid format for configuration setting '");
        Serial.print(setting);
        Serial.println("'. Should be name=value where name is a configurable parameter and value is what it should be set to.");
        success         = false;
        break;
      }

      if (endsWith(setting, "_time")) {
        unsigned long   value       = readDuration();

        if (value <= 0) {
          success       = false;
          break;
        }
        else if (std::strcmp(setting, "max_dispense_time") == 0) {
          MAX_DISPENSE_TIME           = value;
        }
        else if (std::strcmp(setting, "max_flush_time") == 0) {
          MAX_FLUSH_TIME              = value;
        }
        else if (std::strcmp(setting, "max_no_flow_time") == 0) {
          MAX_NO_FLOW_TIME            = value;
        }
        else if (std::strcmp(setting, "flow_check_time") == 0) {
          FLOW_CHECK_TIME             = value;
        }
        else if (std::strcmp(setting, "pre_measure_time") == 0) {
          PRE_MEASURE_TIME            = value;
        }
        else {
          Serial.print("ERROR:  Unknown setting '");
          Serial.print(setting);
          Serial.println("' to configure.");
          success         = false;
          break;
        }

        Serial.print("SET  ");
        Serial.print(setting);
        Serial.print("=");
        Serial.print(value);
        Serial.println("us");
      }

      else if (endsWith(setting, "_volume")) {
        float           value         = readVolume();
        
        if (value <= 0) {
          success       = false;
          break;
        }
        else if (std::strcmp(setting, "pre_flush_volume") == 0) {
          PRE_FLUSH_VOLUME            = value;
        }
        else {
          Serial.print("ERROR:  Unknown setting '");
          Serial.print(setting);
          Serial.println("' to configure.");
          success         = false;
          break;
        }

        Serial.print("SET  ");
        Serial.print(setting);
        Serial.print("=");
        Serial.print(value / 1000);
        Serial.println("mL");
      }

      else {
        float           value         = readNumber();
        
        if (value <= 0) {
          success         = false;
          break;
        }
        else if (std::strcmp(setting, "done_flush_factor") == 0) {
          DONE_FLUSH_FACTOR           = value;
        }
        else if (std::strcmp(setting, "max_flush_discrepancy") == 0) {
          MAX_FLUSH_DISCREPANCY       = value;
        }
        else {
          Serial.print("ERROR:  Unknown setting '");
          Serial.print(setting);
          Serial.println("' to configure.");
          success         = false;
          break;
        }

        Serial.print("SET  ");
        Serial.print(setting);
        Serial.print("=");
        Serial.println(value);
      }

      // Discard line termination characters
      while (Serial.available() && std::isspace(Serial.peek()))
        Serial.read();
    }
  }

  else if (std::strcmp(command, "flush") == 0)
  {
    float               volume      = readVolume();
    int8_t              fluid       = readFluidType();
    success             = volume > 0 && fluid > -2 && flush(volume, fluid);
  }

  else if (std::strcmp(command, "prime") == 0)
  {
    float               volume      = readVolume();
    unsigned long       duration    = readDuration();
    int8_t              fluid       = readFluidType();
    success             = volume > 0 && duration > 0 && fluid > -2 && prime(volume, duration, fluid);
  }

  else if (std::strcmp(command, "purge") == 0)
  {
    unsigned long       duration    = readDuration();
    int8_t              fluid       = readFluidType();
    success             = duration > 0 && fluid > -2 && purge(duration, fluid);
  }

  else if (std::strcmp(command, "measure") == 0)
  {
    int8_t              fluid       = readFluidType();
    success             = fluid > -2 && measure(fluid);
  }

  else if (std::strcmp(command, "start") == 0)
  {
    for (size_t iSensor = 0; iSensor < flowSensor.size(); ++iSensor) {
      if (flowSensor[iSensor].isInMeasurementMode()) {
        Serial.print("WARNING:  Flow sensor 0x");
        Serial.print(flowSensor[iSensor].getPort(), HEX);
        Serial.println(" is already in continuous measurement mode.");
      }
      else if (flowSensor[iSensor].start_measurement()) {
        success         = false;
        Serial.print("ERROR:  Failed to set flow sensor 0x");
        Serial.print(flowSensor[iSensor].getPort(), HEX);
        Serial.println(" to continuous measurement mode.");
      }
    }
  }

  else if (std::strcmp(command, "stop") == 0)
  {
    for (size_t iSensor = 0; iSensor < flowSensor.size(); ++iSensor) {
      if (!flowSensor[iSensor].isInMeasurementMode()) {
        Serial.print("WARNING:  Flow sensor 0x");
        Serial.print(flowSensor[iSensor].getPort(), HEX);
        Serial.println(" is already powered down.");
      }
      else if (flowSensor[iSensor].stop_measurement()) {
        success         = false;
        Serial.print("ERROR:  Failed to stop flow sensor 0x");
        Serial.print(flowSensor[iSensor].getPort(), HEX);
        Serial.println(" continuous measurement mode.");
      }
    }
  }

  else if (std::strcmp(command, "fluidic") == 0)
  {
    FluidicChannel*   fluidic     = readFluidic("state", "on or off.", false);

    if (!fluidic) {
      success         = false;
    } 
    else if (!Serial.available() || std::isspace(Serial.peek())) 
    {
      Serial.print("  fluidic=");
      Serial.print(fluidic->well());
      Serial.print(fluidic->supply().fluid());
      Serial.print(" valve(");
      Serial.print(fluidic->pinType());
      Serial.print(fluidic->pinNumber());
      Serial.print(")=");
      Serial.print(fluidic->get() == 0 ? "OFF" : "ON");
      Serial.print(" supply(0x");
      Serial.print(fluidic->supply()->getAddress(), HEX);
      Serial.print(".");
      Serial.print(fluidic->supply().port(), HEX);
      Serial.print(")=");
      Serial.print(fluidic->supply().state() == 0 ? "OFF": "ON");
      Serial.print(" drain(0x");
      Serial.print(fluidic->drain()->getAddress(), HEX);
      Serial.print(".");
      Serial.print(fluidic->drain().port(), HEX);
      Serial.print(")=");
      Serial.print(fluidic->drain().state() == 0 ? "OFF" : "ON");
      Serial.println();
    }
    else {
      Serial.read();              // '='
      int             state       = readState();

      if (state < 0)  success     = false;
      else if (state) {
        fluidic->supply().on();
        fluidic->drain().on();
        fluidic->open();
        Serial.println(fluidic->get() ? "ON" : "OFF");
      }
      else {
        fluidic->supply().off();
        fluidic->drain().off();
        fluidic->close();
        Serial.println(fluidic->get() ? "ON" : "OFF");
      }
    }
  }

  else if (std::strcmp(command, "supply") == 0)
  {
    FluidicChannel*   fluidic     = readFluidic("state", "on or off.");
    if (!fluidic) {
      success         = false;
    } else {
      int             state       = readState();
      if (state < 0)  success     = false;
      else if (state) fluidic->supply().on();
      else            fluidic->supply().off();
    }
  }

  else if (std::strcmp(command, "drain") == 0)
  {
    FluidicChannel*   fluidic     = readFluidic("state", "on or off.");
    if (!fluidic) {
      success         = false;
    } else {
      int             state       = readState();
      if (state < 0)  success     = false;
      else if (state) fluidic->drain().on();
      else            fluidic->drain().off();
    }
  }

  else if (std::strcmp(command, "valve") == 0)
  {
    FluidicChannel*   fluidic     = readFluidic("state", "on or off.");
    if (!fluidic) {
      success         = false;
    } else {
      int             state       = readState();
      if (state < 0)  success     = false;
      else            fluidic->set(state);
    }
  }

  else if (std::strcmp(command, "give") == 0)
  {
    // Read list of fluid volume and channel requests
    std::vector<Dispensation>       request;
    while (success && Serial.available())
    {
      // Parse channel specification
      FluidicChannel*   fluidic     = readFluidic("vol", "a volume specification.");
      if (!fluidic) {
        success         = false;
        break;
      }
      float             volume      = readVolume();
      if (volume <= 0) {
        success         = false;
        break;
      }

      // Add a dispensation request to the list
      request.push_back(Dispensation(fluidic, volume));

      // Discard line termination characters
      while (Serial.available() && std::isspace(Serial.peek()))
        Serial.read();
    }

    if (request.empty()) {
      Serial.println("WARNING:  No valid fluidic channel dispensations specified.");
    }

    // Execute dispensation requests
    success             = success && dispense(request);
  }

  else if (std::strcmp(command, "describe") == 0)
  {
    success             = describe();
  }

  else if (std::strcmp(command, "hello") == 0)
  {
    Serial.print(SKETCH_NAME);
    Serial.print(": sextant ");
    Serial.print(sextantID);
    Serial.println(" Arduino");
  }
  
  else if (std::strcmp(command, "version") == 0)
  {
    Serial.println(SKETCH_NAME);
    Serial.println(SKETCH_VERSION);
    //Serial.println(ADD_QUOTES(GIT_BRANCH) ": " ADD_QUOTES(GIT_COMMIT));
  }

  else if (std::strcmp(command, "sextant") == 0)
  {
    long                id  = Serial.parseInt(LookaheadMode::SKIP_NONE);
    success             = writeSextantID(static_cast<char>(id));
  }

  else if (std::strcmp(command, "abort") == 0)
  {
    stopAllDevices();
  }

  else if (std::strcmp(command, "buzz_on") == 0)
  {
    success = buzz_state(true);
  }

  else if (std::strcmp(command, "buzz_off") == 0)
  {
    success = buzz_state(false);
  }

  else if (std::strcmp(command, "buzz") == 0)
  {
    // Read and discard any remaining characters from the previous command
    //while (Serial.available() && std::isspace(Serial.peek()))
    //    Serial.read();

    long num_buzz = Serial.available() ? Serial.parseInt(LookaheadMode::SKIP_WHITESPACE) : -1;
    long duration = Serial.available() ? Serial.parseInt(LookaheadMode::SKIP_WHITESPACE) : -1;
    long pause = Serial.available() ? Serial.parseInt(LookaheadMode::SKIP_WHITESPACE) : -1;
    success = buzz(num_buzz, duration, pause);
  }

  else
  {
    Serial.print(command);
    Serial.println(":NO_SUCH_COMMAND\n");
    while (Serial.available() && Serial.read() != '\n');
    return;
  }

  Serial.print(command);
  if (success) {
    Serial.println(":done\n");
  } else {
    Serial.println(":FAILED\n");
    while (Serial.available() && Serial.read() != '\n')
      ;
  }  
}

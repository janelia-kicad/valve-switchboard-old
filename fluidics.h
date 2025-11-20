#pragma once

#include <vector>
#include "sensirion-lf.h"
#include "mp6_highdriver4.h"
#include "ExpWeightedMovingStats.h"


// UGLY : the number of available pins are hardcoded here
static const int8_t       NUM_DOUT            = 8;            //!< Number of available digital output pins

// UGLY : reorder digital I/O pins so that the index follows the numbered pins on the device
static const int          IO_WRITE_PINS[]     = { IO_WRITE_CH_PIN_00, IO_WRITE_CH_PIN_01, IO_WRITE_CH_PIN_02, IO_WRITE_CH_PIN_03, IO_WRITE_CH_PIN_04, IO_WRITE_CH_PIN_05
                                                , IO_WRITE_CH_PIN_06, IO_WRITE_CH_PIN_07, IO_WRITE_CH_PIN_08, IO_WRITE_CH_PIN_09, IO_WRITE_CH_PIN_10, IO_WRITE_CH_PIN_11 };
static const int8_t       NUM_DIO             = sizeof(IO_WRITE_PINS) / sizeof(IO_WRITE_PINS[0]);

static const uint16_t     PUMP_FREQUENCY      = 300;          //!< Frequency of control signal for pumps
static const uint16_t     SUPPLY_PUMP_VOLTAGE = 100;          //!< Voltage setting for supply pumps
static const uint16_t     DRAIN_PUMP_VOLTAGE  = 250;          //!< Voltage setting for drain pumps

static const int          DISPLAY_DIGITS      = 2;            //!< Number of significant digits for floating point number displays

static const int          READ_RETRIES        = 3;            //!< Number of times to retry reading a sample from the sensor, before giving up.
static const int          RESET_RETRIES       = 1;            //!< Number of times to try resetting a sensor if samples cannot be read, before giving up.
static const int          REPORT_INTERVAL     = 1000;         //!< Number of steps in between accumulateFlowStatistics() reports.

static const float        MAX_SKIPS_FRAC      = 0.1;                          //!< Threshold in the fraction of skipped reads above which to consider a sensor as malfunctioning
static const float        WARN_SKIPS_FRAC     = 0.01;                         //!< Threshold in the fraction of skipped reads above which to print a warning
static const float        GOOD_ENOUGH_FRAC    = 0.5;                          //!< Threshold above which to consider a lower-responding sensor as ok, as a fraction of the maximal sensor reading
static const float        FLOW_THRESHOLD      = 0.01;                         //!< Threshold above which there is considered to be significantly nonzero flow, in uL/ms
static const size_t       FLOW_AVG_STEPS      = 20;                           //!< Approximate number of sensor readout steps (at max rate) for moving average of flow during flushing operations
static const double       FLOW_AVG_ALPHA      = 2.0 / (FLOW_AVG_STEPS + 1);   //!< Datum weighing factor for exponentially weighted moving average of flow
static const double       AVG_NEGLIGIBLE      = FLOW_AVG_ALPHA * std::pow(1 - static_cast<float>(FLOW_AVG_ALPHA), FLOW_AVG_STEPS);  //!< Threshold below which a binary-valued variable is considered to have essentially zero exponentially weighted moving average
static const double       VAR_NEGLIGIBLE      = 0.1;                          //!< Standard deviation/mean ratio below which the flow rate is considered be stable


class FluidicChannel;     // forward declaration

enum FlowStatus   { Undetermined = -1, Unresponsive = 0, NoFlow, AbnormallyLow, AirInLine, HighVariance, HighFlow, SteadyFlow, DegradedReadout };
void printStatus(FlowStatus status);


/***************************************************************************************************
  @class SensorSet
  @brief Set of sensors for measurement of a single fluid channel with redundancy
***************************************************************************************************/
class SensorSet
{
protected:
  std::vector<SensirionLF*>               sensors;
  
  unsigned int                            numSteps;
  std::vector<unsigned int>               numSkips;
  std::vector<unsigned long>              startNoFlow;
  std::vector<float>                      minInterval;
  std::vector<float>                      maxInterval;

  std::vector<FlowStatus>                 sensorStatus;
  std::vector<double>                     flowAverage;
  std::vector<double>                     flowStdDev;
  std::vector<ExpWeightedMovingStats>     flowRate;
  std::vector<ExpWeightedMovingStats>     highFlow;
  std::vector<ExpWeightedMovingStats>     airInLine;

  bool                                    hasHighRange;
  bool                                    hasLowRange;
  FlowStatus                              setStatus;

public:
  SensorSet() : numSteps(0), hasHighRange(false), hasLowRange(false), setStatus(FlowStatus::Undetermined) { }

  void        print(bool verbose = true)  const;
  uint8_t     size()                      const { return static_cast<uint8_t>(sensors.size()); }
  FlowStatus  status()                    const { return setStatus; }
  bool        add(SensirionLF* sensor);
  
  //! Reset volume tracking for each sensor and take an initial measurement
  bool        initializeSampling(uint8_t retries = READ_RETRIES, uint8_t resets = 0, unsigned long retryDelay = 1);
  bool        startFlowMeasurement(bool checkRead = true);  //!< Initiate readout mode for all sensors
  bool        stopFlowMeasurement();                        //!< Terminate readout mode for all sensors
  void        printMeasurementIssues();

  void        resetFlowStatistics();
  void        resetFlowState();
  float       accumulateFlowStatistics(bool& allBad, float targetVolume = 0, unsigned long maxNoFlowDur = 0, 
                                       const char* label = 0);
  void        printFlowStatistics(const char* label, float flushedVolume);
  FlowStatus  calculateFlowState(FlowStatus statusOverride = FlowStatus::Undetermined);

  float       readFlow(float& projectedVolume, uint8_t retries = READ_RETRIES);
};


/***************************************************************************************************
  @class FluidicPump
  @brief highdriver4 and pump index for controlling a single pump
***************************************************************************************************/
class FluidicPump
{
protected:
  highdriver4*                  driver;         //!< The driver chip that powers this pump
  uint8_t                       pump;           //!< The index of the pump as provided to the driver
  uint8_t                       onVoltage;      //!< Default driver voltage for turning this pump on

  char                          fluidType;
  std::vector<SensirionLF*>     sensors;
  std::vector<FluidicChannel*>  channels;

public:
  FluidicPump( highdriver4* driver
             , uint8_t      pump
             , uint8_t      onVoltage
             , char         fluidType = 0
             )
    : driver(driver)
    , pump(pump)
    , onVoltage(onVoltage)
    , fluidType(fluidType)
  { }

  void print(bool verbose = true) const;

  char              fluid()            const  { return fluidType;   }
  int               state()            const  { return driver->getPumpState(pump); }
  uint8_t           port()             const  { return pump; }
  highdriver4*      operator->()              { return  driver;     }
  highdriver4&      operator*()               { return *driver;     }
  uint8_t           numberOfChannels() const  { return static_cast<uint8_t>(channels.size()); }
  FluidicChannel*   channel(uint8_t channel);
  void              addChannel(FluidicChannel* channel) { channels.push_back(channel); }
  void              addSensor(SensirionLF* sensor)      { sensors.push_back(sensor);   }
  
  const std::vector<SensirionLF*>&    flowSensors()     { return sensors; }

  bool on(uint8_t voltage, bool verbose = true);
  bool on(bool verbose = true);
  bool off(bool verbose = true);

  /**
    @brief Set the state of all valves associated with this pump.
    @param state LOW or HIGH, as provided to digital_outputs.set() or digital_programmables.set()
  **/
  void setChannels(bool state);
};



/***************************************************************************************************
  @class FluidChannel
  @brief Sensor, pump, digital line and calibration constants for delivering fluid to one channel
***************************************************************************************************/
class FluidicChannel
{
protected:
  char              channelLabel[20];
  FluidicPump*      supplyPump;     //!< Pump for turning on/off liquid flow into this channel
  FluidicPump*      drainPump;      //!< Pump for draining liquid from this channel
  SensorSet         flowSensor;     //!< Set of sensors used to measure liquid flow in this channel

  bool              programmable;   //!< True if the control signal should be sent to a programmable I/O pin, false for a digital output pin
  bool              lastState;      //!< The state that the pin was last set to using this control
  int8_t            digitalPin;     //!< Pin number to control the valve associated with this channel
  uint8_t           wellIndex;      //!< Index of the well supplied by this channel

  float             execTime;       //!< Microseconds required for set() commands
  float             trailVolume;    //!< Excess volume of liquid dispensed after a valve close command is issued

public:
  FluidicChannel( FluidicPump*    supplyPump
                , FluidicPump*    drainPump
                , int8_t          digitalChannel    //!< Effective channel number out of all available digital lines
                , uint8_t         wellIndex
                );

  void print() const;

  FluidicPump&      supply()          const { return *supplyPump;   }
  FluidicPump&      drain()           const { return *drainPump;    }
  SensorSet&        sensor()                { return flowSensor;    }
  const SensorSet&  sensor()          const { return flowSensor;    }

  bool              isInputOutput()   const { return programmable;  }
  const char*       pinType()         const;
  int8_t            pinNumber()       const { return digitalPin;    }
  const char*       label()           const { return channelLabel;  }
  uint8_t           well()            const { return wellIndex;     }
  float             executionTime()   const { return execTime;      }
  float             trailingVolume()  const { return trailVolume;   }
  //! Liquid flow diagnosis according to the last flush or measure operation
  FlowStatus        flowStatus()      const { return sensor().status();  }

  /**
    @brief Reset the channel to an output low state.
  **/
  void reset();

  /**
    @brief Set the state of the digital channel associated with this object.
    @param state LOW or HIGH, as provided to digital_outputs.set() or digital_programmables.set()
  **/
  void set(bool state);

  bool open() { set(HIGH); return true; }
  bool close() { set(LOW); return true; }
  bool measured_open(bool verbose = true);
  bool measured_close(bool verbose = true);

  //! Returns the state of the digital channel associated with this object.
  int get() const;

  // Allow flushing function to set protected calibration info for this object
  friend bool flush(float, int8_t);
};



/***************************************************************************************************
  @class   Dispensation
  @brief   User requested dispensation volume info for a given channel
***************************************************************************************************/
class Dispensation
{
protected:
  FluidicChannel*   channel;    //!< Fluidic channel to control

public:
  const float       requested;  //!< Volume of fluid to be delivered
  float             delivered;  //!< Volume of fluid that has actually been delivered

public:
  Dispensation( FluidicChannel*   channel   //!< Fluidic channel to control
              , float             volume    //!< Fluid volume to be delivered
              )
    : channel(channel)
    , requested(volume)
    , delivered(0.)
  { }

  /**
    @brief  Returns true if this object addresses a valid fluidic control channel.
  **/
  operator bool() const {
    return channel != 0;
  }

  FluidicChannel& operator* ()       { return *channel; }
  FluidicChannel* operator->()       { return  channel; }
  FluidicChannel* operator->() const { return  channel; }
};


/***************************************************************************************************
  @class ExpWeightedMovingStats
  @brief Online algorithm for the exponentially weighted moving average and variance.
***************************************************************************************************/
#pragma once


class ExpWeightedMovingStats
{
protected:
  const double  alpha;
  const double  beta;
  double        avg;
  double        var;
  unsigned long numSamples;

public:
  ExpWeightedMovingStats(double alpha)
    : alpha(alpha)
    , beta(1 - alpha)
    , avg(0)
    , var(0)
    , numSamples(0)
  { }

  ExpWeightedMovingStats(const ExpWeightedMovingStats& ref)
    : alpha(ref.alpha)
    , beta(ref.beta)
    , avg(ref.avg)
    , var(ref.var)
    , numSamples(ref.numSamples)
  { }

  ExpWeightedMovingStats& operator=(const ExpWeightedMovingStats& rhs) 
  {
    const_cast<double&>(alpha)  = rhs.alpha;
    const_cast<double&>(beta)   = rhs.beta;
    avg         = rhs.avg;
    var         = rhs.var;
    numSamples  = rhs.numSamples;
  }

  void clear()
  {
    avg         = 0.;
    var         = 0.;
    numSamples  = 0;
  }

  /**
    @brief Adds a sample to the moving average. Assumes that all values are zero before the first
    sample is provided.
    @param value  Sample to add.

    https://en.wikipedia.org/wiki/Moving_average#Exponentially_weighted_moving_variance_and_standard_deviation
  **/
  void add(double value)
  {
    double  delta = value - avg;
    avg    += alpha * delta;
    var     = beta * (var + alpha * delta * delta);
    ++numSamples;
  }

  double average()  const { return avg; }
  double variance() const { return var; }
  double stdDev()   const { return std::sqrt(var); }
};


class IncrementalStats
{
protected:
  double        avg;
  double        var;
  unsigned long numSamples;

public:
  IncrementalStats()
    : avg(0)
    , var(0)
    , numSamples(0)
  { }

  void clear()
  {
    avg         = 0.;
    var         = 0.;
    numSamples  = 0;
  }

  /**
  @brief Adds a sample to the incrementally calculated statistics.
  @param value  Sample to add.

  https://en.wikipedia.org/wiki/Moving_average#Exponentially_weighted_moving_variance_and_standard_deviation
  **/
  void add(double value)
  {
    ++numSamples;

    double  delta = value - avg;
    avg    += delta / numSamples;
    var    += delta * (value - avg) / numSamples;
  }

  double average()  const { return avg; }
  double variance() const { return var; }
  double stdDev()   const { return std::sqrt(var); }
};


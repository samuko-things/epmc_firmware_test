#include "simple_pid_control.h"

SimplePID::SimplePID(int Kp, int Ki, int Kd, int loop_freq)
{
  reset();

  kp = Kp;
  ki = Ki;
  kd = Kd;
  loopFreq = loop_freq;

  kp_s = Kp;
  ki_s = Ki/loopFreq;
  kd_s = Kd * loopFreq / 100;
}

void SimplePID::setParameters(int Kp, int Ki, int Kd, int loop_freq)
{
  kp = Kp;
  ki = Ki;
  kd = Kd;
  loopFreq = loop_freq;

  kp_s = Kp;
  ki_s = Ki/loopFreq;
  kd_s = Kd * loopFreq / 100;
}

void SimplePID::setGains(int Kp, int Ki, int Kd)
{
  kp = Kp;
  ki = Ki;
  kd = Kd;

  kp_s = Kp;
  ki_s = Ki/loopFreq;
  kd_s = Kd * loopFreq / 100;
}

void SimplePID::setKp(int Kp)
{
  kp = Kp;
  kp_s = Kp;
}

void SimplePID::setKi(int Ki)
{
  ki = Ki;
  ki_s = Ki/loopFreq;
}

void SimplePID::setKd(int Kd)
{
  kd = Kd;
  kd_s = Kd * loopFreq / 100;
}

void SimplePID::setLoopFreq(int loop_freq)
{
  loopFreq = loop_freq;
}

int SimplePID::getLoopFreq()
{
  return loopFreq;
}


void SimplePID::begin()
{
  reset();
}

int SimplePID::compute(int32_t target, int32_t input)
{
  // p_error = target - input;

  // // d_error = -1 * (input - prevInput)*loopFreq;

  // // output = (kp * p_error) + i_term + (kd * d_error);
  // output = ((kp * p_error) - (kd * (input - prevInput)) + i_term) / loopFreq;

  // if (output >= outMax)
  //   output = outMax;
  // else if (output <= outMin)
  //   output = outMin;
  // else
  //   // i_term += ki * p_error / loopFreq;
  //   i_term += ki * p_error;

  // prevTarget = target;
  // prevInput = input;

  // return (int)output;

  int32_t error = target - input;
  int32_t d_input = input - prevInput;

  // --- integral candidate ---
  int64_t new_i = i_term + (int64_t)ki_s * error;

  // --- output ---
  int64_t out =
      (int64_t)kp_s * error
    + new_i
    - (int64_t)kd_s * d_input;

  // --- clamp ---
  if (out > outMax)
    out = outMax;
  else if (out < outMin)
    out = outMin;
  else
    i_term = new_i;   // anti-windup commit

  prevInput = input;
  prevTarget = target;

  return (int32_t)out;
}

void SimplePID::reset()
{
  output = 0;
  prevInput = 0;
  prevTarget = 0;
  i_term = 0;
}
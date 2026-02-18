#ifndef SIMPLE_PID_CONTROL_H
#define SIMPLE_PID_CONTROL_H
#include <Arduino.h>


class SimplePID {
  public:
    SimplePID(int Kp, int Ki, int Kd, int loop_freq=50);

    void setParameters(int Kp, int Ki, int Kd, int loop_freq=50);
    void setGains(int Kp, int Ki, int Kd);
    void setKp(int Kp);
    void setKi(int Ki);
    void setKd(int Kd);
    void setLoopFreq(int loop_freq);
    int getLoopFreq();
    void begin();
    void reset();
    int compute(int32_t target, int32_t actual);

  private:
    int32_t p_error, d_error, i_term, prevInput, prevTarget;
    uint64_t lastTime;
    int kp, ki, kd, loopFreq;
    int32_t kp_s, ki_s, kd_s;
    int32_t outMax=255, outMin=-255;
    int32_t output;
};

#endif

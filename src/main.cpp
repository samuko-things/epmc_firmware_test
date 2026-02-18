#include <Arduino.h>
#include "command_functions.h"
#include "serial_comm.h"
// #include "i2c_comm.h"

//---------------------------------------------------------------------------------------------
// Timing variables in esp_timer_get_timeeconds
// please do not adjust any of the values as it can affect important operations
// uint64_t serialCommTime, serialCommTimeInterval = 5000;
uint64_t sensorReadTime, sensorReadTimeInterval = 10000;
uint64_t pidTime, pidTimeInterval = 25000;

int32_t prev_count[num_of_motors];
//---------------------------------------------------------------------------------------------

void lpfInit()
{
  for (int i = 0; i < num_of_motors; i += 1)
  {
    lpf[i].setLoopFreq((int)(1000000/sensorReadTimeInterval));
    lpf[i].setCutOffFreq(1.0);
  }
}

void encoderInit()
{
  for (int i = 0; i < num_of_motors; i += 1)
  {
    encoder[i].begin();
  }
}

void pidInit()
{
  for (int i = 0; i < num_of_motors; i += 1)
  {
    pidMotor[i].setParameters(kp[i], ki[i], kd[i], (int)(1000000/pidTimeInterval));
    pidMotor[i].begin();
  }
}


void setup()
{
  // loadStoredParams();

  // Serial.begin(57600);
  Serial.begin(115200);
  // Serial.begin(460800);
  // Serial.begin(921600);
  // Serial.setTimeout(2);

  // Wire.begin(i2cAddress);
  // Wire.onReceive(onReceive);
  // Wire.onRequest(onRequest);

  analogWriteResolution(8); // 8 Bit resolution
  analogWriteFrequency(1000); // 1kHz
  // analogWriteFrequency(5000); // 5kHz
  // analogWriteFrequency(10000); // 10kHz
  // analogWriteFrequency(20000); // 20kHz

  encoderInit();
  pidInit();

  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, LOW);
  delay(1000);
  digitalWrite(LED_PIN, HIGH);
  delay(1000);
  digitalWrite(LED_PIN, LOW);

  // Initialize timing markers
  uint64_t now_us = esp_timer_get_time();
  sensorReadTime = now_us;
  pidTime = now_us;
  cmdVelTimeout = now_us;

}

void loop()
{
  uint64_t now_us = esp_timer_get_time();

  // Serial comm loop
  recieve_and_send_data();
  
  // // Velocity reading and filtering
  if ((now_us - sensorReadTime) >= sensorReadTimeInterval)
  {
    for (int i = 0; i < num_of_motors; i += 1)
    {
      int32_t current_count = encoder[i].getCount();
      count_per_loop[i] = (int)lpf[i].filter(current_count-prev_count[i]);
      prev_count[i] = current_count;
    }
    sensorReadTime = now_us;
  }

  // PID control loop
  if ((now_us - pidTime) >= pidTimeInterval)
  {
    if (pidMode)
    {
      for (int i = 0; i < num_of_motors; i += 1)
      { 
        // int32_t current_count = encoder[i].getCount();
        // count_per_loop[i] = current_count-prev_count[i];

        pid_pwm_out[i] = pidMotor[i].compute(target_count_per_loop[i], count_per_loop[i]);
        motor[i].sendPWM(pid_pwm_out[i]);

        // prev_count[i] = current_count;
      }
    }
    // else {
    //   for (int i = 0; i < num_of_motors; i += 1)
    //   {
    //     int32_t current_count = encoder[i].getCount();
    //     count_per_loop[i] = current_count-prev_count[i];
    //     prev_count[i] = current_count;
    //   }
    // }
    pidTime = now_us;
  }

  // stop motor if target is zero.
  if (abs(target_count_per_loop[0]) == 0 && abs(target_count_per_loop[1]) == 0 && abs(target_count_per_loop[2]) == 0 && abs(target_count_per_loop[3]) == 0)
  {
    if (pidMode == 1)
    {
        for (int i = 0; i < num_of_motors; i += 1)
        {
          target_count_per_loop[i] = 0;
          pidMotor[i].reset();
        }
        setPidModeFunc(0);
    }
  }
  else
  {
    if (pidMode == 0)
    {
      setPidModeFunc(1);
    }
  }

  // command timeout
  if (motor_is_commanded) {
    cmdVelTimeout = now_us;
    motor_is_commanded = false;
  }
  
  if (cmdVelTimeoutInterval > 0)
  {
    if ((now_us - cmdVelTimeout) >= cmdVelTimeoutInterval)
    {
      if (pidMode == 1) writeCountPerLoop(0, 0, 0, 0);
      else writePWM(0, 0, 0, 0);
    }
  }
}
#include <Arduino.h>
#include "driver/pcnt.h"

// motor 0 H-Bridge Connection
int IN1_0 = 26, IN2_0 = 27, EN_0 = 12;
// motor 1 H-Bridge Connection
int IN1_1 = 18, IN2_1 = 19, EN_1 = 23;
// motor 2 H-Bridge Connection
int IN1_2 = 33, IN2_2 = 25, EN_2 = 32;
// motor 3 H-Bridge Connection
int IN1_3 = 17, IN2_3 = 5, EN_3 = 16;

// motor 0 encoder connection
int enc0_A = 36, enc0_B = 39;
// motor 1 encoder connection
int enc1_A = 34, enc1_B = 35;
// motor 2 encoder connection
int enc2_A = 13, enc2_B = 14;
// motor 3 encoder connection
int enc3_A = 15, enc3_B = 4;

static const int32_t MAX_INT_RANGE = 32767;
static const int32_t MIN_INT_RANGE = -32768;
static const int32_t MAX_DELTA_COUNT_RANGE = 25000; // check PCNT Overflow

struct EncoderPCNT {
  pcnt_unit_t unit;
  int pulse_pin;
  int ctrl_pin;
};

struct EncoderState {
  int32_t prevCount;
  int32_t totalCount;
};

// Your encoder pins
EncoderPCNT encoders[4] = {
  {PCNT_UNIT_0, enc0_A, enc0_B},
  {PCNT_UNIT_1, enc1_A, enc1_B},
  {PCNT_UNIT_2, enc2_A, enc2_B},
  {PCNT_UNIT_3, enc3_A, enc3_B},
};

EncoderState encoderState[4];

void setup_pcnt(const EncoderPCNT &e)
{
  pcnt_config_t cfg = {};
  cfg.pulse_gpio_num = e.pulse_pin;
  cfg.ctrl_gpio_num  = e.ctrl_pin;
  cfg.channel        = PCNT_CHANNEL_0;
  cfg.unit           = e.unit;

  // Count on rising edge only (minimal)
  cfg.pos_mode = PCNT_COUNT_INC;
  cfg.neg_mode = PCNT_COUNT_DIS;

  // Direction control from ctrl pin
  cfg.lctrl_mode = PCNT_MODE_REVERSE;
  cfg.hctrl_mode = PCNT_MODE_KEEP;

  cfg.counter_h_lim = MAX_INT_RANGE;
  cfg.counter_l_lim = MIN_INT_RANGE;

  pcnt_unit_config(&cfg);

  // Optional glitch filter (very recommended)
  pcnt_set_filter_value(e.unit, 100); // ~1.25us
  pcnt_filter_enable(e.unit);

  pcnt_counter_pause(e.unit);
  pcnt_counter_clear(e.unit);
  pcnt_counter_resume(e.unit);
}

void update_encoder(EncoderState &e, pcnt_unit_t unit)
{
  int16_t currentCount16bit;
  pcnt_get_counter_value(unit, &currentCount16bit);

  int32_t currentCount  = (int32_t)currentCount16bit;

  int32_t deltaCount = currentCount - e.prevCount;

  if (abs(deltaCount) > MAX_DELTA_COUNT_RANGE) {
    if (deltaCount < 0){
      deltaCount =  MAX_INT_RANGE + deltaCount;
    }
    else if (deltaCount > 0){
      deltaCount =  MIN_INT_RANGE + deltaCount;
    }
  }

  e.totalCount += deltaCount;
  e.prevCount = currentCount;

  Serial.print("delta: ");
  Serial.print(deltaCount);
  Serial.print("   ");

}

void setup() {
  Serial.begin(115200);

  for (int i = 0; i < 4; i++) {
    pinMode(encoders[i].pulse_pin, INPUT_PULLUP);
    pinMode(encoders[i].ctrl_pin, INPUT_PULLUP);
    setup_pcnt(encoders[i]);
  }

  Serial.println("PCNT encoder demo started");
}

void loop() {
  for (int i = 0; i < 4; i++) {
    update_encoder(encoderState[i], encoders[i].unit);
    Serial.print("M");
    Serial.print(i);
    Serial.print(": ");
    Serial.print(encoderState[i].totalCount);
    Serial.print("   ");
  }
  Serial.println();

  delay(150);
}




// #include <Arduino.h>
// #include "encoder_setup_pcnt.h"
// #include "l298n_motor_control.h"
// #include "simple_pid_control.h"

// //--------------------------------------------------
// // motor 0 H-Bridge Connection
// int IN1_0 = 5, IN2_0 = 17;
// // motor 1 H-Bridge Connection
// int IN1_1 = 19, IN2_1 = 18;
// // motor 2 H-Bridge Connection
// int IN1_3 = 26, IN2_3 = 27;
// // motor 3 H-Bridge Connection
// int IN1_2 = 33, IN2_2 = 25;

// MotorControl motor[4] = {
//   MotorControl(IN1_0, IN2_0), // motor 0
//   MotorControl(IN1_1, IN2_1), // motor 1
//   MotorControl(IN1_2, IN2_2), // motor 2
//   MotorControl(IN1_3, IN2_3), // motor 3
// };


// // motor 0 encoder connection
// int enc0_B = 15, enc0_A = 4;
// // motor 1 encoder connection
// int enc1_B = 35, enc1_A = 34;
// // motor 2 encoder connection
// int enc2_B = 13, enc2_A = 14;
// // motor 3 encoder connection
// int enc3_B = 39, enc3_A = 36;
// //------------------------------------------------------------------------

// double enc_ppr[4]={
//   494.0, // motor 0 encoder pulse per revolution parameter
//   494.0, // motor 1 encoder pulse per revolution parameter
//   494.0, // motor 2 encoder pulse per revolution parameter
//   494.0 // motor 3 encoder pulse per revolution parameter
// };

// QuadEncoderPCNT encoder[4] = {
//   QuadEncoderPCNT(enc0_A, enc0_B, enc_ppr[0], PCNT_UNIT_0), // motor 0 encoder connection
//   QuadEncoderPCNT(enc1_A, enc1_B, enc_ppr[1], PCNT_UNIT_1), // motor 1 encoder connection
//   QuadEncoderPCNT(enc2_A, enc2_B, enc_ppr[2], PCNT_UNIT_2), // motor 2 encoder connection
//   QuadEncoderPCNT(enc3_A, enc3_B, enc_ppr[3], PCNT_UNIT_3) // motor 3 encoder connection
// };


// int Kp = 400;
// int Kd = 0;
// int Ki = 0;
// int Ko = 50;

// SimplePID pidMotor[4] = {
//   SimplePID(Kp, Ki, Kd, Ko),
//   SimplePID(Kp, Ki, Kd, Ko),
//   SimplePID(Kp, Ki, Kd, Ko),
//   SimplePID(Kp, Ki, Kd, Ko),
// };


// uint64_t pidTime, pidTimeInterval = 50000;
// uint64_t sensorReadTime, sensorReadTimeInterval = 150000;

// int pid_out = 0;

// int32_t target_count_change = 25; //494
// int32_t prev_count = 0;
// int32_t count_change = 0;


// void setup() {
//   Serial.begin(115200);

//   for (int i = 0; i < 4; i++) {
//     pidMotor[i].begin();
//   }

//   for (int i = 0; i < 4; i++) {
//     encoder[i].begin();
//   }

//   for (int i = 0; i < 4; i++) {
//     motor[i].sendPWM(pid_out);
//   }

//   Serial.println("PCNT encoder demo started");

//   // Initialize timing markers
//   uint64_t now_us = esp_timer_get_time();
//   sensorReadTime = now_us;
//   pidTime = now_us;
//   // cmdVelTimeout = now_us;

// }

// void loop() {
//   uint64_t now_us = esp_timer_get_time();
//   // PID control loop
//   if ((now_us - pidTime) >= pidTimeInterval)
//   {
//     int32_t current_count = encoder[0].getCount();
//     count_change = current_count-prev_count;
//     // for (int i = 0; i < num_of_motors; i += 1)
//     // {
//       pid_out = pidMotor[0].compute(target_count_change, count_change);
//       motor[0].sendPWM(pid_out);
//     // }
//     prev_count = current_count;
//     pidTime = now_us;

//   }

//   if ((now_us - sensorReadTime) >= sensorReadTimeInterval)
//   {
//     for (int i = 0; i < 4; i++) {
//       Serial.print("M");
//       Serial.print(i);
//       Serial.print(": ");
//       Serial.print(count_change);
//       Serial.print("   ");
//     }
//     Serial.println();

//   }
//   // for (int i = 0; i < 4; i++) {
//   //   Serial.print("M");
//   //   Serial.print(i);
//   //   Serial.print(": ");
//   //   Serial.print(encoder[i].getCount());
//   //   Serial.print("   ");
//   // }
//   // Serial.println();

//   // delay(150);
// }
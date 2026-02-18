#ifndef COMMAND_FUNCTIONS_H
#define COMMAND_FUNCTIONS_H

#include <Arduino.h>
#include <Preferences.h>
#include "l298n_motor_control.h"
#include "encoder_setup_pcnt.h"
#include "adaptive_low_pass_filter.h"
#include "simple_pid_control.h"

//------------ Communication Command IDs --------------//
enum CommandID : uint8_t {
  START_BYTE = 0xAA,
  WRITE_CNT_PER_LOOP = 0x01,
  WRITE_PWM = 0x02,
  READ_COUNT = 0x03,
  READ_CNT_PER_LOOP = 0x04,
  READ_TARGET_CNT_PER_LOOP = 0x05,
  SET_CPR = 0x07,
  GET_CPR = 0x08,
  SET_KP = 0x09,
  GET_KP = 0x0A,
  SET_KI = 0x0B,
  GET_KI = 0x0C,
  SET_KD = 0x0D,
  GET_KD = 0x0E,
  SET_RDIR = 0x0F,
  GET_RDIR = 0x10,
  SET_KO = 0x11,
  GET_KO = 0x12,
  SET_PID_MODE = 0x15,
  GET_PID_MODE = 0x16,
  SET_CMD_TIMEOUT = 0x17,
  GET_CMD_TIMEOUT = 0x18,
  SET_I2C_ADDR = 0x19,
  GET_I2C_ADDR = 0x1A,
  RESET = 0x1B,
  READ_MOTOR_DATA = 0x2A,
  CLEAR = 0x2C,
  GET_NUM_OF_MOTORS = 0x2D,
};
//---------------------------------------------------//

static_assert(sizeof(float) == 4, "Float must be 32-bit");

float readFloat(const uint8_t* data, uint8_t offset) {
  float v;
  memcpy(&v, &data[offset], sizeof(float));
  return v;
}

//--------------- global variables -----------------//
const int LED_PIN = 2;

const int num_of_motors = 4;

//----------------------------------------------
// // motor 0 H-Bridge Connection
// int IN1_0 = 26, IN2_0 = 27, EN_0 = 12;
// // motor 1 H-Bridge Connection
// int IN1_1 = 18, IN2_1 = 19, EN_1 = 23;
// // motor 2 H-Bridge Connection
// int IN1_2 = 33, IN2_2 = 25, EN_2 = 32;
// // motor 3 H-Bridge Connection
// int IN1_3 = 17, IN2_3 = 5, EN_3 = 16;

// MotorControl motor[num_of_motors] = {
//   MotorControl(IN1_0, IN2_0, EN_0), // motor 0
//   MotorControl(IN1_1, IN2_1, EN_1), // motor 1
//   MotorControl(IN1_2, IN2_2, EN_2), // motor 2
//   MotorControl(IN1_3, IN2_3, EN_3) // motor 3
// };

// // motor 0 encoder connection
// int enc0_A = 36, enc0_B = 39;
// // motor 1 encoder connection
// int enc1_A = 34, enc1_B = 35;
// // motor 2 encoder connection
// int enc2_A = 13, enc2_B = 14;
// // motor 3 encoder connection
// int enc3_A = 15, enc3_B = 4;
//--------------------------------------------------


//--------------------------------------------------
// motor 0 H-Bridge Connection
int IN1_0 = 5, IN2_0 = 17;
// motor 1 H-Bridge Connection
int IN1_1 = 19, IN2_1 = 18;
// motor 2 H-Bridge Connection
int IN1_3 = 26, IN2_3 = 27;
// motor 3 H-Bridge Connection
int IN1_2 = 33, IN2_2 = 25;

MotorControl motor[num_of_motors] = {
  MotorControl(IN1_0, IN2_0), // motor 0
  MotorControl(IN1_1, IN2_1), // motor 1
  MotorControl(IN1_2, IN2_2), // motor 2
  MotorControl(IN1_3, IN2_3), // motor 3
};

// motor 0 encoder connection
int enc0_B = 15, enc0_A = 4;
// motor 1 encoder connection
int enc1_B = 35, enc1_A = 34;
// motor 2 encoder connection
int enc2_B = 13, enc2_A = 14;
// motor 3 encoder connection
int enc3_B = 39, enc3_A = 36;
//------------------------------------------------------------------------

int enc_cpr[num_of_motors]={
  494, // motor 0 encoder count per rev parameter
  494, // motor 1 encoder count per rev parameter
  494, // motor 2 encoder count per rev parameter
  494 // motor 3 encoder count per rev parameter
};

QuadEncoderPCNT encoder[num_of_motors] = {
  QuadEncoderPCNT(enc0_A, enc0_B, enc_cpr[0], PCNT_UNIT_0), // motor 0 encoder connection
  QuadEncoderPCNT(enc1_A, enc1_B, enc_cpr[1], PCNT_UNIT_1), // motor 1 encoder connection
  QuadEncoderPCNT(enc2_A, enc2_B, enc_cpr[2], PCNT_UNIT_2), // motor 2 encoder connection
  QuadEncoderPCNT(enc3_A, enc3_B, enc_cpr[3], PCNT_UNIT_3) // motor 3 encoder connection
};


AdaptiveLowPassFilter lpf[num_of_motors] = {
  AdaptiveLowPassFilter(1, 1.0), // motor 0 velocity filter
  AdaptiveLowPassFilter(1, 1.0), // motor 1 velocity filter
  AdaptiveLowPassFilter(1, 1.0), // motor 2 velocity filter
  AdaptiveLowPassFilter(1, 1.0), // motor 3 velocity filter
};



// motor PID parameters

int count_per_loop[num_of_motors] = {
  0,
  0,
  0,
  0,
};

int target_count_per_loop[num_of_motors] = {
  0,
  0,
  0,
  0,
};

int pid_pwm_out[num_of_motors] = {
  0,
  0,
  0,
  0,
};

int kp[num_of_motors] = {
  0,
  0,
  0,
  0,
};

int ki[num_of_motors] = {
  0,
  0,
  0,
  0,
};

int kd[num_of_motors] = {
  0,
  0,
  0,
  0,
};

int ko[num_of_motors] = {
  50,
  50,
  50,
  50,
};

SimplePID pidMotor[num_of_motors] = {
  SimplePID(kp[0], ki[0], kd[0]),
  SimplePID(kp[1], ki[1], kd[1]),
  SimplePID(kp[2], ki[2], kd[2]),
  SimplePID(kp[3], ki[3], kd[3]),
};


// check if in PID or PWM mode
int pidMode = 0;

int rdir[num_of_motors] = {
  1,
  1,
  1,
  1,
};


// for command timeout.
uint64_t cmdVelTimeoutInterval = 0; // us -> (1000000/sampleTime) hz
uint64_t cmdVelTimeout;
bool motor_is_commanded = false;

// initial i2cAddress
uint8_t i2cAddress = 0x55;

// for stored initialization and reset
bool firstLoad = false;
//-------------------------------------------------//





// //--------------- storage variables -----------------//
// Preferences storage;

// const char * ppr_key[num_of_motors] = {
//   "ppr0",
//   "ppr1",
//   "ppr2",
//   "ppr3",
// };

// const char * cf_key[num_of_motors] = {
//   "cf0",
//   "cf1",
//   "cf2",
//   "cf3",
// };

// const char * kp_key[num_of_motors] = {
//   "kp0",
//   "kp1",
//   "kp2",
//   "kp3",
// };

// const char * ki_key[num_of_motors] = {
//   "ki0",
//   "ki1",
//   "ki2",
//   "ki3",
// };

// const char * kd_key[num_of_motors] = {
//   "kd0",
//   "kd1",
//   "kd2",
//   "kd3",
// };

// const char * rdir_key[num_of_motors] = {
//   "rdir0",
//   "rdir1",
//   "rdir2",
//   "rdir3",
// };

// const char * maxVel_key[num_of_motors] = {
//   "maxVel0",
//   "maxVel1",
//   "maxVel2",
//   "maxVel3",
// };

// const char * i2cAddress_key = "i2cAddress";

// const char * firstLoad_key = "firstLoad";

// const char * params_ns = "params"; // preference namespace

// void resetParamsInStorage(){
//   storage.begin(params_ns, false);

//   for (int i=0; i<num_of_motors; i+=1){
//     storage.putFloat(ppr_key[i], 1000.0);
//     storage.putFloat(kp_key[i], 0.0);
//     storage.putFloat(ki_key[i], 0.0);
//     storage.putFloat(kd_key[i], 0.0);
//     storage.putFloat(cf_key[i], 1.0);
//     storage.putInt(rdir_key[i], 1);
//     storage.putFloat(maxVel_key[i], 10.0);
//   }
//   storage.putUChar(i2cAddress_key, 0x55);

//   storage.end();
// }

// void initParams(){
//   //check for firstLoad
//   storage.begin(params_ns, true);
//   firstLoad = storage.getBool(firstLoad_key);
//   storage.end();
//   // if firsLoad -> reset all params and set firstLoad to false
//   if(firstLoad == true){
//     resetParamsInStorage();
//     firstLoad = false;
//     storage.begin(params_ns, false);
//     storage.putBool(firstLoad_key, firstLoad);
//     storage.end();
//   }

// }

// void loadStoredParams(){
//   initParams();
//   // load each parameter form the storage to the local variables
//   storage.begin(params_ns, true);

//   for (int i=0; i<num_of_motors; i+=1){
//     enc_ppr[i] = storage.getFloat(ppr_key[i], 1000.0);
//     kp[i] = storage.getFloat(kp_key[i], 0.0);
//     ki[i] = storage.getFloat(ki_key[i], 0.0);
//     kd[i] = storage.getFloat(kd_key[i], 0.0);
//     cutOffFreq[i] = storage.getFloat(cf_key[i], 1.0);
//     rdir[i] = storage.getInt(rdir_key[i], 1);
//     maxVel[i] = storage.getFloat(maxVel_key[i], 10.0);
//   }
//   i2cAddress = storage.getUChar(i2cAddress_key, 0x55);

//   storage.end();
// }
// //-------------------------------------------------//




//--------------- global functions ----------------//
int writeCountPerLoop(int c0, int c1, int c2, int c3)
{
  int count_per_rev[num_of_motors] = {c0, c1, c2, c3};
  for (int i = 0; i < num_of_motors; i += 1)
  {
    target_count_per_loop[i] = rdir[i] * count_per_rev[i];
    target_count_per_loop[i] = count_per_rev[i]/pidMotor[i].getLoopFreq();
  }
  motor_is_commanded = true;

  return 1;
}

int writePWM(int pwm0, int pwm1, int pwm2, int pwm3)
{
  int pwm[num_of_motors] = {pwm0, pwm1, pwm2, pwm3};
  if(pidMode == 0){
    for (int i = 0; i < num_of_motors; i += 1){
      int p = constrain(pwm[i], -255, 255);
      motor[i].sendPWM(rdir[i] * p);
    }
    motor_is_commanded = true;
    // cmdVelTimeout = esp_timer_get_time();
  }
  
  return 1;
}

void readCount(int &c0, int &c1, int &c2, int &c3)
{  
  int count[num_of_motors];
  for (int i = 0; i < num_of_motors; i += 1){
    count[i] = rdir[i] * encoder[i].getCount();
  }
  c0 = count[0];
  c1 = count[1];
  c2 = count[2];
  c3 = count[3];
}

void readCountPerLoop(int &c0, int &c1, int &c2, int &c3)
{  
  int count[num_of_motors];
  for (int i = 0; i < num_of_motors; i += 1){
    count[i] = rdir[i] * count_per_loop[i];
  }
  c0 = count[0];
  c1 = count[1];
  c2 = count[2];
  c3 = count[3];
}


void readTargetCountPerLoop(int &c0, int &c1, int &c2, int &c3)
{  
  int count[num_of_motors];
  for (int i = 0; i < num_of_motors; i += 1){
    count[i] = target_count_per_loop[i];
  }
  c0 = count[0];
  c1 = count[1];
  c2 = count[2];
  c3 = count[3];
}

int setEncCPR(int motor_no, int cpr)
{
  if (motor_no<0 || motor_no>num_of_motors-1)
    return 0.0;

  enc_cpr[motor_no] = cpr;
  // storage.begin(params_ns, false);
  // storage.putFloat(ppr_key[motor_no], enc_ppr[motor_no]);
  // storage.end();
  encoder[motor_no].setCountPerRev(enc_cpr[motor_no]);
  return 1.0;
}
int getEncCPR(int motor_no)
{
  if (motor_no<0 || motor_no>num_of_motors-1)
    return 1000.0;

  return enc_cpr[motor_no];
}


int setKp(int motor_no, int Kp)
{
  if (motor_no<0 || motor_no>num_of_motors-1)
    return 0.0;

  kp[motor_no] = Kp;
  // storage.begin(params_ns, false);
  // storage.putFloat(kp_key[motor_no], kp[motor_no]);
  // storage.end();
  pidMotor[motor_no].setKp(kp[motor_no]);
  pidMotor[motor_no].begin();
  return 1;
}
int getKp(int motor_no)
{
  if (motor_no<0 || motor_no>num_of_motors-1)
    return 0;

  return kp[motor_no];
}


int setKi(int motor_no, int Ki)
{
  if (motor_no<0 || motor_no>num_of_motors-1)
    return 0;

  ki[motor_no] = Ki;
  // storage.begin(params_ns, false);
  // storage.putFloat(ki_key[motor_no], ki[motor_no]);
  // storage.end();
  pidMotor[motor_no].setKi(ki[motor_no]);
  pidMotor[motor_no].begin();
  return 1;
}
int getKi(int motor_no)
{
  if (motor_no<0 || motor_no>num_of_motors-1)
    return 0;

  return ki[motor_no];
}


int setKd(int motor_no, int Kd)
{
  if (motor_no<0 || motor_no>num_of_motors-1)
    return 0.0;

  kd[motor_no] = Kd;
  // storage.begin(params_ns, false);
  // storage.putFloat(kd_key[motor_no], kd[motor_no]);
  // storage.end();
  pidMotor[motor_no].setKd(kd[motor_no]);
  pidMotor[motor_no].begin();
  return 1;
}
int getKd(int motor_no)
{
  if (motor_no<0 || motor_no>num_of_motors-1)
    return 0;

  return kd[motor_no];
}


int setKo(int motor_no, int Ko)
{
  if (motor_no<0 || motor_no>num_of_motors-1)
    return 0.0;

  ko[motor_no] = Ko;
  // storage.begin(params_ns, false);
  // storage.putFloat(ko_key[motor_no], ko[motor_no]);
  // storage.end();
  // pidMotor[motor_no].setKo(ko[motor_no]);
  // pidMotor[motor_no].begin();
  lpf[motor_no].setCutOffFreq((float)ko[motor_no]/10.0);
  return 1;
}
int getKo(int motor_no)
{
  if (motor_no<0 || motor_no>num_of_motors-1)
    return 0;

  return ko[motor_no];
}


int setRdir(int motor_no, int dir)
{
  if (motor_no<0 || motor_no>num_of_motors-1)
    return 0;

  if (dir >= 0)
    rdir[motor_no] = 1;
  else
    rdir[motor_no] = -1;
  // storage.begin(params_ns, false);
  // storage.putInt(rdir_key[motor_no], rdir[motor_no]);
  // storage.end();
  return 1;
}
int getRdir(int motor_no)
{
  if (motor_no<0 || motor_no>num_of_motors-1)
    return 1;

  return rdir[motor_no];
}


int setPidModeFunc(int mode)
{
  if (mode == 0)
  {
    pidMode = 0;
    for (int i = 0; i < num_of_motors; i += 1){
      motor[i].sendPWM(0);
      pidMotor[i].begin();
    }
    return 1;
  }
  else if (mode == 1)
  {
    pidMode = 1;
    for (int i = 0; i < num_of_motors; i += 1){
      motor[i].sendPWM(0);
      pidMotor[i].begin();
    }
    return 1;
  }
  else
  {
    return 0;
  }
}
int getPidModeFunc()
{
  if (pidMode == 1) return 1;
  else return 0;
}


int setCmdTimeout(int timeout_ms)
{
  uint64_t cmdTimeout = timeout_ms;
  if (cmdTimeout < 100)
  {
    cmdVelTimeoutInterval = 0;
  }
  else
  {
    cmdVelTimeoutInterval = cmdTimeout*1000;
  }
  cmdVelTimeout = esp_timer_get_time();
  return 1;
}
int getCmdTimeout()
{
  return (int)(cmdVelTimeoutInterval/1000);
}


int clearDataBuffer()
{
  for (int i = 0; i < num_of_motors; i += 1)
  {
    encoder[i].clearCount();
    count_per_loop[i] = 0;
    target_count_per_loop[i] = 0;
    pidMotor[i].begin();
  }
  return 1;
}


int triggerResetParams()
{
  // storage.begin(params_ns, false);
  // firstLoad = true;
  // storage.putBool(firstLoad_key, firstLoad);
  // storage.end();
  // reload to reset
  // loadStoredParams();
  // clearDataBuffer();
  return 1;
}


int getNumOfMotors()
{
  return num_of_motors;
}




// #include "i2c_comm.h"
int setI2cAddress(int address)
{
  if((address <= 0) || (address > 255)){
    return 0.0;
  }
  else {
    i2cAddress = (uint8_t)address;
    // storage.begin(params_ns, false);
    // storage.putUChar(i2cAddress_key, i2cAddress);
    // storage.end();

    // Wire.begin(i2cAddress);

    return 1;
  }
}
int getI2cAddress()
{
  return i2cAddress;
}
//-------------------------------------------------------------------//


#endif
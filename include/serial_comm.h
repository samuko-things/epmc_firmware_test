#ifndef SERIAL_COMM_H
#define SERIAL_COMM_H

#include "command_functions.h"

char null_char = '\0';
// The arguments converted to integers
int cmd;
int cmd_pos;
int arg1;
int arg2;
int arg3;
int arg4;

void send_data(int data1=0, int data2=0, int data3=0, int data4=0){
  Serial.print(data1);
  Serial.print(" ");
  Serial.print(data2);
  Serial.print(" ");
  Serial.print(data3);
  Serial.print(" ");
  Serial.println(data4);
  Serial.flush();
}

/* Clear the current command parameters */
void resetCommand() {
  cmd = 0;
  cmd_pos = 0;
  arg1 = 0;
  arg2 = 0;
}

/* Run a command.  Commands are defined in commands.h */
void runCommand() {
  gpio_set_level((gpio_num_t)LED_PIN, 1);

  int r0 = 0;
  int r1 = 0;
  int r2 = 0;
  int r3 = 0;

  switch (cmd) {
    case WRITE_CNT_PER_LOOP: {
      writeCountPerLoop(arg1, arg2, arg3, arg4);
      break;
    }

    case READ_CNT_PER_LOOP: {
      //read actual speed
      readCountPerLoop(r0, r1, r2, r3);
      send_data(r0, r1, r2, r3);
      break;
    }

    case READ_TARGET_CNT_PER_LOOP: {
      //read actual speed
      readTargetCountPerLoop(r0, r1, r2, r3);
      send_data(r0, r1, r2, r3);
      break;
    }

    case WRITE_PWM: {
      // write PWM
      writePWM(arg1, arg2, arg3, arg4);
      break;
    }

    case READ_COUNT: {
      // read pos
      readCount(r0, r1, r2, r3);
      send_data(r0, r1, r2, r3);
      break;
    }

    case SET_CPR: {
      // write PPR
      setEncCPR(arg1, arg2);
      break;
    }

    case GET_CPR: {
      //read PPR
      r0 = getEncCPR(arg1);
      send_data(r0);
      break;
    }

    case SET_KP: {
      //write KP
      setKp(arg1, arg2);
      break;
    }

    case GET_KP: {
      //read KP
      r0 = getKp(arg1);
      send_data(r0);
      break;
    }


    case SET_KI: {
      //write KI
      setKi(arg1, arg2);
      break;
    }

    case GET_KI: {
      //read KI
      r0 = getKi(arg1);
      send_data(r0);
      break;
    }

    
    case SET_KD: {
      //write KD
      setKd(arg1, arg2);
      break;
    }

    case GET_KD: {
      //read KD
      r0 = getKd(arg1);
      send_data(r0);
      break;
    }



    case SET_KO: {
      //write KO
      setKo(arg1, arg2);
      break;
    }

    case GET_KO: {
      //read KO
      r0 = getKo(arg1);
      send_data(r0);
      break;
    }

    case SET_RDIR: {
      //write RDIR
      setRdir(arg1, arg2);
      break;
    }

    case GET_RDIR: {
      //read KI
      r0 = getRdir(arg1);
      send_data(r0);
      break;
    }

    

    case SET_PID_MODE: {
      //write PID Mode
      setPidModeFunc(arg2);
      break;
    }

    case GET_PID_MODE: {
      //read PID Mode
      r0 = getPidModeFunc();
      send_data(r0);
      break;
    }

    case SET_CMD_TIMEOUT: {
      //write Command Timeout
      setCmdTimeout((int)arg2);
      break;
    }

    case GET_CMD_TIMEOUT: {
      //read Command Timeout
      r0 = getCmdTimeout();
      send_data(r0);
      break;
    }

    case SET_I2C_ADDR: {
      //write I2C Address
      setI2cAddress(arg2);
      break;
    }

    case GET_I2C_ADDR: {
      //read I2C Address
      r0 = getI2cAddress();
      send_data(r0);
      break;
    }


    case RESET: {
      //reset all stored parameters return 1.0 if successfull
      r0 = triggerResetParams();
      send_data(r0);
      break;
    }

    case CLEAR: {
      // clear all inintializing variables
      r0 = clearDataBuffer();
      send_data(r0);
      break;
    }
  }

  gpio_set_level((gpio_num_t)LED_PIN, 0);
}


void recieve_and_send_data() {
  static char rx_buffer[64];
  static uint8_t idx = 0;

  while (Serial.available()) {
    char c = Serial.read();

    // End of line → parse
    if (c == '\n' || c == '\r') {
      rx_buffer[idx] = null_char;
      idx = 0;

      char *ptr = rx_buffer;
      char *end;

      // Parse cmd (int)
      cmd = (int)strtol(ptr, &end, 10);
      ptr = end;

      // Parse arg1
      arg1 = (int)strtol(ptr, &end, 10);
      ptr = end;

      // Parse arg2
      arg2 = (int)strtol(ptr, &end, 10);
      ptr = end;

      // Parse arg3
      arg3 = (int)strtol(ptr, &end, 10);
      ptr = end;

      // Parse arg4
      arg4 = (int)strtol(ptr, &end, 10);

      runCommand();
      return;
    }

    // Store characters safely
    if (idx < sizeof(rx_buffer) - 1) {
      rx_buffer[idx++] = c;
    }
  }
}


#endif
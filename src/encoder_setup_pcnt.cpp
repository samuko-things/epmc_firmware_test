#include "encoder_setup_pcnt.h"

QuadEncoderPCNT* QuadEncoderPCNT::instance_table[PCNT_UNIT_MAX] = {nullptr};

QuadEncoderPCNT::QuadEncoderPCNT(int pulse_pin, int ctrl_pin, int cpr, pcnt_unit_t unit, int16_t high_lim, int16_t low_lim)
{
  pulsePin = pulse_pin;
  ctrlPin = ctrl_pin;
  countPerRev = cpr;
  unit_ = unit;

  high_lim_ = high_lim;
  low_lim_ = low_lim;

  pinMode(pulsePin, INPUT_PULLUP);
  pinMode(ctrlPin, INPUT_PULLUP);
}

void QuadEncoderPCNT::begin()
{
  pcnt_config_t cfg = {};
  cfg.pulse_gpio_num = pulsePin;
  cfg.ctrl_gpio_num  = ctrlPin;
  cfg.channel        = PCNT_CHANNEL_0;
  cfg.unit           = unit_;

  // Count on rising edge only (minimal)
  cfg.pos_mode = PCNT_COUNT_INC;
  cfg.neg_mode = PCNT_COUNT_DIS;

  // Direction control from ctrl pin
  cfg.lctrl_mode = PCNT_MODE_REVERSE;
  cfg.hctrl_mode = PCNT_MODE_KEEP;

  cfg.counter_h_lim = high_lim_;
  cfg.counter_l_lim = low_lim_;

  pcnt_unit_config(&cfg);

  // Optional glitch filter (very recommended)
  pcnt_set_filter_value(unit_, 100); // ~1.25us
  pcnt_filter_enable(unit_);

  pcnt_event_enable(unit_, PCNT_EVT_H_LIM);
  pcnt_event_enable(unit_, PCNT_EVT_L_LIM);

  pcnt_counter_pause(unit_);
  pcnt_counter_clear(unit_);
  pcnt_counter_resume(unit_);

  instance_table[unit_] = this;

  static bool isr_installed = false;
  if (!isr_installed) {
      pcnt_isr_service_install(0);
      isr_installed = true;
  }
  pcnt_isr_handler_add(unit_, pcnt_isr, (void*)unit_);
}

void IRAM_ATTR QuadEncoderPCNT::pcnt_isr(void* arg)
{
  pcnt_unit_t unit = (pcnt_unit_t)(intptr_t)arg;
  QuadEncoderPCNT* inst = instance_table[unit];
  if (!inst) return;

  uint32_t status = 0; 
  pcnt_get_event_status(unit, &status);
  if (status & PCNT_EVT_H_LIM) { 
    inst->accum_ += inst->high_lim_; 
  } 
  if (status & PCNT_EVT_L_LIM) { 
    inst->accum_ += inst->low_lim_; 
  }
}

void QuadEncoderPCNT::setCountPerRev(int cpr)
{
  countPerRev = cpr;
}

int QuadEncoderPCNT::getCountPerRev()
{
  return countPerRev;
}

int32_t QuadEncoderPCNT::getCount()
{
  int16_t raw;
  pcnt_get_counter_value(unit_, &raw);

  int32_t acc;
  noInterrupts();
  acc = accum_;
  interrupts();

  return acc + raw;
}


void QuadEncoderPCNT::clearCount()
{
  pcnt_counter_pause(unit_);
  pcnt_counter_clear(unit_);
  pcnt_counter_resume(unit_);

  noInterrupts();
  accum_ = 0;
  interrupts();
}
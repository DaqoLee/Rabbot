#ifndef TB67H450_H
#define TB67H450_H
#include<stdint.h>

class TB67H450
{
  private:
    int8_t motor_in1, motor_in2, pwm, in1_channel, in2_channel, pwm_channel;
  public:
    TB67H450();
    TB67H450(int8_t, int8_t, int8_t, int8_t, int8_t, int8_t);
    void start(int8_t, int8_t, int8_t, int8_t, int8_t, int8_t);
    void init();
    void normal(uint16_t = 500);
    void reverse(uint16_t = 500);
    void stop();
    void brake();
    void setTorque(uint16_t = 1000);
    void run(uint16_t speed = 0) ;
};

#endif


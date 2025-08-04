#include "user.h"
#include "shell_port.h"
 #include "foc.h"

#define WS_H           136   // 1 码相对计数值
#define WS_L           59   // 0 码相对计数值
#define WS_REST        40   // 复位信号脉冲数量
#define LED_NUM         4  // WS2812灯个数
#define DATA_LEN       24   // WS2812数据长度，单个需要24个字节
#define WS2812_RST_NUM 50   // 官方复位时间为50us（40个周期），保险起见使用50个周期


#define CAN_ID_BASE   (0x100)
#define CAN_ID        (2)

//显存数组，长度为 灯的数量*24+复位周期
uint16_t WS2812_RGB_Buff[LED_NUM*DATA_LEN+WS2812_RST_NUM] = {0}; 
 
 DRV8317 driver;
 MT6835 encoder;
 Current current;

 FOCController motor(7, &encoder, &driver, &current);

 Button button(KEY1_GPIO_Port, KEY1_Pin);//GPIOB 

//  Button S1(GPIOB, GPIO_PIN_6);
//  Button S2(GPIOB, GPIO_PIN_7);

uint8_t mode = 0;
float  vel = 100;
float  vel1 = 100;
void doubleClick()
{

  mode++;
  mode = mode > 2 ? 0 : mode;
  // logInfo("button test vel: %d\r\n",mode);

} 

void clickS1()
{
  if (mode == 1)
  {
    vel = vel >= 500 ? 500 : vel + 50;
  }
  else if (mode == 2)
  {
     vel1 = vel1 >= 200 ? 200 : vel1 + 10;
  }
  
}
void clickS2()
{
  
  if (mode == 1)
  {
    vel = vel <= 0 ? 0 : vel - 50;
  }
  else if (mode == 2)
  {
    vel1 = vel1 <= 0 ? 0 : vel1 - 10;
  }
}

void setup(void)
{
  motor.init();

  button.attachClick(clickS1);
  button.attachDoubleClick(doubleClick);
  WS2812_Init();
  // S1.attachClick(clickS1);
  // S1.attachDoubleClick(doubleClick);

  // S2.attachClick(clickS2);
  // S2.attachDoubleClick(doubleClick);

  // userShellInit();
}


void FocLoop(void)
{
  motor.loop();
  //motor.getMechAngle();
  //printf("angle: %f\r\n", motor.getMechAngle());
  //shellTask(&shell);
  
}
uint8_t r, g, b, v = 0, toggle = 0;
void UserLoop(void)
{

  button.tick();
  // S1.tick();
  // S2.tick();

  motor.logLoop();
  // motor.setTargetVelocity(120);
  // HAL_Delay(100);
  // motor.setTargetVelocity(-120);
  // HAL_Delay(100);

  // if (mode == 0)
  // {
  //   motor.setTargetVelocity(0);
  // }
  // else if (mode == 1)
  // {
  //   motor.setTargetVelocity(vel);

  // }
  // else
  // {
  //   if(motor.getMechAngle() < 120)
  //   {
  //     // vel2 = vel2 <= 10 ? 10 : vel2 - 50;
  //     // vel1 = -200;
  //     motor.setTargetVelocity(vel1);
  //   }
  //   else if(motor.getMechAngle() > 300)
  //   {
  //     // vel1 = vel1 >= -50 ? -50 : vel1 + 50;
  //     // vel2 = 200;

  //     motor.setTargetVelocity(-vel1);
  //   }
  // }
  
  //  switch (CAN_ID)
  //  {
  //  case 1:
  //   HSVtoRGB(0, 255, v, &r, &g, &b);
  //   break;
  //  case 2:
  //   HSVtoRGB(120, 255, v, &r, &g, &b);
  //   break;  
  //  default:
  //   break;
  //  }
  HSVtoRGB(120, 255, v, &r, &g, &b);
  ws2812_set_RGB(r/2, g/2, b/2, 0);
  if (toggle == 0)
  {
    v++;
    if (v == 250)
    {
    toggle = 1;
    }
    
  }
  else
  {
    v--;
    if (v == 5)
    {
    toggle = 0;
    }
  }


  // motor.setTargetPosition(200);
  // HAL_Delay(100);
  // motor.setTargetPosition(80);
  // HAL_Delay(100);
  //motor.getMechAngle();
  //printf("angle: %f\r\n", motor.getMechAngle());
  //shellTask(&shell);
}

void torqueLoop(void)
{
  motor.TorqueLoop();
}


FDCAN_RxHeaderTypeDef RxHeader;
uint8_t RxData[64];

int16_t Vel_can = 0;

void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo0ITs)
{
  if((RxFifo0ITs & FDCAN_IT_RX_FIFO0_NEW_MESSAGE) != RESET)
  {
    /* Retrieve Rx messages from RX FIFO0 */
    if (HAL_FDCAN_GetRxMessage(hfdcan, FDCAN_RX_FIFO0, &RxHeader, RxData) == HAL_OK)
    {
			 
       if (RxHeader.Identifier == (CAN_ID_BASE + CAN_ID))
       {
        /* code */
        Vel_can = (RxData[0] << 8) | RxData[1];
        logInfo("ID: %X Vel_can : %d Data: %X  %X \r\n", RxHeader.Identifier,Vel_can, RxData[0], RxData[1]);
        motor.setTargetVelocity(((float)Vel_can)/100.0f);

       }
       
    }	
	}
}


void ws2812_set_RGB(uint8_t R, uint8_t G, uint8_t B, uint16_t num)
{
    //指针偏移:需要跳过复位信号的N个0
    uint16_t* p = (WS2812_RGB_Buff + WS2812_RST_NUM) + (num * LED_NUM);
    
    for (uint16_t i = 0;i < 8;i++)
    {
        //填充数组
        p[i]      = (G << i) & (0x80)?WS_H : WS_L;
        p[i + 8]  = (R << i) & (0x80)?WS_H : WS_L;
        p[i + 16] = (B << i) & (0x80)?WS_H : WS_L;
    }
}

// HSV到RGB转换函数
void HSVtoRGB(int h, int s, int v, uint8_t *r, uint8_t *g, uint8_t *b) {
    int h_i = (h%360)/60;
    int f = h - 60*h_i;
    int p = (v*(255-s))>>8;
    int q = (v*(255-((s*f)>>8)))>>8;
    int t = (v*(255-((s*(255-f))>>8)))>>8;
    
    switch(h_i) {
        case 0: *r=v; *g=t; *b=p; break;
        case 1: *r=q; *g=v; *b=p; break;
        case 2: *r=p; *g=v; *b=t; break;
        case 3: *r=p; *g=q; *b=v; break;
        case 4: *r=t; *g=p; *b=v; break;
        case 5: *r=v; *g=p; *b=q; break;
    }
}
//WS2812初始化函数
void WS2812_Init()
{
	//设置关闭所有灯
  // for(int i=0;i<LED_NUM;i++)
  // {
	//   WS2812_Set(i,0,20,0);
  // }
  //作用：调用DMA将显存中的内容实时搬运至定时器的比较寄存器
  HAL_TIM_PWM_Start_DMA(&htim3,TIM_CHANNEL_1,(uint32_t *)WS2812_RGB_Buff,sizeof(WS2812_RGB_Buff)/sizeof(uint16_t)); 
}

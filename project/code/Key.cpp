#include "Key.hpp"


zf_driver_gpio key_1(KEY_1_PATH, O_RDWR);
zf_driver_gpio key_2(KEY_2_PATH, O_RDWR);
zf_driver_gpio key_3(KEY_3_PATH, O_RDWR);
zf_driver_gpio key_4(KEY_4_PATH, O_RDWR);

#define PRESSED                 1
#define UNPRESSED               0

#define KEY_COUNT               4//四个按键编号0；1；2；3

#define KEY_TIME_DOUBLE			200
#define KEY_TIME_LONG			1000
#define KEY_TIME_REPEAT			100

int Key_Flag[KEY_COUNT];

int Key_GetState(int n )
{
		 if(n == KEY0 )
		 {
			if(key_1.get_level() == 0)
			{ 
				return PRESSED;
			}
		 }
		 
		 else if(n == KEY1 )
		 {
			if(key_2.get_level() == 0)
			{ 
				return PRESSED;
			}
		 }
		 
		 else if(n == KEY2 )
		 {
			if(key_3.get_level() == 0)
			{ 
				return PRESSED;
			}
		 }
		
		 else if(n == KEY3 )
		 {
			if(key_4.get_level() == 0)
			{ 
				return PRESSED;
			}
		 }
		 return UNPRESSED ;
}

void Key_Tick(void )
{
		 static int Count,i;//计时器，每100ms读取一次状态机
		 static int S[KEY_COUNT] = {0};//状态机核心
		 static int CurrState[KEY_COUNT],PrevState[KEY_COUNT];//按键当前电平；上一次采样电平；
		 static int Time[KEY_COUNT ];//状态机计时器
		 
		 Count ++;
		 
	    for(i = 0;i<KEY_COUNT ;i++)
		{
			if(Time[i]>0)
			{
			   Time[i]--;
			}		    
		}
		 
		 if(Count >= 20)
		 {
		    Count = 0;
			  for(i = 0;i<KEY_COUNT ;i++)
			  {
			    PrevState[i] = CurrState[i];
					CurrState[i] = Key_GetState (i);//读第i个按键的电平
					
					if(CurrState[i] == PRESSED )
					{
					   Key_Flag[i] |= KEY_HOLD;//直接二进制运算，第i个按键的状态置为0001
					}
					else
                    {
					   Key_Flag[i] &= ~KEY_HOLD;
					}
					
					if(CurrState[i] == PRESSED && PrevState[i] == UNPRESSED )
					{
					   Key_Flag[i] |= KEY_DOWN;//直接二进制运算，第i个按键的状态置为0010
					}
					
					if(CurrState[i] == UNPRESSED && PrevState[i] == PRESSED )
					{
					   Key_Flag[i] |= KEY_UP;//直接二进制运算，第i个按键的状态置为0100
					}
					if(S[i] == 0)
					{
					   if(CurrState[i] == PRESSED )
						 {
						    S[i] = 1;
							  Time[i] = KEY_TIME_LONG;//当第i个按键按下时，按键i的状态机变为1意为按键i按下过，按键i开始计时
							  //其主要目的为初始化按键i时钟
						 }
					}
					else if(S[i] == 1)
					{
					   if(Time[i] == 0)
						 {
						    Key_Flag [i] |= KEY_LONG;
							  S[i] = 4;
							  Time[i] = KEY_TIME_REPEAT;
						 }//如果时间到了还按着，按键状态变为长按，状态机置为4，重新计时按键
						 else if(CurrState[i] == UNPRESSED)
						 {
						    S[i] = 2;
							  Time[i] = KEY_TIME_DOUBLE;
						 }//如果计时未到0就松开了，状态机置为2，再次计时判断
					}
					else if(S[i] == 2)//计时器未到0松开时进行下列判断
					{
					   if(Time[i] == 0)
						 {
						    S[i] = 0;//状态机置零
							  Key_Flag [i] |= KEY_SINGLE ;//单击
						 }
						 else if(CurrState[i] == PRESSED )
						 {
						    Key_Flag [i] |= KEY_DOUBLE ;//双击
							  S[i] = 3;
						 }
					}
					else if(S[i] == 3)
					{
					    if(CurrState[i] == UNPRESSED )
							{
							   S[i] = 0;//重新置零，判断结束，状态储存为双击
							}
					}
					else if(S[i] == 4)
					{
					    if(Time[i] == 0)
							{
									Key_Flag [i] |= KEY_REPEAT ;
									Time[i] = KEY_TIME_LONG;
									S[i] = 4;
							}//按键状态机为二次确认
							else if(CurrState[i] == UNPRESSED)
							{
							    S[i] = 0;//重新置零，判断结束，状态储存为长按
							}
					}
			  }
		 }		 
}

int Key_Check(int n,int Flag)//读Key_Flag并清零
{
    if(Key_Flag [n]&Flag)
		{
		   if(Flag != KEY_HOLD)//判断的是按着吗(ing)
										//^^
			 {
			    Key_Flag [n] &=~Flag;
			 }
			 return 1;
		}
		return 0 ;
}

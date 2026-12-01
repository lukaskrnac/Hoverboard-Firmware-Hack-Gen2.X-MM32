#ifndef __HALLHANDLE_H
#define __HALLHANDLE_H
#include <string.h>
#include <stdint.h>
#include "pinout.h"

#define SPEEDX			60000000/WINDINGS*2			//RPM


typedef struct
{
  uint8_t RunHallValue;
  uint8_t PreHallValue;
  uint8_t PreRaw;             //hall state at the last call, direction independent
	int8_t	CMDDIR;
	int8_t	MoveDir;            //measured: 1 electrical angle rising, -1 falling
	int16_t	Angle;
	int16_t IncAngle;
	int16_t IncAngleMax;
	int16_t SpeedTemp;
	uint8_t Time100msCNT;
	uint32_t HallTime[8];
	uint32_t HallTimeSum;
	uint16_t CWAngleTab[8];
}
HALLType;



extern HALLType HALL1;
extern volatile uint8_t hallAngleSure;    //sine/FOC angle known (hallhandle.c); FOC applies d current only then
extern volatile int32_t fastspeed;    //rpm from the last hall interval (hallhandle.c), signed like realspeed
extern uint16_t hallScore;    //hall fault score (hallhandle.c); HALL_TRIP and above: MISSING_ESTIMATE
#define HALL_TRIP 256

extern void HALLModuleInit(HALLType *u);
extern uint8_t HALLModuleCalc(HALLType *u);
extern void HallEdgeIRQ(void);    //TIM2/TIM3 CC1 Hall-edge interrupt handler
extern void HallSlowUpdate(void);    //2 ms main loop: updates realspeed and fastspeed outside ADC ISR
extern void HallSetAdvance(int16_t advAng, int32_t delayUs);    //2 ms main loop: updates advance + delay factor
extern uint8_t HallEdgePending(void);    //1: HallEdgeIRQ latched a new edge not yet processed by HALLModuleCalc
extern volatile int16_t sineAdvAng;    //static + auto-load sine advance, 65536 = 360 deg el (speedupdate)
#ifdef NO_FOC
extern volatile uint32_t diagHallGlitch;    //HallEdgeIRQ anomalous capture count (0/7, raw==prev, jump, <40 us)
extern volatile uint32_t diagPllSnap;       //PLL >15 deg hard-snap count while locked
#endif
extern volatile int32_t hallPosFine;    //position, 1/POS_FINE hall step (bldc.h)
extern volatile int16_t hallAngleSample;    //rotor angle at this period's current sample
#define HALL_FILTER_US 14    //hall timer input filter delay (initialize.c)



#endif

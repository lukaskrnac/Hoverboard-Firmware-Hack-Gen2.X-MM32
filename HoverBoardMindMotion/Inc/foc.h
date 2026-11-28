#ifndef FOC_H
#define FOC_H
#include "mcu.h"

//Field oriented control on two measured phase currents (foc.c). Units: current mA, voltage mV.
//Signs in the motor frame: + = the direction of positive realspeed.

#ifdef NO_FOC
static inline uint8_t FocAvailable(void){ return 0; }
static inline uint8_t FocSensing(void){ return 0; }
static inline void FocInit(void){}
static inline void FocReset(void){}
static inline void FocObserve(void){}
static inline void FocMeasure(void){}
static inline uint8_t FocHoldOff(void){ return 0; }
static inline void FocControl(void){}
static inline void FocSetCurrent(int32_t iq){ (void)iq; }
static inline void FocSetVoltage(int32_t permille){ (void)permille; }
static inline int32_t FocSpeedCtrl(int32_t sp, int32_t meas, uint8_t filt){ (void)sp; (void)meas; (void)filt; return 0; }
static inline void FocHoldStart(int32_t target){ (void)target; }
static inline void FocHoldTarget(int32_t target){ (void)target; }
static inline void FocHoldStop(void){}
static inline void FocSpeedReset(void){}
static inline void FocClearTrip(void){}
static inline int32_t FocIqSetpoint(void){ return 0; }
static inline int32_t FocFieldWeakening(void){ return 0; }
#define focHold     0
#define focHoldSlip 0
#define focHoldPos  0
#define focId       0
#define focIq       0
#define focIqF      0
#define focIdF      0
#define focIdNow    0
#define focTrip     0
#else
uint8_t FocAvailable(void);    //both phase current pins have an adc channel
uint8_t FocSensing(void);      //phase currents measured now (FOC, sine with the pins), offsets known
void FocInit(void);            //adc result registers of the current pins; at boot and on a mode change
void FocReset(void);           //controllers to zero (mode change, gates off)

//adc isr, FOC and sine commutation (sine: bus current, I_q and the trip from the phase currents)
void FocObserve(void);         //sine: I_d / I_q of this period, after HALLModuleCalc()
void FocMeasure(void);         //phase currents of this pwm period; sets itotal from them. Before the gates
uint8_t FocHoldOff(void);      //1: keep the gates off (no current offsets yet and the wheel turns, trip)
void FocControl(void);         //current loop and pwm, after HALLModuleCalc()

//main loop (speedupdate)
void FocSetCurrent(int32_t iq);      //torque: q current reference, mA
void FocSetVoltage(int32_t permille);    //q voltage, permille of the usable maximum, current limited
int32_t FocSpeedCtrl(int32_t sp, int32_t meas, uint8_t filt);    //rpm -> q current reference, mA; filt: set point filter
void FocHoldStart(int32_t target);    //position hold at a fine position (1/POS_FINE step)
void FocHoldTarget(int32_t target);
void FocHoldStop(void);
extern volatile uint8_t focHold, focHoldSlip;
extern volatile int32_t focHoldPos;
void FocSpeedReset(void);
void FocClearTrip(void);
int32_t FocIqSetpoint(void);         //mA
extern volatile int16_t focId, focIq; //measured, mA
extern volatile int16_t focIqF, focIdF;    //I_q, I_d averaged over ~7 ms, mA (telemetry)
int32_t FocFieldWeakening(void);    //field weakening d current, mA (<= 0)
extern volatile int32_t focIdNow;    //d current reference applied, mA
extern volatile uint8_t focTrip;      //phase current above the trip level: gates off until the command is 0
#endif

int32_t CurrentHardMax(void);        //mA, phase current trip
int32_t CurrentPullback(void);       //mA, above it the current is pulled back (no error)
int32_t CurrentImax(void);           //mA, the current limit in use (current_soft_max, below the pullback)
extern volatile int32_t focIdRef;     //d current reference, mA (field weakening, tests over SWD)

#endif

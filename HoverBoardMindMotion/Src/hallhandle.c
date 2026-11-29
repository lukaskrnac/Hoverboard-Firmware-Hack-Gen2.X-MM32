/*-------------------- Includes -----------------------*/
#include "hallhandle.h"
#include "main.h"
#include "pinout.h"
#include "interrupt.h"
#include "bldc.h"
#include "foc.h"
#include "mcu.h"

/*------------------- Private variables ---------------*/
HALLType HALL1;
volatile int32_t fastspeed;
volatile uint8_t hallAngleSure;    //the angle is known: a regular edge, its interpolation not run out
uint16_t hallScore;      //hall fault score: HALL_TRIP and above = MISSING_ESTIMATE (speedupdate)
volatile int16_t hallAngleSample;  //rotor angle at this period's current sample (Angle has the output lead)
volatile int32_t hallPosFine;      //position, 1/POS_FINE hall step (odometer and the angle in the sector)
static uint16_t bndLo[8], bndHi[8];  //per hall state its edges (lower: entered with rising angle, upper)
static uint32_t pllTh, pllBnd;     //angle tracker: angle, the boundary of the last edge (2^32 per electrical turn)
static int32_t pllW;               //its speed, angle per pwm period, signed
static uint8_t pllOn;
static uint32_t edgeMs;    //millis at the last hall edge: interval timing past the 65 ms of the us timer
static volatile int16_t CWShift = 0;    //extra sine angle advance in the direction of motion (65536 = 360 deg el), tuning over SWD
volatile int16_t sineAdvAng;            //static (SINE_ADV) + auto-load (ADV_LOAD) sine advance, 65536 = 360 deg el (bldc.c)
static volatile uint8_t irqRaw;         //hall state latched by HallEdgeIRQ
static volatile uint32_t irqIvl = 250000;    //us interval latched by HallEdgeIRQ
static volatile int8_t irqDir = 1;      //direction (+1/-1) latched by HallEdgeIRQ
static volatile uint32_t irqSeq;        //incremented by HallEdgeIRQ on every valid edge
static uint32_t lastSeq;
static uint8_t hallIdx;
/*------------------ Private functions ----------------*/
void HALLModuleInit(HALLType *u);
void HALLModuleCalc(HALLType *u);


/****************************************************************
	Function Name：HALLModuleInit
	Description：Initialize HALLModule Parameter
	Input：none
	Output：none
****************************************************************/
void HALLModuleInit(HALLType *u)
{
	uint8_t i;

	u->RunHallValue = hallpos(dir);
	u->PreHallValue = u->RunHallValue;
	u->PreRaw = hallpos(1);
	u->CMDDIR = 1;
	u->IncAngle = 5;
	u->IncAngleMax = 10922;
	u->SpeedTemp = 0;
	u->Time100msCNT = 0;
	u->HallTimeSum = 60000;

	//sector centres of states 1-6 (CWAngleTab[1..6])
	static const uint16_t centre[6] = { 43688, 0, 54610, 21844, 32767, 10922 };
	//calibrated edges (PinFinder calibrate hall, all six set): the state from its edge to the next state's
	//edge, the centre in the middle. Unset: +-30 deg around the table above (the bench motor, within 1.5 deg)
	uint8_t cal = 1;
	for(i=1;i<=6;i++) if(HALL_ANG(i)==0||HALL_ANG(i)==0xFFFF) cal = 0;
	for(i=1;i<=6;i++){
		uint16_t c = centre[i-1], lo = (uint16_t)(c-5461), width = 10922;
		if(cal){
			lo = HALL_ANG(i);
			width = 0xFFFF;
			for(uint8_t j=1;j<=6;j++){    //the next edge above (circular)
				uint16_t d = (uint16_t)(HALL_ANG(j)-lo);
				if(j!=i&&d&&d<width) width = d;
			}
			c = (uint16_t)(lo+width/2);
		}
		u->CWAngleTab[i] = c;
		bndLo[i] = lo;
		bndHi[i] = (uint16_t)(lo+width);
	}

	u->MoveDir = 1;
	u->Angle = (int16_t)u->CWAngleTab[u->PreRaw];    //middle of the current sector

	for(i=0;i<8;i++)
	{
		u->HallTime[i] = 10000;
	}
	hallIdx = 0;
	irqRaw = u->PreRaw;
	irqIvl = 250000;
	irqDir = 1;
	irqSeq = lastSeq = 0;
	edgeMs = millis;
}

//TIM2/TIM3 CC1 Hall-edge interrupt (NVIC priority 0): fires on every filtered Hall transition (TI1F_ED).
//In block mode this commutates immediately (zero polling latency up to 10000 rpm). In sine mode it captures
//the exact hardware CCR1 interval and latches the edge for HALLModuleCalc() with zero cnt>thr race.
void HallEdgeIRQ(void){
	TIM_TypeDef* tim = halltimen ? TIM2 : TIM3;
	uint32_t sr = tim->SR;
	uint32_t cap = tim->CCR1;    //us since previous filtered edge (reading CCR1 also clears CC1I)
	tim->SR = ~(TIM_SR_CC1I|TIM_SR_CC1O);
	if(!(sr&TIM_SR_CC1I)) return;

	uint8_t raw = hallpos(1);
	if(!hall_to_pos[raw]) return;    //invalid 0 or 7 glitch; ADC ISR tracks persistent hall faults

	if(COMMUTATION(DRIVEMODE)==COMMUT_BLOCK&&!blockbrake&&!regenShort){
		uint8_t run = HALL1.CMDDIR==1 ? raw : (uint8_t)(7-raw);
		HALL1.RunHallValue = run;
		uint8_t ns = hall_to_pos[run];
		if(ns!=step){
			step = ns;
			commutate();
		}
	}

	uint8_t prev = HALL1.PreRaw;
	if(raw==prev||!hall_to_pos[prev]) return;
	uint8_t d = (uint8_t)((hall_to_pos[raw]+6-hall_to_pos[prev])%6);
	if(d!=1&&d!=5){
		//Non-adjacent jump (missed/double transition): resync PreRaw cleanly
		HALL1.PreRaw = raw;
		return;
	}
	uint32_t ivl;
	if(sr&TIM_SR_UI){
		tim->SR = ~TIM_SR_UI;    //16-bit timer overflowed (>65 ms): use ms timing
		uint32_t ms = millis-edgeMs;
		ivl = ms<250 ? ms*1000 : 250000;
	}else{
		ivl = cap<40 ? HALL1.HallTime[hallIdx] : cap;    //<40 us cannot be real (10000 rpm = 143 us)
	}

	uint8_t reversal = (d==1)!=(realdir==0);
	if(++hallIdx>=6) hallIdx = 0;
	if(d==1){ HALL1.MoveDir = 1; realdir = 0; }
	else{ HALL1.MoveDir = -1; realdir = 1; }

	if(reversal){
		for(uint8_t j=0;j<6;j++) HALL1.HallTime[j] = 250000;
	}else{
		HALL1.HallTime[hallIdx] = ivl;
	}
	edgeMs = millis;
	lastcommutate = millis;
	if(realdir==1) iOdom++; else iOdom--;
	HALL1.PreRaw = raw;

	irqRaw = raw;
	irqIvl = HALL1.HallTime[hallIdx];
	irqDir = HALL1.MoveDir;
	irqSeq++;
}

/****************************************************************
	Function Name：HALLModuleCalc
	Description：Update the rotor electrical angle and motor speed
	Input：HALL--Structure HALLType
	Output：none
****************************************************************/

void HALLModuleCalc(HALLType *u){
	TIM_TypeDef* tim = halltimen ? TIM2 : TIM3;
	uint8_t com = COMMUTATION(DRIVEMODE)==COMMUT_BLOCK;
	uint32_t seq = 0, eIvl = 250000, cnt = 0, sum = 0;
	uint8_t eRaw = 1, ovf = 0;
	int8_t eDir = 1;

	//Atomic snapshot of the latest Hall edge latched by HallEdgeIRQ + hardware timer CNT
	for(uint8_t tries=0;tries<3;tries++){
		__disable_irq();
		if((tim->SR&TIM_SR_CC1I)&&tries<2){
			__enable_irq();
			__NOP();    //let higher-priority HallEdgeIRQ run first
			continue;
		}
		seq = irqSeq;
		eRaw = irqRaw;
		eIvl = irqIvl;
		eDir = irqDir;
		cnt = tim->CNT;
		ovf = (tim->SR&TIM_SR_UI)!=0;
		if(seq!=lastSeq){
			for(uint8_t j=0;j<6;j++) sum += u->HallTime[j];
		}
		__enable_irq();
		break;
	}

	uint8_t raw = hallpos(1);    //polled GPIO for fault scoring and mode/direction switches
	u->RunHallValue = u->CMDDIR==1 ? raw : (uint8_t)(7-raw);

	uint8_t edge = (seq!=lastSeq);
	if(edge){
		lastSeq = seq;
		u->HallTimeSum = sum;
		if(sum){
			uint32_t spd = SPEEDX/sum;
			u->SpeedTemp = (int16_t)(spd>30000 ? 30000 : spd);
			realspeed = realdir ? u->SpeedTemp : -u->SpeedTemp;
		}
	}

	if(!com){
		uint32_t per = (CTRL_ARR+18)/36;    //control period, us
		if(per<1) per = 1;
		if(edge&&eIvl>=65535){
			//no speed known (below ~10 rpm, after a reversal): middle of the sector
			u->Angle = (int16_t)u->CWAngleTab[hall_to_pos[eRaw] ? eRaw : (hall_to_pos[raw] ? raw : 1)];
			u->IncAngleMax = 0;
			hallAngleSure = 0;
			pllOn = 0;
		}else if(edge){
			//alpha-beta PLL locked to hardware-captured Hall edges (HallEdgeIRQ):
			//tim->CNT counts exact us from the filtered edge (HALL_FILTER_US after physical edge)
			int32_t s = eDir;
			uint32_t ivl = eIvl<40 ? 40 : eIvl;
			uint32_t since = cnt+HALL_FILTER_US;
			if(since>ivl) since = ivl;
			uint32_t k = CTRL_ARR*16384/54;    //65536*2*ARR/72/6 / interval: per period, 65536 per turn
			uint32_t q = k/ivl, r = k%ivl;
			int32_t wMeas = s*(int32_t)((q<<16)+(((r<<8)/ivl)<<8));
			uint32_t bnd = (uint32_t)(s>0 ? bndLo[eRaw] : bndHi[eRaw])<<16;
			uint32_t meas = bnd+(uint32_t)(wMeas/(int32_t)per*(int32_t)since);
			uint32_t pred = pllTh+(uint32_t)pllW;
			int32_t e = (int32_t)(meas-pred);
			if(!pllOn||(pllW>0)!=(s>0)||e>(2731<<16)||e<-(2731<<16)){
				pllTh = meas; pllW = wMeas; pllOn = 1;
			}else{
				int32_t n = (int32_t)(ivl/per);
				int32_t gk = (focIdNow<=-6000||focIdNow>=6000) ? 4 : 3;
				pllTh = pred+(uint32_t)(e/(1<<gk));
				pllW += e/(1<<(2*gk))/(n<1 ? 1 : n);
			}
			pllBnd = bnd;
			hallAngleSure = 1;
		}else if(millis-lastcommutate>250||(millis-edgeMs)*1000>2*eIvl+5000){
			//standing or abrupt stop: middle of the sector
			if(hall_to_pos[raw]) u->Angle = (int16_t)u->CWAngleTab[raw];
			u->IncAngleMax = 0;
			hallAngleSure = 0;
			pllOn = 0;
		}else if(pllOn){
			uint32_t next = pllTh+(uint32_t)pllW;
			int32_t travel = (int32_t)(next-pllBnd), aw = pllW<0 ? -pllW : pllW;
			if(u->MoveDir<0) travel = -travel;
			if(travel<=(13653<<16)+aw) pllTh = next; else hallAngleSure = 0;
		}
		if(pllOn){
			//PWM output lead (with CCR preload) + configurable HALL_DELAY (us) + static/auto-load advance
			int32_t aw = pllW<0 ? -pllW : pllW;
			int32_t dUs = cfgOrDefault(HALL_DELAY, 0);
			if(dUs>200) dUs = 200;
			int32_t lead = pllW/16*(24-4/pwmDiv)+(pllW/(int32_t)per)*dUs;
			u->IncAngle = (int16_t)(aw>>16);
			u->Angle = (int16_t)((pllTh+(uint32_t)lead)>>16)+(int16_t)(u->MoveDir*(CWShift+sineAdvAng));
			hallAngleSample = (int16_t)((pllTh-(uint32_t)(pllW/8))>>16);
		}else{
			hallAngleSample = u->Angle;
		}
	}

	//Block commutation fallback: handles direction changes or mode switches between Hall edges
	if(com&&!blockbrake&&!regenShort){
		__disable_irq();
		uint8_t cur = hallpos(1);
		if(hall_to_pos[cur]){
			uint8_t run = u->CMDDIR==1 ? cur : (uint8_t)(7-cur);
			u->RunHallValue = run;
			if(hall_to_pos[run]!=step){
				step = hall_to_pos[run];
				commutate();
			}
		}
		__enable_irq();
	}

	if(millis-lastcommutate>250){
		realspeed = 0;
	}
	{
		uint32_t el = ovf ? (millis-edgeMs)*1000 : cnt;
		uint32_t iv = eIvl>el ? eIvl : el;
		int32_t f = iv>=250000 ? 0 : (int32_t)(SPEEDX/6/iv);
		fastspeed = realdir ? f : -f;
	}
	u->PreHallValue = u->RunHallValue;
	//Hall fault score: HallEdgeIRQ owns PreRaw during normal rotation; only seed PreRaw here if invalid
	uint16_t hs = hallScore;
	if(hall_to_pos[raw]){
		if(!hall_to_pos[u->PreRaw]){
			__disable_irq();
			if(!hall_to_pos[u->PreRaw]) u->PreRaw = raw;
			__enable_irq();
		}
		if(hs) hs--;
	}else if(hs<HALL_TRIP){
		hs += 8;
	}
	hallScore = hs;

	int32_t pf = iOdom*POS_FINE;
	if(focHold) pf = focHoldPos;
	else if(pllOn&&hallAngleSure&&!com) pf -= (int32_t)(int16_t)(hallAngleSample-(int16_t)u->CWAngleTab[u->PreRaw])*POS_FINE/10923;
	hallPosFine = pf;
}


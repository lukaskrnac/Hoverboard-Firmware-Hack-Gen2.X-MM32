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
static uint16_t secW[8];             //per hall state its calibrated sector width (65536 per electrical turn)
static uint32_t secK[8];             //precomputed (secW[i]*CTRL_ARR+18)/36 per sector (zero div in ISR)
static uint32_t ctrlPerUs = 83;      //control period in us (precomputed at boot)
static uint32_t invPerQ16 = 790;     //65536 / ctrlPerUs (division-free /per in ISR)
static int32_t sineLeadMul = 20;     //24 - 4/pwmDiv (precomputed at boot)
static uint32_t speedX = 8571429;    //120000000 / WINDINGS
static uint32_t speedX6 = 1428571;   //20000000 / WINDINGS
static uint8_t hallCal;              //1: all six HALL_ANG(1..6) calibrated
static volatile u32 *hIdrA, *hIdrB, *hIdrC;
static uint32_t hMaskA, hMaskB, hMaskC;
static uint8_t hXor;
static uint32_t pllTh, pllBnd;     //angle tracker: angle, the boundary of the last edge (2^32 per electrical turn)
static int32_t pllW;               //its speed, angle per pwm period, signed
static uint8_t pllOn;
static uint32_t edgeMs;    //millis at the last hall edge: interval timing past the 65 ms of the us timer
static volatile int16_t CWShift = 0;    //extra angle advance in the direction of motion (65536 = 360 deg el), tuning over SWD
volatile int16_t sineAdvAng;            //static (SINE_ADV) + auto-load (ADV_LOAD) advance, 65536 = 360 deg el (bldc.c)
static volatile int32_t hallDelayQ10;   //HALL_DELAY * 1024 / ctrlPerUs (computed in speedupdate)
static volatile uint8_t irqRaw;         //hall state latched by HallEdgeIRQ
static volatile uint8_t irqPrev = 1;    //previous hall state whose sector just completed (width secW[irqPrev])
static volatile uint32_t irqIvl = 250000;    //us interval latched by HallEdgeIRQ
static volatile int8_t irqDir = 1;      //direction (+1/-1) latched by HallEdgeIRQ
static volatile uint32_t irqSeq;        //incremented by HallEdgeIRQ on every valid edge
#ifdef NO_FOC
volatile uint32_t diagHallGlitch;
volatile uint32_t diagPllSnap;
#endif
static uint32_t lastSeq;
static uint8_t hallIdx;
/*------------------ Private functions ----------------*/
void HALLModuleInit(HALLType *u);
uint8_t HALLModuleCalc(HALLType *u);

static void hallPinCache(uint16_t io, volatile u32** idr, uint32_t* mask){
	static GPIO_TypeDef* const hp[4] = { GPIOA, GPIOB, GPIOC, GPIOD };
	uint8_t pb = PinPortBit((uint8_t)io);
	if(pb!=0xFF&&(pb>>4)<4){ *idr = &hp[pb>>4]->IDR; *mask = 1u<<(pb&15); }
	else{ *idr = 0; *mask = 0; }
}

static inline uint8_t fastHallRaw(void){
	uint8_t h = (uint8_t)((hIdrC&&(*hIdrC&hMaskC) ? 4 : 0)|
	                      (hIdrB&&(*hIdrB&hMaskB) ? 2 : 0)|
	                      (hIdrA&&(*hIdrA&hMaskA) ? 1 : 0));
	return (uint8_t)(h^hXor);
}

static inline uint8_t blockAngleActive(void){
	return hallCal||hallDelayQ10||sineAdvAng;
}

uint8_t HallEdgePending(void){
	return irqSeq!=lastSeq;
}

void HallSetAdvance(int16_t advAng, int32_t delayUs){
	if(delayUs<0) delayUs = 0; else if(delayUs>200) delayUs = 200;
	sineAdvAng = advAng;
	hallDelayQ10 = ctrlPerUs ? (delayUs*1024)/(int32_t)ctrlPerUs : 0;
}

//Ideal 6-step block commutation step for calibrated electrical rotor angle (65536 = 360 deg el):
//sector 0 = [-30..+30 deg] around 0 deg, 1 = 60, 2 = 120, 3 = 180, 4 = 240, 5 = 300 deg.
static inline uint8_t blockStepForAngle(int16_t ang, int8_t cmddir){
	static const uint8_t fwd[6] = { 5, 6, 1, 2, 3, 4 };    //CMDDIR == +1 (rising angle, -dir)
	static const uint8_t rev[6] = { 2, 3, 4, 5, 6, 1 };    //CMDDIR == -1 (falling angle, +dir)
	uint8_t sec = (uint8_t)(((uint32_t)(uint16_t)(ang+5461)*6u)>>16);
	if(sec>=6) sec = 0;
	return cmddir==1 ? fwd[sec] : rev[sec];
}


/****************************************************************
	Function Name：HALLModuleInit
	Description：Initialize HALLModule Parameter
	Input：none
	Output：none
****************************************************************/
void HALLModuleInit(HALLType *u)
{
	uint8_t i;

	hallPinCache(HALLAPIN, &hIdrA, &hMaskA);
	hallPinCache(HALLBPIN, &hIdrB, &hMaskB);
	hallPinCache(HALLCPIN, &hIdrC, &hMaskC);
	{
		uint16_t hi = HALL_INVERT;
		hXor = hi==2 ? 1 : (hi==3 ? 6 : 0);
	}
	ctrlPerUs = (CTRL_ARR+18u)/36u;
	if(ctrlPerUs<1u) ctrlPerUs = 1u;
	invPerQ16 = (65536u+ctrlPerUs/2u)/ctrlPerUs;
#ifdef NO_FOC
	//HALLModuleCalc runs first in ADC ISR (~9 us after CNT=0): PWM center is 1.5*T - 9us (~1.39*T @ 12 kHz)
	sineLeadMul = 24-2/(int32_t)pwmDiv;
#else
	sineLeadMul = 24-4/(int32_t)pwmDiv;
#endif
	{
		uint32_t w = (WINDINGS>=2&&WINDINGS<=200) ? WINDINGS : 30u;
		speedX = 120000000u/w;
		speedX6 = 20000000u/w;
	}

	u->RunHallValue = hallpos(dir);
	u->PreHallValue = u->RunHallValue;
	u->PreRaw = fastHallRaw();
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
	hallCal = cal;
	secW[0] = secW[7] = 10922;
	secK[0] = secK[7] = (10922u*CTRL_ARR+18u)/36u;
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
		secW[i] = width;
		secK[i] = ((uint32_t)width*CTRL_ARR+18u)/36u;
	}

	u->MoveDir = 1;
	u->Angle = (int16_t)u->CWAngleTab[u->PreRaw];    //middle of the current sector

	for(i=0;i<8;i++)
	{
		u->HallTime[i] = 10000;
	}
	hallIdx = 0;
	irqRaw = u->PreRaw;
	irqPrev = u->PreRaw;
	irqIvl = 250000;
	irqDir = 1;
	irqSeq = lastSeq = 0;
	edgeMs = millis;
}

//2 ms main-loop speed update (realspeed and fastspeed): keeps all speed divisions out of the 12 kHz ADC ISR.
void HallSlowUpdate(void){
	TIM_TypeDef* tim = halltimen ? TIM2 : TIM3;
	uint32_t sum = 0, eIvl, cnt, eMs, lc;
	uint8_t ovf, rdir;
	__disable_irq();
	for(uint8_t j=0;j<6;j++) sum += HALL1.HallTime[j];
	eIvl = irqIvl;
	cnt = tim->CNT;
	ovf = (tim->SR&TIM_SR_UI)!=0;
	eMs = edgeMs;
	lc = lastcommutate;
	rdir = realdir;
	__enable_irq();

	HALL1.HallTimeSum = sum;
	if(millis-lc>250||sum==0){
		realspeed = 0;
	}else{
		uint32_t spd = speedX/sum;
		HALL1.SpeedTemp = (int16_t)(spd>30000u ? 30000u : spd);
		realspeed = rdir ? HALL1.SpeedTemp : -HALL1.SpeedTemp;
	}
	uint32_t el = ovf ? (millis-eMs)*1000u : cnt;
	uint32_t iv = eIvl>el ? eIvl : el;
	int32_t f = iv>=250000u ? 0 : (int32_t)(speedX6/iv);
	fastspeed = rdir ? f : -f;
}

//TIM2/TIM3 CC1 Hall-edge interrupt (NVIC priority 0): fires on every filtered Hall transition (TI1F_ED).
//In uncalibrated zero-advance block mode this commutates immediately on the Hall edge; in sine or
//calibrated/advanced block mode it captures exact hardware CCR1 timing for HALLModuleCalc() with zero race.
__attribute__((optimize("O2"))) void HallEdgeIRQ(void){
	TIM_TypeDef* tim = halltimen ? TIM2 : TIM3;
	uint32_t sr = tim->SR;
	uint32_t cap = tim->CCR1;    //us since previous filtered edge (reading CCR1 also clears CC1I)
	tim->SR = ~(TIM_SR_CC1I|TIM_SR_CC1O);
	if(!(sr&TIM_SR_CC1I)) return;

	uint8_t raw = fastHallRaw();
	uint8_t posNew = hall_to_pos[raw];
	if(!posNew){
#ifdef NO_FOC
		diagHallGlitch++;
#endif
		return;    //invalid 0 or 7 glitch; ADC ISR tracks persistent hall faults
	}

	if(COMMUTATION(DRIVEMODE)==COMMUT_BLOCK&&!blockbrake&&!regenShort&&!blockAngleActive()){
		uint8_t run = HALL1.CMDDIR==1 ? raw : (uint8_t)(7-raw);
		HALL1.RunHallValue = run;
		uint8_t ns = hall_to_pos[run];
		if(ns!=step){
			step = ns;
			commutate();
		}
	}

	uint8_t prev = HALL1.PreRaw;
	uint8_t posPrev = hall_to_pos[prev];
	if(raw==prev||!posPrev){
#ifdef NO_FOC
		diagHallGlitch++;
#endif
		return;
	}
	int8_t diff = (int8_t)(posNew-posPrev);
	if(diff<0) diff += 6;
	if(diff!=1&&diff!=5){
#ifdef NO_FOC
		diagHallGlitch++;
#endif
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
		if(cap<40){
#ifdef NO_FOC
			diagHallGlitch++;
#endif
			ivl = HALL1.HallTime[hallIdx];    //<40 us cannot be real (10000 rpm = 143 us)
		}else{
			ivl = cap;
		}
	}

	uint8_t reversal = (diff==1)!=(realdir==0);
	if(++hallIdx>=6) hallIdx = 0;
	if(diff==1){ HALL1.MoveDir = 1; realdir = 0; }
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

	irqPrev = prev;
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

__attribute__((optimize("O2"))) uint8_t HALLModuleCalc(HALLType *u){
	TIM_TypeDef* tim = halltimen ? TIM2 : TIM3;
	uint8_t com = COMMUTATION(DRIVEMODE)==COMMUT_BLOCK;
	uint8_t useAng = !com||blockAngleActive();
	uint32_t seq = 0, eIvl = 250000, cnt = 0;
	uint8_t eRaw = 1, ePrev = 1;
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
		ePrev = irqPrev;
		eIvl = irqIvl;
		eDir = irqDir;
		cnt = tim->CNT;
		__enable_irq();
		break;
	}

	uint8_t raw = fastHallRaw();    //direct GPIO IDR read (~0.15 us)
	u->RunHallValue = u->CMDDIR==1 ? raw : (uint8_t)(7-raw);

	uint8_t edge = (seq!=lastSeq);
	if(edge) lastSeq = seq;

	if(useAng){
		if(edge&&eIvl>=65535){
			//no speed known (below ~10 rpm, after a reversal): middle of the calibrated sector
			u->Angle = (int16_t)u->CWAngleTab[hall_to_pos[eRaw] ? eRaw : (hall_to_pos[raw] ? raw : 1)];
			u->IncAngleMax = 0;
			hallAngleSure = 0;
			pllOn = 0;
		}else if(edge){
			//alpha-beta PLL locked to hardware-captured Hall edges (HallEdgeIRQ):
			//uses precomputed secK[ePrev] and invPerQ16 for minimum divisions
			int32_t s = eDir;
			uint32_t ivl = eIvl<40 ? 40 : eIvl;
			uint32_t since = cnt+HALL_FILTER_US;
			if(since>ivl) since = ivl;
			uint32_t k = secK[hall_to_pos[ePrev] ? ePrev : 1];
			uint32_t q = k/ivl, r = k%ivl;
			int32_t wAbs = (int32_t)((q<<16)+(((r<<8)/ivl)<<8));
			int32_t wMeas = s>0 ? wAbs : -wAbs;
			uint32_t bnd = (uint32_t)(s>0 ? bndLo[eRaw] : bndHi[eRaw])<<16;
			int32_t dSince = (wAbs>>12)*(int32_t)((since*invPerQ16)>>4);
			uint32_t meas = bnd+(uint32_t)(s>0 ? dSince : -dSince);
			uint32_t pred = pllTh+(uint32_t)pllW;
			int32_t e = (int32_t)(meas-pred);
			if(!pllOn||(pllW>0)!=(s>0)||e>(2731<<16)||e<-(2731<<16)){
#ifdef NO_FOC
				if(pllOn&&(pllW>0)==(s>0)) diagPllSnap++;
#endif
				pllTh = meas; pllW = wMeas; pllOn = 1;
			}else{
				int32_t n = (int32_t)((ivl*invPerQ16)>>16);
				pllTh = pred+(uint32_t)(e>>3);
				int32_t de = e>>6;
				pllW += n>1 ? (de/n) : de;
			}
			pllBnd = bnd;
			hallAngleSure = 1;
		}else if(millis-lastcommutate>250||(millis-edgeMs)*1000>2*eIvl+5000){
			//standing or abrupt stop: middle of the calibrated sector
			if(hall_to_pos[raw]) u->Angle = (int16_t)u->CWAngleTab[raw];
			u->IncAngleMax = 0;
			hallAngleSure = 0;
			pllOn = 0;
		}else if(pllOn){
			uint32_t next = pllTh+(uint32_t)pllW;
			int32_t travel = (int32_t)(next-pllBnd), aw = pllW<0 ? -pllW : pllW;
			if(u->MoveDir<0) travel = -travel;
			if(travel<=(13653<<16)+aw) pllTh = next; else hallAngleSure = 0;
		}else if(hall_to_pos[raw]){
			//crawling / before PLL lock: always track current calibrated sector centre
			u->Angle = (int16_t)u->CWAngleTab[raw];
		}
		if(pllOn){
			//Division-free output lead: sine uses preloaded CCR, block switches immediately via COM (0.5 period),
			//plus precomputed hallDelayQ10 (HALL_DELAY) + static/auto-load advance (SINE_ADV/ADV_LOAD)
			int32_t aw = pllW<0 ? -pllW : pllW;
			int32_t baseLead = com ? (pllW>>1) : ((pllW>>4)*sineLeadMul);
			int32_t dk = hallDelayQ10;
			int32_t lead = dk ? (baseLead+(pllW>>10)*dk) : baseLead;
			u->IncAngle = (int16_t)(aw>>16);
			u->Angle = (int16_t)((pllTh+(uint32_t)lead)>>16)+(int16_t)(u->MoveDir*(CWShift+sineAdvAng));
			hallAngleSample = (int16_t)((pllTh-(uint32_t)(pllW>>3))>>16);
		}else{
			hallAngleSample = u->Angle;
		}
	}

	//Block commutation: calibrated/advanced angle-driven when hallang1..6 or delay/advance is set;
	//otherwise raw fallback for direction changes / mode switches between Hall edges.
	if(com&&!blockbrake&&!regenShort){
		if(useAng){
			uint8_t ns = blockStepForAngle(u->Angle, u->CMDDIR);
			if(ns!=step){
				step = ns;
				commutate();
			}
		}else{
			__disable_irq();
			uint8_t cur = fastHallRaw();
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
	else if(pllOn&&hallAngleSure&&!com) pf -= ((int32_t)(int16_t)(hallAngleSample-(int16_t)u->CWAngleTab[u->PreRaw])*96)>>16;
	hallPosFine = pf;
	return edge;
}


/*
 * ============================================================
 * IMP  –  Lab 4  (RESENI)
 * Nepretrzite vzorkovani pomoci ADC, zobrazeni vysledku na 7-segmentovem displeji
 * ===============================================================================
 *
 * Student/autor ID
 * ----------------
 * jmeno a prijmeni:
 * login na FIT VUT :
 *
 * ============================================================
 * Cilovy MCU : MCXC143VFT
 *
 * Vyuzite vyvody (piny)
 * --------------
 * PTC0/ADC0_SE14
 *    RPOT_SLIDE (posuvny potenciometr)
 *    PCR MUX = 0 (analogue / pin buffer disabled)
 *
 * Nastaveni hodin
 * ---------------
 * 48 MHz interni IRC (HIRC)
 * 24 MHz kmitocet hodin sbernice (Bus clock)
 * ---------------------------------------------------------------
 *
 * Nastaveni ADC0
 * --------------
 * Kanal              : SE14 (single-ended, PTC0)                   ADCH = 14 = 0b01110
 * Rozliseni          : 8-bit  →  result 0 … 255
 * Zdroj hodin        : internal clock = bus clock / 2 = 12 MHz     CFG1: ADICLK = 01b
 * Delicka hodin      : ADCK = (internal clock) / 8 = 1,5 MHz       CFG1: ADIV = 11b
 * Vykon vzorkovani   : long sample time                            CFG1: ADLSMP = 1
 * Prumerovani vzorku : 32 hardware samples                         SC3:  AVGE=1, AVGS=11b
 * Rezim vzorkovani   : continuous conversion                       SC3:  ADCO = 1
 * Preruseni          : conversion complete                         SC1[0]: AIEN = 1
 * IRQ cislo          : ADC0_IRQn (IRQ 15)
 *
 *
 * Vyvody pro displej
 * ------------------
 * Pripojeni vyvodu displeje LTC-4627G:
 * - spolecne anody pro DIGx, ovladani pres P-FET (LOW = P-FET ON -> HIGH na DIGx),
 * - segmenty aktivni v LOW, ovladani pres SEG_x
 * ---------------------------------------------------------------
 * PTE18 = SEG_A    PTE19 = SEG_B    PTE20 = SEG_C    PTE21 = SEG_D
 * PTE24 = SEG_E    PTE25 = SEG_F    PTE29 = SEG_G    PTE30 = SEG_DP
 * ---------------------------------------------------------------
 * Vyvody pro vyber cislic:
 * PTA1 = DIG1_SEL   PTA2 = DIG2_SEL   PTA4 = DIG3_SEL
 * PTC2 = DIG4_SEL
 *
 * Chovani displeje
 * ----------------
 * displej zobrazuje informaci ve formatu X.YZ
 * 8-bit vysledek z intervalu <0, 255> je transformovan na hodnotu
 * reprezentujici napeti (X.YZ) z intervalu 0.00 V az 3.30 V:
 * DIG1 = jednotky voltu (X) + desetinna carka/tecka
 * DIG2 = desetiny voltu (Y)
 * DIG3 = setiny voltu (Z)
 *
 * Pri casovem multiplexu x ms na cislici
 * je frekvence prekreslovani n-ciferneho displeje
 * 1/(n.x ms) = 1/(n.x 10^-3s) = 1000/(n.x) Hz
 * ============================================================
 */

#include "MCXC143.h"

/* ── Symboly ke zobrazeni ────────────────────────────────────────────────── */

#define SEG_A   (1u << 18)
#define SEG_B   (1u << 19)
#define SEG_C   (1u << 20)
#define SEG_D   (1u << 21)
#define SEG_E   (1u << 24)
#define SEG_F   (1u << 25)
#define SEG_G   (1u << 29)
#define SEG_DP  (1u << 30)
#define ALL_SEGS  (SEG_A|SEG_B|SEG_C|SEG_D|SEG_E|SEG_F|SEG_G|SEG_DP)
#define PATTERN_U (SEG_B|SEG_C|SEG_D|SEG_E|SEG_F)

#define DIG1  (1u << 1)   /* PTA1 */
#define DIG2  (1u << 2)   /* PTA2 */
#define DIG3  (1u << 4)   /* PTA4 */
#define DIG4  (1u << 2)   /* PTC2 */

static const uint32_t DIGIT_PATTERN[10] = {
    SEG_A|SEG_B|SEG_C|SEG_D|SEG_E|SEG_F,           /* 0 */
    SEG_B|SEG_C,                                   /* 1 */
    SEG_A|SEG_B|SEG_D|SEG_E|SEG_G,                 /* 2 */
    SEG_A|SEG_B|SEG_C|SEG_D|SEG_G,                 /* 3 */
    SEG_B|SEG_C|SEG_F|SEG_G,                       /* 4 */
    SEG_A|SEG_C|SEG_D|SEG_F|SEG_G,                 /* 5 */
    SEG_A|SEG_C|SEG_D|SEG_E|SEG_F|SEG_G,           /* 6 */
    SEG_A|SEG_B|SEG_C,                             /* 7 */
    SEG_A|SEG_B|SEG_C|SEG_D|SEG_E|SEG_F|SEG_G,     /* 8 */
    SEG_A|SEG_B|SEG_C|SEG_D|SEG_F|SEG_G,           /* 9 */
};

/* ── Vysledek (vzorek) ADC: zapsan v obsluze preruseni, precten v main) ──── */

static volatile uint8_t adc_result = 0;

/* ── Pomocne funkce  ─────────────────────────────────────────────────────── */

/* SysTick delay – 48 MHz core clock, 24-bit counter max ~349 ms */
#define SYSTICK_MAX_US 349000UL
static void delay_us(uint32_t us) {
    if (!us) return;
    if (us > SYSTICK_MAX_US) us = SYSTICK_MAX_US;
    SysTick->CTRL = 0; SysTick->VAL = 0;
    SysTick->LOAD = 48UL * us - 1UL;
    SysTick->CTRL = SysTick_CTRL_CLKSOURCE_Msk | SysTick_CTRL_ENABLE_Msk;
    while (!(SysTick->CTRL & SysTick_CTRL_COUNTFLAG_Msk)) {}
    SysTick->CTRL = 0;
}
static void delay_ms(uint32_t ms) {
    uint32_t c = ms / 349; while (c--) delay_us(349000UL);
    uint32_t r = ms % 349; if (r) delay_us(r * 1000UL);
}

static void display_off(void)
{
    GPIOE->PSOR = ALL_SEGS;
    GPIOA->PSOR = DIG1|DIG2|DIG3;
    GPIOC->PSOR = DIG4;
}

static void show_digit_123(uint32_t dig_porta_bit, uint8_t value, uint8_t dot)
{
    display_off();
    if(dot) GPIOE->PCOR = DIGIT_PATTERN[value] | SEG_DP;
    else GPIOE->PCOR = DIGIT_PATTERN[value];
    GPIOA->PCOR = dig_porta_bit;
}

static void show_pattern_4(uint32_t pattern)
{
    display_off();
    GPIOE->PCOR = pattern;
    GPIOC->PCOR = DIG4;
}

/* ── Obsluha preruseni od ADC0 (IRQ 15) ──────────────────────────────────── */

void ADC0_IRQHandler(void)
{
    /* UKOL 3: Precteni vysledku z R[0].
     * Cteni R[0] zaroven nuluje priznak COCO -> preruseni uz nezustane
     * aktivni (bez cteni by se obsluha volala porad dokola a main by
     * se nikdy nedostal ke slovu). V 8-bit rezimu je platnych dolnich 8 bitu. */
    adc_result = (uint8_t)ADC0->R[0];
}

/* ── Inicializace ────────────────────────────────────────────────────────── */

static void clock_init(void)
{
    SIM->COPC    = SIM_COPC_COPT(0);
    MCG->MC     |= MCG_MC_HIRCEN_MASK;
    MCG->C1      = (uint8_t)((MCG->C1 & ~MCG_C1_CLKS_MASK) | MCG_C1_CLKS(2));
    while ((MCG->S & MCG_S_CLKST_MASK) != MCG_S_CLKST(1)) { }
    SIM->CLKDIV1 = SIM_CLKDIV1_OUTDIV1(0) | SIM_CLKDIV1_OUTDIV4(1);
}

static void display_init(void)
{
    PORTE->PCR[18] = PORT_PCR_MUX(1); PORTE->PCR[19] = PORT_PCR_MUX(1);
    PORTE->PCR[20] = PORT_PCR_MUX(1); PORTE->PCR[21] = PORT_PCR_MUX(1);
    PORTE->PCR[24] = PORT_PCR_MUX(1); PORTE->PCR[25] = PORT_PCR_MUX(1);
    PORTE->PCR[29] = PORT_PCR_MUX(1); PORTE->PCR[30] = PORT_PCR_MUX(1);
    GPIOE->PDDR   |= ALL_SEGS;
    GPIOE->PSOR    = ALL_SEGS;

    PORTA->PCR[1]  = PORT_PCR_MUX(1); PORTA->PCR[2]  = PORT_PCR_MUX(1);
    PORTA->PCR[4]  = PORT_PCR_MUX(1);
    GPIOA->PDDR   |= DIG1|DIG2|DIG3;
    GPIOA->PSOR    = DIG1|DIG2|DIG3;

    PORTC->PCR[2]  = PORT_PCR_MUX(1);
    GPIOC->PDDR   |= DIG4;
    GPIOC->PSOR    = DIG4;

    display_off();
    for(int i=0; i<3; i++)
    {
        GPIOE->PCOR = SEG_DP;
        GPIOA->PCOR = (i==0? DIG1: (i==1? DIG2: (i==2? DIG3: 0)));
		delay_ms(25);
		display_off();
		delay_ms(25);
    }

    for(int i=0; i<50; i++)
    {
		display_off();
		show_digit_123(DIG1, 1, 1);
		delay_us(500);
		show_digit_123(DIG2, 2, 1);
		delay_us(500);
		show_digit_123(DIG3, 3, 1);
		delay_us(500);
    }


    display_off();
    for(int i=0; i<3; i++)
    {
		show_pattern_4(PATTERN_U);
		delay_ms(25);
		display_off();
		delay_ms(25);
    }

    display_off();
}

/*
 * Nakonfiguruje ADC0 pro 8-bit nepretrzite AD vzorkovani na kanalu SE14
 */
static void adc0_init(void)
{
    SIM->SCGC6 |= SIM_SCGC6_ADC0_MASK;

    /* UKOL 1 a) CFG1 (= 0x71)
     *   ADICLK = 01b -> vstupni hodiny = bus clock / 2 = 12 MHz
     *   ADIV   = 11b -> ADCK = 12 MHz / 8 = 1,5 MHz
     *   MODE   = 00b -> 8-bit vysledek (single-ended)
     *   ADLSMP = 1   -> long sample time                                  */
    ADC0->CFG1 = ADC_CFG1_ADICLK(1)
               | ADC_CFG1_ADIV(3)
               | ADC_CFG1_MODE(0)
               | ADC_CFG1_ADLSMP_MASK;

    /* UKOL 1 b) CFG2 (= 0x00)
     *   MUXSEL = 0 -> kanal 'a' (ADC0_SE14 = PTC0)
     *   ADACKEN = ADHSC = 0, ADLSTS = 00b (nejdelsi prodlouzeni vzorkovani) */
    ADC0->CFG2 = 0;

    /* UKOL 1 c) SC3 (= 0x0F)
     *   ADCO = 1    -> nepretrzity prevod
     *   AVGE = 1    -> hardwarove prumerovani
     *   AVGS = 11b  -> prumer z 32 vzorku                                 */
    ADC0->SC3 = ADC_SC3_ADCO_MASK
              | ADC_SC3_AVGE_MASK
              | ADC_SC3_AVGS(3);

    NVIC_ClearPendingIRQ(ADC0_IRQn);
    NVIC_EnableIRQ(ADC0_IRQn);

    /* UKOL 2: SC1[0] (= 0x4E) – zapis spusti prevod, proto az nakonec.
     *   AIEN = 1   -> preruseni pri COCO
     *   DIFF = 0   -> single-ended
     *   ADCH = 14  -> kanal SE14                                          */
    ADC0->SC1[0] = ADC_SC1_AIEN_MASK
                 | ADC_SC1_ADCH(14);
}

/* ── Main ────────────────────────────────────────────────────────────────── */

int main(void)
{
    // promenne, ktere muzete vyuzit
    uint32_t scaled;
    uint8_t jednotky;
    uint8_t desetiny;
    uint8_t setiny;


    clock_init();

    SIM->SCGC5 |= SIM_SCGC5_PORTA_MASK | SIM_SCGC5_PORTC_MASK
               |  SIM_SCGC5_PORTE_MASK;

    PORTC->PCR[0] = PORT_PCR_MUX(0); /* Analogovy vstup: vypni GPIO buffer */

    display_init();
    adc0_init();


    for (;;) {
        /* UKOL 4: prevod vzorku <0, 255> na napeti v setinach voltu <0, 330>.
         * 255 odpovida 3,30 V  ->  scaled = vzorek * 330 / 255
         * (max. 255 * 330 = 84150, v uint32_t bez preteceni)
         * Pro zaokrouhleni misto useknuti lze pouzit: (vzorek * 330 + 127) / 255 */
        uint8_t vzorek = adc_result;          /* jedno cteni sdilene promenne */

        scaled   = ((uint32_t)vzorek * 330u) / 255u;
        jednotky = (uint8_t)(scaled / 100u);          /* X */
        desetiny = (uint8_t)((scaled / 10u) % 10u);   /* Y */
        setiny   = (uint8_t)(scaled % 10u);           /* Z */

        /* UKOL 5: casovy multiplex X.YZ
         * 1 ms na cislici, 3 cislice -> 1000/(3*1) = cca 333 Hz (bez blikani) */
        display_off();
        show_digit_123(DIG1, jednotky, 1);    /* X + desetinna tecka */
        delay_us(1000);

        show_digit_123(DIG2, desetiny, 0);    /* Y */
        delay_us(1000);

        show_digit_123(DIG3, setiny, 0);      /* Z */
        delay_us(1000);
    }
}

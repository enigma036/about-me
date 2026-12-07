/*
 * ============================================================
 * IMP  –  Lab 3  (RESENI)
 * Generovani PWM casovacem TPM0 pro rizeni svitu RGB LED
 * ============================================================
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
 * ---------------------
 * PTD0   LED_R   TPM0_CH0   (ALT4)
 * PTD1   LED_G   TPM0_CH1   (ALT4)
 * PTD2   LED_B   TPM0_CH2   (ALT4)
 *
 * nastaveni TPM0
 * --------------
 * Clock source : IRC48M (48 MHz)  via SIM->SOPT2[TPMSRC = 1]
 * Prescaler    : /8               -> TPM clock: f_TPM = 6 MHz, T_TPM = 1/6 us
 * Modulo       : 255              -> PWM period = 256 ticks = T_PWM= ~42.6 us, f_PWM = ~23.4 kHz
 * Kanaly 0, 1, 2 : edge-aligned PWM, high-true pulses
 * (vystup v HIGH dokud stav citace < CnV -> jas = CnV / 255)
 * IRQ po preteceni TPM0: TPM0_IRQn = IRQ 17
 *
 * Ocekavane vysledne chovani vestavne aplikace
 * --------------------------------------------
 * Promenna 'brightness' cita 0, 1, ..., 255, 254, .., 0, ... (cyklicke plynule rozsveceni a pote pohasinani RGB LED).
 * Vsechny 3 kanaly (R, G, B) generuji stejny PWM signal.
 * TPM0 preteka s frekvenci ~23.4 kHz,
 * pomoci step_ready signalizuje TPM0_IRQHandler main()
 * kazdych 94 preteceni/obsluh s periodou ~4 ms dochazi ke zmene stridy PWM
 * (zmena 'brightness' vyvolana priznakem 'step_ready'),
 * s periodou ~1 s (po PWM_MAX+1 stridach) je zahajen novy ovladaci cyklus
 * (zmena 'direction' citani na 0->255 resp. 255->0).
 * ============================================================
 */

#include "MCXC143.h"

/* ── stav aplikace ───────────────────────────────────────────────────────── */

#define PWM_MAX  255                   /* 8-bitu na barevnou slozku: PWM strida 0-255 */

static volatile int brightness = 0;    /* aktualni intenzita svitu LED      */
static volatile int step_ready = 0;    /* TPM0_IRQHandler nastavi na 1 je-li cas
                                          na zmenu 'brightness' o krok dany 'direction' */
static volatile int direction  = 1;    /* +1 = rozsveceni, −1 = pohasinani  */

/* ── obsluha preruseni po preteceni TPM0 (IRQ 17) ────────────────────────── */

/*
 * Vyvolava se s frekvenci ~23.4 kHz.
 * Inkrementuje overflow_count, po 94 inkrementech (~4 ms) signalizuje do main():
 * - je potreba zmenit hodnotu 'brightness' o krok dany 'direction', a, v pripade
 *   dosazeni mezni hodnoty 'brightness' (0 resp. 255), zmenit 'direction',
 * - zmenit stridu PWM signalu.
 */
void TPM0_IRQHandler(void)
{
    static uint32_t overflow_count = 0;

    /* UKOL 1: Vynulovani priznaku preteceni TOF.
     * TOF je typu "write 1 to clear": zapis 1 ho vynuluje, zapis 0 nic nedela.
     * Bez vynulovani by preruseni zustalo aktivni a obsluha by se volala
     * porad dokola (main by se nikdy nedostal ke slovu). */
    TPM0->SC |= TPM_SC_TOF_MASK;

    overflow_count++;
    if (overflow_count >= 94) {
        overflow_count = 0;
        step_ready = 1;
    }
}

/* ── inicializace ────────────────────────────────────────────────────────── */

static void clock_init(void)
{
    SIM->COPC = SIM_COPC_COPT(0);
    MCG->MC |= MCG_MC_HIRCEN_MASK;
    MCG->C1  = (uint8_t)((MCG->C1 & ~MCG_C1_CLKS_MASK) | MCG_C1_CLKS(2));
    while ((MCG->S & MCG_S_CLKST_MASK) != MCG_S_CLKST(1)) { }
    SIM->CLKDIV1 = SIM_CLKDIV1_OUTDIV1(0) | SIM_CLKDIV1_OUTDIV4(1);
}

/*
 * Nastavi TPM0 pro synchronizovane generovani tri PWM signalu.
 */
static void tpm0_init(void)
{
    /* Povol hodiny pro PORTD a TPM0 */
    SIM->SCGC5 |= SIM_SCGC5_PORTD_MASK;
    SIM->SCGC6 |= SIM_SCGC6_TPM0_MASK;

    /* nastav IRC48M coby zdroj hodin TPM (TPMSRC = 01) */
    SIM->SOPT2 = (SIM->SOPT2 & ~SIM_SOPT2_TPMSRC_MASK) | SIM_SOPT2_TPMSRC(1);

    /* nastav vyvody coby vystupy TPM0 kanalu (ALT4 = MUX 4) */
    PORTD->PCR[0] = PORT_PCR_MUX(4);
    PORTD->PCR[1] = PORT_PCR_MUX(4);
    PORTD->PCR[2] = PORT_PCR_MUX(4);

    TPM0->SC  = 0;                         /* zastavte TPM0 pred jeho nastavenim */
    TPM0->CNT = 0;                         /* nulujte TPM0 pred spustenim TPM0 */

    /* UKOL 2 a) MOD = 255: citac pocita 0, 1, ..., 255, 0, ...
     *           -> perioda PWM = 256 tiku TPM hodin */
    TPM0->MOD = PWM_MAX;

    /* UKOL 2 b) CnSC = MSB | ELSB (= 0x28) -> edge-aligned PWM, high-true:
     *           vystup HIGH od preteceni citace do shody CNT == CnV, pak LOW
     * UKOL 2 c) CnV = 0 -> na zacatku strida 0 % (LED nesviti) */
    TPM0->CONTROLS[0].CnSC = TPM_CnSC_MSB_MASK | TPM_CnSC_ELSB_MASK;
    TPM0->CONTROLS[0].CnV  = 0;

    TPM0->CONTROLS[1].CnSC = TPM_CnSC_MSB_MASK | TPM_CnSC_ELSB_MASK;
    TPM0->CONTROLS[1].CnV  = 0;

    TPM0->CONTROLS[2].CnSC = TPM_CnSC_MSB_MASK | TPM_CnSC_ELSB_MASK;
    TPM0->CONTROLS[2].CnV  = 0;

    /* UKOL 2 d) Spusteni casovace (= 0x4B), zapis do SC az nakonec:
     *   TOIE = 1   -> preruseni pri preteceni
     *   CMOD = 01b -> citac bezi z interniho TPM clock (48 MHz)
     *   PS   = 011b-> delicka /8 -> 6 MHz                                  */
    TPM0->SC = TPM_SC_TOIE_MASK
             | TPM_SC_CMOD(1)
             | TPM_SC_PS(3);

    NVIC_ClearPendingIRQ(TPM0_IRQn);
    NVIC_EnableIRQ(TPM0_IRQn);
}

/* ── main ────────────────────────────────────────────────────────────────── */

int main(void)
{
    clock_init();
    tpm0_init();

    while (1) {
        if (step_ready) {
            step_ready = 0;

            brightness += direction;

            /* logika pro plynule rozsveceni a pohasinani RGB LED */
            if (brightness >= PWM_MAX) { brightness = PWM_MAX; direction = -1; }
            if (brightness <= 0)       { brightness = 0;       direction = +1; }

            /* UKOL 3: nova strida PWM pro vsechny tri slozky R, G, B.
             * Zapis do CnV se v PWM rezimu projevi az na konci periody,
             * takze pri zmene nevznikne "zubaty" impuls.
             *
             * Tip (konstantni barva, napr. oranzova RGB(255,165,0)):
             *   TPM0->CONTROLS[0].CnV = 255;   // R
             *   TPM0->CONTROLS[1].CnV = 165;   // G
             *   TPM0->CONTROLS[2].CnV = 0;     // B
             */
            TPM0->CONTROLS[0].CnV = brightness;   /* R */
            TPM0->CONTROLS[1].CnV = brightness;   /* G */
            TPM0->CONTROLS[2].CnV = brightness;   /* B */
        }
    }
}

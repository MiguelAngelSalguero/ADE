#include "xspips.h"
#include "xparameters.h"
#include "xparameters_ps.h"
#include "xil_printf.h"
#include "sleep.h"
#include "xiic.h"
#include "xgpio.h"
#include "xscugic.h"
#include "xil_exception.h"
#include "xil_types.h"
#include "xil_io.h"
#include "xstatus.h"
#include <stdint.h>


/* ── Registros AXI Timer ─────────────────────────────────────────────────── */
#define TCSR0_OFFSET    0x00
#define TLR0_OFFSET     0x04
#define TCR0_OFFSET     0x08


#define TCSR_UDT        (1 << 1)
#define TCSR_ARHT       (1 << 4)
#define TCSR_LOAD       (1 << 5)
#define TCSR_ENIT       (1 << 6)
#define TCSR_ENT        (1 << 7)
#define TCSR_T0INT      (1 << 8)


/* ── LPS22HH (presión, SPI) ──────────────────────────────────────────────── */
#define LPS_WHO_AM_I        0x0F
#define LPS_CTRL_REG1       0x10
#define LPS_STATUS          0x27
#define LPS_PRESS_OUT_XL    0x28
#define LPS_WHO_AM_I_VAL    0xB3


/* ── STTS22H (temperatura, I2C) ──────────────────────────────────────────── */
#define SENSOR_ADDR         0x3F
#define STTS22H_WHOAMI      0x01
#define STTS22H_CTRL        0x04
#define STTS22H_STATUS      0x05
#define STTS22H_TEMP_L_OUT  0x06
#define STTS22H_TEMP_H_OUT  0x07


/* ── Timer / GIC ─────────────────────────────────────────────────────────── */
#define TIMER_INTR_ID       121
#define INTC_DEVICE_ID      0
#define TIMER_LOAD_500MS    0x02FAF080U   /* 100 MHz × 0.5 s */


/* ── GPIO ────────────────────────────────────────────────────────────────── */
#define GPIO_CHANNEL        1
#define GPIO_CHANNEL2       2


#define LED_OFF     0x0
#define LED_BLUE    0x1
#define LED_GREEN   0x2
#define LED_RED     0x4
#define LED_MAGENTA 0x5
#define LED_WHITE   0x7


/* ── Media móvil ─────────────────────────────────────────────────────────── */
#define MA_SIZE 5


typedef struct {
    float buf[MA_SIZE];
    int idx;
    int count;
    float sum;
} MovAvg;


/* ── FSM ─────────────────────────────────────────────────────────────────── */
typedef enum { FSM_NORMAL, FSM_CALOR, FSM_FRIO, FSM_ALERTA } Estado;
typedef enum { MODO_AUTO, MODO_MANUAL } Modo;


#define T_FRIO_ENTRA    32.5f
#define T_FRIO_SALE     32.8f
#define T_CALOR_ENTRA   33.5f
#define T_CALOR_SALE    33.2f
#define P_ALERTA        1100.0f
#define P_ALERTA_SALE   1098.0f


/* ── Instancias globales ─────────────────────────────────────────────────── */
static XSpiPs  Spi;
static XIic    iic;
static XScuGic GicInst;
static XGpio   gpio0;
static XGpio   gpio1;


static volatile int TimerExpired = 0;


static MovAvg ma_temp, ma_pres;
static Estado estado = FSM_NORMAL;
static Modo   modo   = MODO_AUTO;
static int btn_last_pressed = 0;

/* SOLO añadido para manual de 5 medidas */
static int manual_count = 0;
static int manual_espera = 0;


/* ══════════════════════════════════════════════════════════════════════════
 *  Media móvil
 * ══════════════════════════════════════════════════════════════════════════ */
static void ma_init(MovAvg *m)
{
    int i;
    for (i = 0; i < MA_SIZE; i++) m->buf[i] = 0.0f;
    m->idx = 0;
    m->count = 0;
    m->sum = 0.0f;
}


static float ma_update(MovAvg *m, float val)
{
    m->sum -= m->buf[m->idx];
    m->buf[m->idx] = val;
    m->sum += val;
    m->idx = (m->idx + 1) % MA_SIZE;
    if (m->count < MA_SIZE) m->count++;
    return m->sum / (float)m->count;
}


/* ══════════════════════════════════════════════════════════════════════════
 *  FSM
 * ══════════════════════════════════════════════════════════════════════════ */
static Estado fsm_update(Estado estado_actual, float temp, float presion)
{
    if (presion > P_ALERTA)
        return FSM_ALERTA;
    if (estado_actual == FSM_ALERTA && presion > P_ALERTA_SALE)
        return FSM_ALERTA;


    switch (estado_actual) {
    case FSM_NORMAL:
        if (temp > T_CALOR_ENTRA) return FSM_CALOR;
        if (temp < T_FRIO_ENTRA)  return FSM_FRIO;
        return FSM_NORMAL;


    case FSM_CALOR:
        if (temp < T_CALOR_SALE) return FSM_NORMAL;
        return FSM_CALOR;


    case FSM_FRIO:
        if (temp > T_FRIO_SALE) return FSM_NORMAL;
        return FSM_FRIO;


    case FSM_ALERTA:
        return FSM_NORMAL;


    default:
        return FSM_NORMAL;
    }
}


static const char *fsm_nombre(Estado e)
{
    switch (e) {
    case FSM_NORMAL: return "NORMAL ";
    case FSM_CALOR:  return "CALOR  ";
    case FSM_FRIO:   return "FRIO   ";
    case FSM_ALERTA: return "ALERTA ";
    default:         return "???????";
    }
}


static u32 fsm_color(Estado e)
{
    switch (e) {
    case FSM_NORMAL: return LED_GREEN;
    case FSM_CALOR:  return LED_RED;
    case FSM_FRIO:   return LED_BLUE;
    case FSM_ALERTA: return LED_MAGENTA;
    default:         return LED_OFF;
    }
}


/* ══════════════════════════════════════════════════════════════════════════
 *  Timer
 * ══════════════════════════════════════════════════════════════════════════ */
static void timer_start(u32 load)
{
    u32 base = XPAR_XTMRCTR_0_BASEADDR;
    Xil_Out32(base + TCSR0_OFFSET, TCSR_T0INT);
    Xil_Out32(base + TLR0_OFFSET,  load);
    Xil_Out32(base + TCSR0_OFFSET, TCSR_LOAD | TCSR_UDT | TCSR_ARHT);
    Xil_Out32(base + TCSR0_OFFSET, TCSR_UDT  | TCSR_ARHT);
    Xil_Out32(base + TCSR0_OFFSET, TCSR_UDT  | TCSR_ARHT | TCSR_ENIT | TCSR_ENT);
}


static void timer_isr(void *ref)
{
    u32 base = XPAR_XTMRCTR_0_BASEADDR;
    u32 tcsr = Xil_In32(base + TCSR0_OFFSET);
    if (tcsr & TCSR_T0INT) {
        Xil_Out32(base + TCSR0_OFFSET, tcsr | TCSR_T0INT);
        TimerExpired = 1;
    }
}


/* ══════════════════════════════════════════════════════════════════════════
 *  GIC
 * ══════════════════════════════════════════════════════════════════════════ */
static int gic_init(void)
{
    XScuGic_Config *cfg;
    int Status;


    cfg = XScuGic_LookupConfig(INTC_DEVICE_ID);
    if (!cfg) { xil_printf("ERROR: GIC LookupConfig\r\n"); return XST_FAILURE; }


    Status = XScuGic_CfgInitialize(&GicInst, cfg, cfg->CpuBaseAddress);
    if (Status != XST_SUCCESS) { xil_printf("ERROR: GIC Init\r\n"); return Status; }


    XScuGic_SetPriorityTriggerType(&GicInst, TIMER_INTR_ID, 0xA0, 0x3);


    Status = XScuGic_Connect(&GicInst, TIMER_INTR_ID,
                             (Xil_ExceptionHandler)timer_isr, NULL);
    if (Status != XST_SUCCESS) { xil_printf("ERROR: GIC Connect\r\n"); return Status; }


    XScuGic_Enable(&GicInst, TIMER_INTR_ID);


    Xil_ExceptionInit();
    Xil_ExceptionRegisterHandler(XIL_EXCEPTION_ID_INT,
                                 (Xil_ExceptionHandler)XScuGic_InterruptHandler,
                                 &GicInst);
    Xil_ExceptionEnable();


    return XST_SUCCESS;
}


/* ══════════════════════════════════════════════════════════════════════════
 *  I2C – STTS22H
 * ══════════════════════════════════════════════════════════════════════════ */
static u8 stts22h_read_byte(XIic *iic_inst, u8 reg)
{
    u8 val = 0;
    XIic_Send(iic_inst->BaseAddress, SENSOR_ADDR, &reg, 1, XIIC_STOP);
    usleep(2000);
    XIic_Recv(iic_inst->BaseAddress, SENSOR_ADDR, &val, 1, XIIC_STOP);
    return val;
}


static void stts22h_write_byte(XIic *iic_inst, u8 reg, u8 val)
{
    u8 buf[2] = {reg, val};
    XIic_Send(iic_inst->BaseAddress, SENSOR_ADDR, buf, 2, XIIC_STOP);
}


/* ══════════════════════════════════════════════════════════════════════════
 *  SPI – LPS22HH
 * ══════════════════════════════════════════════════════════════════════════ */
static int lps_spi_init(XSpiPs *SpiInst)
{
    XSpiPs_Config *Cfg;
    int Status;


    Cfg = XSpiPs_LookupConfig(XPAR_SPI0_BASEADDR);
    if (!Cfg) return XST_FAILURE;


    Status = XSpiPs_CfgInitialize(SpiInst, Cfg, Cfg->BaseAddress);
    if (Status != XST_SUCCESS) return Status;


    Status = XSpiPs_SelfTest(SpiInst);
    if (Status != XST_SUCCESS) return Status;


    XSpiPs_SetOptions(SpiInst, XSPIPS_MASTER_OPTION | XSPIPS_FORCE_SSELECT_OPTION);
    XSpiPs_SetClkPrescaler(SpiInst, XSPIPS_CLK_PRESCALE_64);
    XSpiPs_SetSlaveSelect(SpiInst, 0);
    return XST_SUCCESS;
}


static int lps_write_reg(uint8_t reg, uint8_t val)
{
    uint8_t tx[2] = { reg & 0x7F, val }, rx[2];
    return XSpiPs_PolledTransfer(&Spi, tx, rx, 2);
}


static int lps_read_reg(uint8_t reg, uint8_t *val)
{
    uint8_t tx[2] = { 0x80 | (reg & 0x7F), 0x00 }, rx[2];
    int s = XSpiPs_PolledTransfer(&Spi, tx, rx, 2);
    if (s == XST_SUCCESS) *val = rx[1];
    return s;
}


static int lps_read_multi(uint8_t reg, uint8_t *buf, int len)
{
    uint8_t tx[16], rx[16];
    int i, s;
    if (len > 15) return XST_FAILURE;
    tx[0] = 0x80 | (reg & 0x7F);
    for (i = 1; i <= len; i++) tx[i] = 0x00;
    s = XSpiPs_PolledTransfer(&Spi, tx, rx, len + 1);
    if (s == XST_SUCCESS)
        for (i = 0; i < len; i++) buf[i] = rx[i + 1];
    return s;
}


static int32_t sign_extend24(uint32_t x)
{
    if (x & 0x00800000) x |= 0xFF000000;
    return (int32_t)x;
}


/* ══════════════════════════════════════════════════════════════════════════
 *  GPIO
 * ══════════════════════════════════════════════════════════════════════════ */
static void set_led(u32 color)
{
    XGpio_DiscreteWrite(&gpio0, GPIO_CHANNEL,  color);
    XGpio_DiscreteWrite(&gpio0, GPIO_CHANNEL2, color);
}


static int boton_pulsado(void)
{
    int raw = XGpio_DiscreteRead(&gpio1, GPIO_CHANNEL) & 0x1;
    int pressed = (raw == 0);


    if (pressed && !btn_last_pressed) {
        usleep(20000);
        raw = XGpio_DiscreteRead(&gpio1, GPIO_CHANNEL) & 0x1;
        pressed = (raw == 0);


        if (pressed) {
            btn_last_pressed = 1;
            return 1;
        }
    }


    if (!pressed)
        btn_last_pressed = 0;


    return 0;
}


/* ══════════════════════════════════════════════════════════════════════════
 *  Print helper
 * ══════════════════════════════════════════════════════════════════════════ */
static void print_medidas(const char *estado_txt, const char *modo_txt,
                          float temp_show, float temp_inst, float pres_show)
{
    int t_int  = (int)temp_show;
    int t_dec  = (int)((temp_show >= 0.0f ?
                       temp_show - (int)temp_show :
                       (int)temp_show - temp_show) * 100.0f);


    int ti_int = (int)temp_inst;
    int ti_dec = (int)((temp_inst >= 0.0f ?
                       temp_inst - (int)temp_inst :
                       (int)temp_inst - temp_inst) * 100.0f);


    int p_int  = (int)pres_show;
    int p_dec  = (int)((pres_show - (float)p_int) * 10.0f);
    if (p_dec < 0) p_dec = -p_dec;


    xil_printf("[%s/%s] Temp=%d.%02dC (inst=%d.%02d)  Pres=%d.%dhPa\r\n",
               estado_txt, modo_txt,
               t_int, t_dec,
               ti_int, ti_dec,
               p_int, p_dec);
}


/* ══════════════════════════════════════════════════════════════════════════
 *  main
 * ══════════════════════════════════════════════════════════════════════════ */
int main(void)
{
    int     Status;
    uint8_t who, status_reg, data[5];
    int32_t press_raw;
    float   press_hpa = 0.0f, press_media = 0.0f;
    u8      whoami, temp_l, temp_h;
    XIic_Config *iic_conf;
    int16_t raw_temp;
    float   temperature = 0.0f, temp_media = 0.0f;
    float   temp_fsm, pres_fsm;
    Estado  nuevo_estado;


    xil_printf("\r\n=== Sistema de Monitorizacion Ambiental ===\r\n");
    xil_printf("MANUAL: valores instantaneos + LEDs\r\n");
    xil_printf("AUTO: media movil de 5 muestras cada 0.5 s\r\n");


    Status = gic_init();
    if (Status != XST_SUCCESS) { xil_printf("ERROR GIC\r\n"); return -1; }


    TimerExpired = 0;
    timer_start(TIMER_LOAD_500MS);
    xil_printf("Timer OK (0.5s, IRQ ID=%d)\r\n", TIMER_INTR_ID);


    Status = XGpio_Initialize(&gpio0, XPAR_XGPIO_0_BASEADDR);
    if (Status != XST_SUCCESS) { xil_printf("ERROR GPIO0\r\n"); return -1; }


    Status = XGpio_Initialize(&gpio1, XPAR_XGPIO_1_BASEADDR);
    if (Status != XST_SUCCESS) { xil_printf("ERROR GPIO1\r\n"); return -1; }


    XGpio_SetDataDirection(&gpio0, GPIO_CHANNEL,  0x0);
    XGpio_SetDataDirection(&gpio0, GPIO_CHANNEL2, 0x0);
    XGpio_SetDataDirection(&gpio1, GPIO_CHANNEL,  0xFFFFFFFF);
    set_led(LED_OFF);


    iic_conf = XIic_LookupConfig(XPAR_XIIC_0_BASEADDR);
    if (!iic_conf) { xil_printf("ERROR IIC CFG\r\n"); return -1; }


    Status = XIic_CfgInitialize(&iic, iic_conf, iic_conf->BaseAddress);
    if (Status != XST_SUCCESS) { xil_printf("ERROR IIC INIT\r\n"); return -1; }


    Status = XIic_Start(&iic);
    if (Status != XST_SUCCESS) { xil_printf("ERROR IIC START\r\n"); return -1; }


    whoami = stts22h_read_byte(&iic, STTS22H_WHOAMI);
    xil_printf("STTS22H WHO_AM_I = 0x%02X\r\n", whoami);


    stts22h_write_byte(&iic, STTS22H_CTRL, 0x0C);


    {
        u8 t_out = 100;
        do {
            status_reg = stts22h_read_byte(&iic, STTS22H_STATUS);
            usleep(5000);
            t_out--;
        } while (!(status_reg & 0x01) && t_out > 0);
    }


    Status = lps_spi_init(&Spi);
    if (Status != XST_SUCCESS) { xil_printf("ERROR SPI\r\n"); return -1; }


    Status = lps_read_reg(LPS_WHO_AM_I, &who);
    if (Status != XST_SUCCESS) { xil_printf("ERROR WHO_AM_I\r\n"); return -1; }


    xil_printf("LPS22HH WHO_AM_I = 0x%02X\r\n", who);
    if (who != LPS_WHO_AM_I_VAL) { xil_printf("Sensor presion no detectado\r\n"); return -1; }


    lps_write_reg(LPS_CTRL_REG1, 0x1A);   /* BDU=1, ODR=2Hz aprox para muestreo 0.5 s */
    usleep(200000);


    ma_init(&ma_temp);
    ma_init(&ma_pres);


    xil_printf("Sistema listo. Boton cambia AUTOMATICO<->MANUAL\r\n");
    xil_printf("Modo inicial: AUTOMATICO\r\n\r\n");


    while (1) {

        while (TimerExpired == 0) {
            if (boton_pulsado()) {
                if (modo == MODO_AUTO) {
                    modo = MODO_MANUAL;
                    manual_count = 0;
                    manual_espera = 0;
                    xil_printf("[BOTON] Modo: MANUAL\r\n");
                } else {
                    modo = MODO_AUTO;
                    manual_count = 0;
                    manual_espera = 0;
                    xil_printf("[BOTON] Modo: AUTOMATICO\r\n");
                }
            }
        }
        TimerExpired = 0;

        if (modo == MODO_MANUAL && manual_espera) {
            continue;
        }

        /* ── Leer temperatura instantánea ──────────────────────────────── */
        temp_l = stts22h_read_byte(&iic, STTS22H_TEMP_L_OUT);
        temp_h = stts22h_read_byte(&iic, STTS22H_TEMP_H_OUT);
        raw_temp    = (int16_t)((int16_t)temp_h * 256 + (int16_t)temp_l);
        temperature = (float)raw_temp / 100.0f;


        /* ── Leer presión instantánea ──────────────────────────────────── */
        Status = lps_read_reg(LPS_STATUS, &status_reg);
        if (Status != XST_SUCCESS) {
            xil_printf("ERROR LPS_STATUS\r\n");
            break;
        }


        if (status_reg & 0x03) {
            Status = lps_read_multi(LPS_PRESS_OUT_XL, data, 5);
            if (Status != XST_SUCCESS) {
                xil_printf("ERROR presion\r\n");
                break;
            }


            press_raw = sign_extend24(((uint32_t)data[2] << 16) |
                                      ((uint32_t)data[1] <<  8) |
                                       (uint32_t)data[0]);
            press_hpa = (float)press_raw / 4096.0f;
        }


        if (modo == MODO_MANUAL) {
            temp_fsm = temperature;
            pres_fsm = press_hpa;
            nuevo_estado = fsm_update(estado, temp_fsm, pres_fsm);
            if (nuevo_estado != estado) {
                xil_printf("[FSM] %s -> %s\r\n",
                           fsm_nombre(estado), fsm_nombre(nuevo_estado));
                estado = nuevo_estado;
            }
            set_led(fsm_color(estado));

            print_medidas(fsm_nombre(estado), "MANUAL", temperature, temperature, press_hpa);

            manual_count++;
            if (manual_count >= 5) {
                manual_espera = 1;
                xil_printf("[MANUAL] 5 medidas completadas. Pulse el boton para cambiar de modo.\r\n");
            }
        }
        else {
            temp_media  = ma_update(&ma_temp, temperature);
            press_media = ma_update(&ma_pres, press_hpa);


            temp_fsm = temp_media;
            pres_fsm = press_media;
            nuevo_estado = fsm_update(estado, temp_fsm, pres_fsm);
            if (nuevo_estado != estado) {
                xil_printf("[FSM] %s -> %s\r\n",
                           fsm_nombre(estado), fsm_nombre(nuevo_estado));
                estado = nuevo_estado;
            }
            set_led(fsm_color(estado));


            print_medidas(fsm_nombre(estado), "AUTO  ", temp_media, temperature, press_media);
        }
    }


    return 0;
}
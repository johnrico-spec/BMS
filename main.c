#include <ti/devices/msp/msp.h>
#include <stdio.h>
#include "ti_msp_dl_config.h"
#include "BMS_protocol.h"
#define DELAY (32e6)
#include <time.h>

static void delayMS(uint32_t ms) { while (ms--) delay_cycles(32000); }

extern uint8_t use_crc;

void print_time_and_date()
{
    time_t now;
    struct tm *timeinfo;
    time(&now);
    now += 8 * 3600;
    timeinfo = gmtime(&now);
    printf("Date/Time: %04d-%02d-%02d %02d:%02d:%02d\n",
           timeinfo->tm_year + 1900, timeinfo->tm_mon + 1, timeinfo->tm_mday,
           timeinfo->tm_hour, timeinfo->tm_min, timeinfo->tm_sec);
}

void print_timestamp()
{
    time_t now;
    struct tm *timeinfo;
    time(&now);
    now += 8 * 3600;
    timeinfo = gmtime(&now);
    printf("[%04d-%02d-%02d %02d:%02d:%02d] ",
           timeinfo->tm_year + 1900, timeinfo->tm_mon + 1, timeinfo->tm_mday,
           timeinfo->tm_hour, timeinfo->tm_min, timeinfo->tm_sec);
}

char enableReadFlag = 0;
unsigned int debug[20] = {0};
unsigned char I2Ctxbuff1[8] = {0x90,0x00,0x00,0x00,0x00,0x00,0x00,0x00};
unsigned char I2Ctxbuff[8]  = {0x12,0x00,0x00,0x00,0x00,0x00,0x00,0x00};
unsigned char I2Ctxbuff2[8] = {0x92,0x00,0x00,0x00,0x00,0x00,0x00,0x00};
unsigned char I2Crxbuff[8]  = {0x00};
unsigned char I2Crxbuff1[32] = {0x00};

/* --- I2C1 Buffers and Flags --- */
#define I2C1_TX_MAX_PACKET_SIZE (16)
#define I2C1_RX_MAX_PACKET_SIZE (16)
static uint8_t  i2c1TxPacket[I2C1_TX_MAX_PACKET_SIZE];
static volatile uint32_t i2c1TxLen   = 9;
static volatile uint32_t i2c1TxCount = 0;
static uint8_t  i2c1RxPacket[I2C1_RX_MAX_PACKET_SIZE];
static volatile uint32_t i2c1RxLen   = I2C1_RX_MAX_PACKET_SIZE;
static volatile uint32_t i2c1RxCount = 0;
static volatile bool i2c1_update_requested = false;

extern void     BQ769x2_Init(void);
extern void     BQ769x2_SleepDisable(void);
extern uint16_t BQ769x2_ReadVoltage(uint8_t command);
extern float    BQ769x2_ReadTemperature(uint8_t command);
extern void     BQ769x2_ReadAllVoltages(void);
extern void     BQ769x2_ReadCurrent(void);
extern void     BQ769x2_ReadAllTemperatures(void);
extern void     BQ769x2_ReadFETStatus(void);

static void update_tx_from_cells(void)
{
    uint16_t stackvoltage = BQ769x2_ReadVoltage(StackVoltage);
    uint16_t ts1 = (uint16_t)BQ769x2_ReadTemperature(TS1Temperature);
  //  uint16_t soc = BQ34Z100_ReadSOC();
    uint16_t soh = BQ34Z100_ReadStateOfHealth();
    uint16_t cc  = BQ34Z100_ReadCycleCount();
    uint16_t ttf = BQ34Z100_ReadTimetoFull();

    i2c1TxPacket[0] = (uint8_t)(stackvoltage & 0xFF);
    i2c1TxPacket[1] = (uint8_t)((stackvoltage >> 8) & 0xFF);
    i2c1TxPacket[2] = (uint8_t)(ts1 & 0xFF);
    i2c1TxPacket[3] = (uint8_t)((ts1 >> 8) & 0xFF);
    i2c1TxPacket[4] = SOC_GetPercent();
    i2c1TxPacket[5] = soh;
    i2c1TxPacket[6] = cc;
    i2c1TxPacket[7] = (uint8_t)(ttf & 0xFF);
    i2c1TxPacket[8] = (uint8_t)((ttf >> 8) & 0xFF);
    i2c1TxLen   = 9;
    i2c1TxCount = 0;
}

void I2C_1_INST_IRQHandler(void)
{
    uint32_t pend = DL_I2C_getPendingInterrupt(I2C_1_INST);
    switch (pend)
    {
        case DL_I2C_IIDX_TARGET_START:
            i2c1TxCount = 0;
            i2c1RxCount = 0;
            DL_I2C_flushTargetTXFIFO(I2C_1_INST);
            break;
        case DL_I2C_IIDX_TARGET_RXFIFO_TRIGGER:
            while (DL_I2C_isTargetRXFIFOEmpty(I2C_1_INST) != true) {
                if (i2c1RxCount < i2c1RxLen)
                    i2c1RxPacket[i2c1RxCount++] = DL_I2C_receiveTargetData(I2C_1_INST);
                else
                    (void)DL_I2C_receiveTargetData(I2C_1_INST);
            }
            if (i2c1RxCount >= 1 && i2c1RxPacket[0] == 0x01)
                i2c1_update_requested = true;
            break;
        case DL_I2C_IIDX_TARGET_TXFIFO_TRIGGER:
            if (i2c1TxCount < i2c1TxLen)
                i2c1TxCount += DL_I2C_fillTargetTXFIFO(I2C_1_INST,
                    &i2c1TxPacket[i2c1TxCount], (i2c1TxLen - i2c1TxCount));
            else
                while (DL_I2C_transmitTargetDataCheck(I2C_1_INST, 0x00) != false);
            break;
        case DL_I2C_IIDX_TARGET_STOP:
            DL_GPIO_togglePins(GPIO_LEDS_PORT, GPIO_LEDS_USER_LED_1_PIN);
            break;
        default:
            break;
    }
}

int main(void)
{
    SYSCFG_DL_init();
    I2C_init();
    DL_GPIO_setPins(GPIO_LEDS_PORT, GPIO_LEDS_USER_LED_1_PIN);
    DL_SYSCTL_disableSleepOnExit();
    NVIC_EnableIRQ(I2C_0_INST_INT_IRQN);
    NVIC_EnableIRQ(GPIO_GRP_0_INT_IRQN);

    // ===== CRC DISABLE SEQUENCE =====
    delayMS(2000);      // wait for BQ76942 to fully wake up
    use_crc = 1;        // CRC ON — IC boots with CRC enabled
    CommandSubcommands(SWAP_TO_I2C);  // send SWAP command WITH CRC
    delayMS(50);        // wait for IC to switch mode
    use_crc = 0;        // CRC OFF — IC now in plain I2C mode
    delayMS(10);
    printf("CRC disabled\n");
    // ================================

    BQ769x2_Init();
    delayUS(1000);
    SOC_Init();

    DL_I2C_enableInterrupt(
        I2C_1_INST,
        DL_I2C_INTERRUPT_TARGET_TXFIFO_TRIGGER |
        DL_I2C_INTERRUPT_TARGET_RXFIFO_TRIGGER |
        DL_I2C_INTERRUPT_TARGET_STOP |
        DL_I2C_INTERRUPT_TARGET_START);

#ifdef DL_I2C_setTargetAddress
    DL_I2C_setTargetAddress(I2C_1_INST, I2C_1_TARGET_OWN_ADDR);
#elif defined(DL_I2C_setTargetOwnAddress)
    DL_I2C_setTargetOwnAddress(I2C_1_INST, I2C_1_TARGET_OWN_ADDR);
#endif

    NVIC_EnableIRQ(I2C_1_INST_INT_IRQN);

    BQ769x2_SleepDisable();
    update_tx_from_cells();
    if (i2c1TxLen > 0)
        i2c1TxCount += DL_I2C_fillTargetTXFIFO(I2C_1_INST, &i2c1TxPacket[0], i2c1TxLen);

    uint32_t loop_counter = 0;

    while (1) {
        if (i2c1_update_requested) {
            i2c1_update_requested = false;
            update_tx_from_cells();
            if (i2c1TxLen > 0) {
                i2c1TxCount = 0;
                i2c1TxCount += DL_I2C_fillTargetTXFIFO(I2C_1_INST, &i2c1TxPacket[0], i2c1TxLen);
            }
        }
        loop_counter++;
        printf("======== LOOP COUNT: %u ========\n", loop_counter);
        SOC_Update(); 
        delay_cycles(DELAY);
        /*buttonNow = (DL_GPIO_readPins(GPIOA, BUTTONS_BUTTON_1_PIN) == 0); // ACTIVE-LOW

        if (buttonNow != lastButtonState)
        {
            delayUS(20000); // simple debounce (20 ms)

            if (buttonNow)
            {
                CommandSubcommands(ALL_FETS_ON);
                printf("Button RELEASED -> FETs ON\n");
            }
            else
            {
                
                CommandSubcommands(ALL_FETS_OFF);
                printf("Button PRESSED -> FETs OFF\n");
            }

            lastButtonState = buttonNow;
        }*/
        
    }
    return 0;
}
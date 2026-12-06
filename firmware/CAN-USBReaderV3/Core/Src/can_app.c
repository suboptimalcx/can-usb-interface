/**
 * can_app.c - Two-channel CAN / CAN FD reader (test firmware)
 *
 * All settings are at the top of can_app.h.
 *
 * How it works (big picture):
 *  1. can_app_init() configures both FDCAN controllers: bit timing, an
 *     "accept every frame" filter, the receive interrupt - then starts them.
 *  2. When a frame arrives, the FDCAN hardware stores it in a tiny 3-frame
 *     FIFO and raises an interrupt. HAL_FDCAN_RxFifo0Callback() (below)
 *     immediately copies it into a bigger queue in RAM (128 frames), so
 *     nothing is lost while the main loop is busy printing.
 *  3. can_app_poll(), called from the while(1) loop in main.c, takes frames
 *     out of the queue and prints one text line per frame, sends the test
 *     frames once per second and reports bus errors in plain words.
 */
#include "can_app.h"

#include <stdarg.h>
#include <stdbool.h>
#include <stdio.h>
#include <string.h>

#if (CAN_APP_BOARD == CAN_APP_BOARD_CUSTOM)
#include "usbd_cdc_if.h"
extern USBD_HandleTypeDef hUsbDeviceFS;      /* created by CubeMX in usb_device.c */
#else
extern UART_HandleTypeDef hlpuart1;          /* created by CubeMX in main.c       */
#endif

extern FDCAN_HandleTypeDef hfdcan1;          /* created by CubeMX in main.c       */
extern FDCAN_HandleTypeDef hfdcan2;

#define NUM_CH 2u
static FDCAN_HandleTypeDef *const ch_handle[NUM_CH] = { &hfdcan1, &hfdcan2 };

/* Sample point = where inside each bit the controller "looks" at the bus.
 * 80 % is the usual recommendation (CiA 601-3) for both phases.          */
#define NOMINAL_SAMPLE_POINT_PERMILLE 800u
#define DATA_SAMPLE_POINT_PERMILLE    800u

/* ------------------------------------------------------------------------ */
/* Activity LEDs: light up for a moment whenever a frame is received/sent.  */
/* ------------------------------------------------------------------------ */
typedef struct { GPIO_TypeDef *port; uint16_t pin; } led_t;

#if (CAN_APP_BOARD == CAN_APP_BOARD_CUSTOM)
static const led_t ch_led[NUM_CH] = { { GPIOA, GPIO_PIN_5 }, { GPIOA, GPIO_PIN_2 } }; /* D1 = CAN1, D2 = CAN2 */
#else
/* Nucleo: only one user LED (green LD2 on PA5). PA2 is the UART TX there. */
static const led_t ch_led[NUM_CH] = { { GPIOA, GPIO_PIN_5 }, { NULL, 0u } };
#endif

#define LED_FLASH_MS 30u
static volatile uint8_t activity[NUM_CH];     /* set by interrupt, cleared by main loop */
static uint32_t led_on_time[NUM_CH];
static bool     led_is_on[NUM_CH];

/* ------------------------------------------------------------------------ */
/* Frame queue (ring buffer) between the interrupt and the main loop.       */
/* ------------------------------------------------------------------------ */
#define FLAG_EXT 0x01u   /* 29-bit (extended) identifier           */
#define FLAG_RTR 0x02u   /* remote frame: a request, carries no data */
#define FLAG_FD  0x04u   /* CAN FD frame                           */
#define FLAG_BRS 0x08u   /* CAN FD frame sent with bit-rate switch */
#define FLAG_ESI 0x10u   /* sender was error-passive               */
#define FLAG_TX  0x20u   /* frame sent by us (test frame)          */

typedef struct {
    uint32_t time_ms;    /* HAL_GetTick() when the frame was received/sent */
    uint32_t id;         /* 11-bit or 29-bit identifier                    */
    uint8_t  ch;         /* 0 = CAN1, 1 = CAN2                             */
    uint8_t  flags;      /* FLAG_... bits                                  */
    uint8_t  len;        /* number of data bytes (0..64)                   */
    uint8_t  data[64];
} frame_t;

#define QUEUE_LEN 128u                    /* must be a power of two */
static frame_t queue[QUEUE_LEN];
static volatile uint32_t q_head;          /* next free slot (advanced by writers)  */
static volatile uint32_t q_tail;          /* next frame to print (main loop only)  */

/* statistics */
static volatile uint32_t cnt_queue_full[NUM_CH];  /* frames dropped: queue was full */
static volatile uint32_t cnt_fifo_lost[NUM_CH];   /* hardware FIFO overflow events  */
static uint32_t rep_queue_full[NUM_CH], rep_fifo_lost[NUM_CH]; /* already reported */

static void queue_push(const frame_t *f)
{
    /* Interrupts off for a few hundred ns so two writers can never collide. */
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    if ((q_head - q_tail) >= QUEUE_LEN) {
        cnt_queue_full[f->ch]++;
    } else {
        queue[q_head & (QUEUE_LEN - 1u)] = *f;
        __DMB();
        q_head++;
    }
    __set_PRIMASK(primask);
}

static bool queue_pop(frame_t *out)
{
    if (q_tail == q_head) {
        return false;
    }
    *out = queue[q_tail & (QUEUE_LEN - 1u)];
    __DMB();
    q_tail++;
    return true;
}

/* CAN FD length codes: DLC 0..8 = 0..8 bytes, 9..15 = 12,16,20,24,32,48,64 bytes */
static const uint8_t dlc_to_len[16] = { 0, 1, 2, 3, 4, 5, 6, 7, 8, 12, 16, 20, 24, 32, 48, 64 };
static const uint32_t hal_dlc[16] = {
    FDCAN_DLC_BYTES_0,  FDCAN_DLC_BYTES_1,  FDCAN_DLC_BYTES_2,  FDCAN_DLC_BYTES_3,
    FDCAN_DLC_BYTES_4,  FDCAN_DLC_BYTES_5,  FDCAN_DLC_BYTES_6,  FDCAN_DLC_BYTES_7,
    FDCAN_DLC_BYTES_8,  FDCAN_DLC_BYTES_12, FDCAN_DLC_BYTES_16, FDCAN_DLC_BYTES_20,
    FDCAN_DLC_BYTES_24, FDCAN_DLC_BYTES_32, FDCAN_DLC_BYTES_48, FDCAN_DLC_BYTES_64
};

static uint8_t channel_of(const FDCAN_HandleTypeDef *h)
{
    return (uint8_t)((h->Instance == FDCAN1) ? 0u : 1u);
}

/* Move every frame waiting in the hardware FIFO into our queue. */
static void drain_rx_fifo(FDCAN_HandleTypeDef *h)
{
    const uint8_t ch = channel_of(h);
    FDCAN_RxHeaderTypeDef hdr;
    frame_t f;

    while (HAL_FDCAN_GetRxFifoFillLevel(h, FDCAN_RX_FIFO0) > 0u) {
        if (HAL_FDCAN_GetRxMessage(h, FDCAN_RX_FIFO0, &hdr, f.data) != HAL_OK) {
            break;
        }
        uint32_t dlc = hdr.DataLength;
        if (dlc > 15u) {
            dlc >>= 16;                     /* older HAL versions stored the DLC shifted */
        }
        f.time_ms = HAL_GetTick();
        f.id      = hdr.Identifier;
        f.ch      = ch;
        f.len     = dlc_to_len[dlc & 0x0Fu];
        f.flags   = 0u;
        if (hdr.IdType == FDCAN_EXTENDED_ID)         { f.flags |= FLAG_EXT; }
        if (hdr.RxFrameType == FDCAN_REMOTE_FRAME)   { f.flags |= FLAG_RTR; }
        if (hdr.FDFormat == FDCAN_FD_CAN)            { f.flags |= FLAG_FD;  }
        if (hdr.BitRateSwitch == FDCAN_BRS_ON)       { f.flags |= FLAG_BRS; }
        if (hdr.ErrorStateIndicator == FDCAN_ESI_PASSIVE) { f.flags |= FLAG_ESI; }
        queue_push(&f);
        activity[ch] = 1u;
    }
}

/* Called by the HAL from the FDCANx interrupt (FDCAN1_IT0 / FDCAN2_IT0). */
void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo0ITs)
{
    if ((RxFifo0ITs & FDCAN_IT_RX_FIFO0_MESSAGE_LOST) != 0u) {
        cnt_fifo_lost[channel_of(hfdcan)]++;
    }
    drain_rx_fifo(hfdcan);
}

/* ------------------------------------------------------------------------ */
/* Text output: lines are collected in out_buf and sent in one go.          */
/* ------------------------------------------------------------------------ */
static char     out_buf[1024];
static uint32_t out_len;

#if (CAN_APP_BOARD == CAN_APP_BOARD_CUSTOM)
static uint8_t usb_tx_buf[sizeof(out_buf)];

static void out_flush(void)
{
    if (out_len == 0u) {
        return;
    }
    USBD_CDC_HandleTypeDef *hcdc = (USBD_CDC_HandleTypeDef *)hUsbDeviceFS.pClassData;
    if ((hUsbDeviceFS.dev_state == USBD_STATE_CONFIGURED) && (hcdc != NULL)) {
        const uint32_t t0 = HAL_GetTick();
        while (hcdc->TxState != 0u) {          /* previous USB transfer still running */
            if ((HAL_GetTick() - t0) > 20u) {  /* PC is not reading: drop this text   */
                out_len = 0u;
                return;
            }
        }
        memcpy(usb_tx_buf, out_buf, out_len);
        (void)CDC_Transmit_FS(usb_tx_buf, (uint16_t)out_len);
    }
    out_len = 0u;                              /* not connected: text is dropped */
}
#else
static void out_flush(void)
{
    if (out_len == 0u) {
        return;
    }
    (void)HAL_UART_Transmit(&hlpuart1, (uint8_t *)out_buf, (uint16_t)out_len, 1000u);
    out_len = 0u;
}
#endif

static void out_write(const char *s, uint32_t n)
{
    while (n > 0u) {
        if (out_len == sizeof(out_buf)) {
            out_flush();
        }
        uint32_t chunk = sizeof(out_buf) - out_len;
        if (chunk > n) {
            chunk = n;
        }
        memcpy(&out_buf[out_len], s, chunk);
        out_len += chunk;
        s += chunk;
        n -= chunk;
    }
}

static void out_str(const char *s)
{
    out_write(s, (uint32_t)strlen(s));
}

static void out_printf(const char *fmt, ...)
{
    char line[200];
    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(line, sizeof(line), fmt, ap);
    va_end(ap);
    if (n < 0) {
        return;
    }
    if ((uint32_t)n >= sizeof(line)) {
        n = (int)sizeof(line) - 1;
    }
    out_write(line, (uint32_t)n);
}

/* One line per frame, similar to Linux "candump":
 *      12.345  CAN1  RX       123  [8]   11 22 33 44 55 66 77 88
 *      12.400  CAN2  RX  18FF50E5  [8]   01 02 03 04 05 06 07 08
 *      13.000  CAN1  TX       201  [64]  00 00 00 0D 04 05 ...  FD BRS     */
static void print_frame(const frame_t *f)
{
    static const char hex[] = "0123456789ABCDEF";
    char line[300];
    int n = snprintf(line, sizeof(line), "%7lu.%03lu  CAN%u  %s  ",
                     (unsigned long)(f->time_ms / 1000u), (unsigned long)(f->time_ms % 1000u),
                     (unsigned)(f->ch + 1u), ((f->flags & FLAG_TX) != 0u) ? "TX" : "RX");
    if ((f->flags & FLAG_EXT) != 0u) {
        n += snprintf(&line[n], sizeof(line) - (uint32_t)n, "%08lX", (unsigned long)f->id);
    } else {
        n += snprintf(&line[n], sizeof(line) - (uint32_t)n, "     %03lX", (unsigned long)f->id);
    }
    n += snprintf(&line[n], sizeof(line) - (uint32_t)n, "  [%u]%s", (unsigned)f->len,
                  (f->len < 10u) ? "   " : "  ");

    if ((f->flags & FLAG_RTR) != 0u) {
        n += snprintf(&line[n], sizeof(line) - (uint32_t)n, "remote request");
    } else {
        for (uint32_t i = 0u; i < f->len; i++) {
            line[n++] = hex[f->data[i] >> 4];
            line[n++] = hex[f->data[i] & 0x0Fu];
            line[n++] = ' ';
        }
    }
    if ((f->flags & FLAG_FD) != 0u)  { memcpy(&line[n], " FD", 3);  n += 3; }
    if ((f->flags & FLAG_BRS) != 0u) { memcpy(&line[n], " BRS", 4); n += 4; }
    if ((f->flags & FLAG_ESI) != 0u) { memcpy(&line[n], " ESI", 4); n += 4; }
    line[n++] = '\r';
    line[n++] = '\n';
    out_write(line, (uint32_t)n);
}

/* ------------------------------------------------------------------------ */
/* Bit timing                                                               */
/* ------------------------------------------------------------------------ */
/* One bit is split into "time quanta" (tq):
 *   | sync (1 tq) |      seg1 (tq)      | seg2 (tq) |
 *                                       ^ sample point
 * bit rate = FDCAN clock / (prescaler * (1 + seg1 + seg2))
 * This function finds the smallest prescaler that gives the exact bit rate. */
typedef struct {
    uint32_t presc, seg1, seg2, sjw;
} bit_timing_t;

static bool calc_bit_timing(uint32_t clk_hz, uint32_t bitrate, uint32_t sp_permille,
                            uint32_t max_presc, uint32_t max_seg1, uint32_t max_seg2,
                            uint32_t max_sjw, bit_timing_t *t)
{
    for (uint32_t presc = 1u; presc <= max_presc; presc++) {
        if ((clk_hz % (presc * bitrate)) != 0u) {
            continue;                            /* bit rate would not be exact */
        }
        const uint32_t tq = clk_hz / (presc * bitrate);  /* time quanta per bit */
        if (tq < 8u) {
            break;                               /* too coarse - give up        */
        }
        const uint32_t before_sp = (tq * sp_permille + 500u) / 1000u;
        const uint32_t seg1 = before_sp - 1u;
        const uint32_t seg2 = tq - before_sp;
        if ((seg1 < 1u) || (seg2 < 1u) || (seg1 > max_seg1) || (seg2 > max_seg2)) {
            continue;
        }
        t->presc = presc;
        t->seg1  = seg1;
        t->seg2  = seg2;
        t->sjw   = (seg2 < max_sjw) ? seg2 : max_sjw;
        return true;
    }
    return false;
}

static void print_timing(const char *name, uint32_t bitrate, const bit_timing_t *t)
{
    const uint32_t tq = 1u + t->seg1 + t->seg2;
    const uint32_t sp = ((1u + t->seg1) * 1000u) / tq;
    out_printf("  %-8s %7lu bit/s : prescaler %lu, %lu tq/bit (seg1 %lu, seg2 %lu, sjw %lu), sample point %lu.%lu %%\r\n",
               name, (unsigned long)bitrate, (unsigned long)t->presc, (unsigned long)tq,
               (unsigned long)t->seg1, (unsigned long)t->seg2, (unsigned long)t->sjw,
               (unsigned long)(sp / 10u), (unsigned long)(sp % 10u));
}

/* ------------------------------------------------------------------------ */
/* Channel set-up                                                           */
/* ------------------------------------------------------------------------ */
static bool app_started;
static bit_timing_t nominal_bt, data_bt;

static bool channel_start(uint8_t ch)
{
    FDCAN_HandleTypeDef *h = ch_handle[ch];

    /* Settings made here replace the FDCAN parameters typed into CubeMX. */
    h->Init.ClockDivider       = FDCAN_CLOCK_DIV1;
    h->Init.FrameFormat        = FDCAN_FRAME_FD_BRS;   /* can receive classic AND FD frames */
#if (CAN_APP_MODE == CAN_APP_MODE_LOOPBACK)
    h->Init.Mode               = FDCAN_MODE_INTERNAL_LOOPBACK;
#elif (CAN_APP_MODE == CAN_APP_MODE_SILENT)
    h->Init.Mode               = FDCAN_MODE_BUS_MONITORING;
#else
    h->Init.Mode               = FDCAN_MODE_NORMAL;
#endif
    h->Init.AutoRetransmission = DISABLE;   /* test frames are sent once, never repeated forever */
    h->Init.TransmitPause      = DISABLE;
    h->Init.ProtocolException  = DISABLE;
    h->Init.NominalPrescaler     = nominal_bt.presc;
    h->Init.NominalTimeSeg1      = nominal_bt.seg1;
    h->Init.NominalTimeSeg2      = nominal_bt.seg2;
    h->Init.NominalSyncJumpWidth = nominal_bt.sjw;
    h->Init.DataPrescaler        = data_bt.presc;
    h->Init.DataTimeSeg1         = data_bt.seg1;
    h->Init.DataTimeSeg2         = data_bt.seg2;
    h->Init.DataSyncJumpWidth    = data_bt.sjw;
    h->Init.StdFiltersNbr      = 0u;        /* no filter lists ...                         */
    h->Init.ExtFiltersNbr      = 0u;        /* ... the global filter below accepts all     */
    h->Init.TxFifoQueueMode    = FDCAN_TX_FIFO_OPERATION;

    if (HAL_FDCAN_Init(h) != HAL_OK) {
        return false;
    }
    /* Accept every standard and extended frame (incl. remote frames) into RX FIFO 0. */
    if (HAL_FDCAN_ConfigGlobalFilter(h, FDCAN_ACCEPT_IN_RX_FIFO0, FDCAN_ACCEPT_IN_RX_FIFO0,
                                     FDCAN_FILTER_REMOTE, FDCAN_FILTER_REMOTE) != HAL_OK) {
        return false;
    }
    /* Needed to SEND fast CAN FD frames (data phase above 1 Mbit/s). */
    if (CAN_APP_DATA_BITRATE > 1000000u) {
        uint32_t tdc_offset = data_bt.presc * data_bt.seg1;     /* = data sample point */
        if (tdc_offset > 127u) {
            tdc_offset = 127u;
        }
        (void)HAL_FDCAN_ConfigTxDelayCompensation(h, tdc_offset, 0u);
        (void)HAL_FDCAN_EnableTxDelayCompensation(h);
    }
    if (HAL_FDCAN_ActivateNotification(h, FDCAN_IT_RX_FIFO0_NEW_MESSAGE |
                                          FDCAN_IT_RX_FIFO0_MESSAGE_LOST, 0u) != HAL_OK) {
        return false;
    }
    return (HAL_FDCAN_Start(h) == HAL_OK);
}
 
static uint32_t fdcan_clk;
static bool     timing_ok;x
static bool     ch_ok[NUM_CH];
static volatile bool host_opened;

static void print_banner(void)
{
    out_str("\r\n\r\n==================================================================\r\n");
#if (CAN_APP_BOARD == CAN_APP_BOARD_CUSTOM)
    out_str(" 2-channel CAN reader  |  board: CAN-USBReaderV3\r\n");
#else
    out_str(" 2-channel CAN reader  |  board: NUCLEO-G491RE\r\n");
#endif
#if (CAN_APP_MODE == CAN_APP_MODE_LOOPBACK)
    out_str(" mode: LOOPBACK self-test (frames stay inside the chip)\r\n");
#elif (CAN_APP_MODE == CAN_APP_MODE_SILENT)
    out_str(" mode: SILENT (listen only, never touches the bus)\r\n");
#else
    out_str(" mode: NORMAL (receives and acknowledges frames)\r\n");
#endif
    out_printf(" CPU clock %lu MHz, FDCAN clock %lu MHz\r\n",
               (unsigned long)(HAL_RCC_GetSysClockFreq() / 1000000u), (unsigned long)(fdcan_clk / 1000000u));
    if (!timing_ok) {
        out_str(" ERROR: this bit rate cannot be made from the FDCAN clock.\r\n"
                "        Use an FDCAN clock of 80 MHz (or 40/160 MHz) - see the guide.\r\n");
        return;
    }
    print_timing("nominal", CAN_APP_NOMINAL_BITRATE, &nominal_bt);
    print_timing("FD data", CAN_APP_DATA_BITRATE, &data_bt);
    for (uint8_t ch = 0u; ch < NUM_CH; ch++) {
        out_printf(" CAN%u (%s): %s\r\n", (unsigned)(ch + 1u),
                   (ch == 0u) ? "FDCAN1, RX=PB8  TX=PB9 " : "FDCAN2, RX=PB12 TX=PB13",
                   ch_ok[ch] ? "started" : "FAILED to start");
    }
#if defined(FDCAN1_IT0_IRQn)
    if ((NVIC_GetEnableIRQ(FDCAN1_IT0_IRQn) == 0u) || (NVIC_GetEnableIRQ(FDCAN2_IT0_IRQn) == 0u)) {
        out_str(" NOTE: FDCAN 'interrupt 0' is not enabled in CubeMX (NVIC tab).\r\n"
                "       It still works, but bursts of frames may be lost.\r\n");
    }
#endif
#if defined(FLASH_OPTR_nSWBOOT0)
    if ((FLASH->OPTR & FLASH_OPTR_nSWBOOT0) != 0u) {
        out_str(" WARNING: option bit nSWBOOT0 = 1, so pin PB8 (BOOT0) decides what starts\r\n"
                "          after reset. PB8 is CAN1 RX and a transceiver holds it HIGH, so after\r\n"
                "          a power-up the ST bootloader would start instead of this program.\r\n"
                "          Fix once: STM32CubeProgrammer > OB > User Configuration >\r\n"
                "          untick nSWBOOT0 (keep nBOOT0 ticked) > Apply.\r\n");
    }
#endif
    out_str("==================================================================\r\n");
    out_str("       time  bus   dir       id  len   data\r\n");
}

/* Called from the USB driver (usbd_cdc_if.c) when a PC program such as PuTTY
 * opens the COM port: the start-up text is printed again, because text sent
 * before the port was open is lost. */
void can_app_host_opened(void)
{
    host_opened = true;
}

void can_app_init(void)
{
    /* Weak pull-ups on both RX pins (PB8, PB12): an unconnected channel then
     * reads a quiet ("recessive") bus instead of random noise. Harmless when
     * a transceiver is connected, because it drives the pin itself. */
    MODIFY_REG(GPIOB->PUPDR, GPIO_PUPDR_PUPD8 | GPIO_PUPDR_PUPD12,
               GPIO_PUPDR_PUPD8_0 | GPIO_PUPDR_PUPD12_0);

    fdcan_clk = HAL_RCCEx_GetPeriphCLKFreq(RCC_PERIPHCLK_FDCAN);
    const bool ok_nom = calc_bit_timing(fdcan_clk, CAN_APP_NOMINAL_BITRATE, NOMINAL_SAMPLE_POINT_PERMILLE,
                                        512u, 256u, 128u, 128u, &nominal_bt);
    const bool ok_dat = calc_bit_timing(fdcan_clk, CAN_APP_DATA_BITRATE, DATA_SAMPLE_POINT_PERMILLE,
                                        32u, 32u, 16u, 16u, &data_bt);
    timing_ok = ok_nom && ok_dat;
    if (timing_ok) {
        for (uint8_t ch = 0u; ch < NUM_CH; ch++) {
            ch_ok[ch] = channel_start(ch);
        }
    }
    print_banner();
    out_flush();
    app_started = true;
}

/* ------------------------------------------------------------------------ */
/* Test frames (bench testing only)                                         */
/* ------------------------------------------------------------------------ */
static uint32_t test_counter;

__attribute__((unused)) static void send_test_frame(uint8_t ch, bool fd)
{
    FDCAN_HandleTypeDef *h = ch_handle[ch];
    if (HAL_FDCAN_GetTxFifoFreeLevel(h) == 0u) {
        return;                          /* earlier frames still waiting - skip */
    }
    frame_t f;
    memset(&f, 0, sizeof(f));
    f.ch    = ch;
    f.id    = (fd ? 0x200u : 0x100u) + ch + 1u;   /* CAN1: 0x101/0x201, CAN2: 0x102/0x202 */
    f.len   = fd ? 64u : 8u;
    f.flags = FLAG_TX | (fd ? (FLAG_FD | FLAG_BRS) : 0u);
    f.data[0] = (uint8_t)(test_counter >> 24);
    f.data[1] = (uint8_t)(test_counter >> 16);
    f.data[2] = (uint8_t)(test_counter >> 8);
    f.data[3] = (uint8_t)(test_counter);
    for (uint32_t i = 4u; i < f.len; i++) {
        f.data[i] = (uint8_t)i;
    }

    FDCAN_TxHeaderTypeDef th;
    memset(&th, 0, sizeof(th));
    th.Identifier          = f.id;
    th.IdType              = FDCAN_STANDARD_ID;
    th.TxFrameType         = FDCAN_DATA_FRAME;
    th.DataLength          = hal_dlc[fd ? 15u : 8u];
    th.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    th.BitRateSwitch       = fd ? FDCAN_BRS_ON : FDCAN_BRS_OFF;
    th.FDFormat            = fd ? FDCAN_FD_CAN : FDCAN_CLASSIC_CAN;
    th.TxEventFifoControl  = FDCAN_NO_TX_EVENTS;
    th.MessageMarker       = 0u;

    if (HAL_FDCAN_AddMessageToTxFifoQ(h, &th, f.data) == HAL_OK) {
        f.time_ms = HAL_GetTick();
        queue_push(&f);                  /* show our own frame as a "TX" line */
        activity[ch] = 1u;
    }
}

/* ------------------------------------------------------------------------ */
/* Bus health: report state changes in plain words.                         */
/* ------------------------------------------------------------------------ */
typedef enum { BUS_ACTIVE = 0, BUS_WARNING, BUS_PASSIVE, BUS_OFF } bus_state_t;
static bus_state_t last_state[NUM_CH];
static uint32_t    last_error[NUM_CH];

static const char *error_name(uint32_t lec)
{
    switch (lec) {
    case FDCAN_PROTOCOL_ERROR_STUFF: return "STUFF";
    case FDCAN_PROTOCOL_ERROR_FORM:  return "FORM";
    case FDCAN_PROTOCOL_ERROR_ACK:   return "ACK";
    case FDCAN_PROTOCOL_ERROR_BIT1:  return "BIT1";
    case FDCAN_PROTOCOL_ERROR_BIT0:  return "BIT0";
    case FDCAN_PROTOCOL_ERROR_CRC:   return "CRC";
    default:                         return "none";
    }
}

static const char *error_hint(uint32_t lec)
{
    switch (lec) {
    case FDCAN_PROTOCOL_ERROR_ACK:
        return "nobody acknowledged our frame: is the other node connected, started (e.g. in Cangaroo), at the same bit rate, GND linked?";
    case FDCAN_PROTOCOL_ERROR_BIT0:
    case FDCAN_PROTOCOL_ERROR_BIT1:
        return "we read back something else than we sent: check TX/RX wires and transceiver power (or nothing is connected)";
    case FDCAN_PROTOCOL_ERROR_STUFF:
    case FDCAN_PROTOCOL_ERROR_FORM:
    case FDCAN_PROTOCOL_ERROR_CRC:
        return "garbled bits: usually a different bit rate, CANH/CANL swapped or missing termination";
    default:
        return "";
    }
}

static void check_bus(uint8_t ch)
{
    FDCAN_HandleTypeDef *h = ch_handle[ch];
    FDCAN_ProtocolStatusTypeDef ps;
    FDCAN_ErrorCountersTypeDef ec;

    if ((HAL_FDCAN_GetProtocolStatus(h, &ps) != HAL_OK) ||
        (HAL_FDCAN_GetErrorCounters(h, &ec) != HAL_OK)) {
        return;
    }
    if ((ps.LastErrorCode != FDCAN_PROTOCOL_ERROR_NONE) &&
        (ps.LastErrorCode != FDCAN_PROTOCOL_ERROR_NO_CHANGE)) {
        last_error[ch] = ps.LastErrorCode;
    }

    bus_state_t st = BUS_ACTIVE;
    if (ps.BusOff != 0u)            { st = BUS_OFF; }
    else if (ps.ErrorPassive != 0u) { st = BUS_PASSIVE; }
    else if (ps.Warning != 0u)      { st = BUS_WARNING; }

    if (st != last_state[ch]) {
        static const char *const names[] = {
            "OK (error-active)", "ERROR-WARNING (96+ errors)",
            "ERROR-PASSIVE (128+ errors)", "BUS-OFF (stopped, restarting)"
        };
        out_printf("# CAN%u state: %s  [TX errors %lu, RX errors %lu, last error %s]\r\n",
                   (unsigned)(ch + 1u), names[st], (unsigned long)ec.TxErrorCnt,
                   (unsigned long)ec.RxErrorCnt, error_name(last_error[ch]));
        if ((st != BUS_ACTIVE) && (error_hint(last_error[ch])[0] != '\0')) {
            out_printf("#   hint: %s\r\n", error_hint(last_error[ch]));
        }
        last_state[ch] = st;
    }
    if (ps.BusOff != 0u) {
        /* The controller stopped itself. Clearing INIT starts the automatic
         * recovery (it waits for 128 x 11 quiet bits, then rejoins the bus). */
        CLEAR_BIT(h->Instance->CCCR, FDCAN_CCCR_INIT);
    }

    if (cnt_queue_full[ch] != rep_queue_full[ch]) {
        out_printf("# CAN%u: %lu frames dropped so far (text output too slow for this bus load)\r\n",
                   (unsigned)(ch + 1u), (unsigned long)cnt_queue_full[ch]);
        rep_queue_full[ch] = cnt_queue_full[ch];
    }
    if (cnt_fifo_lost[ch] != rep_fifo_lost[ch]) {
        out_printf("# CAN%u: hardware receive FIFO overflowed %lu times\r\n",
                   (unsigned)(ch + 1u), (unsigned long)cnt_fifo_lost[ch]);
        rep_fifo_lost[ch] = cnt_fifo_lost[ch];
    }
}

/* ------------------------------------------------------------------------ */
/* Main loop work                                                           */
/* ------------------------------------------------------------------------ */
static void update_leds(uint32_t now)
{
    for (uint8_t ch = 0u; ch < NUM_CH; ch++) {
        if (ch_led[ch].port == NULL) {
            continue;
        }
        if (activity[ch] != 0u) {
            activity[ch] = 0u;
            HAL_GPIO_WritePin(ch_led[ch].port, ch_led[ch].pin, GPIO_PIN_SET);
            led_on_time[ch] = now;
            led_is_on[ch] = true;
        } else if (led_is_on[ch] && ((now - led_on_time[ch]) >= LED_FLASH_MS)) {
            HAL_GPIO_WritePin(ch_led[ch].port, ch_led[ch].pin, GPIO_PIN_RESET);
            led_is_on[ch] = false;
        }
    }
}

void can_app_poll(void)
{
    static uint32_t t_test, t_ch2, t_status;
    static bool ch2_due;

    if (!app_started) {
        return;
    }
    if (!timing_ok) {            /* nothing to do but show the error again when PuTTY opens */
        if (host_opened) {
            host_opened = false;
            print_banner();
        }
        out_flush();
        return;
    }
    const uint32_t now = HAL_GetTick();

    if (host_opened) {           /* PuTTY just opened the port: show the start-up text again */
        host_opened = false;
        print_banner();
    }

    /* Safety net: if the FDCAN interrupt is not enabled, collect frames here. */
    for (uint8_t ch = 0u; ch < NUM_CH; ch++) {
        const uint32_t primask = __get_PRIMASK();
        __disable_irq();
        drain_rx_fifo(ch_handle[ch]);
        __set_PRIMASK(primask);
    }

    /* 1) print up to 16 queued frames per call */
    frame_t f;
    for (uint32_t n = 0u; (n < 16u) && queue_pop(&f); n++) {
        print_frame(&f);
    }

    /* 2) test frames once per second: CAN1 first, CAN2 half a second later.
     *    The test frames are sent only once (no automatic retry). If both
     *    channels sent at the same moment onto a shared bus, one frame would
     *    lose arbitration and be dropped, so the two channels take turns. */
#if (CAN_APP_SEND_TEST_FRAMES != 0) && (CAN_APP_MODE != CAN_APP_MODE_SILENT)
    {
        const bool fd = (CAN_APP_MODE == CAN_APP_MODE_LOOPBACK) || (CAN_APP_SEND_FD_TEST != 0);
        if ((now - t_test) >= 1000u) {
            t_test = now;
            send_test_frame(0u, false);
            if (fd) {
                send_test_frame(0u, true);
            }
            t_ch2   = now + 500u;
            ch2_due = true;
        }
        if (ch2_due && ((int32_t)(now - t_ch2) >= 0)) {
            ch2_due = false;
            send_test_frame(1u, false);
            if (fd) {
                send_test_frame(1u, true);
            }
            test_counter++;
        }
    }
#else
    (void)t_test;
    (void)t_ch2;
    (void)ch2_due;
#endif

    /* 3) bus health every 100 ms */
    if ((now - t_status) >= 100u) {
        t_status = now;
        for (uint8_t ch = 0u; ch < NUM_CH; ch++) {
            check_bus(ch);
        }
    }

    update_leds(now);
    out_flush();
}

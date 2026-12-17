/* Host unit tests for the STM32 receiver. Built by tests/host/run.sh, which generates
 * build/extracted.c from the HOSTTEST blocks of Haptic_Drumsticks_STM32/Core/Src/main.c.
 * Everything below the #include of extracted.c is test code; everything in extracted.c
 * is the real firmware code. Tests run in order and share main.c's static state
 * (function-local statics such as the haptic seq and the parser's per-stick last seq
 * cannot be reset), so each test works with deltas or resets the global counters. */
#include "host_stubs.h"
#include "contract.h"
#include "extracted.c"

/* ======================================================================== */
/* Fakes                                                                    */
/* ======================================================================== */
USART_TypeDef host_usart2_regs, host_lpuart1_regs;
SAI_Block_TypeDef host_sai1a_regs;
UART_HandleTypeDef huart2 = { USART2, HAL_UART_STATE_READY, HAL_UART_STATE_BUSY_RX };
UART_HandleTypeDef hlpuart1 = { LPUART1, HAL_UART_STATE_READY, HAL_UART_STATE_READY };
SAI_HandleTypeDef hsai_BlockA1 = { SAI1_Block_A };

/* Interrupt masking / critical sections: track depth so unbalanced use is caught. */
static int irq_depth, crit_depth, crit_max_depth;
void host_disable_irq(void) { irq_depth++; }
void host_enable_irq(void) { irq_depth--; }
void host_enter_critical(void) { if (++crit_depth > crit_max_depth) crit_max_depth = crit_depth; }
void host_exit_critical(void) { crit_depth--; }

uint32_t osKernelGetTickFreq(void) { return 1000U; }

/* imuQueue: FIFO with a test-chosen capacity. */
#define FAKE_Q_MAX 2048
static imu_msg_t q_buf[FAKE_Q_MAX];
static unsigned q_cap = FAKE_Q_MAX, q_head, q_count;
osStatus_t osMessageQueuePut(osMessageQueueId_t mq_id, const void *msg_ptr, uint8_t msg_prio, uint32_t timeout)
{
  (void)mq_id; (void)msg_prio;
  if (timeout != 0U) { fprintf(stderr, "osMessageQueuePut called with timeout %u from the RX ISR\n", timeout); abort(); }
  if (q_count >= q_cap) return osErrorResource;
  memcpy(&q_buf[(q_head + q_count) % FAKE_Q_MAX], msg_ptr, sizeof(imu_msg_t));
  q_count++;
  return osOK;
}
static int q_pop(imu_msg_t *m)
{
  if (q_count == 0) return 0;
  *m = q_buf[q_head];
  q_head = (q_head + 1) % FAKE_Q_MAX;
  q_count--;
  return 1;
}
static void q_reset(unsigned cap) { q_cap = cap; q_head = 0; q_count = 0; }

/* USART2 TX: records every frame handed to HAL_UART_Transmit_IT; stays BUSY_TX until
 * the test calls tx_complete(). tx_ret forces a HAL error. */
#define TX_LOG_MAX 64
static uint8_t tx_log[TX_LOG_MAX][16];
static uint16_t tx_log_len[TX_LOG_MAX];
static int tx_log_n;
static HAL_StatusTypeDef tx_ret = HAL_OK;
HAL_StatusTypeDef HAL_UART_Transmit_IT(UART_HandleTypeDef *huart, const uint8_t *pData, uint16_t Size)
{
  if (huart->gState != HAL_UART_STATE_READY) return HAL_BUSY;
  if (tx_ret != HAL_OK) return tx_ret;
  if (tx_log_n < TX_LOG_MAX && Size <= 16) {
    memcpy(tx_log[tx_log_n], pData, Size);   /* copy now: the caller reuses its buffer */
    tx_log_len[tx_log_n] = Size;
    tx_log_n++;
  }
  huart->gState = HAL_UART_STATE_BUSY_TX;
  return HAL_OK;
}
static void tx_complete(void)   /* what the USART2 TC interrupt does */
{
  huart2.gState = HAL_UART_STATE_READY;
  HAL_UART_TxCpltCallback(&huart2);
}

/* USART2 RX DMA: a 128-byte circular ring like DMA1_Channel3. dma_pos is where the DMA
 * writes next. HAL_UARTEx_ReceiveToIdle_DMA restarts it from the top. */
static uint16_t dma_pos;
static int rx_start_calls;
HAL_StatusTypeDef HAL_UARTEx_ReceiveToIdle_DMA(UART_HandleTypeDef *huart, uint8_t *pData, uint16_t Size)
{
  if (pData != rx_dma || Size != sizeof(rx_dma)) { fprintf(stderr, "unexpected RX DMA buffer\n"); abort(); }
  huart->RxState = HAL_UART_STATE_BUSY_RX;
  dma_pos = 0;
  rx_start_calls++;
  return HAL_OK;
}

/* SAI */
static HAL_StatusTypeDef sai_ret = HAL_OK;
static int sai_start_calls;
HAL_StatusTypeDef HAL_SAI_Transmit_DMA(SAI_HandleTypeDef *hsai, uint8_t *pData, uint16_t Size)
{
  (void)hsai; (void)pData; (void)Size;
  sai_start_calls++;
  return sai_ret;
}

/* ======================================================================== */
/* Tiny test framework                                                      */
/* ======================================================================== */
static int g_fail, g_checks, t_fail;
#define CHECK(cond) do { g_checks++; if (!(cond)) { g_fail++; t_fail++; \
  printf("    FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); } } while (0)
#define CHECK_EQ(a, b) do { long long _a = (long long)(a), _b = (long long)(b); g_checks++; \
  if (_a != _b) { g_fail++; t_fail++; printf("    FAIL %s:%d: %s == %s (%lld != %lld)\n", \
  __FILE__, __LINE__, #a, #b, _a, _b); } } while (0)
static void run(const char *name, void (*fn)(void))
{
  t_fail = 0;
  fn();
  printf("%s %s\n", t_fail ? "FAIL" : "PASS", name);
}

static int bytes_eq(const uint8_t *a, const uint8_t *b, size_t n) { return memcmp(a, b, n) == 0; }

/* PROTOCOL.md section 4 test vectors */
static const uint8_t VEC_IMU_PKT[16] = { 0x01, 0x2a, 0x01, 0x00, 0x08, 0xf0, 0xff, 0x52, 0x08,
                                         0xa4, 0x00, 0x5c, 0xff, 0x00, 0x00, 0xc2 };
static const uint8_t VEC_IMU_FRAME[21] = { 0xaa, 0x55, 0x01, 0x10, 0x01, 0x2a, 0x01, 0x00, 0x08, 0xf0, 0xff,
                                           0x52, 0x08, 0xa4, 0x00, 0x5c, 0xff, 0x00, 0x00, 0xc2, 0xca };
static const uint8_t VEC_HAP_PKT[5] = { 0x00, 0xf2, 0x93, 0x07, 0x71 };
static const uint8_t VEC_HAP_FRAME[10] = { 0xaa, 0x55, 0x02, 0x05, 0x00, 0xf2, 0x93, 0x07, 0x71, 0x34 };

/* ======================================================================== */
/* proto: crc8 + proto_frame                                                */
/* ======================================================================== */
static void test_crc8(void)
{
  CHECK_EQ(crc8((const uint8_t *)"123456789", 9, 0), 0xF4);
  CHECK_EQ(crc8(VEC_IMU_PKT, 15, 0), 0xc2);
  CHECK_EQ(crc8(VEC_HAP_PKT, 4, 0), 0x71);
  CHECK_EQ(crc8(&VEC_IMU_FRAME[2], 18, 0), 0xca);
  CHECK_EQ(crc8(&VEC_HAP_FRAME[2], 7, 0), 0x34);
  /* running CRC (the parser feeds one byte at a time) == one-shot CRC */
  uint8_t c = 0;
  for (int i = 0; i < 9; i++) c = crc8((const uint8_t *)"123456789" + i, 1, c);
  CHECK_EQ(c, 0xF4);
  CHECK_EQ(crc8(NULL, 0, 0), 0x00);
}

static void test_proto_frame(void)
{
  uint8_t out[32];
  imu_pkt_t ip = { .stick_id = 1, .seq = 0x2A, .buttons = 1, .ax = 2048, .ay = -16, .az = 2130,
                   .gx = 164, .gy = -164, .gz = 0 };
  CHECK(bytes_eq((const uint8_t *)&ip, VEC_IMU_PKT, 15));   /* packed little-endian layout */
  ip.crc = crc8((const uint8_t *)&ip, 15, 0);
  CHECK(bytes_eq((const uint8_t *)&ip, VEC_IMU_PKT, 16));
  CHECK_EQ(proto_frame(out, PROTO_TYPE_IMU, &ip, sizeof ip), 21);
  CHECK(bytes_eq(out, VEC_IMU_FRAME, 21));

  haptic_pkt_t hp = { .stick_id = 0, .drive = HAPTIC_DRIVE(200), .duration_ms = HAPTIC_MS(200), .seq = 7 };
  CHECK_EQ(hp.drive, 0xF2);
  CHECK_EQ(hp.duration_ms, 147);
  hp.crc = crc8((const uint8_t *)&hp, 4, 0);
  CHECK(bytes_eq((const uint8_t *)&hp, VEC_HAP_PKT, 5));
  CHECK_EQ(proto_frame(out, PROTO_TYPE_HAPTIC, &hp, sizeof hp), PROTO_HAPTIC_FRAME_LEN);
  CHECK(bytes_eq(out, VEC_HAP_FRAME, 10));
}

/* ======================================================================== */
/* haptic: haptic_send + TX FIFO                                            */
/* ======================================================================== */
static void haptic_reset_log(void) { tx_log_n = 0; haptic_tx_sent = 0; haptic_tx_drop = 0; }

static void check_haptic_frame(int i, uint8_t stick, uint8_t k, uint8_t seq)
{
  haptic_pkt_t hp = { .stick_id = stick, .drive = (uint8_t)(k == 0 ? 0x80 : 0xC0 + k / 4),
                      .duration_ms = (uint8_t)(100 + k * 60 / 255), .seq = seq };
  hp.crc = crc8((const uint8_t *)&hp, 4, 0);
  uint8_t want[10];
  proto_frame(want, PROTO_TYPE_HAPTIC, &hp, 5);
  CHECK_EQ(tx_log_len[i], 10);
  if (!bytes_eq(tx_log[i], want, 10)) {
    printf("    FAIL frame %d: want stick %u drive 0x%02x seq %u, got %02x %02x %02x %02x %02x %02x %02x %02x %02x %02x\n",
           i, stick, hp.drive, seq, tx_log[i][0], tx_log[i][1], tx_log[i][2], tx_log[i][3], tx_log[i][4],
           tx_log[i][5], tx_log[i][6], tx_log[i][7], tx_log[i][8], tx_log[i][9]);
    g_fail++; t_fail++;
  }
  g_checks++;
}

static void test_haptic_idle_and_vector(void)
{
  haptic_reset_log();
  huart2.gState = HAL_UART_STATE_READY;
  /* seq 0..6 with TX idle each time: each frame goes out at once */
  for (int i = 0; i < 7; i++) {
    haptic_send((uint8_t)(i & 1), (uint8_t)(i * 40));
    CHECK_EQ(tx_log_n, i + 1);
    check_haptic_frame(i, (uint8_t)(i & 1), (uint8_t)(i * 40), (uint8_t)i);
    tx_complete();
  }
  /* seq 7: stick 0, k = 200 must be byte-for-byte the PROTOCOL.md vector */
  haptic_send(0, 200);
  CHECK_EQ(tx_log_n, 8);
  CHECK(bytes_eq(tx_log[7], VEC_HAP_FRAME, 10));
  tx_complete();
  CHECK_EQ(haptic_tx_sent, 8);
  CHECK_EQ(haptic_tx_drop, 0);
  CHECK_EQ(haptic_txq_count, 0);
  /* drive mapping limits: k = 0 -> 0x80 (off), k = 64 (1.10 g threshold) -> 0xD0, k = 255 -> 0xFF */
  CHECK_EQ(HAPTIC_DRIVE(0), 0x80);
  CHECK_EQ(HAPTIC_DRIVE(1), 0xC0);
  CHECK_EQ(HAPTIC_DRIVE(64), 0xD0);
  CHECK_EQ(HAPTIC_DRIVE(255), 0xFF);
  /* duration: 115 ms at the threshold, 160 ms max, never 0 or 0xFF (TESTING.md commands) */
  CHECK_EQ(HAPTIC_MS(64), 115);
  CHECK_EQ(HAPTIC_MS(255), 160);
  for (int k = 0; k < 256; k++) {
    CHECK(HAPTIC_DRIVE(k) >= 0x80);
    CHECK(HAPTIC_MS(k) != 0 && HAPTIC_MS(k) != 0xFF);
    if (k > 0) CHECK(HAPTIC_DRIVE(k) >= HAPTIC_DRIVE(k - 1) && HAPTIC_MS(k) >= HAPTIC_MS(k - 1));
  }
  CHECK_EQ(crit_depth, 0);
  CHECK_EQ(crit_max_depth, 1);
}

static void test_haptic_busy_both_sticks(void)
{
  /* haptic seq continues at 8 (static inside haptic_send) */
  haptic_reset_log();
  huart2.gState = HAL_UART_STATE_READY;
  haptic_send(1, 10);                  /* seq 8 goes out now and keeps TX busy */
  CHECK_EQ(tx_log_n, 1);
  CHECK(huart2.gState == HAL_UART_STATE_BUSY_TX);
  haptic_send(0, 100);                 /* seq 9: left stick, queued */
  haptic_send(1, 250);                 /* seq 10: right stick, queued */
  CHECK_EQ(tx_log_n, 1);               /* nothing new while busy */
  CHECK_EQ(haptic_txq_count, 2);
  tx_complete();                       /* TC -> next frame */
  CHECK_EQ(tx_log_n, 2);
  tx_complete();
  CHECK_EQ(tx_log_n, 3);
  tx_complete();                       /* queue empty: TX goes idle */
  CHECK_EQ(tx_log_n, 3);
  CHECK(huart2.gState == HAL_UART_STATE_READY);
  check_haptic_frame(0, 1, 10, 8);
  check_haptic_frame(1, 0, 100, 9);
  check_haptic_frame(2, 1, 250, 10);
  CHECK_EQ(haptic_tx_sent, 3);
  CHECK_EQ(haptic_tx_drop, 0);
  CHECK_EQ(crit_depth, 0);
}

static void test_haptic_fifo_full(void)
{
  haptic_reset_log();
  huart2.gState = HAL_UART_STATE_READY;
  haptic_send(0, 0);                   /* seq 11 in flight */
  for (int i = 0; i < (int)HAPTIC_TXQ_LEN; i++)
    haptic_send((uint8_t)(i & 1), 128); /* seq 12..15 fill the FIFO */
  CHECK_EQ(haptic_txq_count, HAPTIC_TXQ_LEN);
  CHECK_EQ(haptic_tx_drop, 0);
  haptic_send(1, 255);                 /* seq 16: FIFO full -> dropped */
  haptic_send(0, 255);                 /* seq 17: dropped */
  CHECK_EQ(haptic_tx_drop, 2);
  CHECK_EQ(haptic_txq_count, HAPTIC_TXQ_LEN);
  for (int i = 0; i < 6; i++) tx_complete();
  CHECK_EQ(tx_log_n, 1 + (int)HAPTIC_TXQ_LEN);
  check_haptic_frame(0, 0, 0, 11);
  for (int i = 0; i < (int)HAPTIC_TXQ_LEN; i++)
    check_haptic_frame(1 + i, (uint8_t)(i & 1), 128, (uint8_t)(12 + i));
  CHECK_EQ(haptic_tx_sent, 1 + HAPTIC_TXQ_LEN);
  CHECK_EQ(haptic_txq_count, 0);
  /* after draining, a new frame goes straight out (seq 18: the dropped ones used 16, 17) */
  haptic_send(1, 2);
  CHECK_EQ(tx_log_n, 2 + (int)HAPTIC_TXQ_LEN);
  check_haptic_frame(1 + (int)HAPTIC_TXQ_LEN, 1, 2, 18);
  tx_complete();
  CHECK_EQ(crit_depth, 0);
}

static void test_haptic_hal_refuses(void)
{
  haptic_reset_log();
  huart2.gState = HAL_UART_STATE_READY;
  tx_ret = HAL_ERROR;
  haptic_send(0, 50);                  /* HAL_UART_Transmit_IT fails -> counted as a drop */
  tx_ret = HAL_OK;
  CHECK_EQ(haptic_tx_sent, 0);
  CHECK_EQ(haptic_tx_drop, 1);
  CHECK_EQ(haptic_txq_count, 0);
  /* TC from another UART must not touch the haptic FIFO */
  huart2.gState = HAL_UART_STATE_READY;
  haptic_send(0, 60);                  /* in flight */
  haptic_send(1, 60);                  /* queued */
  hlpuart1.gState = HAL_UART_STATE_READY;
  HAL_UART_TxCpltCallback(&hlpuart1);
  CHECK_EQ(haptic_txq_count, 1);
  tx_complete();
  tx_complete();
  CHECK_EQ(haptic_txq_count, 0);
  CHECK_EQ(haptic_tx_sent, 2);
}

/* ======================================================================== */
/* strength: strength_calc                                                  */
/* ======================================================================== */
static void test_strength(void)
{
  /* |a| = sqrt((ax/2048)^2 + (ay/2048)^2 + ((az-200)/2130)^2), HIT_MIN_G = 1.10 */
  CHECK_EQ(strength_calc(0, 0, 200), 0);           /* 0 g */
  CHECK_EQ(strength_calc(0, 0, 2330), 0);          /* 1.0 g at rest (z axis) */
  CHECK_EQ(strength_calc(2048, 0, 200), 0);        /* 1.0 g on x */
  CHECK_EQ(strength_calc(2252, 0, 200), 0);        /* 1.0996 g: just below */
  CHECK_EQ(strength_calc(-2252, 0, 200), 0);
  CHECK_EQ(strength_calc(2253, 0, 200), 64);       /* 1.1001 g: at threshold -> smallest buzz */
  CHECK_EQ(strength_calc(0, -2253, 200), 64);
  CHECK_EQ(strength_calc(0, 0, 200 + 2344), 64);   /* 1.1005 g on z */
  CHECK_EQ(strength_calc(4096, 0, 200), 125);      /* 2 g: 64 + 68.1 * 0.9 = 125.3 */
  CHECK_EQ(strength_calc(32767, 0, 200), 255);     /* 16 g: saturates */
  CHECK_EQ(strength_calc(-32768, -32768, -32768), 255);
  /* monotonic in |a| from threshold to saturation, never above 255 */
  uint8_t prev = 0;
  int ok = 1;
  for (int ax = 2253; ax <= 32767; ax += 7) {
    uint8_t k = strength_calc((int16_t)ax, 0, 200);
    if (k < prev || k < 64) ok = 0;
    prev = k;
  }
  CHECK(ok);
  /* saturation point: 64 + 68.1 * (g - 1.1) > 255 -> g > 3.905 (ax > 7997) */
  CHECK_EQ(strength_calc(8000, 0, 200), 255);
  CHECK_EQ(strength_calc(7960, 0, 200), 254);
}

/* ======================================================================== */
/* parser: USART2 RX ring + parse_byte + imu_frame_ok                      */
/* ======================================================================== */
static uint8_t next_seq[2];        /* seq the harness sends next per stick */
static uint32_t bytes_fed;

/* Write bytes the way the circular DMA does: HAL raises the RX event at half (64) and
 * full (128, i.e. wrap) and, with idle = 1, on the idle line after the last byte. An idle
 * right at the wrap point is reported by HAL as Size = 128 again. */
static void dma_write(const uint8_t *p, size_t n, int idle)
{
  for (size_t i = 0; i < n; i++) {
    rx_dma[dma_pos++] = p[i];
    bytes_fed++;
    if (dma_pos == 64) HAL_UARTEx_RxEventCallback(&huart2, 64);
    else if (dma_pos == 128) { dma_pos = 0; HAL_UARTEx_RxEventCallback(&huart2, 128); }
  }
  if (idle) HAL_UARTEx_RxEventCallback(&huart2, dma_pos ? dma_pos : 128);
}

static void rx_reset_counters(void)
{
  rx_bytes = rx_good = rx_crc_err = rx_inner_crc_err = rx_bad_type = rx_bad_id = rx_q_drop = 0;
  rx_seq_gap[0] = rx_seq_gap[1] = rx_seq_missing[0] = rx_seq_missing[1] = 0;
  rx_restarts = 0;
#if DIAG_STATS
  diag_rx[0] = diag_rx[1] = 0;
#endif
  bytes_fed = 0;
  q_reset(FAKE_Q_MAX);
}

static imu_pkt_t mk_pkt(uint8_t id, uint8_t seq, uint8_t buttons, int16_t ax)
{
  imu_pkt_t p = { .stick_id = id, .seq = seq, .buttons = buttons,
                  .ax = ax, .ay = (int16_t)(-ax), .az = (int16_t)(id * 1000 + seq),
                  .gx = (int16_t)(seq * 3), .gy = (int16_t)(-seq), .gz = (int16_t)(id ? 77 : -77) };
  p.crc = crc8((const uint8_t *)&p, 15, 0);
  return p;
}
static size_t mk_frame(uint8_t *out, const imu_pkt_t *p) { return proto_frame(out, PROTO_TYPE_IMU, p, 16); }

/* Next in-order frame for a stick. */
static size_t next_frame(uint8_t *out, uint8_t id, int16_t ax)
{
  imu_pkt_t p = mk_pkt(id, next_seq[id]++, 0, ax);
  return mk_frame(out, &p);
}

static int msg_matches(const imu_msg_t *m, const imu_pkt_t *p)
{
  return m->id == (char)p->stick_id && m->calib_int == (p->buttons & 1) && m->ax == p->ax && m->ay == p->ay &&
         m->az == p->az && m->gx == p->gx && m->gy == p->gy && m->gz == p->gz;
}

static void test_parser_vector(void)
{
  rx_restart();                       /* fresh parser, DMA from the top */
  rx_reset_counters();
  press_flag[0] = press_flag[1] = 0;
  dma_write(VEC_IMU_FRAME, sizeof VEC_IMU_FRAME, 1);
  CHECK_EQ(rx_good, 1);
  CHECK_EQ(rx_bytes, 21);
  CHECK_EQ(q_count, 1);
  imu_msg_t m;
  CHECK(q_pop(&m));
  CHECK_EQ(m.id, 1);
  CHECK_EQ(m.calib_int, 1);
  CHECK_EQ(m.ax, 2048); CHECK_EQ(m.ay, -16); CHECK_EQ(m.az, 2130);
  CHECK_EQ(m.gx, 164);  CHECK_EQ(m.gy, -164); CHECK_EQ(m.gz, 0);
  CHECK_EQ(press_flag[1], 1);          /* CAL button rising edge */
  CHECK_EQ(press_flag[0], 0);
  CHECK_EQ(rx_latest.id, 1);
  next_seq[1] = 0x2B;
  CHECK_EQ(rx_crc_err + rx_inner_crc_err + rx_bad_type + rx_bad_id, 0);
#if DIAG_STATS
  CHECK_EQ(diag_rx[1], 1);
  CHECK_EQ(diag_rx[0], 0);
#endif
}

static void test_parser_interleaved_wrap(void)
{
  /* 300 frames per stick, L and R alternating, both seqs wrap 255 -> 0. The bytes go in
   * chunks of 1..37 bytes with an idle event after each chunk, so frames are split at
   * every possible place, including across the 128-byte ring wrap. */
  rx_reset_counters();
  next_seq[0] = 200;                   /* first L packet: no previous seq, no gap */
  static uint8_t stream[600 * 21];
  static imu_pkt_t sent[600];
  size_t len = 0;
  for (int i = 0; i < 600; i++) {
    uint8_t id = (uint8_t)(i & 1);
    sent[i] = mk_pkt(id, next_seq[id]++, 0, (int16_t)(i * 13 - 3000));
    len += mk_frame(&stream[len], &sent[i]);
  }
  size_t off = 0;
  for (int c = 1; off < len; c = c % 37 + 1) {
    size_t n = (len - off < (size_t)c) ? len - off : (size_t)c;
    dma_write(&stream[off], n, 1);
    off += n;
  }
  CHECK_EQ(rx_good, 600);
  CHECK_EQ(rx_bytes, len);
  CHECK_EQ(rx_bytes, bytes_fed);
  CHECK_EQ(rx_seq_gap[0], 0);  CHECK_EQ(rx_seq_missing[0], 0);
  CHECK_EQ(rx_seq_gap[1], 0);  CHECK_EQ(rx_seq_missing[1], 0);
  CHECK_EQ(rx_crc_err + rx_inner_crc_err + rx_bad_type + rx_bad_id + rx_q_drop, 0);
  CHECK_EQ(q_count, 600);
  int order_ok = 1;
  for (int i = 0; i < 600; i++) {
    imu_msg_t m;
    if (!q_pop(&m) || !msg_matches(&m, &sent[i])) { order_ok = 0; printf("    first mismatch at frame %d\n", i); break; }
  }
  CHECK(order_ok);
  int wrapped[2] = { 0, 0 };            /* both sticks really went 255 -> 0 */
  for (int i = 2; i < 600; i++)
    if (sent[i].seq == 0 && sent[i - 2].seq == 255) wrapped[sent[i].stick_id] = 1;
  CHECK(wrapped[0] && wrapped[1]);
#if DIAG_STATS
  CHECK_EQ(diag_rx[PROTO_STICK_LEFT], 300);
  CHECK_EQ(diag_rx[PROTO_STICK_RIGHT], 300);
#endif
}

static void test_parser_ring_wrap(void)
{
  rx_reset_counters();
  uint8_t f[21], zero[128] = {0};
  imu_msg_t m;

  /* (a) frame starts at 115: 10 bytes before the wrap (idle at 125), 11 after (TC at 128,
   *     idle at 8) */
  dma_write(zero, (size_t)((115 - dma_pos + 128) % 128), 1);
  CHECK_EQ(dma_pos, 115);
  imu_pkt_t p = mk_pkt(0, next_seq[0]++, 0, 1234);
  mk_frame(f, &p);
  dma_write(f, 10, 1);
  CHECK_EQ(rx_good, 0);
  dma_write(f + 10, 11, 1);
  CHECK_EQ(dma_pos, 8);
  CHECK_EQ(rx_good, 1);
  CHECK(q_pop(&m) && msg_matches(&m, &p));

  /* (b) frame starts at 120 and goes through the wrap without any idle before it */
  dma_write(zero, (size_t)((120 - dma_pos + 128) % 128), 1);
  CHECK_EQ(dma_pos, 120);
  p = mk_pkt(1, next_seq[1]++, 0, -1234);
  mk_frame(f, &p);
  dma_write(f, 21, 1);
  CHECK_EQ(rx_good, 2);
  CHECK(q_pop(&m) && msg_matches(&m, &p));

  /* (c) frame ends exactly at the wrap: TC handles it, then HAL also reports the idle line
   *     with Size = 128; nothing must be parsed twice */
  dma_write(zero, (size_t)((107 - dma_pos + 128) % 128), 1);
  p = mk_pkt(0, next_seq[0]++, 0, 99);
  mk_frame(f, &p);
  uint32_t before = rx_bytes;
  dma_write(f, 21, 1);                 /* ends at 128: TC event, then idle with Size 128 */
  CHECK_EQ(dma_pos, 0);
  CHECK_EQ(rx_bytes - before, 21);
  HAL_UARTEx_RxEventCallback(&huart2, 128);   /* a second late report: still nothing */
  CHECK_EQ(rx_bytes - before, 21);
  CHECK_EQ(rx_good, 3);
  CHECK(q_pop(&m) && msg_matches(&m, &p));
  CHECK_EQ(rx_bytes, bytes_fed);

  /* (d) RX events for another UART are ignored */
  UART_HandleTypeDef other = { LPUART1, HAL_UART_STATE_READY, HAL_UART_STATE_READY };
  rx_dma[0] = 0xAA;
  HAL_UARTEx_RxEventCallback(&other, 1);
  CHECK_EQ(rx_bytes, bytes_fed);
  CHECK_EQ(rx_seq_gap[0] + rx_seq_gap[1], 0);
}

static void test_parser_garbage_resync(void)
{
  rx_reset_counters();
  /* noise, a lone 55, an AA 55 with a bad type, an AA 55 01 with a bad len, then AA AA 55
   * (an extra AA before the real start must not lose the frame) */
  static const uint8_t junk[] = { 0x00, 0xFF, 0x55, 0x13, 0xAA, 0x00, 0xAA, 0x55, 0x07,
                                  0x01, 0x10, 0xAA, 0x55, 0x01, 0x05, 0x13, 0xAA };
  uint8_t f[21];
  imu_msg_t m;
  dma_write(junk, sizeof junk, 1);
  imu_pkt_t p = mk_pkt(0, next_seq[0]++, 0, 555);
  mk_frame(f, &p);
  dma_write(f, 21, 1);
  CHECK_EQ(rx_good, 1);
  CHECK_EQ(rx_bad_type, 2);
  CHECK_EQ(rx_crc_err, 0);
  CHECK(q_pop(&m) && msg_matches(&m, &p));

  /* random garbage (fixed seed) between good frames: every good frame still gets through
   * as long as the garbage does not contain AA (the next frame's AA 55 resyncs) */
  srand(12345);
  int good_expected = 1;
  for (int i = 0; i < 50; i++) {
    uint8_t g[40];
    int n = rand() % 40;
    for (int j = 0; j < n; j++) { g[j] = (uint8_t)rand(); if (g[j] == 0xAA) g[j] = 0x00; }
    dma_write(g, (size_t)n, rand() & 1);
    size_t fl = next_frame(f, (uint8_t)(i & 1), (int16_t)i);
    dma_write(f, fl, 1);
    good_expected++;
  }
  CHECK_EQ(rx_good, good_expected);
  CHECK_EQ(rx_crc_err + rx_inner_crc_err + rx_bad_id, 0);
  CHECK_EQ(rx_seq_gap[0] + rx_seq_gap[1], 0);
}

static void test_parser_truncated_frame(void)
{
  /* A frame cut off after 10 bytes (hub reset, lost bytes). The parser eats the start of
   * the next frame as payload and fails its CRC; the frame after that is received, and
   * the per-stick seq accounting sees the two lost packets. */
  rx_reset_counters();
  uint8_t f0[21], f1[21], f2[21];
  imu_msg_t m;
  next_frame(f0, 0, 10);
  next_frame(f1, 0, 11);
  imu_pkt_t p2 = mk_pkt(0, next_seq[0]++, 0, 12);
  mk_frame(f2, &p2);
  dma_write(f0, 10, 1);
  dma_write(f1, 21, 1);
  dma_write(f2, 21, 1);
  CHECK_EQ(rx_crc_err, 1);
  CHECK_EQ(rx_good, 1);
  CHECK(q_pop(&m) && msg_matches(&m, &p2));
  CHECK_EQ(rx_seq_gap[0], 1);
  CHECK_EQ(rx_seq_missing[0], 2);
}

static void test_parser_bad_frames(void)
{
  rx_reset_counters();
  uint8_t f[21];
  imu_pkt_t p;

  /* bad frame CRC (seq not consumed: the next good frame reuses it) */
  p = mk_pkt(0, next_seq[0], 0, 1);
  mk_frame(f, &p);
  f[20] ^= 0x01;
  dma_write(f, 21, 1);
  CHECK_EQ(rx_crc_err, 1);

  /* payload bit flipped: frame CRC catches it first */
  mk_frame(f, &p);
  f[8] ^= 0x40;
  dma_write(f, 21, 1);
  CHECK_EQ(rx_crc_err, 2);

  /* inner packet CRC wrong but frame CRC right (hub bug / corrupted before framing) */
  p = mk_pkt(1, next_seq[1], 0, 2);
  p.crc ^= 0xFF;
  mk_frame(f, &p);
  dma_write(f, 21, 1);
  CHECK_EQ(rx_inner_crc_err, 1);

  /* HAPTIC frame (type 02, len 05) arriving on the IMU link: bad type */
  dma_write(VEC_HAP_FRAME, sizeof VEC_HAP_FRAME, 1);
  CHECK_EQ(rx_bad_type, 1);
  /* IMU type with the wrong length */
  static const uint8_t badlen[] = { 0xAA, 0x55, 0x01, 0x0F, 0x00 };
  dma_write(badlen, sizeof badlen, 1);
  CHECK_EQ(rx_bad_type, 2);

  /* stick_id 2 with both CRCs right */
  p = mk_pkt(2, 0, 0, 3);
  mk_frame(f, &p);
  dma_write(f, 21, 1);
  CHECK_EQ(rx_bad_id, 1);
  p = mk_pkt(0xFF, 0, 0, 3);
  mk_frame(f, &p);
  dma_write(f, 21, 1);
  CHECK_EQ(rx_bad_id, 2);

  CHECK_EQ(rx_good, 0);
  CHECK_EQ(q_count, 0);

  /* good frames still parse afterwards, with no seq gap */
  for (int i = 0; i < 4; i++) {
    size_t n = next_frame(f, (uint8_t)(i & 1), (int16_t)i);
    dma_write(f, n, 1);
  }
  CHECK_EQ(rx_good, 4);
  CHECK_EQ(rx_seq_gap[0] + rx_seq_gap[1], 0);
#if DIAG_STATS
  CHECK_EQ(diag_rx[0], 2);
  CHECK_EQ(diag_rx[1], 2);
#endif
}

static void send_seq(uint8_t id, uint8_t seq)
{
  uint8_t f[21];
  imu_pkt_t p = mk_pkt(id, seq, 0, 0);
  mk_frame(f, &p);
  dma_write(f, 21, 1);
  next_seq[id] = (uint8_t)(seq + 1);
}

static void test_parser_seq_gaps(void)
{
  rx_reset_counters();
  /* left: 10, 11, 15 -> one gap of 3; right unaffected */
  send_seq(0, 10); send_seq(1, next_seq[1]);
  rx_reset_counters();
  send_seq(0, 11); send_seq(0, 15);
  CHECK_EQ(rx_seq_gap[0], 1); CHECK_EQ(rx_seq_missing[0], 3);
  CHECK_EQ(rx_seq_gap[1], 0); CHECK_EQ(rx_seq_missing[1], 0);
  /* right: 254 -> 1 across the wrap -> one gap of 2 (255, 0) */
  send_seq(1, 254);
  rx_seq_gap[1] = rx_seq_missing[1] = 0;
  send_seq(1, 1);
  CHECK_EQ(rx_seq_gap[1], 1); CHECK_EQ(rx_seq_missing[1], 2);
  /* 255 -> 0 is not a gap */
  send_seq(0, 255); rx_seq_gap[0] = rx_seq_missing[0] = 0;
  send_seq(0, 0);
  CHECK_EQ(rx_seq_gap[0], 0); CHECK_EQ(rx_seq_missing[0], 0);
  /* interleaving does not mix the two sticks' sequences */
  rx_seq_gap[0] = rx_seq_gap[1] = rx_seq_missing[0] = rx_seq_missing[1] = 0;
  send_seq(0, 1); send_seq(1, 2); send_seq(0, 2); send_seq(1, 3); send_seq(1, 5); send_seq(0, 3);
  CHECK_EQ(rx_seq_gap[0], 0);
  CHECK_EQ(rx_seq_gap[1], 1); CHECK_EQ(rx_seq_missing[1], 1);
}

static void test_parser_queue_full_and_button(void)
{
  rx_reset_counters();
  q_reset(2);
  uint8_t f[21];
  for (int i = 0; i < 3; i++) { size_t n = next_frame(f, 0, (int16_t)i); dma_write(f, n, 1); }
  CHECK_EQ(rx_good, 3);
  CHECK_EQ(rx_q_drop, 1);
  CHECK_EQ(q_count, 2);
  q_reset(FAKE_Q_MAX);

  /* CAL button: press_flag set only on the 0 -> 1 edge, per stick */
  press_flag[0] = press_flag[1] = 0;
  const uint8_t btn[] = { 0, 1, 1, 0, 1 };
  int edges = 0;
  for (int i = 0; i < 5; i++) {
    imu_pkt_t p = mk_pkt(0, next_seq[0]++, btn[i], 0);
    mk_frame(f, &p);
    dma_write(f, 21, 1);
    if (press_flag[0]) { edges++; press_flag[0] = 0; }   /* comp_trans clears it */
  }
  CHECK_EQ(edges, 2);
  CHECK_EQ(press_flag[1], 0);
}

static void test_parser_uart_error_restart(void)
{
  /* An RX error mid-frame: HAL ends RX (RxState READY), the error callback restarts DMA
   * from the top with a fresh parser, and the next frame is received. */
  rx_reset_counters();
  uint8_t f[21];
  next_frame(f, 1, 1);
  dma_write(f, 12, 1);                 /* half a frame */
  huart2.RxState = HAL_UART_STATE_READY;
  huart2.gState = HAL_UART_STATE_READY;
  int starts = rx_start_calls;
  HAL_UART_ErrorCallback(&huart2);
  CHECK_EQ(rx_start_calls, starts + 1);
  CHECK_EQ(rx_restarts, 1);
  CHECK_EQ(dma_pos, 0);
  CHECK(huart2.RxState == HAL_UART_STATE_BUSY_RX);
  imu_pkt_t p = mk_pkt(1, next_seq[1]++, 0, 2);
  mk_frame(f, &p);
  dma_write(f, 21, 1);
  CHECK_EQ(rx_good, 1);
  imu_msg_t m;
  CHECK(q_pop(&m) && msg_matches(&m, &p));
  /* TX-only error (RxState still busy): no restart */
  HAL_UART_ErrorCallback(&huart2);
  CHECK_EQ(rx_restarts, 1);
}

/* ======================================================================== */
/* audio: play() voices                                                      */
/* ======================================================================== */
#define SAMPLES 4000
static int16_t pcm_kick[SAMPLES], pcm_snare[SAMPLES], pcm_hat[SAMPLES], pcm_tom[SAMPLES], pcm_crash[SAMPLES];

static void audio_setup(void)
{
  for (int i = 0; i < SAMPLES; i++) {
    pcm_kick[i] = (int16_t)(1000 * ((i % 20) - 10));
    pcm_snare[i] = (int16_t)(900 * ((i % 14) - 7));
    pcm_hat[i] = (int16_t)(800 * ((i % 6) - 3));
    pcm_tom[i] = (int16_t)(700 * ((i % 30) - 15));
    pcm_crash[i] = (int16_t)(600 * ((i % 10) - 5));
  }
  drum_kick = (drum_t){ pcm_kick, SAMPLES, "kick" };
  drum_snare = (drum_t){ pcm_snare, SAMPLES, "snare" };
  drum_closed_hat = (drum_t){ pcm_hat, SAMPLES, "closed_hat" };
  drum_mid_tom = (drum_t){ pcm_tom, SAMPLES, "mid_tom" };
  drum_crash = (drum_t){ pcm_crash, SAMPLES, "crash" };
  ADC_buf[0] = 4095;                   /* volume knob full */
}

static void fill_half(void) { HAL_SAI_TxHalfCpltCallback(&hsai_BlockA1); }

static void test_audio_sai_start_fails(void)
{
  audio_setup();
  sai_ret = HAL_ERROR;
  play(&drum_kick, 0.5f, 1.0f, 1.0f);
  sai_ret = HAL_OK;
  CHECK_EQ(sai_start_calls, 1);
  CHECK_EQ(kt_sound[0].active, 0);
#if DIAG_STATS
  CHECK_EQ(diag_play_kick, 0);
#endif
}

static void test_audio_kick_and_tom_together(void)
{
  play(&drum_kick, 0.5f, 1.0f, 1.0f);
  CHECK_EQ(sai_start_calls, 2);        /* SAI started on the first successful play */
  CHECK_EQ(kt_sound[0].active, 1);
  CHECK_EQ(kt_sound[1].active, 0);
  CHECK(kt_sound[0].data == pcm_kick);
  fill_half();
  play(&drum_mid_tom, 0.5f, 1.0f, 0.8f);
  CHECK_EQ(sai_start_calls, 2);        /* not restarted */
  CHECK_EQ(kt_sound[0].active, 1);     /* tom did not cut off the kick */
  CHECK_EQ(kt_sound[1].active, 1);
  CHECK(kt_sound[1].data == pcm_tom);
  float kick_pos = kt_sound[0].pos;
  CHECK(kick_pos > 0.0f);
  fill_half();
  CHECK(kt_sound[0].pos > kick_pos);   /* both voices advance */
  CHECK(kt_sound[1].pos > 0.0f);
  int nonzero = 0;
  for (int i = 0; i < AUDIO_HALF; i++) nonzero |= (audio_buf[i] != 0);
  CHECK(nonzero);
  CHECK_EQ(irq_depth, 0);

  /* same drum again: the kick restarts from the top, the tom keeps going */
  float tom_pos = kt_sound[1].pos;
  play(&drum_kick, 0.2f, 0.5f, 0.3f);
  CHECK(kt_sound[0].pos == 0.0f);
  CHECK(kt_sound[0].Ep == 1.0f);
  CHECK(fabsf(kt_sound[0].gain - 0.3f * KICK_GAIN) < 1e-6f);   /* new hit's gain (kick x KICK_GAIN) */
  CHECK(kt_sound[1].pos == tom_pos);
  CHECK_EQ(kt_sound[1].active, 1);
}

static void test_audio_hat_and_crash_together(void)
{
  play(&drum_closed_hat, 0.5f, 1.0f, 1.0f);
  play(&drum_crash, 0.5f, 1.0f, 1.0f);
  CHECK_EQ(c_sound[0].active, 1);
  CHECK_EQ(c_sound[1].active, 1);
  CHECK(c_sound[0].data == pcm_hat);
  CHECK(c_sound[1].data == pcm_crash);
  fill_half();
  fill_half();
  CHECK_EQ(c_sound[0].active, 1);
  CHECK_EQ(c_sound[1].active, 1);
  CHECK_EQ(c_sound[0].pos, 2 * AUDIO_HALF);
  CHECK_EQ(c_sound[1].pos, 2 * AUDIO_HALF);
  /* retrigger the hat: hat restarts, crash untouched */
  play(&drum_closed_hat, 0.5f, 1.0f, 0.5f);
  CHECK_EQ(c_sound[0].pos, 0);
  CHECK(c_sound[0].Ep_high == 1.0f && c_sound[0].Ep_low == 1.0f);
  CHECK_EQ(c_sound[1].pos, 2 * AUDIO_HALF);
  CHECK_EQ(irq_depth, 0);
}

static void test_audio_snare_and_full_kit(void)
{
  play(&drum_snare, 0.5f, 1.0f, 1.0f);
  CHECK_EQ(s_sound.active, 1);
  fill_half();
  CHECK(s_sound.pos > 0.0f);
  play(&drum_snare, 0.5f, 1.0f, 1.0f);
  CHECK(s_sound.pos == 0.0f);
  CHECK(s_sound.Ep_wire == 1.0f);
  /* all five voices sound at once */
  play(&drum_kick, 0.5f, 1.0f, 1.0f);
  play(&drum_mid_tom, 0.5f, 1.0f, 1.0f);
  play(&drum_closed_hat, 0.5f, 1.0f, 1.0f);
  play(&drum_crash, 0.5f, 1.0f, 1.0f);
  HAL_SAI_TxCpltCallback(&hsai_BlockA1);
  CHECK(kt_sound[0].active && kt_sound[1].active && s_sound.active && c_sound[0].active && c_sound[1].active);
  /* SAI callbacks from another block are ignored */
  SAI_Block_TypeDef other_regs;
  SAI_HandleTypeDef other = { &other_regs };
  float p = s_sound.pos;
  HAL_SAI_TxHalfCpltCallback(&other);
  CHECK(s_sound.pos == p);
  /* every voice eventually ends (crash tail is the longest, ~22 s) */
  int fills = 0;
  while ((kt_sound[0].active || kt_sound[1].active || s_sound.active || c_sound[0].active || c_sound[1].active)
         && fills < 20000) { fill_half(); fills++; }
  CHECK(fills < 20000);
  CHECK(!kt_sound[0].active && !kt_sound[1].active && !s_sound.active && !c_sound[0].active && !c_sound[1].active);
  CHECK_EQ(irq_depth, 0);
}

static void test_audio_play_counters(void)
{
#if DIAG_STATS
  /* plays so far: kick 3, tom 2, hat 3, crash 2, snare 2 (see the tests above) */
  CHECK_EQ(diag_play_kick, 3);
  CHECK_EQ(diag_play_tom, 2);
  CHECK_EQ(diag_play_hat, 3);
  CHECK_EQ(diag_play_crash, 2);
  CHECK_EQ(diag_play_snare, 2);
  CHECK_EQ(diag_play_double, 0);       /* counted in comp_trans, not in play() */
#else
  CHECK(1);
#endif
}

/* ======================================================================== */
/* diag: STAT line                                                          */
/* ======================================================================== */
#if DIAG_STATS
/* Split "STAT stm k=v k=v ..." into keys; returns count. */
static int stat_keys(const char *line, char keys[][32], unsigned long *vals, int max)
{
  int n = 0;
  if (strncmp(line, "STAT stm ", 9) != 0) return -1;
  const char *p = line + 9;
  while (*p && *p != '\r' && *p != '\n' && n < max) {
    const char *eq = strchr(p, '=');
    if (!eq || eq - p >= 32) return -1;
    memcpy(keys[n], p, (size_t)(eq - p));
    keys[n][eq - p] = 0;
    char *end;
    vals[n] = strtoul(eq + 1, &end, 10);
    if (end == eq + 1) return -1;
    n++;
    p = end;
    while (*p == ' ') p++;
  }
  return n;
}

static void test_diag_stat_line(void)
{
  char keys_c[40][32], keys_f[40][32];
  unsigned long vals_c[40], vals_f[40];
  int nc = stat_keys(CONTRACT_STAT_STM, keys_c, vals_c, 40);
  if (nc <= 0) printf("    contract STAT stm line not found in TESTING.md\n");
  CHECK(nc > 0);

  /* give every counter a distinct value: 1000 + key index */
  rx_bytes = 1001; rx_good = 1002; rx_crc_err = 1003; rx_inner_crc_err = 1004; rx_bad_type = 1005;
  rx_bad_id = 1006; rx_q_drop = 1007; diag_rx[0] = 1008; diag_rx[1] = 1009; rx_seq_gap[0] = 1010;
  rx_seq_missing[0] = 1011; rx_seq_gap[1] = 1012; rx_seq_missing[1] = 1013; rx_restarts = 1014;
  diag_hits[0] = 1015; diag_hits[1] = 1016; haptic_tx_sent = 1017; haptic_tx_drop = 1018;
  diag_play_kick = 1019; diag_play_snare = 1020; diag_play_hat = 1021; diag_play_tom = 1022;
  diag_play_crash = 1023; diag_play_double = 1024;
  char line[DIAG_STAT_LINE_MAX];
  int len = diag_stat_line(line, sizeof line, 1000);
  CHECK(len > 0 && len < (int)sizeof line);
  CHECK_EQ(strlen(line), len);
  CHECK(len >= 2 && line[len - 2] == '\r' && line[len - 1] == '\n');
  int nf = stat_keys(line, keys_f, vals_f, 40);
  CHECK_EQ(nf, nc);
  int same = (nf == nc);
  for (int i = 0; same && i < nc; i++)
    if (strcmp(keys_c[i], keys_f[i]) != 0) { same = 0; printf("    key %d: contract %s, firmware %s\n", i, keys_c[i], keys_f[i]); }
  CHECK(same);
  for (int i = 0; i < nf; i++) CHECK_EQ(vals_f[i], 1000 + i);   /* each counter in its own field */
  printf("    %s", line);

  /* worst case (every counter at 2^32-1) still fits the buffer */
  rx_bytes = rx_good = rx_crc_err = rx_inner_crc_err = rx_bad_type = rx_bad_id = rx_q_drop = UINT32_MAX;
  diag_rx[0] = diag_rx[1] = rx_seq_gap[0] = rx_seq_gap[1] = rx_seq_missing[0] = rx_seq_missing[1] = UINT32_MAX;
  rx_restarts = diag_hits[0] = diag_hits[1] = haptic_tx_sent = haptic_tx_drop = UINT32_MAX;
  diag_play_kick = diag_play_snare = diag_play_hat = diag_play_tom = diag_play_crash = diag_play_double = UINT32_MAX;
  len = diag_stat_line(line, sizeof line, UINT32_MAX);
  CHECK(len > 0 && len < (int)sizeof line);
  /* time to send it at 115200 8N1 is below the HAL timeout */
  CHECK(len * 10 * 1000 / 115200 < (int)DIAG_STAT_TX_TIMEOUT_MS);
}
#endif

/* ======================================================================== */
int main(void)
{
  setvbuf(stdout, NULL, _IONBF, 0);
  printf("(DIAG_STATS=%d)\n", DIAG_STATS);
  run("crc8: check value 0xF4 and PROTOCOL.md vectors", test_crc8);
  run("proto_frame: IMU and HAPTIC frames match PROTOCOL.md vectors", test_proto_frame);
  run("haptic_send: idle TX, seq, PROTOCOL.md haptic vector", test_haptic_idle_and_vector);
  run("haptic_send: TX busy, L and R frames queued and sent in order", test_haptic_busy_both_sticks);
  run("haptic_send: FIFO full -> drop count, FIFO drains in order", test_haptic_fifo_full);
  run("haptic_send: HAL refuses -> drop; other UART TC ignored", test_haptic_hal_refuses);
  run("strength_calc: <1.10 g -> 0, threshold -> 64, saturates at 255", test_strength);
  run("parser: PROTOCOL.md IMU frame vector", test_parser_vector);
  run("parser: 600 interleaved L/R frames, seq wrap, random chunking", test_parser_interleaved_wrap);
  run("parser: frames split across the DMA ring wrap; Size=128 idle", test_parser_ring_wrap);
  run("parser: garbage between frames and resync", test_parser_garbage_resync);
  run("parser: truncated frame -> crc error, resync, seq gap", test_parser_truncated_frame);
  run("parser: bad crc / inner crc / type / len / id counters", test_parser_bad_frames);
  run("parser: per-stick seq gap accounting", test_parser_seq_gaps);
  run("parser: queue full -> qdrop; CAL button edge", test_parser_queue_full_and_button);
  run("parser: UART error mid-frame -> restart and resync", test_parser_uart_error_restart);
  run("audio: SAI start failure leaves voices silent", test_audio_sai_start_fails);
  run("audio: kick + tom ring together; same-drum retrigger restarts", test_audio_kick_and_tom_together);
  run("audio: hat + crash ring together; hat retrigger keeps crash", test_audio_hat_and_crash_together);
  run("audio: snare retrigger; all five voices at once; voices end", test_audio_snare_and_full_kit);
  run("audio: per-drum play counters", test_audio_play_counters);
#if DIAG_STATS
  run("diag: STAT line keys match TESTING.md section 5", test_diag_stat_line);
#endif
  printf("%d checks, %d failed\n", g_checks, g_fail);
  return g_fail ? 1 : 0;
}

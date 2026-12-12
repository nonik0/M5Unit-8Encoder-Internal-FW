// Rescue firmware for an 8Encoder whose I2C2 peripheral is dead. The I2C slave
// is bit-banged on PB10/PB11 via EXTI; the 8 encoders are decoded by polling in a
// timer ISR (EXTI is now reserved for I2C, so the stock EXTI quadrature decode is
// replaced). Register map and button handling match the stock firmware. LEDs are
// stored for readback here (WS2812 output is a later stage). Standalone at
// 0x08000000, no bootloader, no SRAM vector remap.
#include "stm32f0xx_hal.h"
#include <string.h>

#define GPIOA_IDR (*(volatile uint32_t *)0x48000010)
#define GPIOB_IDR (*(volatile uint32_t *)0x48000410)
#define GPIOB_MODER (*(volatile uint32_t *)0x48000400)
#define GPIOB_OTYPER (*(volatile uint32_t *)0x48000404)
#define GPIOB_PUPDR (*(volatile uint32_t *)0x4800040C)
#define GPIOB_BSRR (*(volatile uint32_t *)0x48000418)

#define SCL_PIN 10
#define SDA_PIN 11
#define READ_SCL() ((GPIOB_IDR >> SCL_PIN) & 1u)
#define READ_SDA() ((GPIOB_IDR >> SDA_PIN) & 1u)
#define SDA_LOW() (GPIOB_MODER |= (1u << (SDA_PIN * 2)))
#define SDA_RELEASE() (GPIOB_MODER &= ~(3u << (SDA_PIN * 2)))
#define SCL_LOW() (GPIOB_MODER |= (1u << (SCL_PIN * 2)))
#define SCL_RELEASE() (GPIOB_MODER &= ~(3u << (SCL_PIN * 2)))

#define BUTTON_FILTER 10
#define BUTTON_FILTER_TIMEROUT 150

// ---- register-map state (names/semantics match the stock firmware) ----
uint32_t g_counter[8] = {0};
uint32_t g_inc_counter[8] = {0};
volatile uint8_t g_button_status = 0;
volatile uint8_t g_changed = 0;
volatile uint8_t g_one_button = 0;
uint8_t g_button_status_set[8] = {1, 1, 1, 1, 1, 1, 1, 1};
uint8_t g_button_status_set_counter[8] = {0};
uint8_t g_button_last_status_set[8] = {1, 1, 1, 1, 1, 1, 1, 1};
// WS2812 LED driver lives in ws2812.c; color_buf is its global.
void sk6812_init(uint8_t num);
void neopixel_set_color(uint8_t num, uint32_t color);
void ws2812_show(void);
extern uint32_t *color_buf;
#define PIXEL_MAX 9
volatile uint8_t led_dirty = 0;
uint8_t i2c_buff[3] = {0};
uint8_t fm_version = 1;
uint8_t i2c_address[1] = {0x41};


#define TX_BUF_LEN 50
volatile uint8_t tx_buffer[TX_BUF_LEN];
volatile uint16_t tx_len = 0;

void i2c2_set_send_data(uint8_t *tx_ptr, uint16_t len) {
  if (len > TX_BUF_LEN) len = TX_BUF_LEN;
  tx_len = len;
  if (len == 0 || tx_ptr == NULL) return;
  memcpy((void *)tx_buffer, tx_ptr, len);
}

// Stock pin map (main.h): SW_K1..K8 = PB2..PB9, SW_K9 = PB1.
static uint16_t sw_pin(uint8_t offset) {
  switch (offset) {
  case 0: return GPIO_PIN_2;
  case 1: return GPIO_PIN_3;
  case 2: return GPIO_PIN_4;
  case 3: return GPIO_PIN_5;
  case 4: return GPIO_PIN_6;
  case 5: return GPIO_PIN_7;
  case 6: return GPIO_PIN_8;
  case 7: return GPIO_PIN_9;
  case 0x60: return GPIO_PIN_1;
  default: return 0;
  }
}

uint8_t read_button_switch_status(uint8_t offset) {
  uint16_t pin = sw_pin(offset);
  uint16_t counter = 0;
  uint8_t last = HAL_GPIO_ReadPin(GPIOB, pin);
  for (uint16_t i = 0; i < BUTTON_FILTER_TIMEROUT; i++) {
    uint8_t s = HAL_GPIO_ReadPin(GPIOB, pin);
    if (s == last) {
      counter++;
    } else {
      last = s;
      counter = 0;
    }
    if (counter >= BUTTON_FILTER) return s;
  }
  return 1;
}

// Register dispatch, ported from the stock i2c2_receive_callback. A 1-byte write
// selects a register and stages its read data; a longer write applies values.
void i2c2_receive_callback(uint8_t *rx_data, uint16_t len) {
  uint8_t tx_buf[16];

  if (len > 1 && (rx_data[0] <= 0x1F)) {
    if ((len - 1) % 4 == 0) {
      for (int i = 0; i < (len - 1) / 4; i++) {
        g_counter[(rx_data[0] + i * 4) / 4] =
            (rx_data[4 + i * 4] << 24) | (rx_data[3 + i * 4] << 16) | (rx_data[2 + i * 4] << 8) | (rx_data[1 + i * 4]);
      }
    }
  } else if (len == 1 && (rx_data[0] <= 0x1F)) {
    uint8_t idx = rx_data[0] / 4;
    i2c2_set_send_data((uint8_t *)&g_counter[idx], (8 - idx) * 4);
  } else if (len == 1 && ((rx_data[0] >= 0x20) && (rx_data[0] <= 0x3F))) {
    uint8_t idx = (rx_data[0] - 0x20) / 4;
    i2c2_set_send_data((uint8_t *)&g_inc_counter[idx], (8 - idx) * 4);
    for (int k = idx; k < 8; k++) g_inc_counter[k] = 0;
  } else if (len > 1 && ((rx_data[0] >= 0x40) && (rx_data[0] <= 0x47))) {
    for (int i = 0; i < len - 1; i++) {
      if (rx_data[1 + i]) g_counter[(rx_data[0] + i - 0x40)] = 0;
    }
  } else if (len == 1 && ((rx_data[0] >= 0x50) && (rx_data[0] <= 0x5F))) {
    memcpy(tx_buf, (const void *)g_button_status_set, 8);
    memcpy(tx_buf + 8, (const void *)g_button_status_set_counter, 8);
    i2c2_set_send_data((uint8_t *)&tx_buf[rx_data[0] - 0x50], 0x5F - rx_data[0] + 1);
    if (rx_data[0] >= 0x58 && rx_data[0] <= 0x5F) g_button_status_set_counter[rx_data[0] - 0x58] = 0;
  } else if (len > 1 && ((rx_data[0] >= 0x58) && (rx_data[0] <= 0x5F))) {
    for (int i = 0; i < len - 1; i++) {
      g_button_status_set_counter[rx_data[0] - 0x58 + i] = rx_data[1 + i];
    }
  } else if (len == 1 && (rx_data[0] == 0x60)) {
    g_button_status = read_button_switch_status(rx_data[0]);
    i2c2_set_send_data((uint8_t *)&g_button_status, 1);
  } else if (len == 1 && (rx_data[0] == 0x61)) {
    i2c2_set_send_data((uint8_t *)&g_changed, 1);
    g_changed = 0;
  } else if (len == 1 && (rx_data[0] == 0x62)) {
    i2c2_set_send_data((uint8_t *)&g_one_button, 1);
  } else if (len > 1 && ((rx_data[0] >= 0x70) && (rx_data[0] <= 0x8A))) {
    if ((len - 1) % 3 == 0) {
      for (int i = 0; i < (len - 1) / 3; i++) {
        uint8_t ch = (rx_data[0] + i * 3 - 0x70) / 3;
        neopixel_set_color(ch, (rx_data[1 + i * 3] << 16) | (rx_data[2 + i * 3] << 8) | (rx_data[3 + i * 3]));
      }
      led_dirty = 1;
    }
  } else if (len == 1 && ((rx_data[0] >= 0x70) && (rx_data[0] <= 0x8A))) {
    uint32_t c = color_buf[(rx_data[0] - 0x70) / 3];
    i2c_buff[0] = (c >> 16) & 0xff;
    i2c_buff[1] = (c >> 8) & 0xff;
    i2c_buff[2] = c & 0xff;
    i2c2_set_send_data(i2c_buff, 3);
  } else if (len == 1 && (rx_data[0] == 0xFE)) {
    i2c2_set_send_data((uint8_t *)&fm_version, 1);
  } else if (len > 1 && (rx_data[0] == 0xFF)) {
    if (len == 2 && (rx_data[1] < 128)) i2c_address[0] = rx_data[1];
  } else if (len == 1 && (rx_data[0] == 0xFF)) {
    i2c2_set_send_data(i2c_address, 1);
  }
}

// ---- bit-bang I2C slave ----
enum { ST_IDLE, ST_ADDR, ST_RX, ST_TX };
static volatile uint8_t st = ST_IDLE;
static volatile uint8_t bitcnt = 0;
static volatile uint8_t shiftreg = 0;
static volatile uint8_t ackph = 0;
static volatile uint8_t rw = 0;
static volatile uint8_t nak = 0;
static volatile uint8_t rxbuf[TX_BUF_LEN];
static volatile uint8_t rxidx = 0;
static volatile uint8_t txpos = 0;

static inline uint8_t next_tx(void) {
  uint8_t v = (txpos < tx_len) ? tx_buffer[txpos] : 0xFF;
  txpos++;
  return v;
}

void EXTI4_15_IRQHandler(void) {
  uint32_t pr = EXTI->PR;

  if (pr & (1u << SDA_PIN)) {
    EXTI->PR = (1u << SDA_PIN);
    if (READ_SCL()) {
      if (READ_SDA()) {
        // STOP
        if (rxidx > 0) i2c2_receive_callback((uint8_t *)rxbuf, rxidx);
        rxidx = 0;
        st = ST_IDLE;
        ackph = 0;
        SDA_RELEASE();
      } else {
        // START / repeated START: dispatch a register write that ended with a
        // repeated start (no STOP) so a following read gets fresh tx data.
        if (rxidx > 0) i2c2_receive_callback((uint8_t *)rxbuf, rxidx);
        st = ST_ADDR;
        bitcnt = 0;
        shiftreg = 0;
        ackph = 0;
        rxidx = 0;
        SDA_RELEASE();
      }
    }
  }

  if (pr & (1u << SCL_PIN)) {
    EXTI->PR = (1u << SCL_PIN);
    if (READ_SCL()) {
      if (!ackph) {
        if (st == ST_ADDR || st == ST_RX) {
          shiftreg = (uint8_t)((shiftreg << 1) | READ_SDA());
          bitcnt++;
        }
      } else if (st == ST_TX) {
        nak = READ_SDA();
      }
    } else {
      if (st == ST_ADDR) {
        if (!ackph) {
          if (bitcnt == 8) {
            rw = shiftreg & 1u;
            if ((shiftreg >> 1) == i2c_address[0]) {
              SDA_LOW();
              ackph = 1;
            } else {
              st = ST_IDLE;
              SDA_RELEASE();
            }
          }
        } else {
          SDA_RELEASE();
          ackph = 0;
          if (rw) {
            // A read directly after the register write: hand the pointer byte to
            // the register map so tx_buffer is current, then start sending.
            if (rxidx > 0) {
              i2c2_receive_callback((uint8_t *)rxbuf, rxidx);
              rxidx = 0;
            }
            st = ST_TX;
            txpos = 0;
            shiftreg = next_tx();
            if (shiftreg & 0x80u) SDA_RELEASE(); else SDA_LOW();
            shiftreg <<= 1;
            bitcnt = 1;
          } else {
            st = ST_RX;
            bitcnt = 0;
            shiftreg = 0;
          }
        }
      } else if (st == ST_RX) {
        if (!ackph) {
          if (bitcnt == 8) {
            if (rxidx < TX_BUF_LEN) rxbuf[rxidx++] = shiftreg;
            SDA_LOW();
            ackph = 1;
          }
        } else {
          SDA_RELEASE();
          ackph = 0;
          bitcnt = 0;
          shiftreg = 0;
        }
      } else if (st == ST_TX) {
        if (!ackph) {
          if (bitcnt < 8) {
            if (shiftreg & 0x80u) SDA_RELEASE(); else SDA_LOW();
            shiftreg <<= 1;
            bitcnt++;
          } else {
            SDA_RELEASE();
            ackph = 1;
          }
        } else {
          ackph = 0;
          if (nak) {
            st = ST_IDLE;
            SDA_RELEASE();
          } else {
            shiftreg = next_tx();
            if (shiftreg & 0x80u) SDA_RELEASE(); else SDA_LOW();
            shiftreg <<= 1;
            bitcnt = 1;
          }
        }
      }
    }
  }
}

static void bitbang_i2c_init(void) {
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_SYSCFG_CLK_ENABLE();

  GPIOB_MODER &= ~((3u << (SCL_PIN * 2)) | (3u << (SDA_PIN * 2)));
  GPIOB_OTYPER |= (1u << SCL_PIN) | (1u << SDA_PIN);
  GPIOB_PUPDR &= ~((3u << (SCL_PIN * 2)) | (3u << (SDA_PIN * 2)));
  GPIOB_BSRR = (1u << (SCL_PIN + 16)) | (1u << (SDA_PIN + 16));

  SYSCFG->EXTICR[2] &= ~((0xFu << 8) | (0xFu << 12));
  SYSCFG->EXTICR[2] |= ((0x1u << 8) | (0x1u << 12));
  EXTI->IMR |= (1u << SCL_PIN) | (1u << SDA_PIN);
  EXTI->RTSR |= (1u << SCL_PIN) | (1u << SDA_PIN);
  EXTI->FTSR |= (1u << SCL_PIN) | (1u << SDA_PIN);
  EXTI->PR = (1u << SCL_PIN) | (1u << SDA_PIN);

  HAL_NVIC_SetPriority(EXTI4_15_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(EXTI4_15_IRQn);
}

// ---- encoder polling (quadrature, 1 count/detent on A-falling, dir from B) ----
// index 0..7 -> S1..S8. (port: 0=GPIOA, 1=GPIOB), a-bit, b-bit.
static const uint8_t enc_port[8] = {0, 0, 1, 1, 0, 0, 0, 0};
static const uint8_t enc_a[8] = {10, 8, 14, 12, 6, 4, 2, 0};
static const uint8_t enc_b[8] = {11, 9, 15, 13, 7, 5, 3, 1};
// Quadrature step table indexed by (prev<<2)|cur, state = (A<<1)|B.
static const int8_t qdec[16] = {0, 1, -1, 0, -1, 0, 0, 1, 1, 0, 0, -1, 0, -1, 1, 0};
static uint8_t enc_state[8];
static int8_t enc_sub[8];

static void encoder_poll(void) {
  uint32_t a_idr = GPIOA_IDR, b_idr = GPIOB_IDR;
  for (int i = 0; i < 8; i++) {
    uint32_t idr = enc_port[i] ? b_idr : a_idr;
    uint8_t cur = (uint8_t)((((idr >> enc_a[i]) & 1u) << 1) | ((idr >> enc_b[i]) & 1u));
    int8_t d = -qdec[(enc_state[i] << 2) | cur];  // negated so clockwise -> positive delta
    enc_state[i] = cur;
    if (!d) continue;
    enc_sub[i] += d;
    // This EC11 yields 2 quadrature steps per detent.
    if (enc_sub[i] >= 2) {
      enc_sub[i] -= 2;
      g_counter[i]++;
      g_inc_counter[i]++;
    } else if (enc_sub[i] <= -2) {
      enc_sub[i] += 2;
      g_counter[i]--;
      g_inc_counter[i]--;
    }
  }
}

TIM_HandleTypeDef htim14;

void TIM14_IRQHandler(void) {
  __HAL_TIM_CLEAR_IT(&htim14, TIM_IT_UPDATE);
  encoder_poll();
}

static void encoder_timer_init(void) {
  __HAL_RCC_TIM14_CLK_ENABLE();
  // 48 MHz / 48 = 1 MHz; period 500 -> 2 kHz poll.
  htim14.Instance = TIM14;
  htim14.Init.Prescaler = 48 - 1;
  htim14.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim14.Init.Period = 100 - 1;
  htim14.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim14.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  HAL_TIM_Base_Init(&htim14);
  HAL_NVIC_SetPriority(TIM14_IRQn, 1, 0);
  HAL_NVIC_EnableIRQ(TIM14_IRQn);
  HAL_TIM_Base_Start_IT(&htim14);
}

static void inputs_init(void) {
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();
  GPIO_InitTypeDef g = {0};
  g.Mode = GPIO_MODE_INPUT;
  g.Pull = GPIO_PULLUP;
  g.Speed = GPIO_SPEED_FREQ_HIGH;
  // Encoders on PA0-PA11.
  g.Pin = GPIO_PIN_0 | GPIO_PIN_1 | GPIO_PIN_2 | GPIO_PIN_3 | GPIO_PIN_4 | GPIO_PIN_5 |
          GPIO_PIN_6 | GPIO_PIN_7 | GPIO_PIN_8 | GPIO_PIN_9 | GPIO_PIN_10 | GPIO_PIN_11;
  HAL_GPIO_Init(GPIOA, &g);
  // Encoders S3/S4 on PB12-PB15, buttons SW_K9/K1..K8 on PB1-PB9.
  g.Pin = GPIO_PIN_1 | GPIO_PIN_2 | GPIO_PIN_3 | GPIO_PIN_4 | GPIO_PIN_5 | GPIO_PIN_6 |
          GPIO_PIN_7 | GPIO_PIN_8 | GPIO_PIN_9 | GPIO_PIN_12 | GPIO_PIN_13 | GPIO_PIN_14 | GPIO_PIN_15;
  HAL_GPIO_Init(GPIOB, &g);
}

void SystemClock_Config(void);
void Error_Handler(void);

// ---- WS2812 via TIM3_CH3 + DMA (reused from the stock driver) ----
TIM_HandleTypeDef htim3;
DMA_HandleTypeDef hdma_tim3_ch3;

void HAL_TIM_Base_MspInit(TIM_HandleTypeDef *htim_base) {
  if (htim_base->Instance == TIM3) {
    __HAL_RCC_TIM3_CLK_ENABLE();
    hdma_tim3_ch3.Instance = DMA1_Channel2;
    hdma_tim3_ch3.Init.Direction = DMA_MEMORY_TO_PERIPH;
    hdma_tim3_ch3.Init.PeriphInc = DMA_PINC_DISABLE;
    hdma_tim3_ch3.Init.MemInc = DMA_MINC_ENABLE;
    hdma_tim3_ch3.Init.PeriphDataAlignment = DMA_PDATAALIGN_HALFWORD;
    hdma_tim3_ch3.Init.MemDataAlignment = DMA_MDATAALIGN_HALFWORD;
    hdma_tim3_ch3.Init.Mode = DMA_NORMAL;
    hdma_tim3_ch3.Init.Priority = DMA_PRIORITY_MEDIUM;
    HAL_DMA_Init(&hdma_tim3_ch3);
    __HAL_LINKDMA(htim_base, hdma[TIM_DMA_ID_CC3], hdma_tim3_ch3);
  }
}

void HAL_TIM_MspPostInit(TIM_HandleTypeDef *htim) {
  GPIO_InitTypeDef g = {0};
  if (htim->Instance == TIM3) {
    __HAL_RCC_GPIOB_CLK_ENABLE();
    g.Pin = GPIO_PIN_0;
    g.Mode = GPIO_MODE_AF_PP;
    g.Pull = GPIO_NOPULL;
    g.Speed = GPIO_SPEED_FREQ_LOW;
    g.Alternate = GPIO_AF1_TIM3;
    HAL_GPIO_Init(GPIOB, &g);
  }
}

void HAL_TIM_PWM_PulseFinishedCallback(TIM_HandleTypeDef *htim) {
  (void)htim;
  HAL_TIM_PWM_Stop(&htim3, TIM_CHANNEL_3);
}

void DMA1_Channel2_3_IRQHandler(void) {
  HAL_DMA_IRQHandler(&hdma_tim3_ch3);
}

static void MX_DMA_Init(void) {
  __HAL_RCC_DMA1_CLK_ENABLE();
  HAL_NVIC_SetPriority(DMA1_Channel2_3_IRQn, 2, 0);
  HAL_NVIC_EnableIRQ(DMA1_Channel2_3_IRQn);
}

static void MX_TIM3_Init(void) {
  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};
  htim3.Instance = TIM3;
  htim3.Init.Prescaler = 0;
  htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim3.Init.Period = 60 - 1;
  htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  HAL_TIM_Base_Init(&htim3);
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  HAL_TIM_ConfigClockSource(&htim3, &sClockSourceConfig);
  HAL_TIM_PWM_Init(&htim3);
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  HAL_TIMEx_MasterConfigSynchronization(&htim3, &sMasterConfig);
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_3);
  HAL_TIM_MspPostInit(&htim3);
}

int main(void) {
  __enable_irq();
  HAL_Init();
  SystemClock_Config();

  inputs_init();
  bitbang_i2c_init();
  encoder_timer_init();
  MX_DMA_Init();
  MX_TIM3_Init();
  sk6812_init(PIXEL_MAX);

  while (1) {
    for (int i = 0; i < 8; i++) {
      g_button_status_set[i] = read_button_switch_status(i);
      if (g_button_last_status_set[i] != g_button_status_set[i]) {
        if (g_button_last_status_set[i] == 0) g_button_status_set_counter[i]++;
        g_button_last_status_set[i] = g_button_status_set[i];
        g_changed = 1;
      }
    }
    g_one_button = 0;
    for (int i = 0; i < 8; i++) {
      g_one_button |= (uint8_t)((!!g_button_status_set[i]) << i);
    }
    if (led_dirty) {
      led_dirty = 0;
      ws2812_show();
    }
  }
}

void SysTick_Handler(void) {
  HAL_IncTick();
}

void SystemClock_Config(void) {
  RCC_OscInitTypeDef osc = {0};
  RCC_ClkInitTypeDef clk = {0};
  osc.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  osc.HSIState = RCC_HSI_ON;
  osc.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  osc.PLL.PLLState = RCC_PLL_ON;
  osc.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  osc.PLL.PLLMUL = RCC_PLL_MUL12;
  osc.PLL.PREDIV = RCC_PREDIV_DIV1;
  if (HAL_RCC_OscConfig(&osc) != HAL_OK) Error_Handler();
  clk.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK | RCC_CLOCKTYPE_PCLK1;
  clk.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  clk.AHBCLKDivider = RCC_SYSCLK_DIV1;
  clk.APB1CLKDivider = RCC_HCLK_DIV1;
  if (HAL_RCC_ClockConfig(&clk, FLASH_LATENCY_1) != HAL_OK) Error_Handler();
}

void Error_Handler(void) {
  __disable_irq();
  while (1) {
  }
}

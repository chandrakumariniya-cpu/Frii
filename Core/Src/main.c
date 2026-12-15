/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  *                   Four-port Joybus host (GameCube controller transactions).
  *
  *                   TX: TIM3 CH1..CH4 PWM, all four CCRs reloaded together by
  *                       one DMA burst (TIM3_CH4/UP, DMA1 Stream2).
  *                   RX: TIM1/TIM2/TIM4/TIM5 CH1 input capture. On each port,
  *                       the low time of every bit is captured by CH2 (indirect
  *                       TI1, rising edge) via DMA, with the counter reset on
  *                       every falling edge. A counter overflow (~4.1 ms of
  *                       idle line) marks the end of a frame.
  *
  *                   TX and RX of a port share one line, so every capture
  *                   starts with the echo of the command that was sent. The
  *                   echo (8 symbols per command byte + 1 stop) is skipped
  *                   before the controller's reply is decoded.
  *
  *                   UART output: "<code> <port> <Probe|Poll>: 0xAA, BB, ..."
  *                   Codes: 00 ok
  *                          01 invalid stop bit mode
  *                          02 no stop bit found in the reply
  *                          03 reply bit count not divisible by 8
  *                          04 no reply after the echo (no controller?)
  *                          05 echo stop bit not where expected
  *                          06 transmitter busy / failed to start
  *                          07 nothing captured (TX and RX not on one line?)
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <string.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* ---------------- Transmitter ---------------- */
#define PWM_PERIOD   64U                 /* TIM3 ARR + 1 (Period = 63 in .ioc) */

/*
  TIM3 CH1..CH4 drive the four controller ports. All four CCRs are reloaded
  together on every TIM3 update event by a single DMA burst (TIM3_CH4/UP,
  DMA1 Stream2) writing CCR1, CCR2, CCR3, CCR4 through TIM3->DMAR.
  So pwm_buf is interleaved: [sym0: ch1 ch2 ch3 ch4][sym1: ch1 ch2 ch3 ch4]...
*/
#define PWM_NUM_CH   4U
#define JOYBUS_CH1   0U                  /* TIM3_CH1 - PA6 */
#define JOYBUS_CH2   1U                  /* TIM3_CH2 - PA7 */
#define JOYBUS_CH3   2U                  /* TIM3_CH3 - PB0 */
#define JOYBUS_CH4   3U                  /* TIM3_CH4 - PB1 */

#define CONSOLE_STOP_BIT (0)
#define CONTROLLER_STOP_BIT (1)

#define NUM_WORDS   256
#define NUM_SYMBOLS (NUM_WORDS * 8)

/* Stop bit type the transmitter sends, and the rx_bits symbol its echo decodes to
   (1 us low -> 1, 2 us low -> 2) */
#define TX_STOP_TYPE      CONTROLLER_STOP_BIT
#define ECHO_STOP_SYMBOL  ((TX_STOP_TYPE == CONSOLE_STOP_BIT) ? 1U : 2U)

/* ---------------- Receiver ---------------- */
#define RX_PORTS        4
#define RX_SYMBOLS      1024
#define RX_BYTES        (RX_SYMBOLS / 8)

/* ---------------- Transactions ---------------- */
#define RX_TIMEOUT_MS   10U     /* max wait for a capture (reply + ~4.1 ms frame timeout) */
#define TX_TIMEOUT_MS   20U     /* max wait for TransmitPWM's DMA to finish (~8.2 ms) */
#define POLL_PERIOD_MS  20U   /* delay between polling rounds */
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* Access symbol 'sym' of channel 'ch' in the interleaved buffer */
#define PWM_BUF(sym, ch)  pwm_buf[((sym) * PWM_NUM_CH) + (ch)]

/* Number of captured symbols that are the echo of a command of 'len' bytes */
#define ECHO_SYMBOLS(len) ((8U * (len)) + 1U)
/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
TIM_HandleTypeDef htim1;
TIM_HandleTypeDef htim2;
TIM_HandleTypeDef htim3;
TIM_HandleTypeDef htim4;
TIM_HandleTypeDef htim5;
DMA_HandleTypeDef hdma_tim1_ch2;
DMA_HandleTypeDef hdma_tim2_ch2_ch4;
DMA_HandleTypeDef hdma_tim3_ch4_up;
DMA_HandleTypeDef hdma_tim4_ch2;
DMA_HandleTypeDef hdma_tim5_ch2;

UART_HandleTypeDef huart6;

/* USER CODE BEGIN PV */

volatile uint8_t tx_busy = 0;

/* ---------------- Transmitter ---------------- */

// Note: This uses PWM mode 2 w/ inverted duty cycles
static const uint16_t duty_lut[5] = {
		PWM_PERIOD * 3 / 4,	// 25%  duty cycle, 0 bit
		PWM_PERIOD / 4,	    // 75%  duty cycle, 1 bit
		PWM_PERIOD / 2,		  // 50%  duty cycle, Controller stop bit
		PWM_PERIOD / 4,     // 75%  duty cycle, First Console stop bit
		0         					// 100% duty cycle, Second Console stop bit, IDLE bit
};

static const uint16_t stopbit_lut[2] = {
  3,  // console stop bit
  2   // controller stop bit
};

/*
  Output patterns go here :3
*/
static uint8_t probe_command_tx[] = { 0x00 };
static uint8_t poll_command_tx[]  = { 0x40, 0x03, 0x02};

static uint16_t pwm_buf[NUM_SYMBOLS * PWM_NUM_CH];

/* ---------------- Receiver ---------------- */

/* Timer used by each port; index 0 = Port 1 ... index 3 = Port 4 */
static TIM_HandleTypeDef * const rx_htim[RX_PORTS] = {&htim1, &htim2, &htim4, &htim5};

/* TIM3 channel that drives the same line as each receive port.
   Verify against the board: Port N's RX pin and TX pin must be on one line. */
static const uint8_t rx_tx_ch[RX_PORTS] = {JOYBUS_CH1, JOYBUS_CH2, JOYBUS_CH3, JOYBUS_CH4};

/* Label printed for each port; edit to match the connector numbering on the board */
static const char * const rx_port_name[RX_PORTS] = {
  "Port 1 (RX PA8, TX PA6)",
  "Port 2 (RX PA5, TX PA7)",
  "Port 3 (RX PB6, TX PB0)",
  "Port 4 (RX PA0, TX PB1)"
};

static uint16_t rx_widths[RX_PORTS][RX_SYMBOLS];  /* raw low-time widths per port (DMA) */
static uint8_t  rx_bits[RX_SYMBOLS];              /* widths classified into symbols (shared) */
static uint8_t  rx_buf[RX_BYTES];                 /* decoded bytes (shared) */
static uint32_t rx_len;                           /* number of decoded bytes */
volatile uint8_t  rx_done[RX_PORTS];              /* set by ISR when a port's frame is ready */
volatile uint16_t rx_count[RX_PORTS];             /* number of widths captured per port */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_DMA_Init(void);
static void MX_TIM2_Init(void);
static void MX_TIM3_Init(void);
static void MX_USART6_UART_Init(void);
static void MX_TIM1_Init(void);
static void MX_TIM5_Init(void);
static void MX_TIM4_Init(void);
/* USER CODE BEGIN PFP */

/* Transmitter */
void DmaXferCompleteCallback(DMA_HandleTypeDef *hdma);
void DmaXferErrorCallback(DMA_HandleTypeDef *hdma);
static void BuildPwmBuffer(uint8_t ch, uint8_t* src, uint8_t src_len, uint8_t stop_type);
static void ClearPwmChannel(uint8_t ch);
static void JoybusPinsOpenDrain(void);
HAL_StatusTypeDef TransmitPWM(uint8_t ch, uint8_t* src, uint8_t src_len, uint8_t stop_type);

/* Receiver */
static int8_t PortFromTim(TIM_HandleTypeDef *htim);
static void DiscreteWidths(uint8_t port);
static uint8_t DecodeWidths(uint8_t port, uint8_t mode, uint16_t skip);

/* Transactions / output */
static uint8_t JoybusTransaction(uint8_t port, uint8_t *cmd, uint8_t cmd_len);
static void PrintResult(uint8_t port, const char *label, uint8_t ret);
static void UartPrint(const char *s);
uint8_t u16_to_dec(uint16_t value, uint8_t buf[6]);
void u8_to_hex(uint8_t value, uint8_t buf[2]);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/* ========================== Transmitter ========================== */

static void BuildPwmBuffer(uint8_t ch, uint8_t* src, uint8_t src_len, uint8_t stop_type) {
	// Truncate src_len so we can include the stop bits
	src_len = (src_len > 255) ? 255 : src_len;

	// Fill DMA buffer with source (MSB first)
	for (uint32_t k = 0; k < src_len; k++) {
		uint8_t sym = src[k];
		for (uint8_t bit = 0; bit < 8; bit++) {
			PWM_BUF((8*k)+(7-bit), ch) = duty_lut[(sym >> bit) & 0x1];
		}
	}

	// Include Stop bit
  PWM_BUF(8*src_len, ch) = duty_lut[stopbit_lut[stop_type]];


	// Fill Rest of buffer with secondary stop bits (100% high)
	for (uint8_t bit = 1; bit < 8; bit++) {
		PWM_BUF(8*src_len+bit, ch) = duty_lut[4];
	}
  for (uint32_t k = src_len + 1; k < NUM_WORDS; k++) {
    for (uint8_t bit = 0; bit < 8; bit++) {
      PWM_BUF(8*k+bit, ch) = duty_lut[4];
    }
  }
}

/*
  Fill one channel of the buffer with IDLE (line released / high) so that
  channel sends nothing while the DMA burst runs for the others.
*/
static void ClearPwmChannel(uint8_t ch) {
  for (uint32_t s = 0; s < NUM_SYMBOLS; s++) {
    PWM_BUF(s, ch) = duty_lut[4];
  }
}

/*
  Joybus is open-drain with an external pull-up, so the TIM3 output pins must
  only pull low and release, never drive high. CubeMX generates these pins as
  AF push-pull in HAL_TIM_MspPostInit(), so they are switched to AF open-drain
  here (called from USER CODE 2, so it survives regeneration).
*/
static void JoybusPinsOpenDrain(void) {
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  GPIO_InitStruct.Mode = GPIO_MODE_AF_OD;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
  GPIO_InitStruct.Alternate = GPIO_AF2_TIM3;

  GPIO_InitStruct.Pin = GPIO_PIN_6 | GPIO_PIN_7;      /* TIM3_CH1, TIM3_CH2 */
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  GPIO_InitStruct.Pin = GPIO_PIN_0 | GPIO_PIN_1;      /* TIM3_CH3, TIM3_CH4 */
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);
}

/*
  This function is called to send a new string of PWM data once on one
  channel. The other three channels are held idle for this transfer.
*/
HAL_StatusTypeDef TransmitPWM(uint8_t ch, uint8_t* src, uint8_t src_len, uint8_t stop_type) {
  if (tx_busy) return HAL_BUSY;
  if (ch >= PWM_NUM_CH) return HAL_ERROR;

  for (uint8_t c = 0; c < PWM_NUM_CH; c++) {
    if (c == ch) {
      BuildPwmBuffer(c, src, src_len, stop_type);
    } else {
      ClearPwmChannel(c);
    }
  }
  tx_busy = 1;

  // Burst: start at CCR1, write 4 registers (CCR1..CCR4) per update event
  htim3.Instance->DCR = TIM_DMABASE_CCR1 | TIM_DMABURSTLENGTH_4TRANSFERS;

  HAL_StatusTypeDef ret = HAL_DMA_Start_IT(&hdma_tim3_ch4_up,
                                           (uint32_t)pwm_buf,
                                           (uint32_t)&htim3.Instance->DMAR,
                                           NUM_SYMBOLS * PWM_NUM_CH);
  if (ret != HAL_OK) {
    tx_busy = 0;
    return ret;
  }

  __HAL_TIM_ENABLE_DMA(&htim3, TIM_DMA_UPDATE);
  return ret;
}

/* ============================ Receiver ============================ */

/* Returns the port index (0 to RX_PORTS-1) that uses this timer, or -1 */
static int8_t PortFromTim(TIM_HandleTypeDef *htim)
{
  for (uint8_t p = 0; p < RX_PORTS; p++) {
    if (rx_htim[p]->Instance == htim->Instance) return (int8_t)p;
  }
  return -1;
}

/*
  Width thresholds assume a 16 MHz timer clock (64 ticks per 4 us Joybus bit).

  b = 0: 0 bit                  (~3 us low, ~48 ticks)
  b = 1: 1 bit; Console stop    (~1 us low, ~16 ticks)
  b = 2: Controller stop        (~2 us low, ~32 ticks)
  b = 3: HIGH                   (no low pulse / nothing captured)
  b = 4: LOW                    (low for longer than a bit)
*/
static void DiscreteWidths(uint8_t port) {
  uint16_t count = rx_count[port];

  for (int i = 0; i < RX_SYMBOLS; i++) {
    /* Entries past the end of this frame hold stale data from earlier
       frames; treat them as idle line (HIGH) */
    if (i >= count) {
      rx_bits[i] = 3;
      continue;
    }

    uint16_t w = rx_widths[port][i];
    if      (w < 12)  rx_bits[i] = 3;
    else if (w < 24)  rx_bits[i] = 1;
    else if (w < 40)  rx_bits[i] = 2;
    else if (w < 56)  rx_bits[i] = 0;
    else              rx_bits[i] = 4;
  }
}

/*
  Mode 0: Detect console stop bit
  Mode 1: Detect controller stop bit

  skip: number of captured symbols to ignore before the data starts
        (the echo of our own command; 0 when only listening)

  Errors
  0: success
  1: invalid stop bit input
  2: no stop bit in rx_widths
  3: # of contiguous data bits not divisible by 8 (not including the stop bit)
  4: no reply after the echo
  5: echo stop bit not where expected
*/
static uint8_t DecodeWidths(uint8_t port, uint8_t mode, uint16_t skip)
{
  // Set stop bit
  uint8_t stop_bit = mode + 1;
  if (stop_bit > 2 || stop_bit < 1) return 1;

  DiscreteWidths(port);

  // Check and skip the echo of the transmitted command
  if (skip > 0) {
    if (rx_count[port] <= skip) {
      rx_len = 0;
      rx_done[port] = 0;
      return 4;
    }
    if (rx_bits[skip - 1] != ECHO_STOP_SYMBOL) {
      rx_len = 0;
      rx_done[port] = 0;
      return 5;
    }
  }

  // Get start index (first data symbol after the echo)
  uint16_t start_idx = skip;
  for (int i = skip; i < RX_SYMBOLS; i++) {
    if (rx_bits[i] < 2) {
      start_idx = i;
      break;
    }
  }
  rx_len = (rx_count[port] - start_idx - 1) / 8;

  // Loop by byte
  for (uint16_t j = 0; j < RX_BYTES; j++) {
    uint16_t k = start_idx + (j * 8);
    if (k >= RX_SYMBOLS) break;
    uint8_t val = 0;

    // Loop by bit
    for (uint16_t i = k; (i < (k + 8)) && (i < RX_SYMBOLS); i++) {
      uint8_t bit = rx_bits[i];
      if (bit < 2) val = (uint8_t)((val << 1) | bit);

      // Return if stop bit followed by HIGH; also deassert rx_done
      else if (i > 0 && bit == 3 && rx_bits[i-1] == stop_bit) {
        rx_done[port] = 0;
        if ((i - k) != 1) return 3;   // stop bit must be the first symbol of a byte slot
        return 0;
      }
    }

    // Write byte
    rx_buf[j] = val;
  }

  // No stop bit detected, deassert rx_done and return error
  rx_done[port] = 0;
  return 2;
}

void HAL_TIM_IC_CaptureCallback(TIM_HandleTypeDef *htim)
{
  // Called once when a port's DMA buffer is full
  if (htim->Channel != HAL_TIM_ACTIVE_CHANNEL_2) return;
  int8_t port = PortFromTim(htim);
  if (port < 0) return;

  rx_count[port] = RX_SYMBOLS;
  rx_done[port] = 1;
}

/* ========================== Transactions ========================== */

/*
  Sends cmd on the port's TIM3 channel and decodes the controller's reply
  into rx_buf / rx_len. The port's receiver must already be armed.

  Returns a DecodeWidths error code (0-5), or
  6: transmitter busy / failed to start
  7: nothing captured (no echo; TX and RX not on the same line?)
*/
static uint8_t JoybusTransaction(uint8_t port, uint8_t *cmd, uint8_t cmd_len)
{
  rx_len = 0;

  // Drop any stray capture so the next one starts with our own echo
  if (rx_done[port]) {
    rx_done[port] = 0;
    HAL_TIM_IC_Start_DMA(rx_htim[port], TIM_CHANNEL_2, (uint32_t *)rx_widths[port], RX_SYMBOLS);
  }

  if (TransmitPWM(rx_tx_ch[port], cmd, cmd_len, TX_STOP_TYPE) != HAL_OK) return 6;

  // Wait for the frame to end (~4.1 ms after the last edge)
  uint32_t t0 = HAL_GetTick();
  while (!rx_done[port] && ((HAL_GetTick() - t0) < RX_TIMEOUT_MS)) {}

  // Let the transmit DMA finish so the next TransmitPWM isn't rejected
  while (tx_busy && ((HAL_GetTick() - t0) < TX_TIMEOUT_MS)) {}

  // Nothing captured: receiver is still armed, nothing to decode
  if (!rx_done[port]) return 7;

  // Mode 1: reply ends with a controller stop bit; skip the echo of cmd
  uint8_t ret = DecodeWidths(port, CONSOLE_STOP_BIT, ECHO_SYMBOLS(cmd_len));
  rx_done[port] = 0;

  // Re-arm for the next transaction
  HAL_TIM_IC_Start_DMA(rx_htim[port], TIM_CHANNEL_2, (uint32_t *)rx_widths[port], RX_SYMBOLS);

  return ret;
}

/* Prints "<code> <port> <label>: 0xAA, BB, ...\n" */
static void PrintResult(uint8_t port, const char *label, uint8_t ret)
{
  // uint8_t hex_out[2];

  // u8_to_hex(ret, hex_out);
  // HAL_UART_Transmit(&huart6, hex_out, 2, 0xFFFF);
  // UartPrint(" ");
  // UartPrint(rx_port_name[port]);
  // UartPrint(" ");
  // UartPrint(label);
  // UartPrint(": 0x");

  // for (uint32_t i = 0; i < rx_len; i++) {
  //   u8_to_hex(rx_buf[i], hex_out);
  //   HAL_UART_Transmit(&huart6, hex_out, 2, 0xFFFF);
  //   UartPrint(", ");
  // }
  // UartPrint("\n");
}

static void UartPrint(const char *s)
{
  // HAL_UART_Transmit(&huart6, (uint8_t *)s, strlen(s), 0xFFFF);
}

/* Writes the decimal representation of value into buf as a null-terminated
 * string. buf must hold at least 6 bytes. Returns the number of digits. */
uint8_t u16_to_dec(uint16_t value, uint8_t buf[6])
{
    uint8_t tmp[5];
    uint8_t n = 0;

    /* Extract digits in reverse order (least significant first) */
    do {
        tmp[n++] = (uint8_t)('0' + (value % 10));
        value /= 10;
    } while (value != 0);

    /* Copy them back in the correct order */
    for (uint8_t i = 0; i < n; i++) {
        buf[i] = tmp[n - 1 - i];
    }
    buf[n] = '\0';

    return n;
}

void u8_to_hex(uint8_t value, uint8_t buf[2])
{
    static const uint8_t digits[] = "0123456789ABCDEF";

    buf[0] = digits[value >> 4];     /* high nibble */
    buf[1] = digits[value & 0x0F];   /* low nibble  */
}



/*
0: n/a
1: probe
2: poll
*/
volatile uint8_t current_operation = 0;

/*
  0: unregistered;  board should continue probing
  1: probed;        board should move on to polling
  2: registered     successful poll response, continue polling
*/
volatile uint8_t controller_state[4]       = {0, 0, 0, 0}; 
static uint8_t poll_byte_masks_1[2] = {0b00011111, 0b10000000};
static uint8_t poll_byte_masks_2[2] = {0b00111111, 0b10000000};
static uint8_t controller_registered_mask = 0b10000000;


static uint8_t controller_uart_start[2] = {0xAA, 0x55};


struct controller_state {
  // 1-bit value that determines if the controller is registered or no
  uint8_t registered;

  // 1-bit controller input values
  uint8_t start;
  uint8_t y;
  uint8_t x;
  uint8_t a;
  uint8_t b;
  uint8_t l;
  uint8_t r;
  uint8_t dpad_up;
  uint8_t dpad_down;
  uint8_t dpad_left;
  uint8_t dpad_right;

  // 8-bit values
  uint8_t joystick_x;
  uint8_t joystick_y;
  uint8_t cstick_x;
  uint8_t cstick_y
  uint8_t
};


/*
  TODO: read from this struct 
*/
struct controller_state controller_states[4] = 0;

static void TransmitControllerState(uint8_t port) {
  uint8_t sums[2] = {0, 0};
  uint8_t uart_tx_buf[13];
  uart_tx_buf[0] = controller_uart_start[0];
  uart_tx_buf[1] = controller_uart_start[1];
  uart_tx_buf[2] = port | ((controller_state[port] == 2) ? controller_registered_mask : 0); // MSB in this byte indicates whether the controller is registered or no
  for (int i = 0; i < 8; i++) {
    sums[i%2] += rx_buf[i];
    uart_tx_buf[3+i] = rx_buf[i];
  }
  uart_tx_buf[11] = sums[0];
  uart_tx_buf[12] = sums[1];
  HAL_UART_Transmit(&huart6, uart_tx_buf, sizeof(uart_tx_buf), 0xFFFF);
}

/*
  Reads the transaction response and does the appropriate response

  Returns
  0: Probe operation (success)
  1: Poll operation (success)
  16: Invalid response
*/
uint8_t ObserveTransaction(uint8_t port, uint8_t ret) {

  

  // Poll Operation
  if(rx_len == 8) {
    // Check first two bytes of poll response
    if(
      ((poll_byte_masks_1[0] | rx_buf[0]) == poll_byte_masks_1[0] && (poll_byte_masks_1[1] & rx_buf[1]) == poll_byte_masks_1[1]) || // regular polling
      ((poll_byte_masks_2[0] | rx_buf[0]) == poll_byte_masks_2[0] && (poll_byte_masks_2[1] & rx_buf[1]) == poll_byte_masks_2[1])    // polling but for my weird controller
    ) {
      controller_state[port] = 2;
      TransmitControllerState(port);
      return 1;
    }
    
    return 16;
  }

  // Probe Operation
  if (current_operation == 1) {
    controller_state[port] = 1;
    if (rx_len == 3) {
      return 0;
    }
  }

  // On error, decrement controller state and return error
  if (controller_state[port] > 0) {
      controller_state[port] -= 1;
  }

  // Transmit a signal to indicate that the controller is disconnected
  if (controller_state[port] == 0) {
    TransmitControllerState(port);
  }

  return 16;
}






/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_DMA_Init();
  MX_TIM2_Init();
  MX_TIM3_Init();
  MX_USART6_UART_Init();
  MX_TIM1_Init();
  MX_TIM5_Init();
  MX_TIM4_Init();
  /* USER CODE BEGIN 2 */

  /* ---------------- Transmitter setup ---------------- */
  JoybusPinsOpenDrain();

  hdma_tim3_ch4_up.XferCpltCallback  = DmaXferCompleteCallback;
  hdma_tim3_ch4_up.XferErrorCallback = DmaXferErrorCallback;

  // CCR=0 in PWM2 => output always high (released). Forced here for every
  // channel regardless of the Pulse values in the .ioc.
  __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, 0);
  __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_2, 0);
  __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_3, 0);
  __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_4, 0);
  htim3.Instance->EGR = TIM_EGR_UG;   // load the preloaded CCRs now (UDE is off, no DMA)

  // Start all four outputs so every port idles high instead of floating
  if (HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1) != HAL_OK)
    Error_Handler();
  if (HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_2) != HAL_OK)
    Error_Handler();
  if (HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_3) != HAL_OK)
    Error_Handler();
  if (HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_4) != HAL_OK)
    Error_Handler();

  /* ---------------- Receiver setup ----------------
     Done after the TX pins are configured, so any glitch from reconfiguring
     them isn't captured. */
  for (uint8_t p = 0; p < RX_PORTS; p++) {
    TIM_HandleTypeDef *htim = rx_htim[p];

    /* Only counter overflow (not the slave-mode reset on every falling edge)
       should raise the update interrupt, so it acts as an end-of-frame timeout */
    __HAL_TIM_URS_ENABLE(htim);
    __HAL_TIM_CLEAR_FLAG(htim, TIM_FLAG_UPDATE);
    __HAL_TIM_ENABLE_IT(htim, TIM_IT_UPDATE);

    if (HAL_TIM_IC_Start(htim, TIM_CHANNEL_1) != HAL_OK) {
      UartPrint(rx_port_name[p]);
      UartPrint(": CH1 START ERROR \n");
    }
    if (HAL_TIM_IC_Start_DMA(htim, TIM_CHANNEL_2, (uint32_t *)rx_widths[p], RX_SYMBOLS) != HAL_OK) {
      UartPrint(rx_port_name[p]);
      UartPrint(": CH2 START ERROR \n");
    }
  }

  /* ---------------- Probe every port once ---------------- */
  UartPrint("Joybus host started\n");
  // for (uint8_t p = 0; p < RX_PORTS; p++) {
  //   uint8_t ret = JoybusTransaction(p, probe_command_tx, sizeof(probe_command_tx));
  //   PrintResult(p, "Probe", ret);
  // }


  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    // Poll every port, one at a time (TIM3 sends on one channel per transfer)
    for (uint8_t p = 0; p < RX_PORTS; p++)
    {
      uint8_t ret;
      if (controller_state[p] > 0) {
        current_operation = 2;
        ret = JoybusTransaction(p, poll_command_tx, sizeof(poll_command_tx));
        PrintResult(p, "Poll", ret);
      } else {
        current_operation = 1;
        ret = JoybusTransaction(p, probe_command_tx, sizeof(probe_command_tx));
        PrintResult(p, "Probe", ret);
      }

      // Do necessary ops after transaction
      ret = ObserveTransaction(p, ret);
      if (ret > 16) {
        UartPrint("Transaction Output Invalid\n");
      }
      current_operation = 0;    
      
      HAL_Delay(POLL_PERIOD_MS);
    }

    
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure the main internal regulator output voltage
  */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE2);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = 8;
  RCC_OscInitStruct.PLL.PLLN = 128;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV4;
  RCC_OscInitStruct.PLL.PLLQ = 4;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV8;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV8;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief TIM1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM1_Init(void)
{

  /* USER CODE BEGIN TIM1_Init 0 */

  /* USER CODE END TIM1_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_SlaveConfigTypeDef sSlaveConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_IC_InitTypeDef sConfigIC = {0};

  /* USER CODE BEGIN TIM1_Init 1 */

  /* USER CODE END TIM1_Init 1 */
  htim1.Instance = TIM1;
  htim1.Init.Prescaler = 0;
  htim1.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim1.Init.Period = 65535;
  htim1.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim1.Init.RepetitionCounter = 0;
  htim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim1) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim1, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_IC_Init(&htim1) != HAL_OK)
  {
    Error_Handler();
  }
  sSlaveConfig.SlaveMode = TIM_SLAVEMODE_RESET;
  sSlaveConfig.InputTrigger = TIM_TS_TI1FP1;
  sSlaveConfig.TriggerPolarity = TIM_INPUTCHANNELPOLARITY_FALLING;
  sSlaveConfig.TriggerFilter = 0;
  if (HAL_TIM_SlaveConfigSynchro(&htim1, &sSlaveConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_UPDATE;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim1, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigIC.ICPolarity = TIM_INPUTCHANNELPOLARITY_FALLING;
  sConfigIC.ICSelection = TIM_ICSELECTION_DIRECTTI;
  sConfigIC.ICPrescaler = TIM_ICPSC_DIV1;
  sConfigIC.ICFilter = 0;
  if (HAL_TIM_IC_ConfigChannel(&htim1, &sConfigIC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigIC.ICPolarity = TIM_INPUTCHANNELPOLARITY_RISING;
  sConfigIC.ICSelection = TIM_ICSELECTION_INDIRECTTI;
  if (HAL_TIM_IC_ConfigChannel(&htim1, &sConfigIC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM1_Init 2 */

  /* USER CODE END TIM1_Init 2 */

}

/**
  * @brief TIM2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM2_Init(void)
{

  /* USER CODE BEGIN TIM2_Init 0 */

  /* USER CODE END TIM2_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_SlaveConfigTypeDef sSlaveConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_IC_InitTypeDef sConfigIC = {0};

  /* USER CODE BEGIN TIM2_Init 1 */

  /* USER CODE END TIM2_Init 1 */
  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 0;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 65535;
  htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim2) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim2, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_IC_Init(&htim2) != HAL_OK)
  {
    Error_Handler();
  }
  sSlaveConfig.SlaveMode = TIM_SLAVEMODE_RESET;
  sSlaveConfig.InputTrigger = TIM_TS_TI1FP1;
  sSlaveConfig.TriggerPolarity = TIM_INPUTCHANNELPOLARITY_FALLING;
  sSlaveConfig.TriggerFilter = 0;
  if (HAL_TIM_SlaveConfigSynchro(&htim2, &sSlaveConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_UPDATE;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigIC.ICPolarity = TIM_INPUTCHANNELPOLARITY_FALLING;
  sConfigIC.ICSelection = TIM_ICSELECTION_DIRECTTI;
  sConfigIC.ICPrescaler = TIM_ICPSC_DIV1;
  sConfigIC.ICFilter = 0;
  if (HAL_TIM_IC_ConfigChannel(&htim2, &sConfigIC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigIC.ICPolarity = TIM_INPUTCHANNELPOLARITY_RISING;
  sConfigIC.ICSelection = TIM_ICSELECTION_INDIRECTTI;
  if (HAL_TIM_IC_ConfigChannel(&htim2, &sConfigIC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM2_Init 2 */

  /* USER CODE END TIM2_Init 2 */

}

/**
  * @brief TIM3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM3_Init(void)
{

  /* USER CODE BEGIN TIM3_Init 0 */

  /* USER CODE END TIM3_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM3_Init 1 */

  /* USER CODE END TIM3_Init 1 */
  htim3.Instance = TIM3;
  htim3.Init.Prescaler = 0;
  htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim3.Init.Period = 63;
  htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim3) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim3, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_Init(&htim3) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim3, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM2;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_3) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_4) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM3_Init 2 */

  /* USER CODE END TIM3_Init 2 */
  HAL_TIM_MspPostInit(&htim3);

}

/**
  * @brief TIM4 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM4_Init(void)
{

  /* USER CODE BEGIN TIM4_Init 0 */
  /* USER CODE END TIM4_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_SlaveConfigTypeDef sSlaveConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_IC_InitTypeDef sConfigIC = {0};

  /* USER CODE BEGIN TIM4_Init 1 */

  /* USER CODE END TIM4_Init 1 */
  htim4.Instance = TIM4;
  htim4.Init.Prescaler = 0;
  htim4.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim4.Init.Period = 65535;
  htim4.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim4.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim4) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim4, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_IC_Init(&htim4) != HAL_OK)
  {
    Error_Handler();
  }
  sSlaveConfig.SlaveMode = TIM_SLAVEMODE_RESET;
  sSlaveConfig.InputTrigger = TIM_TS_TI1FP1;
  sSlaveConfig.TriggerPolarity = TIM_INPUTCHANNELPOLARITY_FALLING;
  sSlaveConfig.TriggerFilter = 0;
  if (HAL_TIM_SlaveConfigSynchro(&htim4, &sSlaveConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_UPDATE;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim4, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigIC.ICPolarity = TIM_INPUTCHANNELPOLARITY_FALLING;
  sConfigIC.ICSelection = TIM_ICSELECTION_DIRECTTI;
  sConfigIC.ICPrescaler = TIM_ICPSC_DIV1;
  sConfigIC.ICFilter = 0;
  if (HAL_TIM_IC_ConfigChannel(&htim4, &sConfigIC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigIC.ICPolarity = TIM_INPUTCHANNELPOLARITY_RISING;
  sConfigIC.ICSelection = TIM_ICSELECTION_INDIRECTTI;
  if (HAL_TIM_IC_ConfigChannel(&htim4, &sConfigIC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM4_Init 2 */

  /* USER CODE END TIM4_Init 2 */

}

/**
  * @brief TIM5 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM5_Init(void)
{

  /* USER CODE BEGIN TIM5_Init 0 */
  /* USER CODE END TIM5_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_SlaveConfigTypeDef sSlaveConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_IC_InitTypeDef sConfigIC = {0};

  /* USER CODE BEGIN TIM5_Init 1 */
  /* USER CODE END TIM5_Init 1 */
  htim5.Instance = TIM5;
  htim5.Init.Prescaler = 0;
  htim5.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim5.Init.Period = 65535;
  htim5.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim5.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim5) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim5, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_IC_Init(&htim5) != HAL_OK)
  {
    Error_Handler();
  }
  sSlaveConfig.SlaveMode = TIM_SLAVEMODE_RESET;
  sSlaveConfig.InputTrigger = TIM_TS_TI1FP1;
  sSlaveConfig.TriggerPolarity = TIM_INPUTCHANNELPOLARITY_FALLING;
  sSlaveConfig.TriggerFilter = 0;
  if (HAL_TIM_SlaveConfigSynchro(&htim5, &sSlaveConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_UPDATE;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim5, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigIC.ICPolarity = TIM_INPUTCHANNELPOLARITY_FALLING;
  sConfigIC.ICSelection = TIM_ICSELECTION_DIRECTTI;
  sConfigIC.ICPrescaler = TIM_ICPSC_DIV1;
  sConfigIC.ICFilter = 0;
  if (HAL_TIM_IC_ConfigChannel(&htim5, &sConfigIC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigIC.ICPolarity = TIM_INPUTCHANNELPOLARITY_RISING;
  sConfigIC.ICSelection = TIM_ICSELECTION_INDIRECTTI;
  if (HAL_TIM_IC_ConfigChannel(&htim5, &sConfigIC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM5_Init 2 */

  /* USER CODE END TIM5_Init 2 */

}

/**
  * @brief USART6 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART6_UART_Init(void)
{

  /* USER CODE BEGIN USART6_Init 0 */

  /* USER CODE END USART6_Init 0 */

  /* USER CODE BEGIN USART6_Init 1 */

  /* USER CODE END USART6_Init 1 */
  huart6.Instance = USART6;
  huart6.Init.BaudRate = 19200;
  huart6.Init.WordLength = UART_WORDLENGTH_8B;
  huart6.Init.StopBits = UART_STOPBITS_1;
  huart6.Init.Parity = UART_PARITY_NONE;
  huart6.Init.Mode = UART_MODE_TX_RX;
  huart6.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart6.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart6) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART6_Init 2 */

  /* USER CODE END USART6_Init 2 */

}

/**
  * Enable DMA controller clock
  */
static void MX_DMA_Init(void)
{

  /* DMA controller clock enable */
  __HAL_RCC_DMA1_CLK_ENABLE();
  __HAL_RCC_DMA2_CLK_ENABLE();

  /* DMA interrupt init */
  /* DMA1_Stream2_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Stream2_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA1_Stream2_IRQn);
  /* DMA1_Stream3_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Stream3_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA1_Stream3_IRQn);
  /* DMA1_Stream4_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Stream4_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA1_Stream4_IRQn);
  /* DMA1_Stream6_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Stream6_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA1_Stream6_IRQn);
  /* DMA2_Stream2_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA2_Stream2_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA2_Stream2_IRQn);

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_GPIOC_CLK_ENABLE();

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

void DmaXferCompleteCallback(DMA_HandleTypeDef *hdma)
{
  //Code will reach here if the Transfer completes
  __HAL_TIM_DISABLE_DMA(&htim3, TIM_DMA_UPDATE);  // stop update DMA requests
  tx_busy = 0;                                     // CCRs still hold the last burst (0) -> lines stay high
  __NOP();
}

void DmaXferErrorCallback(DMA_HandleTypeDef *hdma)
{
  // Don't leave tx_busy stuck if the DMA faults; the next TransmitPWM restarts cleanly
  __HAL_TIM_DISABLE_DMA(&htim3, TIM_DMA_UPDATE);
  tx_busy = 0;
}

/* A port's timer overflowed: its line has been idle for ~4.1 ms, so the frame is over */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  int8_t port = PortFromTim(htim);
  if (port < 0 || rx_done[port]) return;

  uint32_t n = RX_SYMBOLS - __HAL_DMA_GET_COUNTER(htim->hdma[TIM_DMA_ID_CC2]);
  if (n > 0) {
    HAL_TIM_IC_Stop_DMA(htim, TIM_CHANNEL_2);
    rx_count[port] = (uint16_t)n;
    rx_done[port]  = 1;
  }
}

/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */

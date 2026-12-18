/*
    (c) 2016 Microchip Technology Inc. and its subsidiaries. You may use this
    software and any derivatives exclusively with Microchip products.

    THIS SOFTWARE IS SUPPLIED BY MICROCHIP "AS IS". NO WARRANTIES, WHETHER
    EXPRESS, IMPLIED OR STATUTORY, APPLY TO THIS SOFTWARE, INCLUDING ANY IMPLIED
    WARRANTIES OF NON-INFRINGEMENT, MERCHANTABILITY, AND FITNESS FOR A
    PARTICULAR PURPOSE, OR ITS INTERACTION WITH MICROCHIP PRODUCTS, COMBINATION
    WITH ANY OTHER PRODUCTS, OR USE IN ANY APPLICATION.

    IN NO EVENT WILL MICROCHIP BE LIABLE FOR ANY INDIRECT, SPECIAL, PUNITIVE,
    INCIDENTAL OR CONSEQUENTIAL LOSS, DAMAGE, COST OR EXPENSE OF ANY KIND
    WHATSOEVER RELATED TO THE SOFTWARE, HOWEVER CAUSED, EVEN IF MICROCHIP HAS
    BEEN ADVISED OF THE POSSIBILITY OR THE DAMAGES ARE FORESEEABLE. TO THE
    FULLEST EXTENT ALLOWED BY LAW, MICROCHIP'S TOTAL LIABILITY ON ALL CLAIMS IN
    ANY WAY RELATED TO THIS SOFTWARE WILL NOT EXCEED THE AMOUNT OF FEES, IF ANY,
    THAT YOU HAVE PAID DIRECTLY TO MICROCHIP FOR THIS SOFTWARE.

    MICROCHIP PROVIDES THIS SOFTWARE CONDITIONALLY UPON YOUR ACCEPTANCE OF THESE
    TERMS.
*/

#include "MCP2515.h"

/* SPI related variables */
extern SPI_HandleTypeDef        hspi2;
#define SPI_CAN                 &hspi2
#define SPI_TIMEOUT             10
#define MCP2515_CS_HIGH()   HAL_GPIO_WritePin(CAN_CS_GPIO_Port, CAN_CS_Pin, GPIO_PIN_SET)
#define MCP2515_CS_LOW()    HAL_GPIO_WritePin(CAN_CS_GPIO_Port, CAN_CS_Pin, GPIO_PIN_RESET)

#define MODE_CHANGE_TIMEOUT_MS  10u   /* a mode change waits for the current bus frame to finish */
#define SELFTEST_ITERATIONS     64u   /* boot */
#define SELFTEST_ITERATIONS_FAST 2u   /* runtime recovery: 0x5A / 0xA5-style patterns, keeps it ~1 ms */

/* diagnostics, readable from the debugger / printed by the sniffer */
volatile uint32_t mcp2515_spi_hal_errors = 0;      /* HAL_SPI_* calls that did not return HAL_OK */
volatile uint32_t mcp2515_selftest_mismatches = 0; /* register read-back mismatches in the last init */
volatile uint8_t  mcp2515_init_stage = 0;          /* where the last MCP2515_Initialize() failed, see MCP2515.h */

/* Prototypes */
static void SPI_Tx(uint8_t data);
static void SPI_TxBuffer(uint8_t *buffer, uint8_t length);
static uint8_t SPI_Rx(void);
static void SPI_RxBuffer(uint8_t *buffer, uint8_t length);
static bool MCP2515_WaitMode(uint8_t mode);

/* initialize MCP2515: reset the chip and prove that SPI really works.
 * Leaves the MCP2515 in configuration mode on success. */
bool MCP2515_Initialize(bool full_selftest)
{
  uint32_t iterations = full_selftest ? SELFTEST_ITERATIONS : SELFTEST_ITERATIONS_FAST;

  MCP2515_CS_HIGH();
  mcp2515_selftest_mismatches = 0;

  mcp2515_init_stage = MCP2515_INIT_FAIL_SPI_PERIPH;
  if (HAL_SPI_GetState(SPI_CAN) != HAL_SPI_STATE_READY)
    return false;

  /* software reset: all registers to default, chip enters configuration mode.
   * No fixed delay: the oscillator start-up after RESET is 128 OSC cycles (16 us at 8 MHz) and
   * MCP2515_WaitMode() keeps polling CANSTAT (up to MODE_CHANGE_TIMEOUT_MS) until it reads config. */
  MCP2515_Reset();

  mcp2515_init_stage = MCP2515_INIT_FAIL_NO_CONFIG_MODE;
  if (!MCP2515_WaitMode(MCP2515_MODE_CONFIG))
    return false;

  /* write/read-back test. CNF1 is only writable in configuration mode and is
   * overwritten by CANSPI_Initialize() afterwards, so it is safe to scribble on.
   * A floating/5V-level-problem MISO or a bad SCK/MOSI line shows up here. */
  for (uint32_t i = 0; i < iterations; i++) {
    uint8_t pattern = (uint8_t)((i & 1u) ? (0xA5u ^ (uint8_t)(i * 37u)) : (0x5Au ^ (uint8_t)(i * 73u)));
    MCP2515_WriteByte(MCP2515_CNF1, pattern);
    if (MCP2515_ReadByte(MCP2515_CNF1) != pattern)
      mcp2515_selftest_mismatches++;
  }
  MCP2515_WriteByte(MCP2515_CNF1, 0x00);

  mcp2515_init_stage = MCP2515_INIT_FAIL_READBACK;
  if (mcp2515_selftest_mismatches != 0)
    return false;

  mcp2515_init_stage = MCP2515_INIT_OK;
  return true;
}

/* wait (up to MODE_CHANGE_TIMEOUT_MS) until CANSTAT.OPMOD reports the requested mode */
static bool MCP2515_WaitMode(uint8_t mode)
{
  uint32_t start = HAL_GetTick();

  do {
    if ((MCP2515_ReadByte(MCP2515_CANSTAT) & MCP2515_MODE_MASK) == mode)
      return true;
  } while (HAL_GetTick() - start < MODE_CHANGE_TIMEOUT_MS);

  return false;
}

/* change mode as configuration mode */
bool MCP2515_SetConfigMode(void)
{
  /* configure CANCTRL Register */
  MCP2515_WriteByte(MCP2515_CANCTRL, MCP2515_MODE_CONFIG | MCP2515_CANCTRL_EXTRA);

  return MCP2515_WaitMode(MCP2515_MODE_CONFIG);
}

/* change mode as normal mode */
bool MCP2515_SetNormalMode(void)
{
  /* configure CANCTRL Register */
  MCP2515_WriteByte(MCP2515_CANCTRL, MCP2515_MODE_NORMAL | MCP2515_CANCTRL_EXTRA);

  return MCP2515_WaitMode(MCP2515_MODE_NORMAL);
}

/* Entering sleep mode */
bool MCP2515_SetSleepMode(void)
{
  /* configure CANCTRL Register */
  MCP2515_WriteByte(MCP2515_CANCTRL, MCP2515_MODE_SLEEP);

  return MCP2515_WaitMode(MCP2515_MODE_SLEEP);
}

/* MCP2515 SPI-Reset */
void MCP2515_Reset(void)
{
  MCP2515_CS_LOW();

  SPI_Tx(MCP2515_RESET);

  MCP2515_CS_HIGH();
}

/* read single byte */
uint8_t MCP2515_ReadByte (uint8_t address)
{
  uint8_t retVal;

  MCP2515_CS_LOW();

  SPI_Tx(MCP2515_READ);
  SPI_Tx(address);
  retVal = SPI_Rx();

  MCP2515_CS_HIGH();

  return retVal;
}

/* read consecutive registers (one READ, the address auto-increments) */
void MCP2515_ReadSequence(uint8_t address, uint8_t *data, uint8_t length)
{
  MCP2515_CS_LOW();

  SPI_Tx(MCP2515_READ);
  SPI_Tx(address);
  SPI_RxBuffer(data, length);

  MCP2515_CS_HIGH();
}

/* STM32 SPI peripheral back to a clean state after HAL errors (MspDeInit/MspInit redo the pins).
 * CS is a plain GPIO and stays high. */
void MCP2515_SpiReinit(void)
{
  MCP2515_CS_HIGH();
  HAL_SPI_DeInit(SPI_CAN);
  if (HAL_SPI_Init(SPI_CAN) != HAL_OK)
    mcp2515_spi_hal_errors++;
}

/* read buffer */
void MCP2515_ReadRxSequence(uint8_t instruction, uint8_t *data, uint8_t length)
{
  MCP2515_CS_LOW();

  SPI_Tx(instruction);
  SPI_RxBuffer(data, length);

  MCP2515_CS_HIGH();
}

/* write single byte */
void MCP2515_WriteByte(uint8_t address, uint8_t data)
{
  MCP2515_CS_LOW();

  SPI_Tx(MCP2515_WRITE);
  SPI_Tx(address);
  SPI_Tx(data);

  MCP2515_CS_HIGH();
}

/* write buffer */
void MCP2515_WriteByteSequence(uint8_t startAddress, uint8_t endAddress, uint8_t *data)
{
  MCP2515_CS_LOW();

  SPI_Tx(MCP2515_WRITE);
  SPI_Tx(startAddress);
  SPI_TxBuffer(data, (endAddress - startAddress + 1));

  MCP2515_CS_HIGH();
}

/* write to TxBuffer */
void MCP2515_LoadTxSequence(uint8_t instruction, uint8_t *idReg, uint8_t dlc, uint8_t *data)
{
  MCP2515_CS_LOW();

  SPI_Tx(instruction);
  SPI_TxBuffer(idReg, 4);
  SPI_Tx(dlc);
  SPI_TxBuffer(data, dlc);

  MCP2515_CS_HIGH();
}

/* write to TxBuffer(1 byte) */
void MCP2515_LoadTxBuffer(uint8_t instruction, uint8_t data)
{
  MCP2515_CS_LOW();

  SPI_Tx(instruction);
  SPI_Tx(data);

  MCP2515_CS_HIGH();
}

/* request to send */
void MCP2515_RequestToSend(uint8_t instruction)
{
  MCP2515_CS_LOW();

  SPI_Tx(instruction);

  MCP2515_CS_HIGH();
}

/* read status */
uint8_t MCP2515_ReadStatus(void)
{
  uint8_t retVal;

  MCP2515_CS_LOW();

  SPI_Tx(MCP2515_READ_STATUS);
  retVal = SPI_Rx();

  MCP2515_CS_HIGH();

  return retVal;
}

/* read RX STATUS register */
uint8_t MCP2515_GetRxStatus(void)
{
  uint8_t retVal;

  MCP2515_CS_LOW();

  SPI_Tx(MCP2515_RX_STATUS);
  retVal = SPI_Rx();

  MCP2515_CS_HIGH();

  return retVal;
}

/* Use when changing register value */
void MCP2515_BitModify(uint8_t address, uint8_t mask, uint8_t data)
{
  MCP2515_CS_LOW();

  SPI_Tx(MCP2515_BIT_MOD);
  SPI_Tx(address);
  SPI_Tx(mask);
  SPI_Tx(data);

  MCP2515_CS_HIGH();
}

/* SPI Tx wrapper function  */
static void SPI_Tx(uint8_t data)
{
  if (HAL_SPI_Transmit(SPI_CAN, &data, 1, SPI_TIMEOUT) != HAL_OK)
    mcp2515_spi_hal_errors++;
}

/* SPI Tx wrapper function */
static void SPI_TxBuffer(uint8_t *buffer, uint8_t length)
{
  if (HAL_SPI_Transmit(SPI_CAN, buffer, length, SPI_TIMEOUT) != HAL_OK)
    mcp2515_spi_hal_errors++;
}

/* SPI Rx wrapper function (clocks out 0x00 instead of whatever is in the buffer) */
static uint8_t SPI_Rx(void)
{
  uint8_t dummy = 0x00;
  uint8_t retVal = 0xFF;
  if (HAL_SPI_TransmitReceive(SPI_CAN, &dummy, &retVal, 1, SPI_TIMEOUT) != HAL_OK)
    mcp2515_spi_hal_errors++;
  return retVal;
}

/* SPI Rx wrapper function */
static void SPI_RxBuffer(uint8_t *buffer, uint8_t length)
{
  for (uint8_t i = 0; i < length; i++)
    buffer[i] = 0x00;
  if (HAL_SPI_TransmitReceive(SPI_CAN, buffer, buffer, length, SPI_TIMEOUT) != HAL_OK)
    mcp2515_spi_hal_errors++;
}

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

#include "CANSPI.h"
#include "MCP2515.h"

extern SPI_HandleTypeDef hspi2;

/** Local Function Prototypes */
static uint32_t convertReg2ExtendedCANid(uint8_t tempRXBn_EIDH, uint8_t tempRXBn_EIDL, uint8_t tempRXBn_SIDH, uint8_t tempRXBn_SIDL);
static uint32_t convertReg2StandardCANid(uint8_t tempRXBn_SIDH, uint8_t tempRXBn_SIDL) ;
static void convertCANid2Reg(uint32_t tempPassedInID, uint8_t canIdType, id_reg_t *passedIdReg);

/** Local Variables */
ctrl_status_t ctrlStatus;
ctrl_error_status_t errorStatus;
id_reg_t idReg;

/* frames thrown away because the RX buffer contents read over SPI were impossible */
volatile uint32_t canspi_rx_corrupt_count = 0;

/* Acceptance filter list set by CANSPI_SetRxFilters(). Kept here so every
 * CANSPI_Initialize() (also the bus-off re-init) programs the same filters.
 * rx_filter_count == 0 -> masks 0 -> accept every frame. */
static uint16_t rx_filter_ids[CANSPI_MAX_RX_FILTERS];
static uint8_t  rx_filter_count = 0;

/* event queue, drained into TXB1 / TXB2 (see CANSPI_Transmit / CANSPI_TxService) */
#define TX_EVENT_QUEUE_LEN 4u
static uCAN_MSG txEventQueue[TX_EVENT_QUEUE_LEN];
static uint8_t  txEventHead = 0, txEventCount = 0;
static bool     txbBusy[3] = { false, false, false }; /* [1], [2]: an event frame was loaded there */
static uint32_t txbLoadTick[3] = { 0, 0, 0 };

static void encodeStdFilter(uint16_t id, uint8_t reg[4]);
static bool writeAndVerify(uint8_t startAddress, uint8_t reg[4]);

/* Bit timing for 500 kbit/s. Set MCP2515_OSC_HZ to the crystal printed on the module.
 * (The common blue MCP2515 + TJA1050 modules carry an 8 MHz crystal.) */
#ifndef MCP2515_OSC_HZ
#define MCP2515_OSC_HZ 8000000u
#endif

#if MCP2515_OSC_HZ == 8000000u
/* tq = 2 * (BRP 0 + 1) / 8 MHz = 250 ns
 * tbit = SYNC 1 + PROP 2 + PS1 3 + PS2 2 = 8 tq = 2 us -> 500 kbit/s, sample point 75 % */
#define CAN_CNF1 0x00   /* SJW 1 tq, BRP 0 */
#define CAN_CNF2 0x91   /* BTLMODE 1, SAM 0, PHSEG1 010 (3 tq), PRSEG 001 (2 tq) */
#define CAN_CNF3 0x81   /* SOF 1, WAKFIL 0, PHSEG2 001 (2 tq) */
#elif MCP2515_OSC_HZ == 16000000u
/* tq = 2 * (BRP 0 + 1) / 16 MHz = 125 ns
 * tbit = SYNC 1 + PROP 6 + PS1 5 + PS2 4 = 16 tq = 2 us -> 500 kbit/s, sample point 75 % */
#define CAN_CNF1 0x00   /* SJW 1 tq, BRP 0 */
#define CAN_CNF2 0xE5   /* BTLMODE 1, SAM 1, PHSEG1 100 (5 tq), PRSEG 101 (6 tq) */
#define CAN_CNF3 0x83   /* SOF 1, WAKFIL 0, PHSEG2 011 (4 tq) */
#else
#error "MCP2515_OSC_HZ must be 8000000 or 16000000"
#endif

/** CAN SPI APIs */

/* Entering Sleep Mode */
void CANSPI_Sleep(void)
{
  /* Clear CAN bus wakeup interrupt */
  MCP2515_BitModify(MCP2515_CANINTF, 0x40, 0x00);

  /* Enable CAN bus activity wakeup */
  MCP2515_BitModify(MCP2515_CANINTE, 0x40, 0x40);

  MCP2515_SetSleepMode();
}

/* Set the standard IDs this node accepts (call before CANSPI_Initialize()).
 * ids[0..1] go to RXB0 (RXF0/RXF1, checked first), ids[2..5] to RXB1 (RXF2..RXF5),
 * so put the most important IDs (motor commands) first. */
bool CANSPI_SetRxFilters(const uint16_t *ids, uint8_t count)
{
  if (count > CANSPI_MAX_RX_FILTERS || (count > 0 && ids == NULL))
    return false;

  for (uint8_t i = 0; i < count; i++)
  {
    if (ids[i] > 0x7FF)
      return false;
  }

  for (uint8_t i = 0; i < count; i++)
    rx_filter_ids[i] = ids[i];
  rx_filter_count = count;

  return true;
}

static bool canspi_init(bool full_selftest);
static uint8_t txb0StuckCount = 0;  /* consecutive SENSORS sends that found TXB0 still pending */

/* Initialize CAN (boot): full 64-pattern SPI self-test */
bool CANSPI_Initialize(void)
{
  return canspi_init(true);
}

/* ---- Health check and fast recovery -------------------------------------------
 * The MCP2515 has no reset or under-voltage flag: after a supply dip / RESET-pin glitch it just
 * comes back with every register at its default (configuration mode, CNF1-3 = 0, filters 0,
 * EFLG 0) and silently stops transmitting, receiving and ACKing. A garbled SPI write can also
 * put it in listen-only / loopback / sleep. Neither shows in EFLG, so bus-off alone can't see it.
 * CANSPI_HealthCheck() reads CNF3, CNF2, CNF1, CANINTE, CANINTF, EFLG, CANSTAT in ONE SPI
 * transaction (0x28..0x2E; CANSTAT is mirrored at every 0xXE address) and checks:
 *   CNF1-3 = configured bit timing (CNF2 0x91 is the sentinel: 0x00 after a reset or with MISO
 *   stuck low, 0xFF with MISO stuck high), OPMOD = normal, EFLG.TXBO = 0,
 *   and TXB0 not left un-ACKed for CANSPI_TX_STUCK_LIMIT sends in a row. */
#define HEALTH_READ_LEN 7u
volatile uint32_t canspi_health_fail[CANSPI_HEALTH_REASONS] = { 0 }; /* confirmed failures per reason */
volatile uint32_t canspi_health_glitches = 0;  /* a bad read that read back fine at once (SPI noise) */
volatile uint8_t  canspi_health_first[CANSPI_HEALTH_SNAP_LEN] = { 0 }; /* first confirmed failure */
volatile uint8_t  canspi_health_last[CANSPI_HEALTH_SNAP_LEN] = { 0 };  /* latest confirmed failure */
volatile uint8_t  canspi_health_last_reason = CANSPI_HEALTH_OK;
volatile uint32_t canspi_recover_count = 0;    /* successful runtime re-inits */
volatile uint32_t canspi_recover_fail = 0;     /* CANSPI_Recover() calls that gave up */
static bool healthFirstSaved = false;
static uint32_t spiErrorsAtLastRecover = 0;

static uint8_t healthClassify(const uint8_t r[HEALTH_READ_LEN])
{
  bool all00 = true, allFF = true;
  for (uint8_t i = 0; i < HEALTH_READ_LEN; i++)
  {
    if (r[i] != 0x00) all00 = false;
    if (r[i] != 0xFF) allFF = false;
  }
  if (all00 || allFF)                        /* after a real reset CANSTAT is 0x80, so this is no reset */
    return CANSPI_HEALTH_SPI_DEAD;
  if ((r[0] & 0xC7) != CAN_CNF3)             /* CNF3 bits 5:3 are unimplemented */
    return CANSPI_HEALTH_CONFIG_LOST;
  if (r[1] != CAN_CNF2 || r[2] != CAN_CNF1)
    return CANSPI_HEALTH_CONFIG_LOST;
  if ((r[6] & MCP2515_MODE_MASK) != MCP2515_MODE_NORMAL)
    return CANSPI_HEALTH_MODE;
  if (r[5] & 0x20)                           /* EFLG.TXBO */
    return CANSPI_HEALTH_BUSOFF;
  return CANSPI_HEALTH_OK;
}

static void healthRecord(uint8_t reason, const uint8_t r[HEALTH_READ_LEN])
{
  uint8_t snap[CANSPI_HEALTH_SNAP_LEN];
  for (uint8_t i = 0; i < HEALTH_READ_LEN; i++)
    snap[i] = r[i];
  snap[7] = MCP2515_ReadByte(MCP2515_TEC);
  snap[8] = MCP2515_ReadByte(MCP2515_REC);
  for (uint8_t i = 0; i < CANSPI_HEALTH_SNAP_LEN; i++)
  {
    canspi_health_last[i] = snap[i];
    if (!healthFirstSaved)
      canspi_health_first[i] = snap[i];
  }
  healthFirstSaved = true;
  canspi_health_last_reason = reason;
  if (reason < CANSPI_HEALTH_REASONS)
    canspi_health_fail[reason]++;
}

uint8_t CANSPI_HealthCheck(void)
{
  uint8_t r[HEALTH_READ_LEN];
  uint8_t reason;

  MCP2515_ReadSequence(MCP2515_CNF3, r, HEALTH_READ_LEN);
  reason = healthClassify(r);
  if (reason != CANSPI_HEALTH_OK)
  {
    /* one immediate re-read: a single noisy SPI read must not cost a re-init */
    MCP2515_ReadSequence(MCP2515_CNF3, r, HEALTH_READ_LEN);
    reason = healthClassify(r);
    if (reason == CANSPI_HEALTH_OK)
      canspi_health_glitches++;
  }

  /* registers fine but our periodic frame is never ACKed (oscillator / transceiver trouble) */
  if (reason == CANSPI_HEALTH_OK && txb0StuckCount >= CANSPI_TX_STUCK_LIMIT)
    reason = CANSPI_HEALTH_TX_STUCK;

  if (reason != CANSPI_HEALTH_OK)
    healthRecord(reason, r);
  return reason;
}

/* Fast runtime re-init (~1-2 ms when the chip answers): RESET, 2-pattern SPI check, masks,
 * filters, bit timing, normal mode. Up to CANSPI_RECOVER_TRIES attempts right away; the STM32
 * SPI peripheral is re-initialised first if HAL SPI errors were counted since the last recovery.
 * It does not touch the motors or the RX path: the RESET empties the RX buffers anyway. */
bool CANSPI_Recover(void)
{
  for (uint8_t attempt = 0; attempt < CANSPI_RECOVER_TRIES; attempt++)
  {
    if (mcp2515_spi_hal_errors != spiErrorsAtLastRecover || HAL_SPI_GetState(&hspi2) != HAL_SPI_STATE_READY)
    {
      MCP2515_SpiReinit();
      spiErrorsAtLastRecover = mcp2515_spi_hal_errors;
    }
    if (canspi_init(false))
    {
      canspi_recover_count++;
      return true;
    }
    if (mcp2515_init_stage == MCP2515_INIT_FAIL_NO_CONFIG_MODE)
      break; /* chip not answering at all: don't burn more 10 ms mode timeouts now, retry later */
  }
  canspi_recover_fail++;
  return false;
}

static bool canspi_init(bool full_selftest)
{
  /* filter register addresses in RXF0..RXF5 order (RXF0-1 -> RXB0, RXF2-5 -> RXB1) */
  static const uint8_t filterAddr[CANSPI_MAX_RX_FILTERS] = {
    MCP2515_RXF0SIDH, MCP2515_RXF1SIDH, MCP2515_RXF2SIDH,
    MCP2515_RXF3SIDH, MCP2515_RXF4SIDH, MCP2515_RXF5SIDH
  };
  uint8_t maskReg[4];
  uint8_t filterReg[4];

  /* the reset below empties the chip's TX buffers, so forget queued/pending event frames */
  txEventHead = 0;
  txEventCount = 0;
  txbBusy[1] = false;
  txbBusy[2] = false;
  txb0StuckCount = 0;

  /* Intialize MCP2515, check SPI */
  if(!MCP2515_Initialize(full_selftest))
  {
    return false;
  }

  /* Change mode as configuration mode */
  if(!MCP2515_SetConfigMode())
  {
    return false;
  }

  /* Configure masks & filters (only writable in configuration mode, which we are in).
   * Mask bit 1 = compare, 0 = don't care.
   *  - filters on: RXM0 = RXM1 = all 11 SID bits. The mask EID bytes stay 0: for
   *    standard frames the MCP2515 would otherwise also compare data bytes 0/1.
   *  - no filter list: masks 0 -> every frame accepted (sniffer / tester behaviour). */
  if (rx_filter_count > 0)
  {
    maskReg[0] = 0xFF;  /* SID10..SID3 */
    maskReg[1] = 0xE0;  /* SID2..SID0 */
  }
  else
  {
    maskReg[0] = 0x00;
    maskReg[1] = 0x00;
  }
  maskReg[2] = 0x00;
  maskReg[3] = 0x00;

  if (!writeAndVerify(MCP2515_RXM0SIDH, maskReg) ||
      !writeAndVerify(MCP2515_RXM1SIDH, maskReg))
  {
    mcp2515_init_stage = MCP2515_INIT_FAIL_FILTER_READBACK;
    return false;
  }

  /* Filters are standard-only (EXIDE = 0), so extended frames are always rejected.
   * Unused slots repeat the last ID in the list: a slot left at 0x000 under a full
   * mask would accept ID 0x000. */
  for (uint8_t i = 0; i < CANSPI_MAX_RX_FILTERS; i++)
  {
    uint16_t id = 0;
    if (rx_filter_count > 0)
      id = rx_filter_ids[(i < rx_filter_count) ? i : (rx_filter_count - 1)];

    encodeStdFilter(id, filterReg);
    if (!writeAndVerify(filterAddr[i], filterReg))
    {
      mcp2515_init_stage = MCP2515_INIT_FAIL_FILTER_READBACK;
      return false;
    }
  }

  /* RXM<6:5> = 00: receive only frames that pass the filters.
   * RXB0: BUKT = 1, a frame accepted by RXF0/1 rolls over into RXB1 if RXB0 is still full. */
  MCP2515_WriteByte(MCP2515_RXB0CTRL, 0x04);
  MCP2515_WriteByte(MCP2515_RXB1CTRL, 0x00);

  /* TX priority inside the chip (TXP<1:0>, 3 = highest): event frames (TXB1, TXB2) go before
   * the periodic frame (TXB0). Between nodes the CAN ID decides. */
  MCP2515_WriteByte(MCP2515_TXB1CTRL, 0x03);
  MCP2515_WriteByte(MCP2515_TXB2CTRL, 0x03);
  MCP2515_WriteByte(MCP2515_TXB0CTRL, 0x02);

  /* 500 kbit/s, values depend on the crystal (see CAN_CNFx above) */
  MCP2515_WriteByte(MCP2515_CNF1, CAN_CNF1);
  MCP2515_WriteByte(MCP2515_CNF2, CAN_CNF2);
  MCP2515_WriteByte(MCP2515_CNF3, CAN_CNF3);

  /* the bit timing must read back exactly, otherwise the chip would sit on the bus at a wrong bit rate */
  if (MCP2515_ReadByte(MCP2515_CNF1) != CAN_CNF1 ||
      MCP2515_ReadByte(MCP2515_CNF2) != CAN_CNF2 ||
      (MCP2515_ReadByte(MCP2515_CNF3) & 0xC7) != CAN_CNF3)
  {
    mcp2515_init_stage = MCP2515_INIT_FAIL_CNF_READBACK;
    return false;
  }

  /* Normal 모드로 설정 */
  if(!MCP2515_SetNormalMode())
  {
    mcp2515_init_stage = MCP2515_INIT_FAIL_NORMAL_MODE;
    return false;
  }

  mcp2515_init_stage = MCP2515_INIT_OK;
  return true;
}

/* ---- Transmit ----------------------------------------------------------------
 *   TXB0       : reserved mailbox for the periodic frame (CANSPI_TransmitMailbox). A frame still
 *                pending (e.g. nobody ACKs) is aborted and replaced by the newer one.
 *   TXB1, TXB2 : event frames (heartbeat replies, sensor checks, limit switches) from a small
 *                queue (CANSPI_Transmit + CANSPI_TxService), loaded into whichever is free.
 *                With both in flight two events may leave out of queue order (they're independent).
 * TX priority inside the MCP2515 (TXP, set in CANSPI_Initialize): TXB1 = TXB2 > TXB0. */

#define TXBCTRL_TXREQ           0x08
#define TX_ABORT_WAIT_MS        2u    /* a frame already on the wire finishes in < 0.3 ms at 500 kbit/s */
#define TX_EVENT_TIMEOUT_MS     100u  /* an event frame pending this long (no ACK) is dropped */

volatile uint32_t canspi_tx_replaced = 0;     /* stale periodic frames replaced in TXB0 */
volatile uint32_t canspi_tx_event_drops = 0;  /* event frames lost: queue full or never ACKed */

static const uint8_t txbCtrlAddr[3] = { MCP2515_TXB0CTRL, MCP2515_TXB1CTRL, MCP2515_TXB2CTRL };
static const uint8_t txbLoadCmd[3]  = { MCP2515_LOAD_TXB0SIDH, MCP2515_LOAD_TXB1SIDH, MCP2515_LOAD_TXB2SIDH };
static const uint8_t txbRtsCmd[3]   = { MCP2515_RTS_TX0, MCP2515_RTS_TX1, MCP2515_RTS_TX2 };

static bool txbPending(uint8_t txb)
{
  return (MCP2515_ReadByte(txbCtrlAddr[txb]) & TXBCTRL_TXREQ) != 0;
}

/* clear TXREQ and wait until the chip has let go of the buffer */
static bool txbAbort(uint8_t txb)
{
  uint32_t start = HAL_GetTick();

  MCP2515_BitModify(txbCtrlAddr[txb], TXBCTRL_TXREQ, 0x00);
  while (txbPending(txb))
  {
    if (HAL_GetTick() - start > TX_ABORT_WAIT_MS)
      return false;
  }
  return true;
}

/* load a frame into a free buffer and request transmission */
static void txbLoad(uint8_t txb, uCAN_MSG *msg)
{
  uint8_t dlc = (msg->frame.dlc > 8) ? 8 : msg->frame.dlc;  /* never clock out more than data0..7 */

  idReg.tempSIDH = 0;
  idReg.tempSIDL = 0;
  idReg.tempEID8 = 0;
  idReg.tempEID0 = 0;
  convertCANid2Reg(msg->frame.id, msg->frame.idType, &idReg);

  MCP2515_LoadTxSequence(txbLoadCmd[txb], &(idReg.tempSIDH), dlc, &(msg->frame.data0));
  MCP2515_RequestToSend(txbRtsCmd[txb]);
}

/* Periodic frame through the reserved mailbox (CANSPI_TXB0 only). Returns 1 if loaded. */
uint8_t CANSPI_TransmitMailbox(uint8_t txb, uCAN_MSG *tempCanMsg)
{
  if (txb != CANSPI_TXB0)
    return 0;

  if (txbPending(txb))
  {
    canspi_tx_replaced++;
    if (txb0StuckCount < 0xFF)
      txb0StuckCount++;  /* previous frame never ACKed: counted for CANSPI_HealthCheck() */
    if (!txbAbort(txb))
      return 0;
  }
  else
  {
    txb0StuckCount = 0;
  }

  txbLoad(txb, tempCanMsg);
  return 1;
}

/* Event frame: queued and sent through TXB1 / TXB2. Returns 0 if the queue is full. */
uint8_t CANSPI_Transmit(uCAN_MSG *tempCanMsg)
{
  if (txEventCount >= TX_EVENT_QUEUE_LEN)
  {
    canspi_tx_event_drops++;
    return 0;
  }

  txEventQueue[(txEventHead + txEventCount) % TX_EVENT_QUEUE_LEN] = *tempCanMsg;
  txEventCount++;

  CANSPI_TxService();  /* send right away if TXB1 or TXB2 is free */
  return 1;
}

/* Call every main-loop pass: frees TXB1 / TXB2 once their frame is sent (or dropped after
 * TX_EVENT_TIMEOUT_MS without an ACK) and loads queued event frames into the free ones. */
void CANSPI_TxService(void)
{
  for (uint8_t txb = 1; txb <= 2; txb++)
  {
    if (txbBusy[txb])
    {
      if (txbPending(txb))
      {
        if (HAL_GetTick() - txbLoadTick[txb] < TX_EVENT_TIMEOUT_MS)
          continue;
        /* never ACKed: drop it so the queue keeps moving */
        if (!txbAbort(txb))
          continue;
        canspi_tx_event_drops++;
      }
      txbBusy[txb] = false;
    }

    if (txEventCount == 0)
      continue;

    txbLoad(txb, &txEventQueue[txEventHead]);
    txbBusy[txb] = true;
    txbLoadTick[txb] = HAL_GetTick();
    txEventHead = (txEventHead + 1) % TX_EVENT_QUEUE_LEN;
    txEventCount--;
  }
}

/* Receive CAN message */
uint8_t CANSPI_Receive(uCAN_MSG *tempCanMsg)
{
  uint8_t returnValue = 0;
  rx_reg_t rxReg;
  ctrl_rx_status_t rxStatus;

  rxStatus.ctrl_rx_status = MCP2515_GetRxStatus();

  /* Check receive buffer */
  if (rxStatus.rxBuffer != 0)
  {
    /* finding buffer which has a message */
    if ((rxStatus.rxBuffer == MSG_IN_RXB0)|(rxStatus.rxBuffer == MSG_IN_BOTH_BUFFERS))
    {
      MCP2515_ReadRxSequence(MCP2515_READ_RXB0SIDH, rxReg.rx_reg_array, sizeof(rxReg.rx_reg_array));
    }
    else if (rxStatus.rxBuffer == MSG_IN_RXB1)
    {
      MCP2515_ReadRxSequence(MCP2515_READ_RXB1SIDH, rxReg.rx_reg_array, sizeof(rxReg.rx_reg_array));
    }

    /* Sanity check what came over SPI. A real frame can never have:
     *  - RXBnSIDL bit 2 set (unimplemented, reads 0)
     *  - RXBnDLC bit 7 set (unimplemented, reads 0)
     *  - RXBnSIDL.IDE disagreeing with the RX STATUS message type
     *  - DLC > 8 (legal on the wire but never sent by our nodes)
     * Reads like all-0xFF (MISO stuck high) fail these checks. */
    {
      uint8_t ide_reg    = (rxReg.RXBnSIDL >> 3) & 0x01;
      uint8_t ide_status = (rxStatus.msgType >> 1) & 0x01;
      if ((rxReg.RXBnSIDL & 0x04) || (rxReg.RXBnDLC & 0x80) ||
          (ide_reg != ide_status) || ((rxReg.RXBnDLC & 0x0F) > 8))
      {
        canspi_rx_corrupt_count++;
        return 0;
      }
    }

    /* if the message is extended CAN type */
    if (rxStatus.msgType == dEXTENDED_CAN_MSG_ID_2_0B)
    {
      tempCanMsg->frame.idType = (uint8_t) dEXTENDED_CAN_MSG_ID_2_0B;
      tempCanMsg->frame.id = convertReg2ExtendedCANid(rxReg.RXBnEID8, rxReg.RXBnEID0, rxReg.RXBnSIDH, rxReg.RXBnSIDL);
    }
    else
    {
      /* Standard type */
      tempCanMsg->frame.idType = (uint8_t) dSTANDARD_CAN_MSG_ID_2_0B;
      tempCanMsg->frame.id = convertReg2StandardCANid(rxReg.RXBnSIDH, rxReg.RXBnSIDL);
    }

    tempCanMsg->frame.dlc   = rxReg.RXBnDLC & 0x0F;
    tempCanMsg->frame.data0 = rxReg.RXBnD0;
    tempCanMsg->frame.data1 = rxReg.RXBnD1;
    tempCanMsg->frame.data2 = rxReg.RXBnD2;
    tempCanMsg->frame.data3 = rxReg.RXBnD3;
    tempCanMsg->frame.data4 = rxReg.RXBnD4;
    tempCanMsg->frame.data5 = rxReg.RXBnD5;
    tempCanMsg->frame.data6 = rxReg.RXBnD6;
    tempCanMsg->frame.data7 = rxReg.RXBnD7;

    returnValue = 1;
  }

  return (returnValue);
}

/* check message buffer and return count */
uint8_t CANSPI_messagesInBuffer(void)
{
  uint8_t messageCount = 0;

  ctrlStatus.ctrl_status = MCP2515_ReadStatus();

  if(ctrlStatus.RX0IF != 0)
  {
    messageCount++;
  }

  if(ctrlStatus.RX1IF != 0)
  {
    messageCount++;
  }

  return (messageCount);
}

/* check BUS off. EFLG is read twice and must agree; 0xFF (MISO stuck high) is not trusted. */
uint8_t CANSPI_isBussOff(void)
{
  uint8_t returnValue = 0;
  uint8_t first = MCP2515_ReadByte(MCP2515_EFLG);

  errorStatus.error_flag_reg = MCP2515_ReadByte(MCP2515_EFLG);

  if(first == errorStatus.error_flag_reg && first != 0xFF && errorStatus.TXBO == 1)
  {
    returnValue = 1;
  }

  return (returnValue);
}

/* transmit / receive error counters and error flags, for diagnostics */
void CANSPI_getErrorCounters(uint8_t *tec, uint8_t *rec, uint8_t *eflg)
{
  *tec  = MCP2515_ReadByte(MCP2515_TEC);
  *rec  = MCP2515_ReadByte(MCP2515_REC);
  *eflg = MCP2515_ReadByte(MCP2515_EFLG);
}

/* check Rx Passive Error */
uint8_t CANSPI_isRxErrorPassive(void)
{
  uint8_t returnValue = 0;

  errorStatus.error_flag_reg = MCP2515_ReadByte(MCP2515_EFLG);

  if(errorStatus.RXEP == 1)
  {
    returnValue = 1;
  }

  return (returnValue);
}

/* check Tx Passive Error */
uint8_t CANSPI_isTxErrorPassive(void)
{
  uint8_t returnValue = 0;

  errorStatus.error_flag_reg = MCP2515_ReadByte(MCP2515_EFLG);

  if(errorStatus.TXEP == 1)
  {
    returnValue = 1;
  }

  return (returnValue);
}

/* standard 11-bit ID -> RXFnSIDH/SIDL/EID8/EID0, EXIDE = 0 (match standard frames only) */
static void encodeStdFilter(uint16_t id, uint8_t reg[4])
{
  reg[0] = (uint8_t)(id >> 3);            /* SID10..SID3 */
  reg[1] = (uint8_t)((id & 0x07) << 5);   /* SID2..SID0, EXIDE = 0 */
  reg[2] = 0x00;
  reg[3] = 0x00;
}

/* write 4 mask/filter registers and read them back */
static bool writeAndVerify(uint8_t startAddress, uint8_t reg[4])
{
  MCP2515_WriteByteSequence(startAddress, startAddress + 3, reg);

  for (uint8_t i = 0; i < 4; i++)
  {
    if (MCP2515_ReadByte(startAddress + i) != reg[i])
      return false;
  }

  return true;
}

/* convert register value to extended CAN ID */
static uint32_t convertReg2ExtendedCANid(uint8_t tempRXBn_EIDH, uint8_t tempRXBn_EIDL, uint8_t tempRXBn_SIDH, uint8_t tempRXBn_SIDL)
{
  uint32_t returnValue = 0;
  uint32_t ConvertedID = 0;
  uint8_t CAN_standardLo_ID_lo2bits;
  uint8_t CAN_standardLo_ID_hi3bits;

  CAN_standardLo_ID_lo2bits = (tempRXBn_SIDL & 0x03);
  CAN_standardLo_ID_hi3bits = (tempRXBn_SIDL >> 5);
  ConvertedID = (tempRXBn_SIDH << 3);
  ConvertedID = ConvertedID + CAN_standardLo_ID_hi3bits;
  ConvertedID = (ConvertedID << 2);
  ConvertedID = ConvertedID + CAN_standardLo_ID_lo2bits;
  ConvertedID = (ConvertedID << 8);
  ConvertedID = ConvertedID + tempRXBn_EIDH;
  ConvertedID = (ConvertedID << 8);
  ConvertedID = ConvertedID + tempRXBn_EIDL;
  returnValue = ConvertedID;
  return (returnValue);
}

/* convert register value to standard CAN ID */
static uint32_t convertReg2StandardCANid(uint8_t tempRXBn_SIDH, uint8_t tempRXBn_SIDL)
{
  uint32_t returnValue = 0;
  uint32_t ConvertedID;

  ConvertedID = (tempRXBn_SIDH << 3);
  ConvertedID = ConvertedID + (tempRXBn_SIDL >> 5);
  returnValue = ConvertedID;

  return (returnValue);
}

/* convert CAN ID to register value */
static void convertCANid2Reg(uint32_t tempPassedInID, uint8_t canIdType, id_reg_t *passedIdReg)
{
  uint8_t wipSIDL = 0;

  if (canIdType == dEXTENDED_CAN_MSG_ID_2_0B)
  {
    //EID0
    passedIdReg->tempEID0 = 0xFF & tempPassedInID;
    tempPassedInID = tempPassedInID >> 8;

    //EID8
    passedIdReg->tempEID8 = 0xFF & tempPassedInID;
    tempPassedInID = tempPassedInID >> 8;

    //SIDL
    wipSIDL = 0x03 & tempPassedInID;
    tempPassedInID = tempPassedInID << 3;
    wipSIDL = (0xE0 & tempPassedInID) + wipSIDL;
    wipSIDL = wipSIDL + 0x08;
    passedIdReg->tempSIDL = 0xEB & wipSIDL;

    //SIDH
    tempPassedInID = tempPassedInID >> 8;
    passedIdReg->tempSIDH = 0xFF & tempPassedInID;
  }
  else
  {
    passedIdReg->tempEID8 = 0;
    passedIdReg->tempEID0 = 0;
    tempPassedInID = tempPassedInID << 5;
    passedIdReg->tempSIDL = 0xFF & tempPassedInID;
    tempPassedInID = tempPassedInID >> 8;
    passedIdReg->tempSIDH = 0xFF & tempPassedInID;
  }
}

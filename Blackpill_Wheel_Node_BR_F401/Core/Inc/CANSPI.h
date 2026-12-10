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

#ifndef __CAN_SPI_H
#define	__CAN_SPI_H

#include <stdbool.h>
#include "main.h"

typedef union {
  struct {
    uint8_t idType;
    uint32_t id;
    uint8_t dlc;
    uint8_t data0;
    uint8_t data1;
    uint8_t data2;
    uint8_t data3;
    uint8_t data4;
    uint8_t data5;
    uint8_t data6;
    uint8_t data7;
  } frame;
  uint8_t array[14];
} uCAN_MSG;

#define dSTANDARD_CAN_MSG_ID_2_0B 1
#define dEXTENDED_CAN_MSG_ID_2_0B 2

/* Hardware acceptance filtering (MCP2515 has 6 exact filters).
 * Call CANSPI_SetRxFilters() before CANSPI_Initialize(). ids are 11-bit standard
 * IDs, most important first: ids[0..1] -> RXB0 (RXF0/1), ids[2..5] -> RXB1 (RXF2..5).
 * Only these IDs are received; extended frames are always rejected.
 * count == 0 (or never called) -> accept every frame.
 * Returns false and changes nothing if count > 6 or an id > 0x7FF.
 * The list is remembered, so a later CANSPI_Initialize() (bus-off recovery)
 * programs the same filters again. */
#define CANSPI_MAX_RX_FILTERS 6
bool CANSPI_SetRxFilters(const uint16_t *ids, uint8_t count);

bool CANSPI_Initialize(void);
void CANSPI_Sleep(void);
/* Transmit, with a fixed use of the 3 MCP2515 TX buffers:
 * CANSPI_TransmitMailbox(CANSPI_TXB0, msg): the periodic "latest value" frame (wheel nodes:
 *   SENSORS). TXB0 is reserved for it. A frame still pending there is aborted and replaced,
 *   so the newest data goes out and a missing ACK can't block it. Returns 1 if loaded.
 * CANSPI_Transmit(msg): event frames (heartbeat reply, sensor check, limit switch). Queued
 *   (4 deep) and sent through whichever of TXB1 / TXB2 is free. Returns 0 if the queue is full.
 * CANSPI_TxService(): call once per main-loop pass, moves queued event frames into TXB1 / TXB2.
 * In-chip priority: TXB1 = TXB2 > TXB0. */
#define CANSPI_TXB0 0
uint8_t CANSPI_TransmitMailbox(uint8_t txb, uCAN_MSG *tempCanMsg);
uint8_t CANSPI_Transmit(uCAN_MSG *tempCanMsg);
void CANSPI_TxService(void);
uint8_t CANSPI_Receive(uCAN_MSG *tempCanMsg);
uint8_t CANSPI_messagesInBuffer(void);
uint8_t CANSPI_isBussOff(void);
uint8_t CANSPI_isRxErrorPassive(void);
uint8_t CANSPI_isTxErrorPassive(void);
void CANSPI_getErrorCounters(uint8_t *tec, uint8_t *rec, uint8_t *eflg);

/* frames discarded by CANSPI_Receive() because the SPI read-out was impossible */
extern volatile uint32_t canspi_rx_corrupt_count;
/* stale periodic frames replaced in TXB0/TXB1; event frames lost (queue full / never ACKed) */
extern volatile uint32_t canspi_tx_replaced;
extern volatile uint32_t canspi_tx_event_drops;

#endif	/* __CAN_SPI_H */

#include "ecu_ref.h"
#include "ecu_ref_ctrl.h"
#include "fdcan.h"            /* hfdcan1, HAL FDCAN */

/* Defined by the P1.7 CAN probe in main.c. The bridge uses it as the frame counter, so it counts every
 * frame the TX FIFO accepted. */
extern volatile uint32_t g_can_tx_count;

volatile uint32_t g_ref_rx_frames  = 0;
volatile uint32_t g_ref_rx_ignored = 0;
volatile uint32_t g_ref_tx_errors  = 0;

static FDCAN_TxHeaderTypeDef s_tx;
static uint8_t s_alive;

void ecu_ref_init(void)
{
  s_tx.Identifier          = ECU_ID_ACTUATOR;
  s_tx.IdType              = FDCAN_STANDARD_ID;
  s_tx.TxFrameType         = FDCAN_DATA_FRAME;
  s_tx.DataLength          = FDCAN_DLC_BYTES_4;
  s_tx.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
  s_tx.BitRateSwitch       = FDCAN_BRS_OFF;
  s_tx.FDFormat            = FDCAN_CLASSIC_CAN;
  s_tx.TxEventFifoControl  = FDCAN_NO_TX_EVENTS;
  s_tx.MessageMarker       = 0;
  s_alive = 0;
}

void ecu_ref_poll(void)
{
  FDCAN_RxHeaderTypeDef rh;
  uint8_t rx[8];
  uint8_t tx[4];

  while (HAL_FDCAN_GetRxFifoFillLevel(&hfdcan1, FDCAN_RX_FIFO0) > 0U)
  {
    if (HAL_FDCAN_GetRxMessage(&hfdcan1, FDCAN_RX_FIFO0, &rh, rx) != HAL_OK)
    {
      g_ref_rx_ignored++;
      break;                                   /* do not spin on a FIFO we cannot read */
    }
    if ((rh.Identifier != ECU_ID_PLANT_STATE) || (rh.IdType != FDCAN_STANDARD_ID) ||
        (rh.DataLength != FDCAN_DLC_BYTES_8))
    {
      g_ref_rx_ignored++;
      continue;
    }
    g_ref_rx_frames++;

    ecu_ref_compute(rx, s_alive, tx);
    if (HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan1, &s_tx, tx) == HAL_OK)
    {
      s_alive++;                               /* +1 per frame actually queued */
      g_can_tx_count++;
    }
    else
    {
      g_ref_tx_errors++;
    }
  }
}

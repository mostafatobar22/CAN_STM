

 /*Heeader file guard*/
#ifndef __CANTP_CFG_H__
#define __CANTP_CFG_H__

/*********************************************************************************/
/**                               Configuration macros                          **/
/*********************************************************************************/

/* Buffer sizes */
#define CANTP_RXDATA_SIZE            (8U)                /* Number of bytes in CAN receive buffer */
#define DIAG_RXDATA_SIZE             (1024)              /* Number of bytes in Diag receive buffer */    
#define CANTP_TXDATA_SIZE            (8U)                /* Maximum number of bytes in a CAN frame */

/* CAN header and ID */
#define CANTP_HEADER_MARKER          (0U)                /* Default CAN header marker */
#define CANTP_MAX_STD_ID             (0x7FFU)            /* Maximum standard 11-bit CAN identifier */

/* Data length constraints */
#define CANTP_MAX_DATA_LENGTH        (7U)                /* Maximum data length in a CAN frame (7 bytes) */
#define CANTP_MIN_DATA_LENGTH        (2U)                /* Minimum data length in a CAN frame (2 bytes) */
#define CANTP_DATA_LENGTH_INDEX      (0U)                /* Index for data length in the receive buffer */
#define CANTP_DATA_START_INDEX       (1U)                /* Start index for data in the receive buffer */

/* CAN FD filter values */
#define CANFD_FILTER_HIGH            (0x0000U)
#define CANFD_FILTER_LOW             (0x0000U)
#define CANTP_FDCAN_FILTER_INDEX     (0U)
#define CANTP_FDCAN_RX_BUFFER_INDEX  (0U)

/* Protocol Control Information (PCI) types */
#define CANTP_PCI_TYPE_SF            (0x00U)
#define CANTP_PCI_TYPE_FF            (0x10U)
#define CANTP_PCI_TYPE_CF            (0x20U)
#define CANTP_PCI_TYPE_MASK          (0xF0U)
#define CANTP_PCI_LENGTH_MASK        (0x0FU)

/* Frame/segment sizes */
#define CANTP_FF_EXTRA_BYTES         (3U)
#define CANTP_CF_DATA_BYTES          (7U)
#define CANTP_FC_FRAME_SIZE          (8U)

/* Flow Control (FC) frame constants */
#define CANTP_FC_PCI                 (0x30U)
#define CANTP_FC_BS_INDEX            (1U)
#define CANTP_FC_STMIN_INDEX         (2U)


#endif /*__CANTP_CFG_H__*/
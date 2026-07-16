

 /*Heeader file guard*/
#ifndef __CANTP_INTERFACE_H__
#define __CANTP_INTERFACE_H__



//#define FDCAN_RX_FIFO0    ((uint32_t)0x00000040U) /*!< Get received message from Rx FIFO 0    */
/*********************************************************************************/
/**                         Interfacing functions' prototypes                   **/
/*********************************************************************************/

/**
 * @brief Initialize filters for receiving data on CAN Bus
 *
 */
void CanTp_Init(void);
void canTP_2_Init(void);
/**
 * @brief Transmit handler for single CAN frames
 * 
 * @param au16_CanID_Req 
 * @param pu8_DiagData 
 * @param au8_DiagLength 
 * @return Std_ErrorStatus_t 
 */
Std_ErrorStatus_t CanTp_TransmitFrame(uint32_t au32_CanID_Req, uint8_t* pu8_DiagData, uint8_t au8_DiagLength);

/**
 * @brief Receive handler for single CAN frames
 * 
 * @param pu8_DiagData 
 * @param au16_DiagLength 
 * @return Std_ErrorStatus_t 
 */
Std_ErrorStatus_t CanTp_ReceiveFrame(uint8_t** pu8_DiagData, uint16_t* au16_DiagLength);

/**
 * @brief Transmit a Flow Control (FC) frame.
 * 
 * @param au16_CanID_Res The CAN ID for the response (ECU expects FC on this ID).
 * @param blockSize The block size for the flow control frame.
 * @param stMin The minimum separation time between frames.
 * @return Std_ErrorStatus_t Returns STD_ERROR_OK on success, otherwise returns an error status.
 */
Std_ErrorStatus_t CanTp_TransmitFrame_FC(uint32_t au32_CanID_Req, uint8_t blockSize, uint8_t stMin);

/**
 * @brief Transmit a Flow Control (FC) frame(same but for CAN 2 ).
 * 
 * @param au16_CanID_Res The CAN ID for the response (ECU expects FC on this ID).
 * @param blockSize The block size for the flow control frame.
 * @param stMin The minimum separation time between frames.
 * @return Std_ErrorStatus_t Returns STD_ERROR_OK on success, otherwise returns an error status.
 */
Std_ErrorStatus_t CanTp_TransmitFrame_FC_2(uint32_t au32_CanID_Req, uint8_t blockSize, uint8_t stMin);

#endif /*__CANTP_INTERFACE_H__*/

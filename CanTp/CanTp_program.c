

/*********************************************************************************/
/**                                     Includes                                **/
/*********************************************************************************/
#include "StdLib_interface.h"
#include "fdcan.h"
#include "StdRingBuffer_interface.h"
#include "CanTp_Cfg.h"
#include "CanTp_interface.h"
#include "OBDHandler_interface.h"

#define CANTP_PCL_TYPE_MASK 0xF0
#define CANTP_PCL_TYPE_SF 0x00
#define CANTP_PCL_TYPE_FF 0x10
#define CANTP_PCL_TYPE_CF 0x20
#define CANTP_PCL_TYPE_FC 0x30
#define CANTP_PCL_LENGTH_MASK 0x0F

/*********************************************************************************/
/**                              Global variables                               **/
/*********************************************************************************/
extern OBD_Request_Type_t default_request_type;
uint8_t gArr_diag_rxData[DIAG_RXDATA_SIZE];
/**
 * @brief Used for Can Channel 2
 *
 */
uint8_t gArr_diag_rxData_2[DIAG_RXDATA_SIZE];
uint8_t gArr_FF_rxData[6];
/**
 * @brief Used for Can Channel 2
 *
 */
uint8_t gArr_FF_rxData_2[6];
uint32_t gu32_CanTp_Res_ID = 0;

uint16_t gu16_mulPids_len = 0;
uint16_t gu16_obd_CF_length = 0;
uint16_t gu16_diagDate_len = 0;
/**
 * @brief Used for Can Channel 2
 * 
 */
uint16_t gu16_diagDate_len_2 = 0;
uint16_t gu16_diagDate_CF_index = 0;
boolean gb_isupdate_diag_rxData = BOOLEAN_FALSE;
boolean gb_mul_rxData_flag = BOOLEAN_FALSE;

FDCAN_RxHeaderTypeDef gstr_rxHeader;
/**
 * @brief This instance is used to receive data from CAN 2
 *
 */
FDCAN_RxHeaderTypeDef gstr_rxHeader_2;
/**
 * @brief This flag just to indicate if the vehicle is support can 2
 *
 */
boolean gb_CAN2_IsSupported = BOOLEAN_FALSE;
uint8_t arr_fcFrame[8] = {0x30, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00}; // request frame for VIN
/**
 * @brief Used for Can Channel 2
 *
 */
uint8_t OBD_Buffer_2[8] = {0};
uint8_t OBD_Buffer[8] = {0};
uint8_t Chery_DoorStatus_Buffer[8] = {0};
uint8_t Chery_HandbrakeStatus_Buffer[8] = {0};
uint8_t Chery_GearStatus_Buffer[8] = {0};

uint8_t OBD_standard_request_flag = 0;
uint8_t OBD_extended_request_flag = 0;

/**
 * @brief Used for Can Channel 2
 *
 */
uint8_t OBD_standard_request_flag_2 = 0;
/**
 * @brief Used for Can Channel 2
 *
 */
uint8_t OBD_extended_request_flag_2 = 0;

uint8_t OBD_multi_frame_request_flag = 0;
uint8_t FF_flag = 0;
uint8_t FC_flag = 0;

uint8_t arr_rxData[CANTP_RXDATA_SIZE] = {0};
/**
 * @brief This buffer is used to save data from CAN channel 2
 *
 */
uint8_t arr_rxData_2[CANTP_RXDATA_SIZE] = {0};

/* ===== CAN Channel 2 Separate State Variables ===== */
uint16_t gu16_diagDate_CF_index_2 = 0;
uint16_t gu16_mulPids_len_2 = 0;
uint16_t gu16_obd_CF_length_2 = 0;
boolean gb_isupdate_diag_rxData_2 = BOOLEAN_FALSE;
boolean gb_mul_rxData_flag_2 = BOOLEAN_FALSE;
uint8_t OBD_multi_frame_request_flag_2 = 0;
uint8_t FF_flag_2 = 0;
uint8_t FC_flag_2 = 0;
/* CAN transmit header configuration */
FDCAN_TxHeaderTypeDef CanTp_Header = {
    0 /* Set the message identifier */
    ,
    FDCAN_STANDARD_ID /* Use a standard 11-bit identifier */
    ,
    FDCAN_DATA_FRAME /* Specify this is a data frame */
    ,
    FDCAN_DLC_BYTES_8 /* Data length code: 8 bytes */
    ,
    FDCAN_ESI_ACTIVE /* Error state indicator: active */
    ,
    FDCAN_BRS_ON /* Enable bit rate switching */
    ,
    FDCAN_FD_CAN /* Use CAN FD format */
    ,
    FDCAN_NO_TX_EVENTS /* No transmission events */
    ,
    CANTP_HEADER_MARKER /* Message marker */
};

/* CAN transmit header configuration 2*/
FDCAN_TxHeaderTypeDef CanTp_Header_2 = {
    0 /* Set the message identifier */
    ,
    FDCAN_STANDARD_ID /* Use a standard 11-bit identifier */
    ,
    FDCAN_DATA_FRAME /* Specify this is a data frame */
    ,
    FDCAN_DLC_BYTES_8 /* Data length code: 8 bytes */
    ,
    FDCAN_ESI_ACTIVE /* Error state indicator: active */
    ,
    FDCAN_BRS_ON /* Enable bit rate switching */
    ,
    FDCAN_FD_CAN /* Use CAN FD format */
    ,
    FDCAN_NO_TX_EVENTS /* No transmission events */
    ,
    CANTP_HEADER_MARKER /* Message marker */
};

/*********************************************************************************/
/**                              Functions' definitions                         **/
/*********************************************************************************/
void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo0ITs)
{
    if (((RxFifo0ITs & FDCAN_IT_RX_FIFO0_NEW_MESSAGE) != 0) && (gb_isupdate_diag_rxData == BOOLEAN_FALSE))
    {
        // Retrieve the message from FIFO0 - handle both CAN1 and CAN2
        if (hfdcan == &hfdcan1 && HAL_FDCAN_GetRxMessage(&hfdcan1, FDCAN_RX_FIFO0, &gstr_rxHeader, arr_rxData) == HAL_OK)
        {
            if ((OBD_standard_request_flag == 0) && (OBD_extended_request_flag == 0))
            {
                switch (gstr_rxHeader.Identifier)
                {

                case OBD_Response_Standard_ECU_1: // OBD response ECU #1
                    OBD_standard_request_flag = 1;
                    CanTp_Header.Identifier = OBD_Request_Standard_ECU_1;
                    break;
                case OBD_Response_Standard_ECU_2: // OBD response ECU #2
                    OBD_standard_request_flag = 1;
                    CanTp_Header.Identifier = OBD_Request_Standard_ECU_2;
                    break;
                case OBD_Response_Extended_ECU_1: // OBD response ECU #1
                    OBD_extended_request_flag = 1;
                    // CanTp_Header.Identifier =
                    break;
                case OBD_Response_Extended_ECU_2: // OBD response ECU #2
                    OBD_extended_request_flag = 1;
                    // CanTp_Header.Identifier = s
                    break;
                default:
                    break;
                }
            }  
            if (gstr_rxHeader.Identifier == OBD_Response_Standard_ECU_1 || gstr_rxHeader.Identifier == OBD_Response_Standard_ECU_2 ||
                gstr_rxHeader.Identifier == OBD_Response_Extended_ECU_1 || gstr_rxHeader.Identifier == OBD_Response_Extended_ECU_2)
            {
                uint8_t pci_type = arr_rxData[0] & CANTP_PCL_TYPE_MASK;

                switch (pci_type)
                {
                case CANTP_PCL_TYPE_SF: // Single Frame
                    Std_MemCopy(arr_rxData, OBD_Buffer, 8);
                    if (gb_mul_rxData_flag == BOOLEAN_TRUE)
                    {
                        gb_isupdate_diag_rxData = 1;
                        gu16_mulPids_len = ((arr_rxData[0]) - 1);
                        Std_MemCopy(&arr_rxData[2], &gArr_diag_rxData[0], gu16_mulPids_len);
                        gb_mul_rxData_flag = BOOLEAN_FALSE;
                    }
                    else
                    {
                        OBD_Recieve_Response();
                    }
                    break;

                case CANTP_PCI_TYPE_FF: // First Frame
                    FF_flag = 0;
                    FC_flag = 0;
                    gu16_diagDate_len = ((uint16_t)((arr_rxData[0] & 0x0F) << 8) | arr_rxData[1]) - 1;
                    gu16_obd_CF_length = gu16_diagDate_len;
                    gu16_mulPids_len = gu16_diagDate_len;
                    switch (arr_rxData[2])
                    {
                    case 0x41:
                        Std_MemCopy(arr_rxData, gArr_diag_rxData, CANTP_RXDATA_SIZE);
                        Std_MemCopy(&arr_rxData[3], gArr_FF_rxData, 5);
                        gu16_diagDate_len -= 5;     /* Subtract mode, PID, and PCI bytes */
                        gu16_diagDate_CF_index = 0; /* Reset CF index */
                        gb_mul_rxData_flag = BOOLEAN_TRUE;
                        FF_flag = 1;
                        break;
                    case 0x43:
                        Std_MemCopy(arr_rxData, gArr_diag_rxData, CANTP_RXDATA_SIZE);
                        Std_MemCopy(&arr_rxData[3], gArr_FF_rxData, 5);
                        gu16_diagDate_len -= 5;     /* Subtract mode, PID, and PCI bytes */
                        gu16_diagDate_CF_index = 0; /* Reset CF index */
                        FF_flag = 1;
                        break;
                    case 0x49:
                        Std_MemCopy(arr_rxData, gArr_diag_rxData, CANTP_RXDATA_SIZE);
                        Std_MemCopy(&arr_rxData[5], gArr_FF_rxData, 3);
                        gu16_diagDate_len -= 5; /* Subtract mode, PID, and PCI bytes */
                        gu16_obd_CF_length -= 2;
                        gu16_diagDate_CF_index = 0; /* Reset CF index */
                        FF_flag = 1;
                        break;
                    case 0x62:
                        Std_MemCopy(arr_rxData, gArr_diag_rxData, CANTP_RXDATA_SIZE);
                        Std_MemCopy(&arr_rxData[3], gArr_FF_rxData, 5);
                        gu16_diagDate_len -= 5;     /* Subtract mode, PID, and PCI bytes */
                            gu16_obd_CF_length -=2 ;
                        gu16_diagDate_CF_index = 0; /* Reset CF index */
                        FF_flag = 1;
                        break;
                    default:
                        break;
                    }

                    // Send Flow Control frame
                    if (default_request_type == OBD_REQUEST_STANDARD && FF_flag == 1)
                    {
                        CanTp_TransmitFrame_FC((gstr_rxHeader.Identifier - 0x08), 0x00, 0x00);
                        OBD_multi_frame_request_flag = 1; // Set multi-frame flag
                    }
                    else if (default_request_type == OBD_REQUEST_EXTENDED && FF_flag == 1)
                    {
                        CanTp_TransmitFrame_FC((gstr_rxHeader.Identifier - 0x10), 0x00, 0x00);
                        OBD_multi_frame_request_flag = 1; // Set multi-frame flag
                    }
                    else
                    {
                        // Invalid request type
                    }

                    break;

                case CANTP_PCL_TYPE_CF: // Consecutive Frame
                    FC_flag = 1;
                    FF_flag = 0;

                    if (OBD_multi_frame_request_flag)
                    {
                        if (gu16_diagDate_len > CANTP_CF_DATA_BYTES)
                        {
                            Std_MemCopy(&arr_rxData[1], &gArr_diag_rxData[gu16_diagDate_CF_index], CANTP_CF_DATA_BYTES);
                            gu16_diagDate_CF_index += CANTP_CF_DATA_BYTES;
                            gu16_diagDate_len -= CANTP_CF_DATA_BYTES;
                        }
                        else
                        {
                            Std_MemCopy(&arr_rxData[1], &gArr_diag_rxData[gu16_diagDate_CF_index], gu16_diagDate_len);
                            gu16_diagDate_CF_index += gu16_diagDate_len;
                            gu16_diagDate_len = 0;
                            gb_isupdate_diag_rxData = 1;
                            OBD_multi_frame_request_flag = 2; // Reset flag
                        }
                    }

                    break;

                default:
                    // Unknown PCI type
                    break;
                }
            }

            if(gstr_rxHeader.Identifier == 0x391 || gstr_rxHeader.Identifier == 0x500 || gstr_rxHeader.Identifier == 0x1AE  ){
                switch (gstr_rxHeader.Identifier)
                {
                    case 0x391: // Chery Arrizo 5 2023 Doors Status
                    Std_MemCopy(arr_rxData, Chery_DoorStatus_Buffer, 8);
                    break;
                    case 0x500: // Chery Arrizo 5 2023 Handbrake
                    Std_MemCopy(arr_rxData, Chery_HandbrakeStatus_Buffer, 8);
                    break;
                    case 0x1AE: // Chery Arrizo 5 2023 GEAR (R/N/D)
                    Std_MemCopy(arr_rxData, Chery_GearStatus_Buffer, 8);
                    break;
                }
                // clear the buffer after copying
                Std_MemSet(arr_rxData, 0, CANTP_RXDATA_SIZE);
            }
        

        }
        else if ( hfdcan == &hfdcan2 &&  HAL_FDCAN_GetRxMessage(&hfdcan2, FDCAN_RX_FIFO0, &gstr_rxHeader_2, arr_rxData_2) == HAL_OK)
        {
            /*Raise Flag the Channel is detected : will be updated */
            gb_CAN2_IsSupported = BOOLEAN_TRUE;
        }
    }
    else
    {
        /*Do nothing */
    }

    // Return from this function
    return;
}

void CanTp_Init(void)
{
    /*Local variable used in initialization of CAN filter*/
    FDCAN_FilterTypeDef xFdcanfilterconfig;
    //FDCAN_FilterTypeDef xFdcanfilterconfig2;
   
    /* Configure global filter to reject all remote frames */
    HAL_FDCAN_ConfigGlobalFilter(&hfdcan1, FDCAN_REJECT, FDCAN_REJECT, FDCAN_REJECT_REMOTE, FDCAN_REJECT_REMOTE);
 
    /* Configure filter to receive all standard IDs */
    xFdcanfilterconfig.IdType = FDCAN_STANDARD_ID;
    xFdcanfilterconfig.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;
    xFdcanfilterconfig.RxBufferIndex = CANTP_FDCAN_RX_BUFFER_INDEX;
    xFdcanfilterconfig.FilterType = FDCAN_FILTER_MASK;
 
    xFdcanfilterconfig.FilterIndex = 0;     // First STD filter
    xFdcanfilterconfig.FilterID1 = OBD_Response_Standard_ECU_1 ;  // Accept ID 0x7E8
    xFdcanfilterconfig.FilterID2 = 0x7FF ;  
    HAL_FDCAN_ConfigFilter(&hfdcan1, &xFdcanfilterconfig);
 
    xFdcanfilterconfig.FilterIndex = 1;     // Second STD filter
    xFdcanfilterconfig.FilterID1 = OBD_Response_Standard_ECU_2 ;  // Accept ID 0x7E9
    xFdcanfilterconfig.FilterID2 = 0X7FF ;  
    HAL_FDCAN_ConfigFilter(&hfdcan1, &xFdcanfilterconfig);
 
    xFdcanfilterconfig.FilterIndex = 2;     //3rd STD filter
    xFdcanfilterconfig.FilterID1 = 0X7CE ;  // Accept ID 0x7CE Hyundai odometer
    xFdcanfilterconfig.FilterID2 = 0X7FF ;  
    HAL_FDCAN_ConfigFilter(&hfdcan1, &xFdcanfilterconfig);

    xFdcanfilterconfig.FilterIndex = 3;     // 4th STD filter
    xFdcanfilterconfig.FilterID1 = 0X1AE ;  // Accept ID 0x1AE Chery Gear status
    xFdcanfilterconfig.FilterID2 = 0X7FF ;  
    HAL_FDCAN_ConfigFilter(&hfdcan1, &xFdcanfilterconfig);

    xFdcanfilterconfig.FilterIndex = 4;     // 5th STD filter
    xFdcanfilterconfig.FilterID1 = 0X391 ;  // Accept ID 0x391 Chery Door status
    xFdcanfilterconfig.FilterID2 = 0X7FF ;  
    HAL_FDCAN_ConfigFilter(&hfdcan1, &xFdcanfilterconfig);

    xFdcanfilterconfig.FilterIndex = 5;     // 6th STD filter
    xFdcanfilterconfig.FilterID1 = 0X500 ;  // Accept ID 0x500 Chery Handbrake status
    xFdcanfilterconfig.FilterID2 = 0X7FF ;  
    HAL_FDCAN_ConfigFilter(&hfdcan1, &xFdcanfilterconfig);

    xFdcanfilterconfig.IdType = FDCAN_EXTENDED_ID;
    xFdcanfilterconfig.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;
    xFdcanfilterconfig.RxBufferIndex = CANTP_FDCAN_RX_BUFFER_INDEX;
    xFdcanfilterconfig.FilterType = FDCAN_FILTER_MASK;
 
    xFdcanfilterconfig.FilterIndex = 0;               // First EXT filter
    xFdcanfilterconfig.FilterID1 = OBD_Response_Extended_ECU_1; // Accept ID 0x18DAF110
    xFdcanfilterconfig.FilterID2 = 0x1FFFFFFF; //
    HAL_FDCAN_ConfigFilter(&hfdcan1, &xFdcanfilterconfig);
 
    xFdcanfilterconfig.FilterIndex = 1;               // Second EXT filter
    xFdcanfilterconfig.FilterID1 = OBD_Response_Extended_ECU_2; // Accept ID 0x18DAF111
    xFdcanfilterconfig.FilterID2 = 0x1FFFFFFF; //
    HAL_FDCAN_ConfigFilter(&hfdcan1, &xFdcanfilterconfig);
 
    /* Start the CAN FD module */
    HAL_FDCAN_Start(&hfdcan1);
   
    /* Enable interrupts */
    HAL_FDCAN_ActivateNotification(&hfdcan1, FDCAN_IT_RX_FIFO0_NEW_MESSAGE, 0);
 
    /* Get a CAN FD frame from the Rx FIFO zone into the message RAM */
    HAL_FDCAN_GetRxMessage(&hfdcan1, FDCAN_RX_FIFO0, &gstr_rxHeader, gArr_diag_rxData);
    
    /*Return from this function */
    return;
 
    /*Return from this function */
    // return;
}

    

void canTP_2_Init(void)
{
    /*Local variable used in initialization of CAN filter*/
    FDCAN_FilterTypeDef xFdcanfilterconfig2;


    /* Configure global filter to reject all remote frames */
    HAL_FDCAN_ConfigGlobalFilter(&hfdcan2, FDCAN_REJECT, FDCAN_REJECT, FDCAN_REJECT_REMOTE, FDCAN_REJECT_REMOTE);
 
    /* Configure filter to receive all standard IDs */
    xFdcanfilterconfig2.IdType = FDCAN_STANDARD_ID;
    xFdcanfilterconfig2.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;
    xFdcanfilterconfig2.RxBufferIndex = CANTP_FDCAN_RX_BUFFER_INDEX;
    xFdcanfilterconfig2.FilterType = FDCAN_FILTER_MASK;

    xFdcanfilterconfig2.FilterIndex = 0;     // First STD filter
    xFdcanfilterconfig2.FilterID1 = 0x430 ;  // Accept ID 
    xFdcanfilterconfig2.FilterID2 = 0x7FF ;  
    HAL_FDCAN_ConfigFilter(&hfdcan2, &xFdcanfilterconfig2);
 
    xFdcanfilterconfig2.FilterIndex = 1;     // Second STD filter
    xFdcanfilterconfig2.FilterID1 = 0x392 ;  // Accept ID 
    xFdcanfilterconfig2.FilterID2 = 0X7FF ;  
    HAL_FDCAN_ConfigFilter(&hfdcan2, &xFdcanfilterconfig2);
 
    xFdcanfilterconfig2.FilterIndex = 2;     // Second STD filter
    xFdcanfilterconfig2.FilterID1 = 0x287 ;  // Accept ID  
    xFdcanfilterconfig2.FilterID2 = 0X7FF ;  
    HAL_FDCAN_ConfigFilter(&hfdcan2, &xFdcanfilterconfig2);
 
    /* Start the CAN FD module */
    HAL_FDCAN_Start(&hfdcan2);
   
    /* Enable interrupts */
    HAL_FDCAN_ActivateNotification(&hfdcan2, FDCAN_IT_RX_FIFO0_NEW_MESSAGE, 0);
 
    /* Get a CAN FD frame from the Rx FIFO zone into the message RAM */
    HAL_FDCAN_GetRxMessage(&hfdcan2, FDCAN_RX_FIFO0, &gstr_rxHeader_2, gArr_diag_rxData_2);


    /*Return from this function */
    return;
} 

void canTP_2_DeInit(void)
{
    /* Stop the CAN FD module */
    HAL_FDCAN_Stop(&hfdcan2);

    /*Return from this function */
    return;
}

/* Receive handler for single CAN frames */
Std_ErrorStatus_t CanTp_ReceiveFrame(uint8_t **pu8_DiagData, uint16_t *pu16_DiagLength)
{
    /*Local variable used in error logging*/
    Std_ErrorStatus_t xError_status = STD_ERROR_NOK;

    /* Check for invalid input pointers */
    if ((pu8_DiagData == NULL_PTR) || (pu16_DiagLength == NULL_PTR))
    {
        /*Report invalid input*/
        xError_status = STD_ERROR_INVALID_INPUT;
    }
    /* If new data is available, copy it to output parameters */
    else if (gb_isupdate_diag_rxData == BOOLEAN_TRUE)
    {
        /* Copy the received data to the output parameters */
        *pu8_DiagData = gArr_diag_rxData;
        *pu16_DiagLength = gu16_diagDate_len;
        gb_isupdate_diag_rxData = BOOLEAN_FALSE;
        /*Report No error*/
        xError_status = STD_ERROR_OK;
    }
    else
    {
        /*Report buffer is empty */
        xError_status = STD_ERROR_BUFFER_EMPTY;
    }

    /*Return the error status */
    return xError_status;
}

/* Transmit handler for single CAN frames */
Std_ErrorStatus_t CanTp_TransmitFrame(uint32_t au32_CanID_Req, uint8_t *pu8_DiagData, uint8_t au8_DiagLength)
{
    /*Local variable used in error logging */
    Std_ErrorStatus_t xError_status = STD_ERROR_NOK;

    /*Local variable used in diagnostic frame*/
    uint8_t arr_diagFrame[CANTP_TXDATA_SIZE] = {0};

    CanTp_Header.Identifier = au32_CanID_Req;

    /* Validate input parameters */
    if ((au32_CanID_Req > CANTP_MAX_STD_ID) || (pu8_DiagData == NULL_PTR) || (au8_DiagLength > CANTP_MAX_DATA_LENGTH) || (au8_DiagLength < CANTP_MIN_DATA_LENGTH))
    {
        /*Report invalid input*/
        xError_status = STD_ERROR_INVALID_INPUT;
    }
    else
    {
        /* Prepare the frame for transmission */
        arr_diagFrame[CANTP_DATA_LENGTH_INDEX] = au8_DiagLength;
        Std_MemCopy(&pu8_DiagData[CANTP_DATA_START_INDEX], &arr_diagFrame[CANTP_DATA_START_INDEX], (uint32_t)(au8_DiagLength));

        /* Transmit the CAN frame */
        if (HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan1, &CanTp_Header, arr_diagFrame) == HAL_OK)
        {
            /*Report No error*/
            xError_status = STD_ERROR_OK;
        }
        else
        {
            /* Do nothing */
        }
    }

    /*Return the error status*/
    return xError_status;
}

/* Transmit handler for Flow Control frame */
Std_ErrorStatus_t CanTp_TransmitFrame_FC(uint32_t au32_CanID_Req, uint8_t au8_BlockSize, uint8_t au8_StMin)
{
    /*Local variable used in error logging */
    Std_ErrorStatus_t xError_status = STD_ERROR_NOK;
    /*Local variable used in Flow Control frame */
    uint8_t arr_fcFrame[CANTP_FC_FRAME_SIZE] = {0};

    /* Validate input parameters */
    CanTp_Header.Identifier = au32_CanID_Req;

    /*Construct the Flow Control Frame */
    arr_fcFrame[CANTP_DATA_LENGTH_INDEX] = CANTP_FC_PCI; /* PCI: Flow Control, Continue To Send (CTS) */
    arr_fcFrame[CANTP_FC_BS_INDEX] = au8_BlockSize;      /* Block Size (number of consecutive frames allowed) */
    arr_fcFrame[CANTP_FC_STMIN_INDEX] = au8_StMin;       /* STmin (minimum separation time between frames) */

    // Transmit the FC frame
    if (HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan1, &CanTp_Header, arr_fcFrame) == HAL_OK)
    {
        if((arr_rxData[2] == 0x41) || (arr_rxData[2] == 0x43) || ((arr_rxData[2] == 0x62)&&((arr_rxData[3] == 0xF4)||(arr_rxData[3] == 0xB0))))
        {
            Std_MemCopy(gArr_FF_rxData, gArr_diag_rxData, 5);
            Std_MemSet(gArr_FF_rxData, 0, 5);
            gb_isupdate_diag_rxData = BOOLEAN_FALSE;
            gu16_diagDate_CF_index = 5;
            xError_status = STD_ERROR_OK;
        }
        else if ( (arr_rxData[2] == 0x49) ) 
        {
            Std_MemCopy(gArr_FF_rxData, gArr_diag_rxData, 3);
            Std_MemSet(gArr_FF_rxData, 0, 3);
            gb_isupdate_diag_rxData = BOOLEAN_FALSE;
            gu16_diagDate_CF_index = 3;
            xError_status = STD_ERROR_OK;
        }
        else if (((arr_rxData[2] == 0x62)&&(arr_rxData[3] == 0xF1)))
        {
            Std_MemCopy(&gArr_FF_rxData[2], gArr_diag_rxData, 5);
            Std_MemSet(gArr_FF_rxData, 0, 5);
            gb_isupdate_diag_rxData = BOOLEAN_FALSE;
            gu16_diagDate_CF_index = 5;
            xError_status = STD_ERROR_OK;
        }
        else
        {
            /* Do nothing */
        }
    }
    else
    {
        /* Do nothing */
    }

    return xError_status;
}

/* Receive handler for single CAN frames - CAN Channel 2 */
Std_ErrorStatus_t CanTp_ReceiveFrame_2(uint8_t **pu8_DiagData, uint16_t *pu16_DiagLength)
{
    /*Local variable used in error logging*/
    Std_ErrorStatus_t xError_status = STD_ERROR_NOK;

    /* Check for invalid input pointers */
    if ((pu8_DiagData == NULL_PTR) || (pu16_DiagLength == NULL_PTR))
    {
        /*Report invalid input*/
        xError_status = STD_ERROR_INVALID_INPUT;
    }
    /* If new data is available, copy it to output parameters */
    else if (gb_isupdate_diag_rxData_2 == BOOLEAN_TRUE)
    {
        /* Copy the received data from CAN2 buffer to output parameters */
        *pu8_DiagData = gArr_diag_rxData_2;
        *pu16_DiagLength = gu16_diagDate_len_2;
        gb_isupdate_diag_rxData_2 = BOOLEAN_FALSE;
        /*Report No error*/
        xError_status = STD_ERROR_OK;
    }
    else
    {
        /*Report buffer is empty */
        xError_status = STD_ERROR_BUFFER_EMPTY;
    }

    /*Return the error status */
    return xError_status;
}

/* Transmit handler for single CAN frames - CAN Channel 2 */
Std_ErrorStatus_t CanTp_TransmitFrame_2(uint32_t au32_CanID_Req, uint8_t *pu8_DiagData, uint8_t au8_DiagLength)
{
    /*Local variable used in error logging */
    Std_ErrorStatus_t xError_status = STD_ERROR_NOK;

    /*Local variable used in diagnostic frame*/
    uint8_t arr_diagFrame[CANTP_TXDATA_SIZE] = {0};

    CanTp_Header_2.Identifier = au32_CanID_Req;

    /* Validate input parameters */
    if ((au32_CanID_Req > CANTP_MAX_STD_ID) || (pu8_DiagData == NULL_PTR) || (au8_DiagLength > CANTP_MAX_DATA_LENGTH) || (au8_DiagLength < CANTP_MIN_DATA_LENGTH))
    {
        /*Report invalid input*/
        xError_status = STD_ERROR_INVALID_INPUT;
    }
    else
    {
        /* Prepare the frame for transmission */
        arr_diagFrame[CANTP_DATA_LENGTH_INDEX] = au8_DiagLength;
        Std_MemCopy(&pu8_DiagData[CANTP_DATA_START_INDEX], &arr_diagFrame[CANTP_DATA_START_INDEX], (uint32_t)(au8_DiagLength));

        /* Transmit the CAN frame on hfdcan2 */
        if (HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan2, &CanTp_Header_2, arr_diagFrame) == HAL_OK)
        {
            /*Report No error*/
            xError_status = STD_ERROR_OK;
        }
        else
        {
            /* Do nothing */
        }
    }

    /*Return the error status*/
    return xError_status;
}

/* Transmit handler for Flow Control frame - CAN Channel 2 */
Std_ErrorStatus_t CanTp_TransmitFrame_FC_2(uint32_t au32_CanID_Req, uint8_t au8_BlockSize, uint8_t au8_StMin)
{
    /*Local variable used in error logging */
    Std_ErrorStatus_t xError_status = STD_ERROR_NOK;
    /*Local variable used in Flow Control frame */
    uint8_t arr_fcFrame[CANTP_FC_FRAME_SIZE] = {0};

    /* Validate input parameters */
    CanTp_Header_2.Identifier = au32_CanID_Req;

    /*Construct the Flow Control Frame */
    arr_fcFrame[CANTP_DATA_LENGTH_INDEX] = CANTP_FC_PCI; /* PCI: Flow Control, Continue To Send (CTS) */
    arr_fcFrame[CANTP_FC_BS_INDEX] = au8_BlockSize;      /* Block Size (number of consecutive frames allowed) */
    arr_fcFrame[CANTP_FC_STMIN_INDEX] = au8_StMin;       /* STmin (minimum separation time between frames) */

    /* Transmit the FC frame on hfdcan2 */
    if (HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan2, &CanTp_Header_2, arr_fcFrame) == HAL_OK)
    {
        if((arr_rxData[2] == 0x41) || (arr_rxData[2] == 0x43) || ((arr_rxData[2] == 0x62)&&((arr_rxData[3] == 0xF4)||(arr_rxData[3] == 0xB0))))
        {
            Std_MemCopy(gArr_FF_rxData, gArr_diag_rxData, 5);
            Std_MemSet(gArr_FF_rxData, 0, 5);
            gb_isupdate_diag_rxData = BOOLEAN_FALSE;
            gu16_diagDate_CF_index = 5;
            xError_status = STD_ERROR_OK;
        }
        else if ( (arr_rxData[2] == 0x49) ) 
        {
            Std_MemCopy(gArr_FF_rxData, gArr_diag_rxData, 3);
            Std_MemSet(gArr_FF_rxData, 0, 3);
            gb_isupdate_diag_rxData = BOOLEAN_FALSE;
            gu16_diagDate_CF_index = 3;
            xError_status = STD_ERROR_OK;
        }
        else if (((arr_rxData[2] == 0x62)&&(arr_rxData[3] == 0xF1)))
        {
            Std_MemCopy(&gArr_FF_rxData[2], gArr_diag_rxData, 5);
            Std_MemSet(gArr_FF_rxData, 0, 5);
            gb_isupdate_diag_rxData = BOOLEAN_FALSE;
            gu16_diagDate_CF_index = 5;
            xError_status = STD_ERROR_OK;
        }
        else
        {
            /* Do nothing */
        }
    }
    else
    {
        /* Do nothing */
    }

    return xError_status;
}
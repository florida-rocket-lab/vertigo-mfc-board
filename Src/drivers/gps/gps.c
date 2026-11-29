// for now, let's just use 1 hz; we can push performance if this works, by using gps_send_cmd to change rate.
// also, I am assuming we only need GGA and RMC NMEA sentences, and that we can disregard satellite info.

#include <string.h>
#include "gps.h"

#define RECEIVE_BUFFER_SIZE 512
#define PARSER_BUFFER_SIZE 512

//will all get modified by callbacks 
volatile RECEIVE_GPS_RING receiver_ring = {0, 0, {0}};
volatile PARSE_GPS_RING parser_ring = {0, 0, {0}};
volatile GPS_STATE gps_state = PREINIT;
//all needed by parser 
GPS_t gps_t = {0, 0, 0, 0, 0};
volatile uint32_t parser_overrun = 0;
PARSER_STATE parser_state = PARSER_IDLE;

// disables all sentences except for RMC and GGA, set to update once every position fix
static uint8_t cmd[] = "$PMTK314,0,1,0,1,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0*28\r\n";

HAL_StatusTypeDef GPS_INIT()
{

    gps_state = INITIALIZING;

    // get to listening as soon as possible! don't want an overrun error in the uart registers

    if (gps_receive(receiver_ring.buffer) != HAL_OK)
    {
        gps_state = ERR_INIT;
        return HAL_ERROR;
    }

    //-1 to avoid sending the string null terminator over. the init function sets the state machine to initializing, further initialization
    // can be dealt with in the callback function, since it will change what it does depending on what state the gps is in. we can add more states
    // to be more specific in terms of where in the initialization process we are in, or we can add flags to keep the state machine simple and determine
    // what the next command to be run is within the callback. for now, this is the only initialization command we need to send (since we are testing at
    // 9600 baudrate and 1hz.
    if (gps_send_cmd_dma(cmd, sizeof(cmd) - 1) != HAL_OK)
    {
        gps_state = ERR_INIT;
        return HAL_ERROR;
    }

    return HAL_OK;
}

// i have added all scenarios of the gps state here in case we realize there are other things we need to write to the gps
void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
    /* Prevent unused argument(s) compilation warning */
    UNUSED(huart);
    if (huart == &huart3)
    {
        switch (gps_state)
        {
        case PREINIT:
            break;
        case INITIALIZING:
            // set state of gps to receiving. useful to check state of gps as the application runs, see if an error has ocurred.
            gps_state = RECEIVING;
            break;
        case ERR_INIT:
            break;
        case INITIALIZED:
            break;
        case RECEIVING:
            break;
        case ERR:
            break;
        default:
            gps_state = ERR;
            break;
        }
    }

    /* NOTE : This function should not be modified, when the callback is needed,
              the HAL_UART_TxCpltCallback can be implemented in the user file.
     */
}

void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
    /* Prevent unused argument(s) compilation warning */
    // UNUSED(huart);
    // UNUSED(Size);

    if (huart == &huart3)
    {
        receiver_ring.head = (Size >= RECEIVE_BUFFER_SIZE) ? 0 : Size;

        // if line is idle, copy what has been received into another ring buffer to parse the data

        while (receiver_ring.tail != receiver_ring.head)
        {
            uint16_t receiver_read_next = receiver_ring.tail + 1;
            uint16_t parser_write_next = parser_ring.head + 1;

            // handle wrap around
            if (receiver_read_next >= RECEIVE_BUFFER_SIZE)
            {
                receiver_read_next = 0;
            }
            if (parser_write_next >= PARSER_BUFFER_SIZE)
            {
                parser_write_next = 0;
            }

            // handle parser buffer being full, discard newest. a race condition would mess parsing up, and cause invalid data to be stored
            // in gps struct. ensure proper calculations, and to avoid losing packets, run parser as much as possible. i will have it to
            // only do its job if the state of the gps is set to data ready to be parsed, otherwise it will do nothing, so we don't lose
            // performance if there is nothing to be done.
            if (parser_write_next != parser_ring.tail)
            {
                parser_ring.buffer[parser_ring.head] = receiver_ring.buffer[receiver_ring.tail];
                parser_ring.head = parser_write_next;
                receiver_ring.tail = receiver_read_next;
            }
            else
            {
                parser_overrun++;
                receiver_ring.tail = receiver_read_next;
            }
        }
    }

    /* NOTE : This function should not be modified, when the callback is needed,
                the HAL_UARTEx_RxEventCallback can be implemented in the user file.
    */
}

void parser(PARSE_GPS_RING *parser_ring, GPS_t gps_t)
{
    static uint8_t identifier_buffer[6];
    static uint8_t identifier_count = 0;
    while (parser_ring->tail != parser_ring->head)
    {
        uint16_t read_next = parser_ring->tail + 1;

        switch (parser_state)
        {
            case PARSER_IDLE:
                // $ beginning of nmea sentence. if we get this, we know we are receiving a sentence. set state to unknown sentence
                if (parser_ring->buffer[parser_ring->tail] == '$')
                {
                    identifier_buffer[identifier_count] = parser_ring->buffer[parser_ring->tail];
                    identifier_count++;
                    parser_state = PARSER_UNKNOWN_SENTENCE_IP;
                    parser_ring->tail = read_next;
                    break;
                } else
                {
                    parser_ring->tail = read_next;
                    break; //this branch occurs when an unsupported sentence comes through. we still want tail to match head though, to show we have read the buffer.
                }

            case PARSER_UNKNOWN_SENTENCE_IP:
                identifier_buffer[identifier_count] = parser_ring->buffer[parser_ring->tail];
                identifier_count++;
                if (identifier_count == 6) // we have parsed through the entire identification field. check it now, to see which sentence is being parsed.
                {
                    //check first letter of the actual sentence. $gpG or $gpR. that determines the nmea packet currently being parsed
                    if (identifier_buffer[3] == 'G')
                    {
                        parser_state = PARSER_GGA;
                        parser_ring->tail = read_next;
                        identifier_count = 0; //reset back to zero, so that the next identifier field would be inputted properly
                        break;
                    } else if (identifier_buffer[3] == 'R')
                    {
                        parser_state = PARSER_RMC;
                        parser_ring->tail = read_next;
                        identifier_count = 0;
                        break;
                    } else
                    {
                        //non supported sentence. dont do anything.
                        parser_state = PARSER_IDLE;
                        parser_ring->tail = read_next;
                        identifier_count = 0;
                        break;
                    }
                }
                parser_ring->tail = read_next;
                break;

            case PARSER_GGA:
                
        }
    }
}

HAL_StatusTypeDef gps_send_cmd_dma(uint8_t *cmd, uint8_t length)
{
    return HAL_UART_Transmit_DMA(&huart3, cmd, length);
}

HAL_StatusTypeDef gps_receive(uint8_t *rx)
{
    return HAL_UARTEx_ReceiveToIdle_DMA(&huart3, rx, RECEIVE_BUFFER_SIZE);
}
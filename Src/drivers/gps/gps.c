// for now, let's just use 1 hz; we can push performance if this works, by using gps_send_cmd to change rate.
// also, I am assuming we only need GGA and RMC NMEA sentences, and that we can disregard satellite info.

#include <string.h>
#include <stdlib.h>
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


// the general idea for the parser is to keep track of whatever state is in, because this is parsing asynchronous data from uart. 
// that way, whenever callbacks come in, the parser can parse *whatever* has come through, regardless of if it is a full sentence.
// but, because of that, it needs to track its state (i.e, in the middle of a gga sentence, or rmc, or in the middle of parsing an
// unknown sentence because it hasn't reached the end of the identifier field), in order to pick
// up where it left off, in the case of an incomplete sentence rolling through. the parser will only run if tail != head of the parser ring.
// the gps_t struct will only fill if it has a fix. because if it doesn't have a fix, no valid data is coming through anyways. so what's the point.
// FIELDS TO ADD: MSL ALTITUDE AND ITS UNITS.
void parser(PARSE_GPS_RING *parser_ring, GPS_t *gps_t)
{
    static uint8_t field_count = 1;
    static uint32_t XOR_checksum = 0;

    static uint8_t identifier_buffer[6];
    static uint8_t identifier_count = 0;
    
    static uint8_t utc_buffer[11]; utc_buffer[10] = '\0'; // utc field has 10 characters plus one for null terminator
    static uint8_t utc_count = 0;

    static uint8_t latitude_buffer[10]; latitude_buffer[9] = '\0'; // lat field has 9 characters plus one for null terminator
    static uint8_t latitude_count = 0;

    static uint8_t longitude_buffer[11]; longitude_buffer[10] = '\0'; // long field has 10 characters plus one for null terminator
    static uint8_t longitude_count = 0;

    static uint8_t checksum_buffer[3]; checksum_buffer[2] = '\0'; // 8-bit hex plus null terminator
    static uint8_t checksum_field = 0; // flag to see if we are in the checksum
    static uint8_t checksum_count = 0;

    static uint8_t set_speed = 0;
    static uint8_t set_course = 0; //these two are flags, because these fields are variable length, so I cannot just track how many digits have been parsed over in their field. a flag needs to be set for them.
    

    while (parser_ring->tail != parser_ring->head)
    {
        uint16_t read_next = parser_ring->tail + 1;
        if (read_next >= PARSER_BUFFER_SIZE)
        {
            read_next = 0;
        }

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
                XOR_checksum ^= parser_ring->buffer[parser_ring->tail];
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
                        //un supported sentence. set back to idle, it will go through the branch where nothing happens. also, reset checksum to zero.
                        parser_state = PARSER_IDLE;
                        XOR_checksum = 0;
                        parser_ring->tail = read_next;
                        identifier_count = 0;
                        break;
                    }
                }
                parser_ring->tail = read_next;
                break;

            case PARSER_GGA:
                if (parser_ring->buffer[parser_ring->tail] == ',')
                {
                    field_count++;
                    XOR_checksum ^= parser_ring->buffer[parser_ring->tail];
                    parser_ring->tail = read_next;
                    break;
                }

                if (field_count == 2) //utc_time_field
                {
                    utc_buffer[utc_count] = parser_ring->buffer[parser_ring->tail];
                    utc_count++;
                    XOR_checksum ^= parser_ring->buffer[parser_ring->tail];
                    if (utc_count == 10)
                    {
                        gps_t->time = strtod(utc_buffer, NULL);
                        utc_count = 0;
                        parser_ring->tail = read_next;
                        break;
                    }
                    parser_ring->tail = read_next;
                    break;
                }

                if (field_count == 3) //latitude field
                {
                    latitude_buffer[latitude_count] = parser_ring->buffer[parser_ring->tail];
                    latitude_count++;
                    XOR_checksum ^= parser_ring->buffer[parser_ring->tail];
                    if (latitude_count == 9)
                    {
                        gps_t -> latitude = strtod(latitude_buffer, NULL);
                        latitude_count = 0;
                        parser_ring->tail = read_next;
                        break;
                    }
                    parser_ring->tail = read_next;
                    break;
                }

                if (field_count == 4) // N_S indicator
                {
                    gps_t -> N_S = parser_ring->buffer[parser_ring->tail];
                    XOR_checksum ^= parser_ring->buffer[parser_ring->tail];
                    parser_ring->tail = read_next;
                    break;
                }

                if (field_count == 5) // longitude
                {
                    longitude_buffer[longitude_count] = parser_ring->buffer[parser_ring->tail];
                    longitude_count++;
                    XOR_checksum ^= parser_ring->buffer[parser_ring->tail];
                    if (latitude_count == 10)
                    {
                        gps_t -> longitude = strtod(latitude_buffer, NULL);
                        longitude_count = 0;
                        parser_ring->tail = read_next;
                        break;
                    }
                    parser_ring->tail = read_next;
                    break;
                }

                if (field_count == 6) // E_W indicator
                {
                    gps_t -> E_W = parser_ring->buffer[parser_ring->tail];
                    XOR_checksum ^= parser_ring->buffer[parser_ring->tail];
                    parser_ring->tail = read_next;
                    break;
                }

                if(field_count == 7) // position fix indicator
                {
                    uint8_t fix[2]; fix[1] = '\0';
                    fix[0] = parser_ring->buffer[parser_ring->tail];
                    XOR_checksum ^= parser_ring->buffer[parser_ring->tail];
                    gps_t -> fix = atoi(fix);
                    parser_ring->tail = read_next;
                    break;
                }

                if(parser_ring->buffer[parser_ring->tail] == '*')
                {
                    checksum_field = 1;
                    parser_ring->tail = read_next;
                    break;
                }

                if (checksum_field == 1)
                {
                    checksum_buffer[checksum_count] = parser_ring->buffer[parser_ring->tail];
                    checksum_count++;
                    if (checksum_count == 2)
                    {
                        uint32_t checksum = strtoul(checksum_buffer, NULL, 16);
                        if (checksum == XOR_checksum)
                        {
                            gps_t -> checksum_equal = 1;
                        } else
                        {
                            gps_t -> checksum_equal = 0;
                        }

                        parser_ring->tail = read_next;
                        checksum_count = 0;
                        break;
                    }
                    parser_ring->tail = read_next;
                    break;
                }

                if (parser_ring->buffer[parser_ring->tail] == '\n') // the end of the sentence
                {
                    parser_state = PARSER_IDLE;
                    XOR_checksum = 0;
                    parser_ring->tail = read_next;
                    break;
                }

                //if it is NONE of the fields we care about, augment tail anyways because we read from the buffer. we still need to be checksumming.
                XOR_checksum ^= parser_ring->buffer[parser_ring->tail];
                parser_ring->tail = read_next;
                break;
                
            case PARSER_RMC:
                if (parser_ring->buffer[parser_ring->tail] == ',')
                {
                    field_count++;
                    XOR_checksum ^= parser_ring->buffer[parser_ring->tail];
                    parser_ring->tail = read_next;
                    break;
                }


                if ((field_count == 8) && (set_speed == 0)) //speed over ground. variable length field, cannot rely on known-width buffers.
                {
                    uint8_t size = 0;
                    for (uint8_t i = 0; i < 11; i++) //count ahead in the buffer to find the next comma. can't be too many digits, right? will go up to 10 bytes ahead of tail
                    {
                        uint16_t future_index = (parser_ring->tail + i) & (PARSER_BUFFER_SIZE - 1); // apparently using bitwise & is faster than modular arithmetic for wrap around, according to gemini. i am not familiar with either, so i'm taking its word for it.
                        if (parser_ring->buffer[future_index] == ',')
                        {
                            size = i;
                            break; //find the nearest comma, break out of the for loop.
                        }
                        
                    }

                    uint8_t speed_buffer[size + 1]; speed_buffer[size] = '\0'; //fill in buffer with the speed data. will be used to convert to number
                    for (uint8_t i = 0; i < size; i++)
                    {
                        uint16_t write_index = (parser_ring->tail + i) & (PARSER_BUFFER_SIZE - 1);
                        speed_buffer[i] = parser_ring->buffer[write_index];
                    }

                    gps_t -> speed = strtod(speed_buffer, NULL);
                    set_speed = 1;
                    parser_ring->tail = read_next;
                    break;
                }

                if ((field_count == 9) && (set_course == 0))
                {
                    uint8_t size = 0 ;
                    for (uint8_t i = 0; i < 11; i++) //count ahead in the buffer to find the next comma. can't be too many digits, right? will go up to 10 bytes ahead of tail
                    {
                        uint16_t future_index = (parser_ring->tail + i) & (PARSER_BUFFER_SIZE - 1); // apparently using bitwise & is faster than modular arithmetic for wrap around, according to gemini. i am not familiar with either, so i'm taking its word for it.
                        if (parser_ring->buffer[future_index] == ',')
                        {
                            size = i;
                            break; //find the nearest comma, break out of the for loop.
                        }
                        
                    }

                    uint8_t course_buffer[size + 1]; course_buffer[size] = '\0'; //fill in buffer with the speed data. will be used to convert to number
                    for (uint8_t i = 0; i < size; i++)
                    {
                        uint16_t write_index = (parser_ring->tail + i) & (PARSER_BUFFER_SIZE - 1);
                        course_buffer[i] = parser_ring->buffer[write_index];
                    }

                    gps_t -> course = strtod(course_buffer, NULL);
                    set_course = 1;
                    parser_ring->tail = read_next;
                    break;
                }

                if(parser_ring->buffer[parser_ring->tail] == '*')
                {
                    checksum_field = 1;
                    parser_ring->tail = read_next;
                    break;
                }

                if (checksum_field == 1)
                {
                    checksum_buffer[checksum_count] = parser_ring->buffer[parser_ring->tail];
                    checksum_count++;
                    if (checksum_count == 2)
                    {
                        uint32_t checksum = strtoul(checksum_buffer, NULL, 16);
                        if (checksum == XOR_checksum)
                        {
                            gps_t -> checksum_equal = 1;
                        } else
                        {
                            gps_t -> checksum_equal = 0;
                        }

                        parser_ring->tail = read_next;
                        checksum_count = 0;
                        break;
                    }
                    parser_ring->tail = read_next;
                    break;
                }

                if (parser_ring->buffer[parser_ring->tail] == '\n') // the end of the sentence
                {
                    parser_state = PARSER_IDLE;
                    XOR_checksum = 0;
                    parser_ring->tail = read_next;
                    break;
                }

                //if it is NONE of the fields we care about, augment tail anyways because we read from the buffer. we still need to be checksumming.
                XOR_checksum ^= parser_ring->buffer[parser_ring->tail];
                parser_ring->tail = read_next;
                break;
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
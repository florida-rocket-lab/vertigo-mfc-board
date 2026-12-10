
#include <string.h>
#include <stdlib.h>
#include <stdio.h>
#include "gps.h"

// will all get modified by callbacks
extern volatile RECEIVE_GPS_RING receiver_ring;
extern volatile PARSE_GPS_RING parser_ring;
extern volatile GPS_STATE gps_state;

// all needed by parser
GPS_t gps_t = {0, 0, 0, 0, 0, 0, 0, 0, 0};
volatile uint32_t parser_overrun = 0;
PARSER_STATE parser_state = PARSER_IDLE;

// needed by initializer parser
volatile INIT_PARSER_STATE init_parser_state = IDLE;
volatile uint8_t RESPONSE_COUNT = 0;
static uint8_t ack_msg_flag = 0;

// disables all sentences except for RMC and GGA, set to update once every position fix
static uint8_t cmd1[] = "$PMTK314,0,1,0,1,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0*28\r\n";
// set baud rate to 57600
static uint8_t cmd2[] = "$PMTK251,57600*2C\r\n";
// set update rate to 10hz
static uint8_t cmd3[] = "$PMTK220,100*2F\r\n";

// won't return until timeout, error, or intialized. sends commands, and listens for acknowledgements from the gps before sending the next command
GPS_STATE GPS_INIT()
{
    uint32_t tick = HAL_GetTick();
    if (gps_receive(receiver_ring.buffer) != HAL_OK)
    {
        gps_state = ERR_INIT_OUTPUT_HAL;
        return gps_state;
    }

    while (gps_state != INITIALIZED)
    {
        // timeout set to 5 seconds
        if ((HAL_GetTick() - tick) >= GPS_INIT_TIMEOUT_MS)
        {
            return gps_state;
        }
        switch (gps_state)
        {
        case STARTING_UP:
            uninitialized_parser(&parser_ring);
            if ((ack_msg_flag & MSG_STARTUP) == MSG_STARTUP)
            {
                if (gps_send_cmd_dma(cmd1, sizeof(cmd1) - 1) != HAL_OK)
                {
                    gps_state = ERR_INIT_OUTPUT_HAL;
                    continue;
                }

                ack_msg_flag &= ~(MSG_STARTUP);
                gps_state = SENT_OUTPUT_COMMAND;
                continue;
            }
            continue;
        case SENT_OUTPUT_COMMAND:
            uninitialized_parser(&parser_ring);
            if ((ack_msg_flag & ACK_1) == ACK_1)
            {
                if (HAL_UART_AbortReceive(&huart3) != HAL_OK)
                {
                    gps_state = ERR_INIT_BAUD_HAL;
                    continue;
                }
                if (gps_send_cmd_dma(cmd2, sizeof(cmd2) - 1) != HAL_OK)
                {
                    gps_state = ERR_INIT_BAUD_HAL;
                    continue;
                }
                gps_state = SENDING_BAUD_COMMAND;
                ack_msg_flag &= ~(ACK_1);
                continue;
            }
            else if ((ack_msg_flag & NACK0) == NACK0)
            {
                gps_state = ERR_INIT_OUTPUT_ACK0;
                continue;
            }
            else if ((ack_msg_flag & NACK1) == NACK1)
            {
                gps_state = ERR_INIT_OUTPUT_ACK1;
                continue;
            }
            else if ((ack_msg_flag & NACK2) == NACK2)
            {
                gps_state = ERR_INIT_OUTPUT_ACK2;
                continue;
            }
            continue;

        case SENDING_BAUD_COMMAND:
            continue;

        case SENT_BAUD_COMMAND:
            if (gps_receive(receiver_ring.buffer) != HAL_OK)
            {
                gps_state = ERR_INIT_BAUD_HAL;
                continue;
            }
            HAL_Delay(50);
            if (gps_send_cmd_dma(cmd3, sizeof(cmd3) - 1) != HAL_OK)
            {
                gps_state = ERR_INIT_HZ_HAL;
                continue;
            }
            gps_state = SENT_HZ_COMMAND;
            continue;

        case SENT_HZ_COMMAND:
            uninitialized_parser(&parser_ring);
            if ((ack_msg_flag & ACK_3) == ACK_3)
            {
                gps_state = INITIALIZED;
                continue;
            }
            else if ((ack_msg_flag & NACK0) == NACK0)
            {
                gps_state = ERR_INIT_HZ_ACK0;
                continue;
            }
            else if ((ack_msg_flag & NACK1) == NACK1)
            {
                gps_state = ERR_INIT_HZ_ACK1;
                continue;
            }
            else if ((ack_msg_flag & NACK2) == NACK2)
            {
                gps_state = ERR_INIT_HZ_ACK2;
                continue;
            }
            else if ((ack_msg_flag & NACK3) == NACK3)
            {
                gps_state = ERR_INIT_HZ_ACK3;
                continue;
            }
            continue;

        default:
            return gps_state;
        }
    }
    return gps_state;
}

// the only time we care about this callback is when we are changing the baud rate.
void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
    /* Prevent unused argument(s) compilation warning */
    UNUSED(huart);
    if (huart == &huart3)
    {
        if (gps_state == SENDING_BAUD_COMMAND)
        {
            change_baud(huart);
            // just-in-case measures. i am ensuring that no garbage/stale bytes get parsed. not strictly necessary, but you never know.
            reset_init_parser();
            receiver_ring.tail = 0;
            parser_ring.tail = parser_ring.head;
            gps_state = SENT_BAUD_COMMAND;
        }
    }
}

void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
    if (huart == &huart3)
    {

        receiver_ring.head = Size & (RECEIVE_BUFFER_SIZE - 1);

        // copy into parser ring buffer

        while (receiver_ring.tail != receiver_ring.head)
        {
            uint16_t receiver_read_next = (receiver_ring.tail + 1) & (RECEIVE_BUFFER_SIZE - 1);
            uint16_t parser_write_next = (parser_ring.head + 1) & (PARSER_BUFFER_SIZE - 1);

            // handle full parser ring, reject newest
            if (parser_write_next != parser_ring.tail)
            {
                receiver_pop(&parser_ring, &receiver_ring, parser_write_next, receiver_read_next);
            }
            else
            {
                parser_overrun++;
                receiver_ring.tail = receiver_read_next;
            }
        }
    }
}

// will listen for gps acknowledgement, and set the appropriate flag corresponding to what the gps said
void uninitialized_parser(volatile PARSE_GPS_RING *parser_ring)
{
    static char RESPONSE[18] = {0};
    static char ACKB1[11] = {'P', 'M', 'T', 'K', '0', '0', '1', ',', '3', '1', '4'};
    static char ACKB2[11] = {'P', 'M', 'T', 'K', '0', '0', '1', ',', '2', '5', '1'};
    static char ACKB3[11] = {'P', 'M', 'T', 'K', '0', '0', '1', ',', '2', '2', '0'};
    static char MSGB[7] = {'P', 'M', 'T', 'K', '0', '1', '0'};

    while (parser_ring->tail != parser_ring->head)
    {
        uint16_t read_next = (parser_ring->tail + 1) & (PARSER_BUFFER_SIZE - 1);

        switch (init_parser_state)
        {
        case IDLE:
            if (parser_ring->buffer[parser_ring->tail] == 'P')
            {
                parser_pop(parser_ring, RESPONSE, (uint8_t *)&RESPONSE_COUNT, read_next);
                init_parser_state = UNKNOWN_RESPONSE_IP;
                continue;
            }
            else
            {
                parser_ring->tail = read_next;
                continue;
            }
        case UNKNOWN_RESPONSE_IP:

            parser_pop(parser_ring, RESPONSE, (uint8_t *)&RESPONSE_COUNT, read_next);
            if ((RESPONSE[RESPONSE_COUNT - 1] != 'M') && (RESPONSE_COUNT == 2))
            {
                reset_init_parser();
                continue;
            }

            if (RESPONSE_COUNT == 11)
            {
                if (memcmp(RESPONSE, ACKB1, 11) == 0)
                {
                    init_parser_state = ACK1;
                }
                else if (memcmp(RESPONSE, ACKB2, 11) == 0)
                {
                    init_parser_state = ACK2;
                }
                else if (memcmp(RESPONSE, ACKB3, 11) == 0)
                {
                    init_parser_state = ACK3;
                }
                else if (memcmp(RESPONSE, MSGB, 7) == 0)
                {
                    init_parser_state = MSG;
                }
                else
                {
                    reset_init_parser();
                }
            }

            continue;

        case ACK1:

            parser_pop(parser_ring, RESPONSE, (uint8_t *)&RESPONSE_COUNT, read_next);
            if (RESPONSE_COUNT == 18)
            {
                if (RESPONSE[12] == '3')
                {
                    reset_init_parser();
                    ack_msg_flag |= ACK_1;
                }
                else if (RESPONSE[12] == '2')
                {
                    reset_init_parser();
                    ack_msg_flag |= NACK2;
                }
                else if (RESPONSE[12] == '1')
                {
                    reset_init_parser();
                    ack_msg_flag |= NACK1;
                }
                else
                {
                    reset_init_parser();
                    ack_msg_flag |= NACK0;
                }

                continue;
            }

            continue;

        case ACK2:

            parser_pop(parser_ring, RESPONSE, (uint8_t *)&RESPONSE_COUNT, read_next);
            if (RESPONSE_COUNT == 18)
            {
                if (RESPONSE[12] == '3')
                {
                    reset_init_parser();
                    ack_msg_flag |= ACK_2;
                }
                else if (RESPONSE[12] == '2')
                {
                    reset_init_parser();
                    ack_msg_flag |= NACK2;
                }
                else if (RESPONSE[12] == '1')
                {
                    reset_init_parser();
                    ack_msg_flag |= NACK1;
                }
                else
                {
                    reset_init_parser();
                    ack_msg_flag |= NACK0;
                }
            }

            continue;

        case ACK3:
            parser_pop(parser_ring, RESPONSE, (uint8_t *)&RESPONSE_COUNT, read_next);
            if (RESPONSE_COUNT == 18)
            {
                if (RESPONSE[12] == '3')
                {
                    reset_init_parser();
                    ack_msg_flag |= ACK_3;
                }
                else if (RESPONSE[12] == '2')
                {
                    reset_init_parser();
                    ack_msg_flag |= NACK2;
                }
                else if (RESPONSE[12] == '1')
                {
                    reset_init_parser();
                    ack_msg_flag |= NACK1;
                }
                else
                {
                    reset_init_parser();
                    ack_msg_flag |= NACK0;
                }
            }

            continue;
        case MSG:
            parser_pop(parser_ring, RESPONSE, (uint8_t *)&RESPONSE_COUNT, read_next);
            if (RESPONSE_COUNT == 16)
            {
                if (RESPONSE[10] == '0')
                {
                    reset_init_parser();
                }
                else
                {
                    ack_msg_flag |= MSG_STARTUP;
                    reset_init_parser();
                }
            }

            continue;
        }
    }
}

// parser that actually parses after initialization. works as sentences come in; does not depend on a complete sentence being present

void initialized_parser(volatile PARSE_GPS_RING *parser_ring, GPS_t *gps_t)
{

    static uint8_t field_count = 1;
    static uint8_t XOR_checksum = 0;

    static char identifier_buffer[6];
    static uint8_t identifier_count = 0;

    static char utc_buffer[11];
    utc_buffer[10] = '\0'; // utc field has 10 characters plus one for null terminator
    static uint8_t utc_count = 0;

    static char latitude_buffer[10];
    latitude_buffer[9] = '\0'; // lat field has 9 characters plus one for null terminator
    static uint8_t latitude_count = 0;

    static char longitude_buffer[11];
    longitude_buffer[10] = '\0'; // long field has 10 characters plus one for null terminator
    static uint8_t longitude_count = 0;

    static char checksum_buffer[3];
    checksum_buffer[2] = '\0';         // 8-bit hex plus null terminator
    static uint8_t checksum_field = 0; // flag to see if we are in the checksum
    static uint8_t checksum_count = 0;

    static char msl[11] = {'\0'};
    static uint8_t msl_count = 0;

    static char speed[11] = {'\0'};
    static char course[11] = {'\0'}; // these buffers are 10 digits because im assuming that these fields wont be longer than 10 digits. initialized all to null terminator, because you don't know where the string will end
    static uint8_t speed_count = 0;
    static uint8_t course_count = 0;
    static uint8_t set_speed = 0;  // flag to determine if we have measured the speed over ground yet
    static uint8_t set_course = 0; // same as above, but for course

    while (parser_ring->tail != parser_ring->head)
    {

        // handle wrap around
        uint16_t read_next = (parser_ring->tail + 1) & (PARSER_BUFFER_SIZE - 1);
        switch (parser_state)
        {
        case PARSER_IDLE:
            // $ beginning of nmea sentence. if we get this, we know we are receiving a sentence. set state to unknown sentence
            if (parser_ring->buffer[parser_ring->tail] == '$')
            {
                parser_pop(parser_ring, identifier_buffer, &identifier_count, read_next);
                parser_state = PARSER_UNKNOWN_SENTENCE_IP;
                continue;
            }
            else
            {
                parser_ring->tail = read_next;
                continue; // this branch occurs when an unsupported sentence comes through. we still want tail to match head though, to show we have read the buffer.
            }

        case PARSER_UNKNOWN_SENTENCE_IP:
            XOR_checksum ^= parser_ring->buffer[parser_ring->tail];
            parser_pop(parser_ring, identifier_buffer, &identifier_count, read_next);
            if (identifier_count == 6) // we have parsed through the entire identification field. check it now, to see which sentence is being parsed.
            {
                // check first letter of the actual sentence. $gpG or $gpR. that determines the nmea packet currently being parsed
                if (identifier_buffer[4] == 'G')
                {
                    parser_state = PARSER_GGA;
                    identifier_count = 0; // reset back to zero, so that the next identifier field would be inputted properly
                    continue;
                }
                else if (identifier_buffer[4] == 'M')
                {
                    parser_state = PARSER_RMC;
                    identifier_count = 0;
                    continue;
                }
                else
                {
                    // un supported sentence. set back to idle, it will go through the branch where nothing happens. also, reset checksum to zero.
                    parser_state = PARSER_IDLE;
                    XOR_checksum = 0;
                    identifier_count = 0;
                    continue;
                }
            }
            continue;

        case PARSER_GGA:
            if (parser_ring->buffer[parser_ring->tail] == ',')
            {
                field_count++;
                XOR_checksum ^= parser_ring->buffer[parser_ring->tail];
                parser_ring->tail = read_next;
                continue;
            }

            if (field_count == 2) // utc_time_field
            {
                XOR_checksum ^= parser_ring->buffer[parser_ring->tail];
                parser_pop(parser_ring, utc_buffer, &utc_count, read_next);
                if (utc_count == 10)
                {
                    gps_t->time = strtod(utc_buffer, NULL);
                    utc_count = 0;
                }
                continue;
            }

            if (field_count == 3) // latitude field
            {
                XOR_checksum ^= parser_ring->buffer[parser_ring->tail];
                parser_pop(parser_ring, latitude_buffer, &latitude_count, read_next);
                if (latitude_count == 9)
                {
                    gps_t->latitude = strtod(latitude_buffer, NULL);
                    latitude_count = 0;
                }
                continue;
            }

            if (field_count == 4) // N_S indicator
            {
                gps_t->N_S = parser_ring->buffer[parser_ring->tail];
                XOR_checksum ^= parser_ring->buffer[parser_ring->tail];
                parser_ring->tail = read_next;
                continue;
            }

            if (field_count == 5) // longitude
            {
                XOR_checksum ^= parser_ring->buffer[parser_ring->tail];
                parser_pop(parser_ring, longitude_buffer, &longitude_count, read_next);
                if (longitude_count == 10)
                {
                    gps_t->longitude = strtod(longitude_buffer, NULL);
                    longitude_count = 0;
                }
                continue;
            }

            if (field_count == 6) // E_W indicator
            {
                gps_t->E_W = parser_ring->buffer[parser_ring->tail];
                XOR_checksum ^= parser_ring->buffer[parser_ring->tail];
                parser_ring->tail = read_next;
                continue;
            }

            if (field_count == 7) // position fix indicator
            {
                char fix[2];
                fix[1] = '\0';
                fix[0] = parser_ring->buffer[parser_ring->tail];
                XOR_checksum ^= parser_ring->buffer[parser_ring->tail];
                gps_t->fix = atoi(fix);
                parser_ring->tail = read_next;
                continue;
            }

            // altitude field
            if (field_count == 10)
            {
                if (msl_count < 10)
                {
                    XOR_checksum ^= parser_ring->buffer[parser_ring->tail];
                    parser_pop(parser_ring, msl, &msl_count, read_next);
                    continue;
                }

                XOR_checksum ^= parser_ring->buffer[parser_ring->tail];
                parser_ring->tail = read_next;
                continue;
            }

            // in the next field, so we know altitude info is all filled in. this is also the units field.
            if (field_count == 11)
            {
                gps_t->msl = strtod(msl, NULL);
                gps_t->msl_units = parser_ring->buffer[parser_ring->tail];
                msl_count = 0;
                memset(msl, '\0', sizeof(msl));
                XOR_checksum ^= parser_ring->buffer[parser_ring->tail];
                parser_ring->tail = read_next;
                continue;
            }

            if (parser_ring->buffer[parser_ring->tail] == '*')
            {
                checksum_field = 1;
                parser_ring->tail = read_next;
                continue;
            }

            if (checksum_field == 1)
            {

                parser_pop(parser_ring, checksum_buffer, &checksum_count, read_next);
                if (checksum_count == 2)
                {
                    uint32_t checksum = strtoul(checksum_buffer, NULL, 16);
                    if (checksum == XOR_checksum)
                    {
                        gps_t->checksum_equal = 1;
                    }
                    else
                    {
                        gps_t->checksum_equal = 0;
                    }

                    checksum_count = 0;
                    checksum_field = 0;
                }
                continue;
            }

            if (parser_ring->buffer[parser_ring->tail] == '\n') // the end of the sentence
            {
                parser_state = PARSER_IDLE;
                XOR_checksum = 0;
                parser_ring->tail = read_next;
                field_count = 1;
                utc_count = 0;
                latitude_count = 0;
                longitude_count = 0;
                checksum_count = 0;
                msl_count = 0;
                continue;
            }

            // if it is NONE of the fields we care about, augment tail anyways because we read from the buffer. we still need to be checksumming.
            XOR_checksum ^= parser_ring->buffer[parser_ring->tail];
            parser_ring->tail = read_next;
            continue;

        case PARSER_RMC:
            if (parser_ring->buffer[parser_ring->tail] == ',')
            {
                field_count++;
                XOR_checksum ^= parser_ring->buffer[parser_ring->tail];
                parser_ring->tail = read_next;
                continue;
            }

            if ((field_count == 8)) // speed over ground. variable length field, cannot rely on known-width buffers. so, we will only fill the info into the gps_t struct when we are in the NEXT field, since that way we know we have all the digits the gps has outputted for this field.
            {
                if (speed_count < 10)
                {
                    XOR_checksum ^= parser_ring->buffer[parser_ring->tail];
                    parser_pop(parser_ring, speed, &speed_count, read_next);
                    continue;
                }

                XOR_checksum ^= parser_ring->buffer[parser_ring->tail];
                parser_ring->tail = read_next;
                continue;
            }

            if ((field_count == 9) && (set_speed == 0)) // when we are in this field, we know all the speed info is filled in, so we can put it into gps_t struct now
            {
                gps_t->speed = strtod(speed, NULL);
                speed_count = 0;
                memset(speed, '\0', sizeof(speed));
                set_speed = 1;
                XOR_checksum ^= parser_ring->buffer[parser_ring->tail];
                parser_pop(parser_ring, course, &course_count, read_next);
                continue;
            }
            else if ((field_count == 9) && (set_speed == 1))
            {
                if (course_count < 10)
                {
                    XOR_checksum ^= parser_ring->buffer[parser_ring->tail];
                    parser_pop(parser_ring, course, &course_count, read_next);
                    continue;
                }

                XOR_checksum ^= parser_ring->buffer[parser_ring->tail];
                parser_ring->tail = read_next;
                continue;
            }

            if ((field_count == 10) && (set_course == 0)) // when we are in this field, we know all the course info is filled in, so we can put it into gps_t struct now
            {
                gps_t->course = strtod(course, NULL);
                course_count = 0;
                memset(course, '\0', sizeof(course));
                set_course = 1;
                XOR_checksum ^= parser_ring->buffer[parser_ring->tail];
                parser_ring->tail = read_next;
                continue;
            }

            if (parser_ring->buffer[parser_ring->tail] == '*')
            {
                checksum_field = 1;
                parser_ring->tail = read_next;
                continue;
            }

            if (checksum_field == 1)
            {

                parser_pop(parser_ring, checksum_buffer, &checksum_count, read_next);
                if (checksum_count == 2)
                {
                    uint32_t checksum = strtoul(checksum_buffer, NULL, 16);
                    if (checksum == XOR_checksum)
                    {
                        gps_t->checksum_equal = 1;
                    }
                    else
                    {
                        gps_t->checksum_equal = 0;
                    }

                    checksum_count = 0;
                    checksum_field = 0;
                }
                continue;
            }

            if (parser_ring->buffer[parser_ring->tail] == '\n') // the end of the sentence
            {
                parser_state = PARSER_IDLE;
                XOR_checksum = 0;
                set_course = 0;
                set_speed = 0;
                checksum_count = 0;
                parser_ring->tail = read_next;
                field_count = 1;
                continue;
            }

            // if it is NONE of the fields we care about, augment tail anyways because we read from the buffer. we still need to be checksumming.
            XOR_checksum ^= parser_ring->buffer[parser_ring->tail];
            parser_ring->tail = read_next;
            continue;
        }
    }
}

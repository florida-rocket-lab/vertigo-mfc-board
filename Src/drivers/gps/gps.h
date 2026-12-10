#ifndef _GPS_H
#define _GPS_H

#include <stdio.h>
#include "stm32h7xx_hal.h"

#define RECEIVE_BUFFER_SIZE 512
#define PARSER_BUFFER_SIZE 512
#define MSG_STARTUP 0x01
#define ACK_1 0x02
#define ACK_2 0x04
#define ACK_3 0x08
#define NACK0 0x10
#define NACK1 0x20
#define NACK2 0x40
#define NACK3 0x80
#define CLK 75000000U
#define BAUD 57600U
#define GPS_INIT_TIMEOUT_MS 5000

#define BRR(_CLK_, _BAUD_) (((_CLK_) + ((_BAUD_) / 2)) / (_BAUD_))

extern UART_HandleTypeDef huart3;

typedef struct
{
    uint16_t head;
    uint16_t tail;
    uint8_t buffer[RECEIVE_BUFFER_SIZE];
} RECEIVE_GPS_RING;

typedef struct
{
    uint16_t head;
    uint16_t tail;
    uint8_t buffer[PARSER_BUFFER_SIZE];
} PARSE_GPS_RING;

typedef struct
{
    double time;
    double latitude;
    char N_S;
    double longitude;
    char E_W;
    uint8_t fix;
    double msl;
    char msl_units;
    uint8_t checksum_equal;
    double course;
    double speed;
} GPS_t;

typedef enum
{
    STARTING_UP,
    ERR_NO_STARTUP,
    SENT_OUTPUT_COMMAND,
    ERR_INIT_OUTPUT_HAL,
    ERR_INIT_OUTPUT_ACK0,
    ERR_INIT_OUTPUT_ACK1,
    ERR_INIT_OUTPUT_ACK2,
    SENDING_BAUD_COMMAND,
    ERR_INIT_BAUD_HAL,
    SENT_BAUD_COMMAND,
    BAUD_FAILED,
    ERR_INIT_BAUD_ACK0,
    ERR_INIT_BAUD_ACK1,
    ERR_INIT_BAUD_ACK2,
    ERR_INIT_BAUD_ACK3,
    SENT_HZ_COMMAND,
    ERR_INIT_HZ_HAL,
    ERR_INIT_HZ_ACK0,
    ERR_INIT_HZ_ACK1,
    ERR_INIT_HZ_ACK2,
    ERR_INIT_HZ_ACK3,
    ERR,
    INITIALIZED
} GPS_STATE;

typedef enum
{
    PARSER_IDLE,
    PARSER_UNKNOWN_SENTENCE_IP,
    PARSER_GGA,
    PARSER_RMC
} PARSER_STATE;

typedef enum
{
    IDLE,
    UNKNOWN_RESPONSE_IP,
    ACK1,
    ACK2,
    ACK3,
    MSG
} INIT_PARSER_STATE;

// send PMTK NMEA command to gps, used for configuration.
// the first arg is a buffer containing the command (max length of 255 bytes)
// the second arg is the length of the command

HAL_StatusTypeDef gps_send_cmd_dma(uint8_t *cmd, uint8_t length);

// buffer to store received sentence. DMA will be in circular mode, with an interrupt whenever it is idle (suggesting the GPS's burst is finished)
HAL_StatusTypeDef gps_receive(volatile uint8_t *rx);

GPS_STATE GPS_INIT();

void initialized_parser(volatile PARSE_GPS_RING *parser_ring, GPS_t *gps_t);
void uninitialized_parser(volatile PARSE_GPS_RING *parser_ring);

void parser_pop(volatile PARSE_GPS_RING *parser_ring, char *buff, uint8_t *counter, uint16_t read_next);
void receiver_pop(volatile PARSE_GPS_RING *parser_ring, volatile RECEIVE_GPS_RING *receiver_ring, uint16_t write_next, uint16_t read_next);
void change_baud(UART_HandleTypeDef *huart);
void reset_init_parser();

void print_gps(GPS_t *gps_t);

#endif
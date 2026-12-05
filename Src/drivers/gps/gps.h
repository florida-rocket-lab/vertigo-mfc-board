#include "stm32h7xx_hal.h"

#define RECEIVE_BUFFER_SIZE 512
#define PARSER_BUFFER_SIZE 512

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
    uint8_t checksum_equal;
    double course;
    double speed;
} GPS_t;

typedef enum
{
    PREINIT,
    SENT_OUTPUT_COMMAND,
    SENDING_BAUD_COMMAND,
    SENT_BAUD_COMMAND,
    CHANGED_UART_BAUD,
    SENT_HZ_COMMAND,
    ERR_INIT_OUTPUT_HAL,
    ERR_INIT_OUTPUT_ACK,
    ERR_INIT_BAUD_HAL,
    ERR_INIT_CHANGED_UART,
    ERR_INIT_HZ,
    ERR_INIT_HZ_HAL,
    ERR_INIT_HZ_ACK,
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

// send PMTK NMEA command to gps, used for configuration.
// the first arg is a buffer containing the command (max length of 255 bytes)
// the second arg is the length of the command

HAL_StatusTypeDef gps_send_cmd_dma(uint8_t *cmd, uint8_t length);

// buffer to store received sentence. DMA will be in circular mode, with an interrupt whenever it is idle (suggesting the GPS's burst is finished)
HAL_StatusTypeDef gps_receive(volatile uint8_t *rx);

GPS_STATE GPS_INIT();

void initialized_parser(volatile PARSE_GPS_RING *parser_ring, GPS_t *gps_t);
void uninitialized_parser(volatile PARSE_GPS_RING *parser_ring);

void print_gps(GPS_t *gps_t);
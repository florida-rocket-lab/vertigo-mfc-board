#include "gps.h"

volatile RECEIVE_GPS_RING receiver_ring = {0, 0, {0}};
volatile PARSE_GPS_RING parser_ring = {0, 0, {0}};
volatile GPS_STATE gps_state = 0;

// pop from parser ring, push to whatever field static buffer we're in
void parser_pop(volatile PARSE_GPS_RING *parser_ring, char *buff, uint8_t *counter, uint16_t read_next)
{
    *(buff + (*counter)) = parser_ring->buffer[parser_ring->tail];
    (*counter)++;
    parser_ring->tail = read_next;
}

void receiver_pop(volatile PARSE_GPS_RING *parser_ring, volatile RECEIVE_GPS_RING *receiver_ring, uint16_t write_next, uint16_t read_next)
{
    parser_ring->buffer[parser_ring->head] = receiver_ring->buffer[receiver_ring->tail];
    parser_ring->head = write_next;
    receiver_ring->tail = read_next;
}

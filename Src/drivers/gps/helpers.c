#include "gps.h"

volatile RECEIVE_GPS_RING receiver_ring = {0, 0, {0}};
volatile PARSE_GPS_RING parser_ring = {0, 0, {0}};
volatile GPS_STATE gps_state = 0;
extern volatile INIT_PARSER_STATE init_parser_state;
extern volatile uint8_t RESPONSE_COUNT;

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

void print_gps(GPS_t *gps_t)
{
    printf("State: %d\n", gps_state);
    printf("Time: %lf\n", gps_t->time);
    printf("Latitude: %lf %c\n", gps_t->latitude, gps_t->N_S);
    printf("Longitude: %lf %c\n", gps_t->longitude, gps_t->E_W);
    printf("Fix: %d\n", gps_t->fix);
    printf("Altitude: %lf %c\n", gps_t->msl, gps_t->msl_units);
    printf("Checksum equal: %d\n", gps_t->checksum_equal);
    printf("Course: %lf\n", gps_t->course);
    printf("Speed: %lf\n", gps_t->speed);
}

HAL_StatusTypeDef gps_send_cmd_dma(uint8_t *cmd, uint8_t length)
{
    return HAL_UART_Transmit_DMA(&huart3, cmd, length);
}

HAL_StatusTypeDef gps_receive(volatile uint8_t *rx)
{
    return HAL_UARTEx_ReceiveToIdle_DMA(&huart3, (uint8_t *)rx, RECEIVE_BUFFER_SIZE);
}

void change_baud(UART_HandleTypeDef *huart)
{
    // disable usart, write into brr to change baudrate, then reenable usart.
    huart->Instance->CR1 &= ~(USART_CR1_UE);
    huart->Instance->BRR = BRR(CLK, BAUD);
    huart->Instance->CR1 |= USART_CR1_UE;
}

void reset_init_parser()
{
    RESPONSE_COUNT = 0;
    init_parser_state = IDLE;
}

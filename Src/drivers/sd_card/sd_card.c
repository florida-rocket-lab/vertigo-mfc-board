#include "sd_card.h"
#include "fatfs.h"
#include "usb_device.h"
#include "usbd_cdc_if.h"
#include <stdio.h>
#include <string.h>

void SD_FatFsTest(void)
{
    FRESULT result;
    FIL file;
    UINT bytes_written;
    UINT bytes_read;

    char write_buffer[] = "Hello from STM32H750!\r\n";
    char read_buffer[128] = {0};

    // Mount filesystem
    result = f_mount(&SDFatFS, SDPath, 1);

    printf("Mount result: %d\r\n", result);
    HAL_Delay(100);

    if (result != FR_OK)
        return;

    // Create test file
    result = f_open(&file, "0:/sd_test.txt",
                    FA_CREATE_ALWAYS | FA_WRITE);

    printf("Open result: %d\r\n", result);
    HAL_Delay(100);

    if (result != FR_OK)
        return;

    // Write to file
    result = f_write(&file, write_buffer,
                     strlen(write_buffer),
                     &bytes_written);

    printf("Write result: %d\r\n", result);
    HAL_Delay(100);

    printf("Bytes written: %u\r\n", bytes_written);
    HAL_Delay(100);

    result = f_close(&file);

    printf("Close result: %d\r\n", result);
    HAL_Delay(100);

    // Reopen file for reading
    result = f_open(&file, "0:/sd_test.txt", FA_READ);

    printf("Read open result: %d\r\n", result);
    HAL_Delay(100);

    if (result != FR_OK)
        return;

    result = f_read(&file, read_buffer,
                    sizeof(read_buffer) - 1,
                    &bytes_read);

    printf("Read result: %d\r\n", result);
    HAL_Delay(100);

    printf("Bytes read: %u\r\n", bytes_read);
    HAL_Delay(100);

    printf("File contents: %s\r\n", read_buffer);
    HAL_Delay(100);

    result = f_close(&file);

    printf("Close result: %d\r\n", result);
    HAL_Delay(100);

    printf("Test completed\r\n");
}
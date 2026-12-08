#include "sd_card.h"

uint8_t DISK_FULL = 0;
FRESULT SD_Init()
{
    return f_mount(&SDFatFS, SDPath, 1);
}

// will always open a file. if it doesn't exist, it will create one. length is the size of the filename string, minus the null terminator.
FRESULT SD_OpenFile(FIL *file, char *filename, uint8_t length)
{
    char buff[4 + length];
    buff[0] = '0';
    buff[1] = ':';
    buff[2] = '/';
    buff[4] = '\0';
    strncat(buff, filename, length);
    return f_open(file, buff, FA_OPEN_ALWAYS | FA_READ | FA_WRITE);
}

// reads from a file
FRESULT SD_ReadFile(FIL *file, void *buff, UINT btr, UINT *br)
{
    return f_read(file, buff, btr, br);
}

// writes to a file
int SD_WriteFile(FIL *file, const void *buff, UINT btw, UINT *bw)
{
    FRESULT res = f_write(file, buff, btw, bw);
    if (res != FR_OK)
    {
        return -1;
    }
    else
    {
        if (*bw < btw)
        {
            DISK_FULL = 1;
        }
        return 0;
    }
}

FRESULT SD_CloseFile(FIL *file)
{
    return f_close(file);
}

// read and write pointer are the SAME POINTER. so if you write to a file, and want to read some of its contents, you need to change the pointer to where you want to start reading from
FRESULT SD_SetPointer(FIL *file, FSIZE_t ofs)
{
    return f_lseek(file, ofs);
}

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
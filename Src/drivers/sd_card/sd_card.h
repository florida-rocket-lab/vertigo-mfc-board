#ifndef _SD_CARD_H
#define _SD_CARD_H

#include "fatfs.h"
#include "usb_device.h"
#include "usbd_cdc_if.h"
#include <stdio.h>
#include <string.h>
void SD_FatFsTest();

FRESULT SD_Init();
FRESULT SD_OpenFile(FIL *file, char *filename, uint8_t length);
FRESULT SD_ReadFile(FIL *file, void *buff, UINT btr, UINT *br);
int SD_WriteFile(FIL *file, const void *buff, UINT btw, UINT *bw);
FRESULT SD_CloseFile(FIL *file);
FRESULT SD_SetPointer(FIL *file, FSIZE_t ofs);

#endif
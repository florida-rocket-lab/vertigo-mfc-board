#ifndef SCHEDULER_H
#define SCHEDULER_H

#include "tasks.h"
#include "stm32h7xx_hal.h"
#include <stdio.h>

void do_task(void);

void scheduler_init(void);

void run_scheduler(void);

#endif
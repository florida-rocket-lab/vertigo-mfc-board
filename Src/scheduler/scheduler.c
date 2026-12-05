#ifndef SCHEDULER_C
#define SCHEDULER_C

#include "scheduler.h"

void do_task(void) {
    return;
}

void scheduler_init(void) {
    init_tasks();
    for (int i = 0; i < MAX_TASKS; i++) {
        add_task(do_task, 1000, i); 
    }
}

void run_scheduler(void) {
    for (int i = 0; i < MAX_TASKS; i++) {
        struct task_block *task = get_task(i);
        if (task != NULL && task->state == TASK_READY) {
            int curr_time = HAL_GetTick();
            bool task_runnable = (curr_time - task->prev_run_time) >= task->scheduled_run_time;
            if (task_runnable) {
                task->state = TASK_RUNNING;
                task->task_func(NULL);
                task->prev_run_time = HAL_GetTick(); 
                printf("Task %d finished executing at time %ld\n", i, task->prev_run_time);
                task->state = TASK_READY; 
            }
        }
    }
}

#endif
#ifndef TASKS_C
#define TASKS_C

#include "tasks.h"

struct task_block tasks[MAX_TASKS];

void init_tasks(void) {
    for (int i = 0; i < MAX_TASKS; i++) {
        tasks[i].state = NULL_TASK;
        tasks[i].prev_run_time = 0;
        tasks[i].scheduled_run_time = 0;
        tasks[i].task_func = NULL;
    }
}

bool add_task(void (*task_func)(), int scheduled_run_time, int task_id) {
    if (task_func == NULL || scheduled_run_time <= 0 || task_id < 0 || task_id >= MAX_TASKS) {
        return false;
    }
    if (tasks[task_id].state != NULL_TASK) {
        return false;
    }
    tasks[task_id].task_func = task_func;
    tasks[task_id].scheduled_run_time = scheduled_run_time;
    tasks[task_id].state = TASK_READY;
    return true;
}

bool remove_task(int task_id) {
    if (task_id < 0 || task_id >= MAX_TASKS) {
        return false;
    }
    if (tasks[task_id].state == NULL_TASK) {
        return false;
    }
    tasks[task_id].state = NULL_TASK;
    tasks[task_id].prev_run_time = 0;
    tasks[task_id].scheduled_run_time = 0;
    tasks[task_id].task_func = NULL;
    return true;
}

bool set_task_state(int task_id, enum task_state new_state) {
    if (task_id < 0 || task_id >= MAX_TASKS) {
        return false;
    }
    if (tasks[task_id].state == NULL_TASK) {
        return false;
    }
    tasks[task_id].state = new_state;
    return true;
}

struct task_block *get_task(int task_id) {
    if (task_id < 0 || task_id >= MAX_TASKS) {
        return NULL;
    }
    if (tasks[task_id].state == NULL_TASK) {
        return NULL;
    }
    return &tasks[task_id];
}

#endif
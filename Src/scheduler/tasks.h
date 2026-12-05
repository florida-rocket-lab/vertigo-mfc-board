#ifndef TASKS_H
#define TASKS_H

#include <stdbool.h>
#include <stddef.h>

#define MAX_TASKS 10

enum task_state {
    TASK_READY = 0,
    TASK_RUNNING = 1,
    TASK_BLOCKED = 2,
    NULL_TASK = 3,
    TASK_OFF = 4
};

struct task_block {
    long prev_run_time;
    int scheduled_run_time;
    void (*task_func)();
    enum task_state state;
};

extern struct task_block tasks[MAX_TASKS];

void init_tasks(void);

bool add_task(void (*task_func)(), int scheduled_run_time, int task_id);

bool remove_task(int task_id);

bool set_task_state(int task_id, enum task_state new_state);

struct task_block *get_task(int task_id);

#endif
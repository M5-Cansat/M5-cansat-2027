
#ifndef MOTOR_MANAGER_H
#define MOTOR_MANAGER_H


#include <stdint.h>

void Motor_Manager_Init(void);
void Motor_Manager_Stop(void);
void Motor_Manager_Execute(uint8_t accion);

#endif


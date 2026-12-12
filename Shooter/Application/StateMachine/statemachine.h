#ifndef _STATE_MACHINE_H_
#define _STATE_MACHINE_H_

/* 主状态类型（rc_state_t / shoot_state_t / system_state_t）和 extern state
 * 统一在 system.h 里定义；本头文件只保留状态机的接口。 */
#include "system.h"

void StateInit(void);
void StateUpdate(void);
void Protect_Judge(void);

#endif

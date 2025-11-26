#ifndef BLE_SERVER_TASK_H
#define BLE_SERVER_TASK_H

#include "app_context.h"

/**
 * @brief Start the BLE GATT server task
 * 
 * Initializes NimBLE stack, creates GATT service with command and status
 * characteristics, and starts advertising "MIPIRobot" device.
 * 
 * @param ctx Application context containing queues for command routing
 */
void ble_server_task_start(app_context_t *ctx);

/**
 * @brief Stop the BLE GATT server task
 * 
 * Stops advertising, disconnects clients, and deinitializes NimBLE stack.
 */
void ble_server_task_stop(void);

#endif // BLE_SERVER_TASK_H

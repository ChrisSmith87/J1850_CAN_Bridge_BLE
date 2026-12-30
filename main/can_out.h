/* CAN output through the ESP32's TWAI controller and the board's TCAN334G. */
#pragma once
#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

enum { CAN_SLOTS = 9 };     /* one per CAN ID, 0x600-0x608 */

void can_out_init(void);
/* Never blocks. False if this slot's previous frame is still waiting (nobody acknowledges) or the bus is off. */
bool can_out_send(int slot, uint32_t id, const uint8_t data[8]);
/* Call regularly: restarts the controller after bus-off. */
void can_out_service(void);
bool can_out_healthy(void);
uint32_t can_out_sent(void);
uint32_t can_out_failed(void);
void can_out_print_status(void);

#ifdef __cplusplus
}
#endif

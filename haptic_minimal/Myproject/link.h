#ifndef ROBOT_LINK_H
#define ROBOT_LINK_H
#include "controller.h"
#include <stddef.h>
typedef bool (*LinkSend)(const char *frame); /* Copy entire string into a bounded TX queue. */
typedef struct {
    char rx[128], pending_cmd[20];
    size_t used;
    bool dropping, connected, pending, link_fault_seen;
    uint32_t session, last_seq, pending_seq, telemetry_seq;
} RobotLink;
uint16_t link_crc(const uint8_t *data,size_t length);
void link_init(RobotLink *l,uint32_t boot_session_seed);
void link_byte(RobotLink *l,Controller *c,uint32_t now,uint8_t byte,LinkSend send);
void link_after_step(RobotLink *l,Controller *c,LinkSend send);
void link_overflow(RobotLink *l,Controller *c);
void link_telemetry(RobotLink *l,Controller *c,uint32_t now,LinkSend send);
#endif

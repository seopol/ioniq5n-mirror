#pragma once
struct twai_message_t {};
constexpr int TWAI_STATE_RUNNING=1;
struct twai_status_info_t {int state=TWAI_STATE_RUNNING;unsigned tx_failed_count=0;};
extern bool autoBusOk;
inline int twai_get_status_info(twai_status_info_t *s){s->state=autoBusOk?TWAI_STATE_RUNNING:0;s->tx_failed_count=0;return 0;}

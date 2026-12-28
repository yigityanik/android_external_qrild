// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define VOICE_MAX_CALLS 8

struct voice_call {
    int id;
    int state;
    bool is_mt;
    bool is_mpty;
    bool is_voice;
    int als;
    int num_pres;
    char number[84];
};

struct voice_callbacks {
    void (*call_state_changed)(int slot);
    void (*on_ussd)(int slot, int mode, const char *msg);
};

int voice_init(const struct voice_callbacks *cb, int num_slots);
int voice_get_calls(int slot, struct voice_call *out, int max_calls);
int voice_dial(int slot, const char *number, bool emergency);
int voice_answer(int slot);
int voice_hangup(int slot, int call_id);
int voice_reject(int slot);
int voice_hangup_waiting_or_bg(int slot);
int voice_hangup_fg_resume_bg(int slot);
int voice_switch_calls(int slot);
int voice_separate(int slot, int call_id);
int voice_conference(int slot);
int voice_send_dtmf(int slot, const char *digits);
int voice_start_dtmf(int slot, char digit);
int voice_stop_dtmf(int slot);
int voice_send_ussd(int slot, const char *ussd);
int voice_cancel_ussd(int slot);
int voice_get_last_fail_cause(int slot);
void voice_set_mute(int slot, bool mute);
bool voice_get_mute(int slot);

#ifdef __cplusplus
}
#endif

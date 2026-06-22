#pragma once
#ifdef __cplusplus
#include <mutex>
#endif

#include "zf_common_headfile.hpp"
#include <cstdint>

// C-compatible ring types.
typedef enum
{
    RING_NONE = 0,
    RING_LEFT,
    RING_RIGHT,
} ring_types;

typedef enum
{
    Ring_state1,
    Ring_state2,
    Ring_state3,
    Ring_state4,
    Ring_state5,
    Ring_state6,
    Ring_state7,
    Ring_state8,
    Ring_state9,
} ring_state;

// Ring state data.
typedef struct 
{
    ring_state state;
    ring_types type;
    uint8 phase_counter;
    float sum_zangle;
    uint8 last_high;
    uint32 time_counter;
    uint8 flag;
    uint16 start_x;
    uint16 start_y;
    uint16 Lpt;
    uint16 Lpt_Found;
    uint16 Lpt_x;
    uint16 Lpt_y;
    uint16 patch_Lpt;
    uint16 patch_Lpt_x;
    uint16 patch_Lpt_y;    
    float  patch_ux;
    float  patch_uy;
    uint8  patch_active; 
    uint16 patch_Lpt_r;
    uint16 patch_Lpt_r_x;
    uint16 patch_Lpt_r_y;
    float  patch_ux_r;
    float  patch_uy_r;
    uint8  patch_active_r;

} RingState;

#ifdef __cplusplus
extern "C" {
#endif
extern int time_flag;
extern RingState ring_ctrl;
extern float ring_force_L;
extern float ring_force_R;
int check_boundary_monotone(uint16_t pts[][2], int num);
void check_ring(void);
void run_ring(void);
void ring_entry_control(float *force_l, float *force_r);
#ifdef __cplusplus
}
#endif

#ifdef __cplusplus
extern std::mutex frame_mutex;
#endif

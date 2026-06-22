#include "tuoluo.hpp"
#include "motor.hpp"
#include "close_loop.hpp"
#include "encoder.hpp"
#include <math.h>
#define START_TIME_LIMIT 400  //软起动时常

int target_a_L;
int target_a_R;
//速度环
float err_speed = 0;
float out_L = 0,out_R = 0;
float err_sum = 0;

//方向环
float expect_gyro = 0;
float correct_L = 0;
float Out_angle =0 ;
float gyro_out = 0;
float speed_target = 90;
float target_angle = 0;      // 目标绝对角度
bool  angle_ctrl_enable = false;
static float direction_return_err[4] = {0};
static float direction_loop_err[4] = {0};
static float direction_loop_err_sum = 0;
static bool direction_loop_sync_pending = false;

/* 电压11.2～11.4*/
static int soft_start_time=0;
//1-速度环
struct PID pid_left_speed = {1.5,5,0,0,0,0};
struct PID pid_right_speed = {1.5,5,0,0,0,0};

//2-循迹
struct PID pid_motor_run = {0.333,0,1.19,0.73,0,0.5};//{1.5,0,0.8,0.55,0,0.5}/{0.5,0,2,0.55,0,0.5}

struct PID pid_gyro = {0.18,0,0,0,0,0};

struct PID pid_angle = {6,0,0,0,0,0};

//角速度环
int out_gyro = 0;

float d1 = 0.1;

// 根据赛道可见行数、横向偏差和偏差变化率动态调整目标速度。
// base_speed: 基础目标速度；err_position: 已滤波的视觉偏差；white_rows: 每行白点数。
float adaptive_speed_target(float base_speed, float err_position, uint32 white_rows[], int row_count)
{
	// 跨帧状态：速度因子用于平滑输出，上一帧偏差用于判断偏差变化率。
	static float speed_factor_filt = 1.0f;
	static float last_err_position = 0.0f;

	if(row_count <= 0) return base_speed;

	int visible_rows = 0;
	int gap_rows = 0;

	// 从近端向远端统计有效行，允许少量断行，避免单行噪声导致误判。
	for(int i = row_count - 1; i >= 0; i--)
	{
		if(white_rows[i] > 37)
		{
			visible_rows++;
			gap_rows = 0;
		}
		else
		{
			gap_rows++;
			if(gap_rows >= 3) break;
		}
	}

	float visible_ratio = visible_rows / (float)row_count;
	if(visible_ratio > 1.0f) visible_ratio = 1.0f;
	if(visible_ratio < 0.0f) visible_ratio = 0.0f;

	// 可见距离决定基础速度因子；偏差越大、偏差变化越快，速度越保守。
	float speed_factor = 0.75f + 0.35f * visible_ratio;
	float abs_err = fabsf(err_position);

	if(abs_err > 35.0f)      speed_factor *= 0.75f;
	else if(abs_err > 25.0f) speed_factor *= 0.85f;
	else if(abs_err > 15.0f) speed_factor *= 0.95f;

	float err_diff = fabsf(err_position - last_err_position);
	last_err_position = err_position;

	if(err_diff > 20.0f)      speed_factor *= 0.85f;
	else if(err_diff > 12.0f) speed_factor *= 0.92f;

	if(speed_factor > 1.10f) speed_factor = 1.10f;
	if(speed_factor < 0.70f) speed_factor = 0.70f;

	// 一阶低通滤波，filter_k 越大响应越快、速度波动也越明显。
	float filter_k = (speed_factor < speed_factor_filt) ? 0.25f : 0.35f;
	speed_factor_filt = (1.0f - filter_k) * speed_factor_filt + filter_k * speed_factor;

	return base_speed * speed_factor_filt;
}

//摄像头采集位置->方向环->电机差速
void direction_return(float err_position)
{
	// Sync one frame to suppress the D kick after forced ring entry.
	if(direction_loop_sync_pending)
	{
		direction_loop_sync_pending = false;
		direction_return_err[0] = err_position;
		direction_return_err[1] = err_position;
		err_sum = 0;
	}
	else
	{
		direction_return_err[1] = direction_return_err[0];
		direction_return_err[0] = err_position;
	}
	err_sum += err_position;

	//P D
	expect_gyro =  pid_motor_run.Kp *  direction_return_err[0]
		         + pid_motor_run.Kd * (direction_return_err[0] - direction_return_err[1]);

	if(expect_gyro >= 1500){expect_gyro = 1500;}
	if(expect_gyro <= -1500){expect_gyro = -1500;}
        
}


void direction_loop(float err_position)
{
	// Sync one frame to suppress the D kick after forced ring entry.
	if(direction_loop_sync_pending)
	{
		direction_loop_sync_pending = false;
		direction_loop_err[0] = err_position;
		direction_loop_err[1] = err_position;
		direction_loop_err_sum = 0;
	}
	else
	{
		direction_loop_err[1] = direction_loop_err[0];
		direction_loop_err[0] = err_position;
	}
	direction_loop_err_sum += err_position;

	//P D
	correct_L =  (pid_motor_run.Kp *  direction_loop_err[0]+ pid_motor_run.Kd * (direction_loop_err[0] - direction_loop_err[1])- d1 * avl_gyro_z);

	if(correct_L >= 200){correct_L = 200;}
	if(correct_L <= -200){correct_L = -200;}
        
}

void direction_loop_sync_next(void)
{
	direction_loop_sync_pending = true;
}

void direction_loop_reset(void)
{
	for(int i = 0; i < 4; i++)
	{
		direction_return_err[i] = 0;
		direction_loop_err[i] = 0;
	}
	direction_loop_err_sum = 0;
	err_sum = 0;
	expect_gyro = 0;
	correct_L = 0;
	direction_loop_sync_pending = false;
}


//软起动
void soft_start(float target_adjusted)//软起动函数
{	target_a_L= target_adjusted + correct_L + ring_force_L;
	target_a_R= target_adjusted - correct_L + ring_force_R;
	soft_start_time++;
	if (soft_start_time>START_TIME_LIMIT)
	{
	soft_start_time=START_TIME_LIMIT;
	
	
	}
	if (!speed_control_enable)
	{
		soft_start_time=0;
	}
	target_a_L*=((float)soft_start_time/START_TIME_LIMIT);
	target_a_R*=((float)soft_start_time/START_TIME_LIMIT);
}

//角速度环
void gyro_loop(void)
{
    static float  err_gyro;//dec=0;
    static float  direction_err2[2]={0};

	err_gyro = expect_gyro - avl_gyro_z;
	direction_err2[1] = direction_err2[0];
	direction_err2[0] = err_gyro;
	
	correct_L=  pid_motor_run.Kp_gyro *  direction_err2[0]
		      + pid_motor_run.Kd_gyro * (direction_err2[0] - direction_err2[1]); 	

	if(correct_L >= 200) {correct_L = 200;}
	if(correct_L <= -200){correct_L = -200;}
   
}

void loop_speed_LR(int16 speed_L_t,int16 speed_R_t) 
{
	static int16 err_speed_L_last = 0,err_speed_L = 0;
	static float dec_speed_loop_L = 0;
	static int16 err_speed_R_last = 0,err_speed_R = 0;
	static float dec_speed_loop_R = 0;
	
	
	err_speed_L_last = err_speed_L;
	err_speed_L = speed_L_t - speed_L;
	
	// ============ 2026-05-15 移除积分限幅 ============//
	dec_speed_loop_L =  pid_left_speed.Kp * (err_speed_L - err_speed_L_last)
									  + pid_left_speed.Ki *  err_speed_L;

	
	if(dec_speed_loop_L > 1000 ){dec_speed_loop_L = 1000; }
	if(dec_speed_loop_L < -1000){dec_speed_loop_L = -1000;}
	
	
	out_L += dec_speed_loop_L;

	
	err_speed_R_last = err_speed_R;
	err_speed_R = speed_R_t - speed_R;
	
	// ============ 2026-05-15 移除积分限幅 ============//
	dec_speed_loop_R =  pid_right_speed.Kp * (err_speed_R - err_speed_R_last)
									  + pid_right_speed.Ki *  err_speed_R;

	
	if(dec_speed_loop_R > 1000 ){dec_speed_loop_R = 1000; }
	if(dec_speed_loop_R < -1000){dec_speed_loop_R = -1000;}
	
	
	out_R += dec_speed_loop_R;
	
    if(out_L > 8000 ){out_L = 8000; }
	if(out_L < -8000){out_L = -8000;}
	if(out_R > 8000 ){out_R = 8000; }
	if(out_R < -8000){out_R = -8000;}
}


// 调用一次 -> 从当前位置转 delta_deg 度
void set_relative_angle(float delta_deg)
{
    target_angle = angle + delta_deg;   // 当前角度 + 增量，不清零
    angle_ctrl_enable = true;
}

void angle_loop(void)
{
	static float err_angle = 0;
    static float  direction_err[2] = {0};

	err_angle = target_angle - angle;
	direction_err[1] = direction_err[0];
	direction_err[0] = err_angle;

	Out_angle = pid_angle.Kp * direction_err[0] 
	            + pid_angle.Kd * (direction_err[0] - direction_err[1]);

	if(Out_angle >= 9000){Out_angle = 9000;}
	if(Out_angle <= -9000){Out_angle = -9000;}

}

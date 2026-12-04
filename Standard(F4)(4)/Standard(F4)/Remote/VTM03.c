#include "VTM03.h"

#define VTM_Mid_Value 1024

#define Chassis_Mag_Factor 400.0f  /* 键盘前后左右基础速度(不按 Shift) */
#define Chassis_Shift_Factor 1.5f  /* 长按 Shift 时的加速倍率，按需修改 */
/* 键盘速度量一阶低通滤波系数 alpha，范围 0~1：
   越大响应越快(越接近阶跃)，越小越平滑。
   需根据 VTM 数据的接收频率调整(频率越高可适当减小)。 */
#define Chassis_Mag_Filter_Coeff 0.04f

static bool VTM_Data_Init(VTM_Data_t *data)
{
    if (data != NULL)
    {
        data->rc_ch0 = 0;
        data->rc_ch1 = 0;
        data->rc_ch2 = 0;
        data->rc_ch3 = 0;
        data->rc_s1 = 0;
        data->rc_stop = false;
        data->rc_left_key = false;
        data->rc_right_key = false;
        data->rc_trigger = false;
        data->rc_pause_button = 0;
        data->mouse_x = 0;
        data->mouse_y = 0;
        data->mouse_left = false;
        data->mouse_right = false;
        data->mouse_mid = false;
        data->kb_w = false;
        data->kb_s = false;
        data->kb_a = false;
        data->kb_d = false;
        data->kb_shift = false;
        data->kb_ctrl = false;
        data->kb_q = false;
        data->kb_e = false;
        data->kb_r = false;
        data->kb_f = false;
        data->kb_g = false;
        data->kb_z = false;
        data->kb_x = false;
        data->kb_c = false;
        data->kb_v = false;
        data->kb_b = false;
        return true;
    }
    else
        return false;
}

static bool VTM_Data_Flag_Init(VTM_Data_Flag_t *flag)
{
    if (flag == NULL)
        return false;
    flag->rc_stop_flag = false;
    flag->rc_left_key_flag = false;
    flag->rc_right_key_flag = false;
    flag->rc_trigger_flag = false;
    flag->mouse_left_flag = false;
    flag->mouse_right_flag = false;
    flag->mouse_mid_flag = false;
    flag->kb_w_flag = false;
    flag->kb_s_flag = false;
    flag->kb_a_flag = false;
    flag->kb_d_flag = false;
    flag->kb_shift_flag = false;
    flag->kb_ctrl_flag = false;
    flag->kb_q_flag = false;
    flag->kb_e_flag = false;
    flag->kb_r_flag = false;
    flag->kb_f_flag = false;
    flag->kb_g_flag = false;
    flag->kb_z_flag = false;
    flag->kb_x_flag = false;
    flag->kb_c_flag = false;
    flag->kb_v_flag = false;
    flag->kb_b_flag = false;
    return true;
}

static bool VTM_Data_LastStatus_Init(VTM_Data_LastStatus_t *last_status)
{
    if (last_status == NULL)
        return false;
    last_status->last_rc_stop_status = false;
    last_status->last_rc_left_key_status = false;
    last_status->last_rc_right_key_status = false;
    last_status->last_rc_trigger_status = false;
    last_status->last_mouse_left_status = false;
    last_status->last_mouse_right_status = false;
    last_status->last_mouse_mid_status = false;
    last_status->last_kb_w_status = false;
    last_status->last_kb_s_status = false;
    last_status->last_kb_a_status = false;
    last_status->last_kb_d_status = false;
    last_status->last_kb_shift_status = false;
    last_status->last_kb_ctrl_status = false;
    last_status->last_kb_q_status = false;
    last_status->last_kb_e_status = false;
    last_status->last_kb_r_status = false;
    last_status->last_kb_f_status = false;
    last_status->last_kb_g_status = false;
    last_status->last_kb_z_status = false;
    last_status->last_kb_x_status = false;
    last_status->last_kb_c_status = false;
    last_status->last_kb_v_status = false;
    last_status->last_kb_b_status = false;
    return true;
}

static bool Chassis_Mag_Init(Chassis_Mag *mag)
{
    if (!mag)
        return false;
    mag->wmag = mag->xmag = mag->ymag = 0.0f;
    return true;
}

static bool Chassis_Mag_Filter_Init(Chassis_Mag_Filter *filter)
{
    if (!filter)
        return false;
    filter->x = filter->y = filter->w = 0.0f;
    return true;
}

bool VTM_Handle_Init(VTM_Handle_t *vt)
{
    if (!vt)
        return false;

    if (!VTM_Data_Init(&vt->data) || !VTM_Data_LastStatus_Init(&vt->data_last_status) ||
        !VTM_Data_Flag_Init(&vt->data_flag) || !Chassis_Mag_Init(&vt->mag) ||
        !Chassis_Mag_Filter_Init(&vt->mag_filter))
    {
        return false;
    }
    else
    {
        return true;
    }
}

static inline void flag_process(bool status, bool *last_status, bool *flag)
{
    if (status == true && *last_status == false)
    {
        *flag = !*flag;
        *last_status = true;
    }
    else if (status == false && *last_status == true)
    {
        *last_status = false;
    }
    else
    {
        return;
    }
}

bool VTM_Data_Flag_Process(VTM_Handle_t *vt)
{
    if (vt == NULL)
        return false;
    flag_process(vt->data.rc_stop, &vt->data_last_status.last_rc_stop_status, &vt->data_flag.rc_stop_flag);
    flag_process(vt->data.rc_left_key, &vt->data_last_status.last_rc_left_key_status, &vt->data_flag.rc_left_key_flag);
    flag_process(vt->data.rc_right_key, &vt->data_last_status.last_rc_right_key_status, &vt->data_flag.rc_right_key_flag);
    flag_process(vt->data.rc_trigger, &vt->data_last_status.last_rc_trigger_status, &vt->data_flag.rc_trigger_flag);
    flag_process(vt->data.mouse_left, &vt->data_last_status.last_mouse_left_status, &vt->data_flag.mouse_left_flag);
    flag_process(vt->data.mouse_right, &vt->data_last_status.last_mouse_right_status, &vt->data_flag.mouse_right_flag);
    flag_process(vt->data.mouse_mid, &vt->data_last_status.last_mouse_mid_status, &vt->data_flag.mouse_mid_flag);
    flag_process(vt->data.kb_w, &vt->data_last_status.last_kb_w_status, &vt->data_flag.kb_w_flag);
    flag_process(vt->data.kb_s, &vt->data_last_status.last_kb_s_status, &vt->data_flag.kb_s_flag);
    flag_process(vt->data.kb_a, &vt->data_last_status.last_kb_a_status, &vt->data_flag.kb_a_flag);
    flag_process(vt->data.kb_d, &vt->data_last_status.last_kb_d_status, &vt->data_flag.kb_d_flag);
    flag_process(vt->data.kb_shift, &vt->data_last_status.last_kb_shift_status, &vt->data_flag.kb_shift_flag);
    flag_process(vt->data.kb_ctrl, &vt->data_last_status.last_kb_ctrl_status, &vt->data_flag.kb_ctrl_flag);
    flag_process(vt->data.kb_q, &vt->data_last_status.last_kb_q_status, &vt->data_flag.kb_q_flag);
    flag_process(vt->data.kb_e, &vt->data_last_status.last_kb_e_status, &vt->data_flag.kb_e_flag);
    flag_process(vt->data.kb_r, &vt->data_last_status.last_kb_r_status, &vt->data_flag.kb_r_flag);
    flag_process(vt->data.kb_f, &vt->data_last_status.last_kb_f_status, &vt->data_flag.kb_f_flag);
    flag_process(vt->data.kb_g, &vt->data_last_status.last_kb_g_status, &vt->data_flag.kb_g_flag);
    flag_process(vt->data.kb_z, &vt->data_last_status.last_kb_z_status, &vt->data_flag.kb_z_flag);
    flag_process(vt->data.kb_x, &vt->data_last_status.last_kb_x_status, &vt->data_flag.kb_x_flag);
    flag_process(vt->data.kb_c, &vt->data_last_status.last_kb_c_status, &vt->data_flag.kb_c_flag);
    flag_process(vt->data.kb_v, &vt->data_last_status.last_kb_v_status, &vt->data_flag.kb_v_flag);
    flag_process(vt->data.kb_b, &vt->data_last_status.last_kb_b_status, &vt->data_flag.kb_b_flag);
    return true;
}

/*遥控器数据解析*/
bool VTM_Data_Process(VTM_Data_t *data, uint8_t *vtm_buf)
{
    if (data != NULL)
    {
        data->rc_ch0 = (int16_t)(((vtm_buf[0]) | (vtm_buf[1] << 8)) & 0x07FF) - VTM_Mid_Value;
        data->rc_ch1 = (int16_t)(((vtm_buf[1] >> 3) | (vtm_buf[2] << 5)) & 0x07FF) - VTM_Mid_Value;
        data->rc_ch2 = (int16_t)(((vtm_buf[2] >> 6) | (vtm_buf[3] << 2) | (vtm_buf[4] << 10)) & 0x07FF) - VTM_Mid_Value;
        data->rc_ch3 = (int16_t)(((vtm_buf[4] >> 1) | (vtm_buf[5] << 7)) & 0x07FF) - VTM_Mid_Value;
        data->rc_s1 = (vtm_buf[5] >> 4) & 0x03;
        data->rc_stop = (vtm_buf[5] >> 6) & 0x01;
        data->rc_left_key = (vtm_buf[5] >> 7) & 0x01;
        data->rc_right_key = vtm_buf[6] & 0x01;
        data->rc_pause_button = (int16_t)(((vtm_buf[6] >> 1) | (vtm_buf[7] << 7)) & 0x07FF) - VTM_Mid_Value;
        data->rc_trigger = (vtm_buf[7] >> 4) & 0x01;

        data->mouse_x = (int16_t)(vtm_buf[8] | vtm_buf[9] << 8);
        data->mouse_y = (int16_t)(vtm_buf[10] | vtm_buf[11] << 8);
        data->mouse_left = vtm_buf[12] & 0x03;
        data->mouse_right = (vtm_buf[12] >> 2) & 0x03;
        data->mouse_mid = (vtm_buf[12] >> 4) & 0x03;

        data->kb_w = vtm_buf[13] & 0x01;
        data->kb_s = (vtm_buf[13] >> 1) & 0x01;
        data->kb_a = (vtm_buf[13] >> 2) & 0x01;
        data->kb_d = (vtm_buf[13] >> 3) & 0x01;
        data->kb_shift = (vtm_buf[13] >> 4) & 0x01;
        data->kb_ctrl = (vtm_buf[13] >> 5) & 0x01;
        data->kb_q = (vtm_buf[13] >> 6) & 0x01;
        data->kb_e = (vtm_buf[13] >> 7) & 0x01;
        data->kb_r = vtm_buf[14] & 0x01;
        data->kb_f = (vtm_buf[14] >> 1) & 0x01;
        data->kb_g = (vtm_buf[14] >> 2) & 0x01;
        data->kb_z = (vtm_buf[14] >> 3) & 0x01;
        data->kb_x = (vtm_buf[14] >> 4) & 0x01;
        data->kb_c = (vtm_buf[14] >> 5) & 0x01;
        data->kb_v = (vtm_buf[14] >> 6) & 0x01;
        data->kb_b = (vtm_buf[14] >> 7) & 0x01;
        /**遥控器数据
         *通道0(右侧拨杆水平杆量):-660 - 660
         *通道1(右侧拨杆竖直杆量):-660 - 660
         *通道2(左侧拨杆竖直杆量):-660 - 660
         *通道3(左侧拨杆水平杆量):-660 - 660
         *通道4(左上角滚轮量)    :-660 - 660
         */
        return true;
    }
    else
        return false;
}

/* 一阶低通滤波：out = out_prev + alpha * (target - out_prev) */
static inline float Chassis_Mag_LowPass(float target, float *prev)
{
    float out = *prev + Chassis_Mag_Filter_Coeff * (target - *prev);
    *prev = out;
    return out;
}

static bool Get_Chassis_Mag(VTM_Handle_t *vtm)
{
    if (!vtm)return false;
	
    int8_t w_state, s_state, a_state, d_state, shift_state;

    w_state = vtm->data.kb_w == 1 ? 1 : 0;
    s_state = vtm->data.kb_s == 1 ? -1 : 0;
    a_state = vtm->data.kb_a == 1 ? -1 : 0;
    d_state = vtm->data.kb_d == 1 ? 1 : 0;
    shift_state = vtm->data.kb_shift == 1 ? 1 : 0; /* 长按 Shift 仅加速 */

    float speed_factor = shift_state == 0 ? 1.0f : Chassis_Shift_Factor;

    float target_ymag = (w_state + s_state) * Chassis_Mag_Factor * speed_factor;
    float target_xmag = (a_state + d_state) * Chassis_Mag_Factor * speed_factor;

    /* 键盘某轴无输入时该轴立刻停止，不经过低通滤波 */
    if (target_ymag == 0.0f)
    {
        vtm->mag.ymag = 0.0f;
        vtm->mag_filter.y = 0.0f;
    }
    else
    {
        vtm->mag.ymag = Chassis_Mag_LowPass(target_ymag, &vtm->mag_filter.y);
    }

    if (target_xmag == 0.0f)
    {
        vtm->mag.xmag = 0.0f;
        vtm->mag_filter.x = 0.0f;
    }
    else
    {
        vtm->mag.xmag = Chassis_Mag_LowPass(target_xmag, &vtm->mag_filter.x);
    }

    return true;
}

bool VTM_Recv_Process(VTM_Handle_t *vt, uint8_t *FDCAN_BUF)
{
    if (!vt || !FDCAN_BUF)
        return false;
    if (!VTM_Data_Process(&vt->data, FDCAN_BUF) || !VTM_Data_Flag_Process(vt) || !Get_Chassis_Mag(vt))
    {
        return false;
    }
    else
    {
        true;
    }
    return true;
}

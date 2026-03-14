#include "dmmotor.h"
#include "memory.h"
#include "general_def.h"
#include "user_lib.h"
#include "cmsis_os.h"
#include "string.h"
#include "daemon.h"
#include "stdlib.h"
#include "bsp_log.h"
#include "dm_imu.h"
#include "ins_task.h"
#include "robot_cmd.h"
#include "robot_def.h"
#include "vofa.h"
#include "gimbal.h"
#include "dji_motor.h"

// float shootData[3]= {0};


extern imu_t imu;
extern INS_t INS;

extern DJIMotorInstance *yaw1_motor;

extern float yaw1_motor_zero_position;

extern Chassis_Upload_Data_s chassis_fetch_data;  // 从底盘应用接收的反馈信息信息,底盘功率枪口热量与底盘运动状态等
extern Chassis_Ctrl_Cmd_s chassis_cmd_send;  // 发送给底盘应用的信息,包括控制信息和UI绘制相关

static uint8_t idx;
static DMMotorInstance *dm_motor_instance[DM_MOTOR_CNT];
static osThreadId dm_task_handle[DM_MOTOR_CNT];

//用于重力补偿的拟合函数
// 上部分正弦拟合函数（θ：弧度）对应枪管放下
//τ_upper(θ) = -0.55443236 × sin(θ - (-1.48681688)) + 0.08980941
double  tau_lower(double theta_rad) {
    double mL = -0.55443236;
    double theta0 = -1.48681688;
    double C = 0.08980941;
    return mL * sin(theta_rad - theta0) + C;
}

// 下部分正弦拟合函数（θ：弧度）对应枪管抬起
//τ_lower(θ) = -0.42157359 × sin(θ - 5.30738329) + (-0.37167813)
double tau_upper(double theta_rad) {
    double mL = -0.22157359;
    double theta0 = 4.80738329;//5.30738329
    double C = -0.87167813;
    return mL * sin(theta_rad - theta0) + C;
}

// 全局正弦拟合函数（θ：弧度）只对应重力
//τ_global(θ) = -0.50313777 × sin(θ - 6.73306800) + (-0.87631187)
double tau_global(double theta_rad) {
    double mL = -0.50313777;
    double theta0 = 6.73306800;
    double C = -0.87631187;
    return mL * sin(theta_rad - theta0) + C;
}

/* 两个用于将uint值和float值进行映射的函数,在设定发送值和解析反馈值时使用 */
uint16_t float_to_uint(float x, float x_min, float x_max, uint8_t bits)
{
    float span = x_max - x_min;
    float offset = x_min;
    return (uint16_t)((x - offset) * ((float)((1 << bits) - 1)) / span);
}
float uint_to_float(int x_int, float x_min, float x_max, int bits)
{
    float span = x_max - x_min;
    float offset = x_min;
    return ((float)x_int) * span / ((float)((1 << bits) - 1)) + offset;
}

static void DMMotorSetMode(DMMotor_Mode_e cmd, DMMotorInstance *motor)
{
    memset(motor->motor_can_instace->tx_buff, 0xff, 7);  // 发送电机指令的时候前面7bytes都是0xff
    motor->motor_can_instace->tx_buff[7] = (uint8_t)cmd; // 最后一位是命令id
    CANTransmit(motor->motor_can_instace, 1);
}

static void DMMotorDecode(CANInstance *motor_can)
{
    uint16_t tmp; // 用于暂存解析值,稍后转换成float数据,避免多次创建临时变量
    uint8_t *rxbuff = motor_can->rx_buff;
    DMMotorInstance *motor = (DMMotorInstance *)motor_can->id;
    DM_Motor_Measure_s *measure = &(motor->measure); // 将can实例中保存的id转换成电机实例的指针

    DaemonReload(motor->motor_daemon);

    measure->last_position = measure->position;
    tmp = (uint16_t)((rxbuff[1] << 8) | rxbuff[2]);
    measure->position = uint_to_float(tmp, DM_P_MIN, DM_P_MAX, 16);

    tmp = (uint16_t)((rxbuff[3] << 4) | rxbuff[4] >> 4);
    measure->velocity = uint_to_float(tmp, DM_V_MIN, DM_V_MAX, 12);

    tmp = (uint16_t)(((rxbuff[4] & 0x0f) << 8) | rxbuff[5]);
    measure->torque = uint_to_float(tmp, DM_T_MIN, DM_T_MAX, 12);

    measure->T_Mos = (float)rxbuff[6];
    measure->T_Rotor = (float)rxbuff[7];
}

static void DMMotorLostCallback(void *motor_ptr)
{
}
void DMMotorCaliEncoder(DMMotorInstance *motor)
{
    DMMotorSetMode(DM_CMD_ZERO_POSITION, motor);
    DWT_Delay(0.1);
}
DMMotorInstance *DMMotorInit(Motor_Init_Config_s *config)
{
    DMMotorInstance *motor = (DMMotorInstance *)malloc(sizeof(DMMotorInstance));
    memset(motor, 0, sizeof(DMMotorInstance));
    
    motor->motor_settings = config->controller_setting_init_config;
    PIDInit(&motor->current_PID, &config->controller_param_init_config.current_PID);
    PIDInit(&motor->speed_PID, &config->controller_param_init_config.speed_PID);
    PIDInit(&motor->angle_PID, &config->controller_param_init_config.angle_PID);
    motor->other_angle_feedback_ptr = config->controller_param_init_config.other_angle_feedback_ptr;
    motor->other_speed_feedback_ptr = config->controller_param_init_config.other_speed_feedback_ptr;

    config->can_init_config.can_module_callback = DMMotorDecode;
    config->can_init_config.id = motor;
    motor->motor_can_instace = CANRegister(&config->can_init_config);

    Daemon_Init_Config_s conf = {
        .callback = DMMotorLostCallback,
        .owner_id = motor,
        .reload_count = 10,
    };
    motor->motor_daemon = DaemonRegister(&conf);

    DMMotorEnable(motor);
    DMMotorSetMode(DM_CMD_MOTOR_MODE, motor);
    DWT_Delay(0.1);
    if(config->motor_type==set_zero)
    {
        DMMotorCaliEncoder(motor);
    }
    DWT_Delay(0.1);
    dm_motor_instance[idx++] = motor;
    return motor;
}

void DMMotorSetRef(DMMotorInstance *motor, float ref)
{
    motor->pid_ref = ref;
}

void DMMotorEnable(DMMotorInstance *motor)
{
    motor->stop_flag = MOTOR_ENALBED;
}

void DMMotorStop(DMMotorInstance *motor)//不使用使能模式是因为需要收到反馈
{
    motor->stop_flag = MOTOR_STOP;
}

void DMMotorOuterLoop(DMMotorInstance *motor, Closeloop_Type_e type)
{
    motor->motor_settings.outer_loop_type = type;
}

float reset_imu_data_range(float data)
{
    if (data>180){
        data=data-360;}
    else if (data<-180){
        data=data+360;}
    return data;
}

float pitch_cmd_data_change(float cmd_pitch_data , float pitch_init_imu_data)
{
     // 弧度转角度公式: 角度 = 弧度 * (180 / π)
    const float RAD_TO_DEG = 180.0f / 3.14159265359f;
    float pitch_data = cmd_pitch_data * RAD_TO_DEG;
    pitch_data = reset_imu_data_range(pitch_init_imu_data - pitch_data);
    return pitch_data;
}


float angle_feedback;
float yaw_2_angle_feedback;
float yaw_2_angle_feedback1;
float speed_ref;

//last_set用于拨弹盘电机设置零点标志位
float err_feedback_yaw2_to_yaw1;//大小yaw同时动，大yaw给小yaw的前馈
extern float err_feedback_yaw1_to_yaw2;//小yaw超限，小yaw给大yaw的前馈

uint8_t protect_flag = 0;

//@Todo: 

float forword_sppeed_feedback=0.0f;
float err;
void DMMotorTask(void const *argument)
{
    DMMotorInstance *motor = (DMMotorInstance *)argument;
    DMMotorSetMode(DM_CMD_MOTOR_MODE, motor);
    Motor_Control_Setting_s *setting = &motor->motor_settings;
    DMMotor_Send_s motor_send_mailbox;
    while (1)
    {
        DMMotorSetMode(DM_CMD_MOTOR_MODE, motor);
        // 根据闭环类型选择不同的控制策略
        if(setting->close_loop_type==ANGLE_AND_SPEED_LOOP){
             // 反馈位置+电机速度双环控制模式
            if (setting->angle_feedback_source == MOTOR_FEED ) 
            {
                angle_feedback = yaw1_motor->measure.angle_single_round;
            } 
            else if (setting->angle_feedback_source == BM1088_FEED) 
            {
                angle_feedback = INS.Yaw;
            } 
            else if (setting->angle_feedback_source == IMU_FEED) 
            {
                // 使用IMU的yaw角度作为反馈
                angle_feedback = reset_imu_data_range(imu.yaw);
            }
            if (setting->feedback_reverse_flag == FEEDBACK_DIRECTION_REVERSE)
                angle_feedback *= -1;
                
            // 计算位置环PID输出（期望速度）
            if(setting->outer_loop_type==ANGLE_LOOP){//yaw2   加了反向
                speed_ref=-DMPIDCalculate(&motor->angle_PID, angle_feedback, yaw1_motor_zero_position);
                err_feedback_yaw2_to_yaw1=speed_ref;
                speed_ref+=1.2*chassis_fetch_data.real_wz;
                chassis_fetch_data.real_wz=0;
                speed_ref-=err_feedback_yaw1_to_yaw2;
                err_feedback_yaw1_to_yaw2 = 0.0f;
                yaw_2_angle_feedback=speed_ref;
                yaw_2_angle_feedback1=speed_ref;
                motor_send_mailbox.Kd = 0x500; 
            }

            // 设置位置和速度目标
            motor_send_mailbox.position_des = float_to_uint(0, DM_P_MIN, DM_P_MAX, 16);
            motor_send_mailbox.velocity_des = float_to_uint(speed_ref, DM_V_MIN, DM_V_MAX, 12);
            motor_send_mailbox.torque_des = float_to_uint(0, DM_T_MIN, DM_T_MAX, 12);
            motor_send_mailbox.Kp = 0; 
           
        }

        if(motor->stop_flag == MOTOR_STOP || protect_flag==1) {
            motor_send_mailbox.position_des = float_to_uint(0, DM_P_MIN, DM_P_MAX, 16);
            motor_send_mailbox.velocity_des = float_to_uint(0, DM_V_MIN, DM_V_MAX, 12);
            motor_send_mailbox.torque_des = float_to_uint(0, DM_T_MIN, DM_T_MAX, 12);
            motor_send_mailbox.Kp = 0;
            motor_send_mailbox.Kd = 0;
        }

        motor->motor_can_instace->tx_buff[0] = (uint8_t)(motor_send_mailbox.position_des >> 8);
        motor->motor_can_instace->tx_buff[1] = (uint8_t)(motor_send_mailbox.position_des);
        motor->motor_can_instace->tx_buff[2] = (uint8_t)(motor_send_mailbox.velocity_des >> 4);
        motor->motor_can_instace->tx_buff[3] = (uint8_t)(((motor_send_mailbox.velocity_des & 0xF) << 4) | (motor_send_mailbox.Kp >> 8));
        motor->motor_can_instace->tx_buff[4] = (uint8_t)(motor_send_mailbox.Kp);
        motor->motor_can_instace->tx_buff[5] = (uint8_t)(motor_send_mailbox.Kd >> 4);
        motor->motor_can_instace->tx_buff[6] = (uint8_t)(((motor_send_mailbox.Kd & 0xF) << 4) | (motor_send_mailbox.torque_des >> 8));
        motor->motor_can_instace->tx_buff[7] = (uint8_t)(motor_send_mailbox.torque_des);

        CANTransmit(motor->motor_can_instace,1);
        osDelay(10);
    }
}
void DMMotorControlInit()
{
    char dm_task_name[5] = "dm";
    // 遍历所有电机实例,创建任务
    if (!idx)
        return;
    for (size_t i = 0; i < idx; i++)
    {
        char dm_id_buff[2] = {0};
        __itoa(i, dm_id_buff, 10);
        strcat(dm_task_name, dm_id_buff);
        osThreadDef(dm_task_name, DMMotorTask, osPriorityNormal, 0, 128);
        dm_task_handle[i] = osThreadCreate(osThread(dm_task_name), dm_motor_instance[i]);
    }
}
#include "gimbal.h"
#include "robot_def.h"
#include "dji_motor.h"
#include "ins_task.h"
#include "message_center.h"
#include "general_def.h"

#include "bmi088.h"
#include "dmmotor.h"
#include "vofa.h"
#include "robot_cmd.h"

#include "xrobot_imu_driver.h"

#include "buzzer.h"

extern INS_t INS;
extern ImuData imu_data;

extern float err_feedback_yaw2_to_yaw1;

extern Vision_Recv_s *vision_recv_data; // 视觉接收数据指针,初始化时返回
extern Vision_Send_s vision_send_data;  // 视觉发送数据

extern uint8_t flag_vision_mode;

static attitude_t *gimba_IMU_data; // 云台IMU数据
DJIMotorInstance *yaw1_motor, *pitch_motor;
DMMotorInstance *dmmotor_yaw2;

static Publisher_t *gimbal_pub;                   // 云台应用消息发布者(云台反馈给cmd)
static Subscriber_t *gimbal_sub;                  // cmd控制消息订阅者
static Gimbal_Upload_Data_s gimbal_feedback_data; // 回传给cmd的云台状态信息
static Gimbal_Ctrl_Cmd_s gimbal_cmd_recv;         // 来自cmd的控制信息

static Chassis_Upload_Data_s chassis_real_speed;
static Subscriber_t *chassis_speed_sub; // 底盘反馈信息订阅者

static float yaw_gyro_feedforward = -0.0f;

static float yaw_current_forward_abs = 0.0f;
static float pitch_current_forward_abs = 0.0f;

static float yaw1_current_feedforward = 0.0f;
static float yaw1_speed_feedforward = 0.0f;

static float pitch_current_feedforward = 0.0f;
static float pitch_speed_feedforward = 0.0f;

float yaw1_motor_zero_position = 330.0f;//yaw1电机初始位置

//static float yaw1_begin_angle = 150.0f;

// float shootData[2]= {0};
//static float yaw_current_feedforward = 0.f;
// 定义VOFA+ USART实例
// static USARTInstance *vofa_usart_instance;
BuzzzerInstance* gimbal_motor_alarm;
BuzzzerInstance* imu_alarm;

float begin_xrimu_yaw = 0;
float begin_xrimu_pitch = 0;
float yaw1_aim_angle = 0;
float pitch_aim_angle = 0;

// float cmdData[4]= {0};

float reset_xrimu_data_range(float data) // -180~180
{
    if (data>180){
        data=data-360;}
    else if (data<-180){
        data=data+360;}
    return data;
}
void GimbalInit()

{
    //gimba_IMU_data = INS_Init(); // IMU先初始化,获取姿态数据指针赋给yaw电机的其他数据来源,

    Motor_Init_Config_s yaw1_config = {
        .can_init_config = {
            .can_handle = &hcan1,
            .tx_id = 1,
            .rx_id = 1,
        },  
        .controller_param_init_config = {
            .angle_PID = {
                .Kp = 15, // 10
                .Ki = 8,
                .Kd = 1,
                .Improve = PID_Trapezoid_Intergral | PID_ChangingIntegrationRate | PID_Integral_Limit | PID_OutputFilter | PID_DerivativeFilter,
                .CoefA = 0.5, // 0.5
                .CoefB = 0.6, // 0.6
                .Output_LPF_RC = 0, // 0
                .Derivative_LPF_RC = 0.015, // 0.008 0.01
                .IntegralLimit = 100,
                .MaxOut = 600,
            },
            .speed_PID = {
                .Kp = 100, // 0
                .Ki = 0, // 0
                .Kd = 0,
                .Improve = PID_Integral_Limit | PID_ErrorHandle  ,
                .IntegralLimit = 200,
                .MaxOut = 20000,
            },
            .other_angle_feedback_ptr = &(imu_data.eulr.yaw),
            .other_speed_feedback_ptr=&(imu_data.gyro.z),
            .speed_feedforward_ptr = &yaw1_speed_feedforward,
            .current_feedforward_ptr = &yaw1_current_feedforward,
        },
        .controller_setting_init_config = {
            .angle_feedback_source = OTHER_FEED, 
            .speed_feedback_source = OTHER_FEED,
            .outer_loop_type = ANGLE_LOOP,
            .close_loop_type = ANGLE_AND_SPEED_LOOP,
            .motor_reverse_flag = MOTOR_DIRECTION_NORMAL, 
            .feedforward_flag = SPEED_FEEDFORWARD | CURRENT_FEEDFORWARD,
        },
        .motor_type = GM6020
    };
    yaw1_motor = DJIMotorInit(&yaw1_config);


    Motor_Init_Config_s pitch_config = {
        .can_init_config = {
            .can_handle = &hcan1,
            .tx_id = 2,
            .rx_id = 2,
        },  
        .controller_param_init_config = {
            .angle_PID = {
                .Kp =0.17,//0.45
                .Ki = 0.5,//0.5
                .Kd = 0.001,//0.005
                .CoefA = 0.7,//0.7
                .CoefB = 0.6,//0.6
                .DeadBand = 0,//0
                .Output_LPF_RC = 0.01,//0.01
                .Improve = PID_Trapezoid_Intergral |PID_ChangingIntegrationRate | PID_Integral_Limit| PID_OutputFilter|PID_DerivativeFilter,
                .IntegralLimit =30,//5
                .MaxOut = 1200,//600
            },
            .speed_PID = {
                .Kp=8000,//3500
                .Ki =0,//0
                .Kd =0.0005,//0.0005
                .CoefA =1500,//1500
                .CoefB =2000,//2000
                .Output_LPF_RC = 0.005,//0.005
                .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit  | PID_OutputFilter,
                .IntegralLimit =3000,//3000
                .MaxOut = 20000,//20000
            },
            .other_angle_feedback_ptr = &(imu_data.eulr.pitch),
            .other_speed_feedback_ptr=&(imu_data.gyro.y),
            .speed_feedforward_ptr = &pitch_speed_feedforward,
            .current_feedforward_ptr = &pitch_current_feedforward,
        },
        .controller_setting_init_config = {
            .angle_feedback_source = OTHER_FEED, 
            .speed_feedback_source = OTHER_FEED,
            .outer_loop_type = ANGLE_LOOP,
            .close_loop_type = ANGLE_AND_SPEED_LOOP,
            .motor_reverse_flag = MOTOR_DIRECTION_NORMAL, 
            .feedforward_flag = SPEED_FEEDFORWARD | CURRENT_FEEDFORWARD,
        },
        .motor_type = GM6020
    };
    pitch_motor = DJIMotorInit(&pitch_config);

    //大yaw
    Motor_Init_Config_s dm8006_yaw2={
       .can_init_config ={
         .can_handle = &hcan2,
         .tx_id = 8 ,
         .rx_id = 18
       },
       .controller_param_init_config = {
           .angle_PID = {
                .Kp = 0.18,           // 减小Kp从0.2到0.15
                .Ki = 0.1,              // 保持或减小
                .Kd = 0.006,      // 0.006
                .CoefA = 0.5,          // 0.5
                .CoefB = 0.6,          // 0.6
                .DeadBand = 4,     // 0.005
                .Output_LPF_RC = 0.01, // 0.01
                .Improve = PID_Trapezoid_Intergral | PID_ChangingIntegrationRate | PID_Integral_Limit | PID_OutputFilter | PID_DerivativeFilter,
                .IntegralLimit = 1, // 1
                .MaxOut = 45,      // 600
            },
        },
        .controller_setting_init_config = {
            .angle_feedback_source = MOTOR_FEED,
            .speed_feedback_source = MOTOR_FEED,
            .outer_loop_type = ANGLE_LOOP,          //这里改成前馈计算和使用的标志位了，不是原来的意思，ANGLE_LOOP是被计算反馈，SPEED_LOOP是使用反馈
            .close_loop_type = ANGLE_AND_SPEED_LOOP,
            .motor_reverse_flag = MOTOR_DIRECTION_NORMAL,  
            .feedback_reverse_flag = FEEDBACK_DIRECTION_NORMAL 
        },
        .motor_type = no_set_zero
    };
    dmmotor_yaw2 = DMMotorInit(&dm8006_yaw2);

    BuzzerInit();

    Buzzer_config_s buzzer_config ={
        .alarm_level = ALARM_LEVEL_HIGH, //设置警报等级 同一状态下 高等级的响应
        .loudness=  0.0, //设置响度
        .octave=  OCTAVE_1, // 设置音阶
    };
    gimbal_motor_alarm = BuzzerRegister(&buzzer_config);
    buzzer_config.octave = OCTAVE_8;
    imu_alarm = BuzzerRegister(&buzzer_config);


    gimbal_pub = PubRegister("gimbal_feed", sizeof(Gimbal_Upload_Data_s));
    gimbal_sub = SubRegister("gimbal_cmd", sizeof(Gimbal_Ctrl_Cmd_s));
    chassis_speed_sub = SubRegister("chassis_feed", sizeof(Chassis_Upload_Data_s));

    DJIMotorStop(yaw1_motor);
    DJIMotorStop(pitch_motor);
    DMMotorStop(dmmotor_yaw2);
}

uint8_t cheek_motor_and_imu_online()
{ 
    uint8_t flag = 1;

    if(imu_data.eulr.yaw==0 && imu_data.eulr.roll==0 && imu_data.eulr.pitch==0)
    {
        flag = 0;AlarmSetStatus(imu_alarm, ALARM_ON);
    }
    else if(yaw1_motor->dt==0 || pitch_motor->dt==0 || dmmotor_yaw2->lost_cnt==0)
    {
        flag = 0;AlarmSetStatus(gimbal_motor_alarm, ALARM_ON);
    }
    else
    {
        AlarmSetStatus(gimbal_motor_alarm, ALARM_OFF);AlarmSetStatus(imu_alarm, ALARM_OFF);
    }

    return flag;
}

uint8_t remote_pitch_contral_flage = 0;//pitch映射开启标志位

float err_remote_pitch;

/* 机器人云台控制核心任务,后续考虑只保留IMU控制,不再需要电机的反馈 */
void GimbalTask()
{

    // 获取云台控制数据
    // 后续增加未收到数据的处理
    SubGetMessage(gimbal_sub, &gimbal_cmd_recv);
    SubGetMessage(chassis_speed_sub, &chassis_real_speed);

    // //判断xrimu是否离线
    // while(begin_xrimu_yaw==0 || begin_xrimu_pitch==0)
    // {
    //     begin_xrimu_yaw=imu_data.eulr.yaw;
    //     begin_xrimu_pitch=imu_data.eulr.pitch;
    // }

    // @todo:现在已不再需要电机反馈,实际上可以始终使用IMU的姿态数据来作为云台的反馈,yaw电机的offset只是用来跟随底盘
    // 根据控制模式进行电机反馈切换和过渡,视觉模式在robot_cmd模块就已经设置好,gimbal只看yaw_ref和pitch_ref
    switch (gimbal_cmd_recv.gimbal_mode)
    {
    // 停止
    case GIMBAL_ZERO_FORCE:
        remote_pitch_contral_flage=0;
        DJIMotorStop(yaw1_motor);
        DJIMotorStop(pitch_motor);
        DMMotorStop(dmmotor_yaw2);
        begin_xrimu_yaw=imu_data.eulr.yaw - gimbal_cmd_recv.yaw;
        begin_xrimu_pitch=imu_data.eulr.pitch - gimbal_cmd_recv.pitch;

        yaw1_aim_angle = reset_xrimu_data_range(gimbal_cmd_recv.yaw + begin_xrimu_yaw);
        pitch_aim_angle = reset_xrimu_data_range(gimbal_cmd_recv.pitch + begin_xrimu_pitch);

        //yaw1_speed_feedforward = -err_feedback_yaw2_to_yaw1*50;//大yaw2给小yaw1的前馈

        DJIMotorSetRef(yaw1_motor, yaw1_aim_angle);
        DJIMotorChangeFeed(pitch_motor, ANGLE_LOOP, OTHER_FEED);
        DJIMotorSetRef(pitch_motor, pitch_aim_angle);

        // if(flag_vision_mode==1)//哨兵模式
        // {
        //     DJIMotorChangeFeed(pitch_motor, ANGLE_LOOP, OTHER_FEED);
        //     DJIMotorSetRef(pitch_motor, pitch_aim_angle);
        // }
        // else//非哨兵模式
        // {
        //     DJIMotorChangeFeed(pitch_motor, ANGLE_LOOP, MOTOR_FEED);
        //     DJIMotorSetRef(pitch_motor, gimbal_cmd_recv.pitch);
        // }

        break;

    // 使用陀螺仪的反馈,底盘根据yaw电机的offset跟随云台或视觉模式采用
    case GIMBAL_GYRO_MODE: // 后续只保留此模式
        if(cheek_motor_and_imu_online())
        {
            DJIMotorEnable(yaw1_motor);
            DJIMotorEnable(pitch_motor);
            DMMotorEnable(dmmotor_yaw2);
            // DJIMotorStop(yaw1_motor);
            // DJIMotorStop(pitch_motor);
            // DMMotorStop(dmmotor_yaw2);
        }
        else
        { 
            DJIMotorStop(yaw1_motor);
            DJIMotorStop(pitch_motor);
            DMMotorStop(dmmotor_yaw2);           
        }

        yaw1_aim_angle = reset_xrimu_data_range(gimbal_cmd_recv.yaw + begin_xrimu_yaw);
        pitch_aim_angle = reset_xrimu_data_range(gimbal_cmd_recv.pitch + begin_xrimu_pitch);

        yaw1_speed_feedforward = -err_feedback_yaw2_to_yaw1*60;//大yaw2给小yaw1的前馈

        DJIMotorSetRef(yaw1_motor, yaw1_aim_angle);

        if(flag_vision_mode==1)//哨兵模式
        {   
            DJIMotorChangeFeed(pitch_motor, ANGLE_LOOP, OTHER_FEED);
            DJIMotorSetRef(pitch_motor, pitch_aim_angle);
        }
        else//非哨兵模式
        {
            //遥控器模式（pitch映射靠近时再动，防止运动过猛）
            DJIMotorChangeFeed(pitch_motor, ANGLE_LOOP, MOTOR_FEED);
            err_remote_pitch=gimbal_cmd_recv.pitch - pitch_motor->measure.angle_single_round;
            if(err_remote_pitch<=60.0 && err_remote_pitch>=-60.0)
            {remote_pitch_contral_flage=1;}
            else
            {remote_pitch_contral_flage=0;}

            if(remote_pitch_contral_flage)
            {
                DJIMotorSetRef(pitch_motor, gimbal_cmd_recv.pitch-360.0f);
            }
            else
            {
                DJIMotorSetRef(pitch_motor, pitch_motor->measure.angle_single_round);
            } 
        }
        
        break;
    // 云台自由模式,使用编码器反馈,底盘和云台分离,仅云台旋转,一般用于调整云台姿态(英雄吊射等)/能量机关
    case GIMBAL_FREE_MODE: // 后续删除,或加入云台追地盘的跟随模式(响应速度更快)
        // DJIMotorEnable(yaw1_motor);
        // DJIMotorEnable(pitch_motor);
        // // DMMotorEnable(dmmotor_yaw2);

        // DMMotorStop(dmmotor_yaw2);
        // yaw1_aim_angle = reset_xrimu_data_range(gimbal_cmd_recv.yaw + begin_xrimu_yaw);
        // DJIMotorSetRef(yaw1_motor, yaw1_aim_angle);
        // // pitch_aim_angle = reset_xrimu_data_range(gimbal_cmd_recv.pitch + begin_xrimu_pitch);
        // // DJIMotorSetRef(pitch_motor, pitch_aim_angle); 
        // //遥控器模式
        // DJIMotorSetRef(pitch_motor, gimbal_cmd_recv.pitch);
        break;
    default:
        DMMotorStop(dmmotor_yaw2);
        DJIMotorStop(yaw1_motor);
        DJIMotorStop(pitch_motor);
        break;
    }
    // 在合适的地方添加pitch重力补偿前馈力矩
    // 根据IMU姿态/pitch电机角度反馈计算出当前配重下的重力矩
    // ...

    // 设置反馈数据, 推送给视觉模块 
    gimbal_feedback_data.gimbal_imu_data = *gimba_IMU_data;
    gimbal_feedback_data.yaw_motor_single_round_angle = dmmotor_yaw2->measure.position;
    ////////////////////////////车的朝向

    // 推送消息
    PubPushMessage(gimbal_pub, (void *)&gimbal_feedback_data);
    // vision_send_data.robotPitch=dmmotor_pitch->measure.position;//传电机的pitch位置
    // vision_send_data.robotYaw=INS.Yaw+dmmotor_yaw1->measure.position;//传yaw位置
    ///////////////////////////////////////
    // shootData[0]=dmmotor_pitch->measure.position;
    // shootData[1]=dmmotor_pitch->measure.torque;
    // vofa_justfloat_output(shootData, 2, &huart10);

    // cmdData[0] = yaw1_aim_angle;
    // cmdData[1] = imu_data.eulr.yaw;cmdData[2] = gimbal_cmd_recv.pitch;
    
    // cmdData[3] = imu_data.eulr.pitch;
    // vofa_justfloat_output(cmdData, 4 , &huart7);
}

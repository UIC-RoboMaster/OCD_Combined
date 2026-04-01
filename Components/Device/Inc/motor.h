/**
 * @file motor.h
 * @brief 电机控制模块头文件.
 * @author Gao Xing
 * @date 2025/2/12
 * @version 1.1
 */

#ifndef MOTOR_H
#define MOTOR_H

#include "bsp_can.h"
#include "pid.h"

/**
 * @brief Maximum number of DJI motors.
 */
#define DJI_MOTOR_MAX_CNT 16

/**
 * @brief Maximum number of DM motors.
 */
#define DM_MOTOR_MAX_CNT 6

/**
 * @brief Minimum position value for DM motor.
 */
#define DM_P_MIN (-12.5f)

/**
 * @brief Maximum position value for DM motor.
 */
#define DM_P_MAX 12.5f

/**
 * @brief Minimum velocity value for DM motor.
 */
#define DM_V_MIN (-6.0f)

/**
 * @brief Maximum velocity value for DM motor.
 */
#define DM_V_MAX 6.0f

/**
 * @brief Minimum torque value for DM motor.
 */
#define DM_T_MIN (-15.0f)

/**
 * @brief Maximum torque value for DM motor.
 */
#define DM_T_MAX 15.0f

/**
 * @brief Transform angle for DMJ4310 motor.
 */
#define DMJ4310TransformAngle 14.4f

/**
 * @brief Enum that contains the error status for motor device.
 */
typedef enum
{
	MOTOR_ERROR_NONE = 0x00U,		/*!< No error */
	MOTOR_CAN_OFFLINE = 0x01U,		/*!< CAN transfer failed */
	MOTOR_OVER_TEMPERATURE = 0x02U, /*!< Abnormal motor temperature */
} Motor_Status_e;

/**
 * @brief Enum that contains the closed-loop type for motor control.
 */
typedef enum
{
	OPEN_LOOP = 0x00U,
	VELOCITY_LOOP = 0x01U,
	ANGLE_LOOP = 0x10U,
	ANGLE_AND_VELOCITY_LOOP = 0x11U,
} Motor_ClosedLoop_Type_e;

/**
 * @brief Enum that contains the reverse flag for motor control.
 */
typedef enum
{
	REVERSE_OFF = 0x00U,
	REVERSE_ON = 0x01U,
} Motor_Reverse_Flag_e;

/**
 * @brief Enum that contains the feedback type for motor controller.
 */
typedef enum
{
	ENCODER = 0x01U,
	IMU_PITCH = 0x02U,
	IMU_YAW = 0x03U,
	IMU_ROLL = 0x04U,
	OTHER = 0x05U,
} Motor_Controller_Measure_e;

typedef enum
{
	POWER_CONTROL_DISABLE = 0x00U,
	POWER_CONTROL_ENABLE = 0x01U,
} Motor_PowerCtrl_Flag_e;

/**
 * @brief Enum that contains the type of RMD motor device.
 */
typedef enum
{
	RMD_L9025,
	RMD_MOTOR_TYPE_NUM,
} RMD_Motor_Type_e;

/**
 * @brief Enum that contains the type of DJI motor device.
 */
typedef enum
{
	DJI_GM6020 = 0x01U,
	DJI_M3508 = 0x02U,
	DJI_M2006 = 0x03U,
} DJI_Motor_Type_e;

/**
 * @brief Enum that contains the enable flag for DJI motor.
 */
typedef enum
{
	DJI_DISABLE = 0x00U,
	DJI_ENABLE = 0x01U,
} DJI_Motor_Enable_Flag_e;

/**
 * @brief Enum that contains the mode for DM motor.
 */
typedef enum
{
	DM_START = 0x01U,
	DM_Enable = 0x02U,
	DM_Disable = 0x03U,
	DM_SetZeroPoint = 0x04U,
	DM_ClearError = 0x05U,
} DM_Motor_Mode_e;

/**
 * @brief Enum that contains the type of DM motor device.
 */
typedef enum
{
	DM_J4310 = 0x01U,
} DM_Motor_Type_e;

/**
 * @brief 底盘类型枚举
 */
typedef enum
{
	MECANUM_CHASSIS, /*!< 麦克纳姆轮底盘 */
	STEER_CHASSIS,	 /*!< 舵轮底盘 */
} Chassis_Type_e;

/**
 * @brief 功率控制器参数配置结构体
 */
typedef struct
{
	float lambda;				 /*!< RLS遗忘因子 */
	float p;					 /*!< RLS初始P矩阵对角线值 */
	float k1;					 /*!< 力矩平方项系数 */
	float k2;					 /*!< 角速度平方项系数 */
	float k3;					 /*!< 固有功耗系数 */
	float err_lower;			 /*!< PID误差下限 */
	float err_upper;			 /*!< PID误差上限 */
	Chassis_Type_e chassis_type; /*!< 底盘类型 */
} Motor_PowerCtrl_Config_s;

/**
 * @brief Structure that contains the parameters for motor controller.
 */
#pragma pack(1)
typedef struct
{
	float velocity[PID_PARAMETER_NUM];	/**< Speed PID parameters */
	float angle[PID_PARAMETER_NUM];		/**< Angle PID parameters */
	PID_Improvement_e improve_velocity; /**< Speed PID improvement */
	PID_Improvement_e improve_angle;	/**< Angle PID improvement */
	Motor_PowerCtrl_Config_s power_ctrl_param;
} Motor_Controller_Para_s;
#pragma pack()
/**
 * @brief Structure that contains the instance for motor controller.
 */
typedef struct
{
	float *velocity_feedback_ptr;  /**< Source of velocity feedback */
	float *angle_feedback_ptr;	   /**< Source of angle feedback */
	float target;				   /**< Target value */
	PID_Info_TypeDef pid_velocity; /**< Velocity PID information */
	PID_Info_TypeDef pid_angle;	   /**< Angle PID information */
} Motor_Controller_Instance_s;

/**
 * @brief Structure that contains the configuration for motor control.
 */
typedef struct
{
	Motor_Reverse_Flag_e reverse_flag;				   /**< Reverse flag */
	Motor_ClosedLoop_Type_e closedloop_type;		   /**< Closed-loop type */
	Motor_Controller_Measure_e velocity_feedback_type; /**< Velocity feedback type */
	Motor_Controller_Measure_e angle_feedback_type;	   /**< Angle feedback type */
	Motor_Controller_Para_s controller_para;		   /**< Controller parameters */
	Motor_PowerCtrl_Flag_e power_ctrl_flag;			   /**< Power control flag */
} Motor_Control_Config_s;

/**
 * @brief Structure that contains the measurement data for DJI motor.
 */
typedef struct
{
	bool Initlized_anglesum; /**< Initialization flag for angle sum */
	bool Initlized_angle;	 /**< Initialization flag for angle */

	int16_t current;			   /**< Motor electric current */
	int16_t velocity;			   /**< Motor rotate velocity */
	int16_t encoder;			   /**< Motor encoder angle */
	int16_t last_encoder_anglesum; /**< Previous motor encoder angle sum */
	int16_t last_encoder_angle;	   /**< Previous motor encoder angle */
	float angle_sum;			   /**< Motor angle sum in degree */
	float angle;				   /**< Motor angle in degree */
	uint8_t temperature;		   /**< Motor temperature */
} DJI_Motor_Measure_s;

/**
 * @brief Structure that contains the instance for DJI motor.
 */
typedef struct
{
	CAN_Instance *can_instance;				/**< Pointer to the CAN instance */
	DJI_Motor_Type_e motor_type;			/**< Type of DJI motor */
	DJI_Motor_Measure_s measure;			/**< Measurement data for DJI motor */
	Motor_Controller_Instance_s controller; /**< Motor controller instance */
	Motor_Control_Config_s control_config;	/**< Motor control configuration */
	DJI_Motor_Enable_Flag_e enable_flag;	/**< Enable flag for DJI motor */
	uint8_t group_index;					/**< Group index */
} DJI_Motor_Instance_s;

/**
 * @brief Structure that contains the initialization configuration for DJI motor.
 */
typedef struct
{
	CAN_Init_Config_s can_config;		   /**< CAN initialization configuration */
	Motor_Control_Config_s control_config; /**< Motor control configuration */
	DJI_Motor_Type_e motor_type;		   /**< Type of DJI motor */
} DJI_Motor_Init_Config_s;

/**
 * @brief Structure that contains the measurement data for DM motor.
 */
typedef struct
{
	uint8_t id;				   /**< Motor ID */
	uint8_t error_type;		   /**< Error type */
	float angle;			   /**< Motor angle */
	float velocity;			   /**< Motor velocity */
	float torque;			   /**< Motor torque */
	uint8_t mos_temperature;   /**< MOS temperature */
	uint8_t rotor_temperature; /**< Rotor temperature */
} DM_Motor_Measure_s;

/**
 * @brief Structure that contains the send data for DM motor.
 */
typedef struct
{
	uint16_t position_des; /**< Desired position */
	uint16_t velocity_des; /**< Desired velocity */
	uint16_t torque_des;   /**< Desired torque */
	uint16_t kp_des;	   /**< Desired KP value */
	uint16_t kd_des;	   /**< Desired KD value */
} DM_Motor_Send_s;

/**
 * @brief Structure that contains the MIT configuration for DM motor.
 */
typedef struct
{
	uint16_t position; /**< Position value */
	uint16_t velocity; /**< Velocity value */
	uint16_t torque;   /**< Torque value */
	uint16_t kp;	   /**< KP value */
	uint16_t kd;	   /**< KD value */
} DM_Motor_MIT_Config_s;

/**
 * @brief Structure that contains the instance for DM motor.
 */
typedef struct
{
	bool enable_flag; /**< Enable flag */

	CAN_Instance *can_instance;				/**< Pointer to the CAN instance */
	DM_Motor_Type_e motor_type;				/**< Type of DM motor */
	DM_Motor_Measure_s measure;				/**< Measurement data for DM motor */
	Motor_Controller_Instance_s controller; /**< Motor controller instance */
	Motor_Control_Config_s control_config;	/**< Motor control configuration */
	DM_Motor_MIT_Config_s mit_config;		/**< MIT configuration */
	DM_Motor_Mode_e mode;					/**< Mode of DM motor */
} DM_Motor_Instance_s;

/**
 * @brief Structure that contains the initialization configuration for DM motor.
 */
typedef struct
{
	CAN_Init_Config_s can_config;		   /**< CAN initialization configuration */
	Motor_Control_Config_s control_config; /**< Motor control configuration */
	DM_Motor_Type_e motor_type;			   /**< Type of DM motor */
	DM_Motor_MIT_Config_s mit_config;	   /**< MIT configuration */
} DM_Motor_Init_Config_s;

/**
 * @brief  Initialize a DJI motor instance.
 * @param  config  Pointer to the DJI motor initialization configuration.
 * @retval Pointer to the initialized DJI motor instance.
 */
DJI_Motor_Instance_s *initDJIMotor(DJI_Motor_Init_Config_s *config);

/**
 * @brief  Control DJI motors.
 * @retval None.
 */
void controlDJIMotor(void);

/**
 * @brief  Set the reference value for the DJI motor.
 * @param  motor Pointer to the DJI motor instance.
 * @param  ref   The reference value to set.
 * @retval None.
 */
void setDJIMotorRef(DJI_Motor_Instance_s *motor, float ref);

/**
 * @brief  Change the feedback type for the DJI motor.
 * @param  motor     Pointer to the DJI motor instance.
 * @param  loop      The closed-loop type (VELOCITY_LOOP or ANGLE_LOOP).
 * @param  feedback  The feedback type to set.
 * @retval None.
 */
void changeDJIMotorFeedback(DJI_Motor_Instance_s *motor, Motor_ClosedLoop_Type_e loop, Motor_Controller_Measure_e feedback);

/**
 * @brief  Set the DJI motor enable flag.
 * @param  motor Pointer to the DJI motor instance.
 * @param  flag  The enable flag to set.
 * @retval None.
 */
void setDJIMotorEnableFlag(DJI_Motor_Instance_s *motor, DJI_Motor_Enable_Flag_e flag);

/**
 * @brief  Initialize a DM motor instance.
 * @param  config  Pointer to the DM motor initialization configuration.
 * @retval Pointer to the initialized DM motor instance.
 */
DM_Motor_Instance_s *initDMMotor(DM_Motor_Init_Config_s *config);

/**
 * @brief  Control the DM motor based on the given parameters.
 * @retval None.
 */
void controlDMMotor(void);

/**
 * @brief  Set the reference value for the DM motor.
 * @param  motor Pointer to the DM motor instance.
 * @param  ref   The reference value to set.
 * @retval None.
 */
void setDMMotorRef(DM_Motor_Instance_s *motor, float ref);

/**
 * @brief  Change the feedback type for the DM motor.
 * @param  motor     Pointer to the DM motor instance.
 * @param  loop      The closed-loop type (VELOCITY_LOOP or ANGLE_LOOP).
 * @param  feedback  The feedback type to set.
 * @retval None.
 */
void changeDMMotorFeedback(DM_Motor_Instance_s *motor, Motor_ClosedLoop_Type_e loop, Motor_Controller_Measure_e feedback);

/**
 * @brief  Set the mode for the DM motor.
 * @param  motor Pointer to the DM motor instance.
 * @param  mode  The mode to set.
 * @retval None.
 */
void setDMMotorMode(DM_Motor_Instance_s *motor, DM_Motor_Mode_e mode);

#endif // MOTOR_H

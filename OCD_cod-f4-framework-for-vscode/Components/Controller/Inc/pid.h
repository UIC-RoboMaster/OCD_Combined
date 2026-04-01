/* USER CODE BEGIN Header */
/**
 ******************************************************************************
 * @file           : pid.c
 * @brief          : pid functions
 * @author         : Yan Yuanbin(update by Gao Xing)
 * @date           : 2024/09/23
 * @version        : v1.1
 ******************************************************************************
 * @attention      : To be perfected
 ******************************************************************************
 */
/* USER CODE END Header */

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef CONTROLLER_PID_H
#define CONTROLLER_PID_H

/* Includes ------------------------------------------------------------------*/
#include "config.h"
#include "cmsis_os.h"

/* Exported defines -----------------------------------------------------------*/
/**
 * @brief macro definition of the VAL_LIMIT that restricts the value of the specified variable.
 * @param x: the specified variable
 * @param min: the minimum value of the specified variable
 * @param max: the maximum value of the specified variable
 * @retval none
 */
#define VAL_LIMIT(x, min, max) \
	do                         \
	{                          \
		if ((x) > (max))       \
		{                      \
			(x) = (max);       \
		}                      \
		else if ((x) < (min))  \
		{                      \
			(x) = (min);       \
		}                      \
	} while (0U)

/**
 * @brief macro definition of the number of pid parameters
 */
#ifndef PID_PARAMETER_NUM
#define PID_PARAMETER_NUM 10
#endif

#ifndef abs
#define abs(x) ((x > 0) ? x : -x)
#endif

/* Exported types ------------------------------------------------------------*/
/**
 * @brief typedef enum that contains the Error status for the pid controller.
 */
typedef enum
{
	PID_ERROR_NONE = 0x00U,	 /*!< No error */
	PID_FAILED_INIT = 0x01U, /*!< Initialization failed */
	PID_CALC_NANINF = 0x02U, /*!< Not-a-number (NaN) or infinity is generated */
	PID_Status_NUM,
} PID_Status_e;

/**
 * @brief typedef enum that contains the type for the pid controller.
 */
typedef enum
{
	PID_Type_None = 0x00U, /*!< No Type */
	PID_POSITION = 0x01U,  /*!< position pid */
	PID_VELOCITY = 0x02U,  /*!< velocity pid */
	PID_TYPE_NUM,
} PID_Type_e;

typedef enum pid_Improvement_e
{
	IMPROVE_NONE = 0x00U,
	Derivative_On_Measurement = 0x01U,
	Trapezoid_Intergral = 0x02U,
	// Proportional_On_Measurement = 0b00000100,
	ChangingIntegrationRate = 0x03U,
	DerivativeFilter = 0x04U,
	OutputFilter = 0x05U,
} PID_Improvement_e;

/**
 * @brief typedef structure that contains the information for the pid Error handler.
 */
typedef struct
{
	uint16_t ErrorCount; /*!< Error status judgment count */
	PID_Status_e Status; /*!< Error Status */
} PID_ErrorHandler_Typedef;

/**
 * @brief typedef structure that contains the parameters for the pid controller.
 */
typedef struct
{
	float Kp; /*!< Proportional Gain */
	float Ki; /*!< Integral Gain */
	float Kd; /*!< Derivative Gain */

	float Deadband;		 /*!< Response Dead Zone */
	float limitIntegral; /*!< Integral Limit */
	float limitOutput;	 /*!< Output Limit */

	float CoefA;			 // 变速积分 For Changing Integral
	float CoefB;			 // 变速积分 ITerm = Err*((A-abs(err)+B)/A)  when B<|err|<A+B
	float Output_LPF_RC;	 // 输出滤波器系数 RC = 1/omegac
	float Derivative_LPF_RC; // 微分滤波器系数

} PID_Parameter_Typedef;

/**
 * @brief typedef structure that contains the information for the pid controller.
 */
typedef struct _PID_TypeDef
{
	PID_Type_e type; /*!< type of pid */

	float Target;  /*!< target value */
	float Measure; /*!< measurement value */
	float Last_Measure;
	float Err[3]; /*!< Error;previous Error;previous previous Error */
	float ITerm;  /*!< Integral */
	float Last_ITerm;

	float Pout; /*!< Proportional Output */
	float Iout; /*!< Integral Output */
	float Dout; /*!< Derivative Output */
	float Last_Dout;
	float Output; /*!< PID Output */
	float Last_Output;

	uint32_t DWT_CNT;
	float dt;

	uint8_t Improve;

	PID_Parameter_Typedef param;		   /*!< structure that contains the parameters */
	PID_ErrorHandler_Typedef ERRORHandler; /*!< structure that contains the pid Error handler. */

	/**
	 * @brief pointer for the function that Initializes the pid parameters.
	 * @param pid: pointer to a _PID_TypeDef structure that
	 *         contains the information for the PID controller.
	 * @param para: pointer to a floating-point array that
	 *         contains the parameters for the PID controller.
	 * @retval pid error status
	 */
	PID_Status_e (*PID_Param_Init)(struct _PID_TypeDef *pid, float *para);

	/**
	 * @brief pointer for the function that Clear the pid Calculation.
	 * @param pid: pointer to a _PID_TypeDef structure that
	 *         contains the information for the PID controller.
	 * @retval none
	 */
	void (*PID_Calc_Clear)(struct _PID_TypeDef *pid);

} PID_Info_TypeDef;

/* Exported functions prototypes ---------------------------------------------*/
/**
 * @brief Initializes the PID Controller.
 */
extern void PID_Init(PID_Info_TypeDef *pid, PID_Type_e type, float para[PID_PARAMETER_NUM], PID_Improvement_e improve);
/**
 * @brief  Caculate the PID Controller
 */
extern float f_PID_Calculate(PID_Info_TypeDef *pid, float target, float measure);

#endif // CONTROLLER_PID_H

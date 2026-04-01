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

/* Includes ------------------------------------------------------------------*/
#include "pid.h"
#include "bsp_dwt.h"

/**
 * @brief Initializes the PID Parameters.
 * @param pid: pointer to a PID_Info_TypeDef structure that
 *         contains the information for the PID controller.
 * @param para: pointer to a floating-point array that
 *         contains the parameters for the PID controller.
 * @retval pid error status
 */
static PID_Status_e PID_Param_Init(PID_Info_TypeDef *pid, float para[PID_PARAMETER_NUM])
{
	/* judge the pointer of PID Parameters */
	if (pid->type == PID_Type_None || para == NULL)
	{
		return PID_FAILED_INIT;
	}

	/* Initializes the pid Parameters ------------------*/
	pid->param.Kp = para[0];
	pid->param.Ki = para[1];
	pid->param.Kd = para[2];
	pid->param.Deadband = para[3];
	pid->param.limitIntegral = para[4];
	pid->param.limitOutput = para[5];

	pid->param.CoefA = para[6];
	pid->param.CoefB = para[7];
	pid->param.Derivative_LPF_RC = para[8];
	pid->param.Output_LPF_RC = para[9];

	/* clear the pid error judgement count */
	pid->ERRORHandler.ErrorCount = 0;

	return PID_ERROR_NONE;
}
//------------------------------------------------------------------------------

/**
 * @brief Clear the Pid Calculation.
 * @param pid: pointer to a PID_Info_TypeDef structure that
 *         contains the information for the PID controller.
 * @retval none
 */
static void PID_Calc_Clear(PID_Info_TypeDef *pid)
{
	memset(pid->Err, 0, sizeof(pid->Err));
	pid->ITerm = 0;

	pid->Pout = 0;
	pid->Iout = 0;
	pid->Dout = 0;
	pid->Output = 0;
}
//------------------------------------------------------------------------------

/**
 * @brief Initializes the PID Controller.
 * @param pid: pointer to a PID_Info_TypeDef structure that
 *         contains the information for the PID controller.
 * @param type: type of pid controller
 * @param para: pointer to a floating-point array that
 *         contains the parameters for the PID controller.
 * @retval pid error status
 */
void PID_Init(PID_Info_TypeDef *pid, PID_Type_e type, float para[PID_PARAMETER_NUM], PID_Improvement_e improve)
{
	pid->type = type;

	pid->PID_Calc_Clear = PID_Calc_Clear;
	pid->PID_Param_Init = PID_Param_Init;

	pid->Improve = improve;

	pid->PID_Calc_Clear(pid);
	pid->ERRORHandler.Status = pid->PID_Param_Init(pid, para);

	DWT_GetDeltaT(&pid->DWT_CNT); // 初始化时间戳
}
//------------------------------------------------------------------------------

/**
 * @brief  Judge the pid error status
 * @param pid: pointer to a PID_Info_TypeDef structure that
 *         contains the information for the PID controller.
 * @retval None
 */
static void PID_ErrorHandle(PID_Info_TypeDef *pid)
{
	/* Judge NAN/INF */
	if (isnan(pid->Output) == true || isinf(pid->Output) == true)
	{
		pid->ERRORHandler.Status = PID_CALC_NANINF;
	}
}

// 梯形积分
static void f_Trapezoid_Intergral(PID_Info_TypeDef *pid)
{
	// 计算梯形的面积,(上底+下底)*高/2
	pid->ITerm = pid->param.Ki * ((pid->Err[0] + pid->Err[1]) / 2) * pid->dt;
}

// 微分先行(仅使用反馈值而不计参考输入的微分)
static void f_Derivative_On_Measurement(PID_Info_TypeDef *pid)
{
	pid->Dout = pid->param.Kd * (pid->Last_Measure - pid->Measure) / pid->dt;
}

// 积分限幅
static void f_Integral_Limit(PID_Info_TypeDef *pid)
{
	static float temp_Output, temp_Iout;
	temp_Iout = pid->Iout + pid->ITerm;
	temp_Output = pid->Pout + pid->Iout + pid->Dout;
	if (abs(temp_Output) > pid->param.limitOutput)
	{
		if (pid->Err[0] * pid->Iout > 0) // 积分却还在累积
		{
			pid->ITerm = 0; // 当前积分项置零
		}
	}

	if (temp_Iout > pid->param.limitIntegral)
	{
		pid->ITerm = 0;
		pid->Iout = pid->param.limitIntegral;
	}
	if (temp_Iout < -pid->param.limitIntegral)
	{
		pid->ITerm = 0;
		pid->Iout = -pid->param.limitIntegral;
	}
}

// 输出限幅
static void f_Output_Limit(PID_Info_TypeDef *pid)
{
	if (pid->Output > pid->param.limitOutput)
	{
		pid->Output = pid->param.limitOutput;
	}

	if (pid->Output < -(pid->param.limitOutput))
	{
		pid->Output = -(pid->param.limitOutput);
	}
}

// 变速积分(误差小时积分作用更强)
static void f_Changing_Integration_Rate(PID_Info_TypeDef *pid)
{
	if (pid->Err[0] * pid->Iout > 0)
	{
		// 积分呈累积趋势
		if (abs(pid->Err[0]) <= pid->param.CoefB)
			return; // Full integral
		if (abs(pid->Err[0]) <= (pid->param.CoefA + pid->param.CoefB))
			pid->ITerm *= (pid->param.CoefA - abs(pid->Err[0]) + pid->param.CoefB) / pid->param.CoefA;
		else // 最大阈值,不使用积分
			pid->ITerm = 0;
	}
}

// 微分滤波(采集微分时,滤除高频噪声)
static void f_Derivative_Filter(PID_Info_TypeDef *pid)
{
	pid->Dout = pid->Dout * pid->dt / (pid->param.Derivative_LPF_RC + pid->dt) +
				pid->Last_Dout * pid->param.Derivative_LPF_RC / (pid->param.Derivative_LPF_RC + pid->dt);
}

// 输出滤波
static void f_Output_Filter(PID_Info_TypeDef *pid)
{
	pid->Output = pid->Output * pid->dt / (pid->param.Output_LPF_RC + pid->dt) +
				  pid->Last_Output * pid->param.Output_LPF_RC / (pid->param.Output_LPF_RC + pid->dt);
}

//------------------------------------------------------------------------------

/**
 * @brief  Caculate the PID Controller
 * @param  *pid pointer to a PID_TypeDef_t structure that contains
 *              the configuration information for the specified PID.
 * @param  Target  Target for the pid controller
 * @param  Measure Measure for the pid controller
 * @retval the Pid Output
 */
float f_PID_Calculate(PID_Info_TypeDef *pid, float target, float measure)
{
	/* update the pid error status */
	PID_ErrorHandle(pid);
	if (pid->ERRORHandler.Status != PID_ERROR_NONE)
	{
		pid->PID_Calc_Clear(pid);
		return 0;
	}

	pid->dt = DWT_GetDeltaT(&pid->DWT_CNT); // 获取两次pid计算的时间间隔,用于积分和微分

	/* update the target/measure */
	pid->Target = target;
	pid->Measure = measure;

	/* update the error */
	pid->Err[2] = pid->Err[1];
	pid->Err[1] = pid->Err[0];
	pid->Err[0] = pid->Target - pid->Measure;

	if (fabsf(pid->Err[0]) >= pid->param.Deadband)
	{
		/* update the pid controller output */
		if (pid->type == PID_POSITION)
		{
			/* Update the Proportional Output,Integral Output,Derivative Output */
			// 位置式PID计算
			pid->Pout = pid->param.Kp * pid->Err[0];
			pid->ITerm = pid->param.Ki * pid->Err[0] * pid->dt;
			pid->Dout = pid->param.Kd * (pid->Err[0] - pid->Err[1]) / pid->dt;

			// 梯形积分
			if (pid->Improve & Trapezoid_Intergral)
				f_Trapezoid_Intergral(pid);
			// 变速积分
			if (pid->Improve & ChangingIntegrationRate)
				f_Changing_Integration_Rate(pid);
			// 微分先行
			if (pid->Improve & Derivative_On_Measurement)
				f_Derivative_On_Measurement(pid);
			// 微分滤波器
			if (pid->Improve & DerivativeFilter)
				f_Derivative_Filter(pid);
			// 积分限幅
			f_Integral_Limit(pid);

			/*update the Integral output*/
			if (pid->param.Ki != 0)
				pid->Iout += pid->ITerm;
			else
				pid->Iout = 0;

			/* update the PID output */
			pid->Output = pid->Pout + pid->Iout + pid->Dout;

			// 输出滤波
			if (pid->Improve & OutputFilter)
				f_Output_Filter(pid);

			// 输出限幅
			f_Output_Limit(pid);
		}
		else if (pid->type == PID_VELOCITY)
		{
			/* Update the Proportional Output,Integral Output,Derivative Output */
			pid->Pout = pid->param.Kp * (pid->Err[0] - pid->Err[1]);
			pid->Iout = pid->param.Ki * (pid->Err[0]);
			pid->Dout = pid->param.Kd * (pid->Err[0] - 2.f * pid->Err[1] + pid->Err[2]);

			/* update the PID output */
			pid->Output += pid->Pout + pid->Iout + pid->Dout;
			VAL_LIMIT(pid->Output, -pid->param.limitOutput, pid->param.limitOutput);
		}
	}
	else // 进入死区, 则清空积分和输出
	{
		pid->Output = 0;
		pid->ITerm = 0;
	}

	pid->Last_Measure = pid->Measure;
	pid->Last_Output = pid->Output;
	pid->Last_Dout = pid->Dout;
	pid->Last_ITerm = pid->ITerm;

	return pid->Output;
}
//------------------------------------------------------------------------------

/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : PID.c
  * @brief          : PID functions 
  * @author         : GrassFan Wang
  * @date           : 2024/12/29
  * @version        : v1.1
  ******************************************************************************
  * @attention      : To be perfected
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "pid.h"


/* Includes ------------------------------------------------------------------*/

/**
 * @brief ???PID??.
 * @Param PID: ??PID_Info_TypeDef?????,??PID??????.
 * @Param Param: ??PID????????,??PID????.
 * @retval PID????.
 */
static PID_Status_e PID_Param_Init(PID_Info_TypeDef *PID,float Param[PID_PARAMETER_NUM], float *Err_Param, float *Ec_Param)
{
    //??PID????????? ??? ??PID_FAILED_INIT(?????)
    if(PID->Type == PID_Type_None || Param == NULL)
    {
      return PID_FAILED_INIT;
    }
    
    //???PID??
    PID->Param.KP = Param[0];
    PID->Param.KI = Param[1];
    PID->Param.KD = Param[2];
    PID->Param.Alpha = Param[3];
    if( PID->Param.Alpha > 0.f &&  PID->Param.Alpha < 1.f) 
		LowPassFilter1p_Init(&PID->Dout_LPF,PID->Param.Alpha);
		
		PID->Param.Deadband = Param[4];
    PID->Param.LimitIntegral = Param[5];
    PID->Param.LimitOutput = Param[6];

    //??PID????
    PID->ERRORHandler.ErrorCount = 0;

		//??PID_ERROR_NONE(?????)
    return PID_ERROR_NONE;
}
//------------------------------------------------------------------------------


/**
 * @brief ??PID???,??????0.
 * @Param PID: ??PID_Info_TypeDef?????,??PID??????.
 * @retval ?.
 */
static void PID_Calc_Clear(PID_Info_TypeDef *PID)
{
	//??????0
	memset(PID->Err,0,sizeof(PID->Err));
	PID->Integral = 0;
		
	PID->Pout = 0;
	PID->Iout = 0;
	PID->Dout = 0;
	PID->Output = 0;
}
//------------------------------------------------------------------------------


/**
 * @brief ???PID???.
 * @Param PID: ??PID_Info_TypeDef?????,??PID??????.
 * @Param Type: PID?????.
 * @Param Param:??PID????????,??PID????.
 * @retval PID????.
 */
void PID_Init(PID_Info_TypeDef *Pid, PID_Type_e Type, float Param[PID_PARAMETER_NUM], float Err_Param[7], float Ec_Param[7])
{
	
		Pid->Type = Type;

		Pid->PID_Calc_Clear = PID_Calc_Clear;
    Pid->PID_Param_Init = PID_Param_Init;

	
	  for (int i = 0; i < 7; i++)
  {
    Pid->FPID.F_EArea[i] = Ec_Param[i];
    Pid->FPID.F_EcArea[i] = Ec_Param[i];
  }
		Pid->PID_Calc_Clear(Pid);
    Pid->ERRORHandler.Status = Pid->PID_Param_Init(Pid, Param,Err_Param,Ec_Param);
}
//------------------------------------------------------------------------------


/**
  * @brief ??PID????
  * @Param PID: ??PID_Info_TypeDef?????,??PID??????.
  * @retval ?.
  */
static void PID_ErrorHandle(PID_Info_TypeDef *PID)
{
		/* Judge NAN/INF */
		if(isnan(PID->Output) == true || isinf(PID->Output)==true)
		{
				PID->ERRORHandler.Status = PID_CALC_NANINF;
		}
}
//------------------------------------------------------------------------------

float K_Rules[3][7][7] =
    {
        [Kp_param] = {
            {PB, PB, PB, PB, PM, PM, PB},
            {PB, PB, PB, PM, PS, PS, PM},
            {PB, PB, PM, PS, NS, NS, PM},
            {PB, PM, PS, ZO, NS, NM, PM},
            {PM, PS, NS, NS, NM, NM, PS},
            {PM, PS, NS, NM, NM, NB, PS},
            {PB, PM, NM, NM, NB, NB, PB}},

        [Ki_param] = {
            {NB, NB, NM, NM, NS, ZO, NS},
            {NB, NB, NM, NS, NS, ZO, NS},
            {NB, NM, NS, NS, ZO, PS, NS},
            {NM, NS, NS, ZO, PS, PS, NM},
            {NS, NS, ZO, PS, PS, PM, NS},
            {NS, ZO, PS, PS, PM, PB, NS},
            {NS, ZO, PS, PM, PB, PB, NS},
        },
        [Kd_param] = {
            {PS, ZO, NS, NM, NB, NB, NS},
            {ZO, NS, NS, NM, NB, NB, NM},
            {ZO, NS, NS, NS, NM, NB, NM},
            {ZO, NS, NS, NS, NM, NM, NS},
            {ZO, ZO, NS, NS, NS, NS, ZO},
            {PS, PS, ZO, ZO, ZO, ZO, PS},
            {PB, PB, PS, PS, PS, ZO, PB},
        }};

float F_Number[7] = {-1, -0.1, 0.001, 0, 0.001, 0.1, 1};
static void To_Fuzzy(PID_Info_TypeDef *Pid)
{
  float fkp, fki, fkd;
  if (Pid->Err[0] < Pid->FPID.F_EArea[0])
    Pid->FPID.fuzzyErr = NB;
  else if (Pid->Err[0] < Pid->FPID.F_EArea[1])
    Pid->FPID.fuzzyErr= NM;
  else if (Pid->Err[0] < Pid->FPID.F_EArea[2])
    Pid->FPID.fuzzyErr= NS;
  else if (Pid->Err[0] < Pid->FPID.F_EArea[3])
    Pid->FPID.fuzzyErr = ZO;
  else if (Pid->Err[0] < Pid->FPID.F_EArea[4])
    Pid->FPID.fuzzyErr= PS;
  else if (Pid->Err[0] < Pid->FPID.F_EArea[5])
    Pid->FPID.fuzzyErr = PM;
  else
    Pid->FPID.fuzzyErr= PB;
  if (Pid->Ec < Pid->FPID.F_EcArea[0])
    Pid->FPID.fuzzyEc = NB;
  else if (Pid->Ec < Pid->FPID.F_EcArea[1])
    Pid->FPID.fuzzyEc = NM;
  else if (Pid->Ec < Pid->FPID.F_EcArea[2])
    Pid->FPID.fuzzyEc = NS;
  else if (Pid->Ec < Pid->FPID.F_EcArea[3])
    Pid->FPID.fuzzyEc = ZO;
  else if (Pid->Ec < Pid->FPID.F_EcArea[4])
    Pid->FPID.fuzzyEc = PS;
  else if (Pid->Ec < Pid->FPID.F_EcArea[5])
    Pid->FPID.fuzzyEc = PM;
  else
    Pid->FPID.fuzzyEc = PB;

  // ????????????kp?ki?kd
  Pid->FPID.fuzzyKp = K_Rules[Kp_param][Pid->FPID.fuzzyErr][Pid->FPID.fuzzyEc];
  Pid->FPID.fuzzyKi = K_Rules[Ki_param][Pid->FPID.fuzzyErr][Pid->FPID.fuzzyEc];
  Pid->FPID.fuzzyKd = K_Rules[Kd_param][Pid->FPID.fuzzyErr][Pid->FPID.fuzzyEc];
}

static float MapFuzzy(PID_Info_TypeDef *Pid, Fuzzy_Type_e Evar, Fuzzy_Type_e Ecvar, Fuzzy_Type_e var, Fuzzy_Param_e Param_K)
{
  float Param_Rules[7][7];
  for (int i = 0; i < 7; i++)
    for (int j = 0; j < 7; j++)
      Param_Rules[i][j] = K_Rules[Param_K][i][j];

  if (Evar > 1)
    Pid->FPID.a = ((Pid->Err[0] - Pid->FPID.F_EArea[Evar - 1]) / (Pid->FPID.F_EArea[Evar] - Pid->FPID.F_EArea[Evar - 1]));
  else
    Pid->FPID.a = 1;
  if (Ecvar > 1)
    Pid->FPID.b = ((Pid->Ec - Pid->FPID.F_EcArea[Ecvar - 1]) / (Pid->FPID.F_EcArea[Ecvar] - Pid->FPID.F_EcArea[Ecvar - 1]));
  else
    Pid->FPID.b = 1;
  Pid->FPID.menbership = (Pid->FPID.a * Pid->FPID.b * Param_Rules[Evar - 1][Ecvar - 1] + (1 - Pid->FPID.a) * Pid->FPID.b * Param_Rules[Evar][Ecvar - 1] + (Pid->FPID.a) * (1 - Pid->FPID.b) * Param_Rules[Evar - 1][Ecvar] + (1 - Pid->FPID.a) * (1 - Pid->FPID.b) * Param_Rules[Evar][Ecvar]);
  switch (var)
  {
  case NB:
    return F_Number[NB] * Pid->FPID.menbership;
  case NM:
    return F_Number[NM] * Pid->FPID.menbership;
  case NS:
    return F_Number[NS] * Pid->FPID.menbership;
  case ZO:
    return F_Number[ZO] * Pid->FPID.menbership;
  case PS:
    return F_Number[PS] * Pid->FPID.menbership;
  case PM:
    return F_Number[PM] * Pid->FPID.menbership;
  case PB:
    return F_Number[PB] * Pid->FPID.menbership;
  default:
    return 0;
  }
}

// ????????PID??
static void FPID_update(PID_Info_TypeDef *Pid)
{
  float fkp, fki, fkd;
  To_Fuzzy(Pid);

  fkp = MapFuzzy(Pid, Pid->FPID.fuzzyErr, Pid->FPID.fuzzyEc, Pid->FPID.fuzzyKp, Kp_param);
  fki = MapFuzzy(Pid, Pid->FPID.fuzzyErr, Pid->FPID.fuzzyEc, Pid->FPID.fuzzyKi, Ki_param);
  fkd = MapFuzzy(Pid, Pid->FPID.fuzzyErr, Pid->FPID.fuzzyEc, Pid->FPID.fuzzyKd, Kd_param);

  Pid->Param.KP = fkp + Pid->FPID.Kp0;
  Pid->Param.KI = fki + Pid->FPID.Ki0;
  Pid->Param.KD = fkd + Pid->FPID.Kd0;
  ;
}

/**
  * @brief  PID???????
  * @Param  *PID pointer to a PID_TypeDef_t structure that contains
  *              the configuration information for the specified PID. 
  * @Param  Target  Target for the PID controller
  * @Param  Measure Measure for the PID controller
  * @retval the PID Output
  */
float PID_Calculate(PID_Info_TypeDef *Pid, float Target,float Measure)
{		
  /* update the Pid error status */
  PID_ErrorHandle(Pid);
  if(Pid->ERRORHandler.Status != PID_ERROR_NONE)
  {
    Pid->PID_Calc_Clear(Pid);
    return 0;
  }
  
  /* update the target/measure */
  Pid->Target =  Target;
  Pid->Measure = Measure;

  /* update the error */
	Pid->Err[2] = Pid->Err[1];
	Pid->Err[1] = Pid->Err[0];
	Pid->Err[0] = Pid->Target - Pid->Measure;
		
  if(fabsf(Pid->Err[0]) >= Pid->Param.Deadband)
  {
		/* update the Pid controller output */
		if(Pid->Type == PID_POSITION)
		{
      /* Update the Pid Integral */
      if(Pid->Param.KI != 0)
        Pid->Integral += Pid->Err[0];
      else
        Pid->Integral = 0;

      VAL_LIMIT(Pid->Integral,-Pid->Param.LimitIntegral,Pid->Param.LimitIntegral);
      
      /* Update the Proportional Output,Integral Output,Derivative Output */
      Pid->Pout = Pid->Param.KP * Pid->Err[0];
      Pid->Iout = Pid->Param.KI * Pid->Integral;
      Pid->Dout = Pid->Param.KD * (Pid->Err[0] - Pid->Err[1]);
      if( Pid->Param.Alpha > 0.f &&  Pid->Param.Alpha < 1.f){
			
				 Pid->Dout_LPF.Alpha = Pid->Param.Alpha;
			   Pid->Dout = LowPassFilter1p_Update(&Pid->Dout_LPF, Pid->Dout);
			
			}
      /* update the Pid output */
      Pid->Output = Pid->Pout + Pid->Iout + Pid->Dout;
      VAL_LIMIT(Pid->Output,-Pid->Param.LimitOutput,Pid->Param.LimitOutput);
		}
		else if(Pid->Type == PID_VELOCITY)
		{
      /* Update the Proportional Output,Integral Output,Derivative Output */
      Pid->Pout = Pid->Param.KP * (Pid->Err[0] - Pid->Err[1]);
      Pid->Iout = Pid->Param.KI * (Pid->Err[0]);
      Pid->Dout = Pid->Param.KD * (Pid->Err[0] - 2.f*Pid->Err[1] + Pid->Err[2]);
      if( Pid->Param.Alpha > 0.f &&  Pid->Param.Alpha < 1.f){
			
				 Pid->Dout_LPF.Alpha = Pid->Param.Alpha;
			   Pid->Dout = LowPassFilter1p_Update(&Pid->Dout_LPF, Pid->Dout);
			
			}
      /* update the Pid output */
      Pid->Output += Pid->Pout + Pid->Iout + Pid->Dout;
      VAL_LIMIT(Pid->Output,-Pid->Param.LimitOutput,Pid->Param.LimitOutput);
		}
  
  else if (Pid->Type == PID_TRAPEZOID)
       {
         Pid->Ec = Pid->Err[0] - Pid->Err[1];
         /* Update the PID Integral */
         if (Pid->Param.KI != 0)
           Pid->Integral += (Pid->Err[0] + Pid->Err[1]) / 2;
         else
           Pid->Integral = 0;

         VAL_LIMIT(Pid->Integral, -Pid->Param.LimitIntegral, Pid->Param.LimitIntegral);

         /* Update the Proportional Output,Integral Output,Derivative Output */
         Pid->Pout = Pid->Param.KP * Pid->Err[0];
         Pid->Iout = Pid->Param.KI * Pid->Integral;
         Pid->Dout = Pid->Param.KD * Pid->Ec;

         /* update the PID output */
         Pid->Output = Pid->Pout + Pid->Iout + Pid->Dout;
         VAL_LIMIT(Pid->Output, -Pid->Param.LimitOutput, Pid->Param.LimitOutput);
       }
       else if (Pid->Type == PID_SEPARATION)
       {
         Pid->Ec = Pid->Err[0] - Pid->Err[1];
         int K = 1;
         /* Update the PID Integral */
         if (Pid->Param.KI != 0)
           Pid->Integral += Pid->Err[0];
         else
           Pid->Integral = 0;

         VAL_LIMIT(Pid->Integral, -Pid->Param.LimitIntegral, Pid->Param.LimitIntegral);
         if (Pid->Err[0] > Pid->Err_Lower)
           K = 1.f;
         else
         {
           K = 0.f;
           Pid->Integral = 0;
         }

         /* Update the Proportional Output,Integral Output,Derivative Output */
         Pid->Pout = Pid->Param.KP * Pid->Err[0];
         Pid->Iout = Pid->Param.KI * Pid->Integral;
         Pid->Dout = Pid->Param.KD * Pid->Ec;

         /* update the PID output */
         Pid->Output = Pid->Pout + Pid->Iout * K + Pid->Dout;
         VAL_LIMIT(Pid->Output, -Pid->Param.LimitOutput, Pid->Param.LimitOutput);
       }
       else if (Pid->Type == PID_ANTISATUR)
       {
         Pid->Ec = Pid->Err[0] - Pid->Err[1];
         float K = 1;
         /* Update the PID Integral */

         if (Pid->Err[0] > Pid->Err_Lower)
           K = 1.f;
         else
           K = 0.f;
         if (Pid->Param.KI != 0)
         {
           if (Pid->Measure > Pid->Param.LimitOutput)
           {
             if (Pid->Err[0] <= 0)
               Pid->Integral += Pid->Err[0];
             else
               Pid->Integral += 0;
           }

           else if (Pid->Measure < -Pid->Param.LimitOutput)
           {
             if (Pid->Err[0] > 0)
               Pid->Integral += Pid->Err[0];
             else
               Pid->Integral += 0;
           }
           else
             Pid->Integral += Pid->Err[0];
         }
         else
           Pid->Integral = 0;
         VAL_LIMIT(Pid->Integral, -Pid->Param.LimitIntegral, Pid->Param.LimitIntegral);
         /* Update the Proportional Output,Integral Output,Derivative Output */
         Pid->Pout = Pid->Param.KP * Pid->Err[0];
         Pid->Iout = Pid->Param.KI * Pid->Integral;
         Pid->Dout = Pid->Param.KD * Pid->Ec;

         /* update the PID output */
         Pid->Output = Pid->Pout + Pid->Iout * K + Pid->Dout;
         VAL_LIMIT(Pid->Output, -Pid->Param.LimitOutput, Pid->Param.LimitOutput);
       }
       else if (Pid->Type == PID_FUZZY)
       {
         Pid->Ec = Pid->Err[0] - Pid->Err[1];
         /* Update the PID Integral */
         if (Pid->Param.KI != 0)
           Pid->Integral += Pid->Err[0];
         else
           Pid->Integral = 0;

         VAL_LIMIT(Pid->Integral, -Pid->Param.LimitIntegral, Pid->Param.LimitIntegral);

         FPID_update(Pid);
         /* Update the Proportional Output,Integral Output,Derivative Output */
         Pid->Pout = Pid->Param.KP * Pid->Err[0];
         Pid->Iout = Pid->Param.KI * Pid->Integral;
         Pid->Dout = Pid->Param.KD * Pid->Ec;

         /* update the PID output */
         Pid->Output = Pid->Pout + Pid->Iout + Pid->Dout;
         VAL_LIMIT(Pid->Output, -Pid->Param.LimitOutput, Pid->Param.LimitOutput);
       }

     }
     return Pid->Output;
    }
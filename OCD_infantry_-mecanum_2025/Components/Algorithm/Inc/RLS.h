#ifndef RLS_H
#define RLS_H

#include "Config.h"
#include "stdint.h"
#include "arm_math.h"


// 定义了矩阵类型 `Matrix` 为 `arm_matrix_instance_f32`，这是一个浮点类型矩阵，使用 ARM Cortex-M 的数学库（CMSIS-DSP）。
#define Matrix arm_matrix_instance_f32

// 定义了64位浮点类型矩阵 `Matrix_64` 为 `arm_matrix_instance_f64`，这与上述定义相似，只不过是针对双精度浮点数的矩阵。
#define Matrix_64 arm_matrix_instance_f64

// 定义了初始化 32 位浮点矩阵的函数 `Matrix_Init`，将调用 `arm_mat_init_f32` 来初始化矩阵。
#define Matrix_Init arm_mat_init_f32

// 定义了矩阵加法操作的宏 `Matrix_Add`，它调用 `arm_mat_add_f32` 函数执行两个矩阵的加法运算。
#define Matrix_Add arm_mat_add_f32

// 定义了矩阵减法操作的宏 `Matrix_Subtract`，它调用 `arm_mat_sub_f32` 函数执行两个矩阵的减法运算。
#define Matrix_Subtract arm_mat_sub_f32

// 定义了矩阵乘法操作的宏 `Matrix_Multiply`，它调用 `arm_mat_mult_f32` 函数执行矩阵的乘法运算。
#define Matrix_Multiply arm_mat_mult_f32

// 定义了矩阵转置操作的宏 `Matrix_Transpose`，它调用 `arm_mat_trans_f32` 函数将矩阵转置。
#define Matrix_Transpose arm_mat_trans_f32

// 定义了矩阵求逆操作的宏 `Matrix_Inverse`，它调用 `arm_mat_inverse_f32` 函数计算矩阵的逆矩阵。
#define Matrix_Inverse arm_mat_inverse_f32

// 定义了64位浮点数矩阵求逆的宏 `Matrix_Inverse_64`，调用 `arm_mat_inverse_f64` 进行64位浮动矩阵的逆运算。
#define Matrix_Inverse_64 arm_mat_inverse_f64



typedef struct
{

  uint8_t sizeof_float;

  uint8_t X_Size;//输入矩阵的大小
  uint8_t Y_Size;//输出矩阵的大小
  uint8_t P_Size;//协方差矩阵的大小
  

  struct
  {
    Matrix X;//输入矩阵
    Matrix XT;//X的转置矩阵
    Matrix Lamda;//遗忘因子
    Matrix E;//误差矩阵
    Matrix W;//参数估计矩阵（系数a，b）
    Matrix P;//协方差矩阵
    Matrix Y;//输出矩阵
    Matrix U;//状态矩阵
    Matrix K;//增益向量
    Matrix K_Numerator;//增益矩阵的分子矩阵
    Matrix K_Denominator;//增益矩阵的分母矩阵
    Matrix Cache_Matrix[3];//缓存矩阵
    Matrix Cache_Vector[3];//缓存向量
    Matrix Output;//输出结果矩阵
  } Mat;//相关的矩阵数据

  arm_status MatStatus;//矩阵操作的状态

  struct
  {
    float *X;// 输入矩阵 X（预测变量）
    float *XT;// 输入矩阵 X 的转置（通常用于计算增益等）
    float *Lamda;// 遗忘因子矩阵 Lamda，用于调整历史数据的影响
    float *E;// 误差矩阵 E，表示估计与实际输出之间的误差
    float *W;// 参数估计矩阵 W，存储估计的参数
    float *Y;// 输出矩阵 Y，实际系统输出或目标值
    float *K;// 增益矩阵 K，用于更新系统参数
    float *U;// 状态矩阵 U，可能用于描述系统状态
    float *P;// 协方差矩阵 P，表示参数估计的误差
    float *K_Numerator;// 增益矩阵计算的分子
    float *K_Denominator;// 增益矩阵计算的分母
    float *Cache_Matrix[3];// 缓存矩阵 Cache_Matrix[3]，用于存储中间结果
    float *Cache_Vector[1];// 缓存向量 Cache_Vector[1]，用于存储中间结果
    float *Output; // 最终输出矩阵 Output，存储计算结果

  } Data;

} RLS_Info_TypeDef;

extern void RLS_Update(RLS_Info_TypeDef *RLS);
extern void RLS_Init(RLS_Info_TypeDef *RLS, uint8_t X_Size, uint8_t Y_Size, float Lamda, float P_Init);

#endif

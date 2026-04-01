#include "RLS.h"
void RLS_Init(RLS_Info_TypeDef *RLS, uint8_t X_Size, uint8_t Y_Size, float Lamda, float P_Init)
{
    // 设置浮动类型大小
    RLS->sizeof_float = sizeof(float);
    
    // 设置矩阵尺寸
    RLS->X_Size = X_Size;
    RLS->P_Size = X_Size * X_Size;
    RLS->Y_Size = Y_Size;
    
    // 为 W 矩阵分配内存并初始化
    RLS->Data.W = (float *)malloc(RLS->sizeof_float * X_Size);
    memset(RLS->Data.W, 0, RLS->sizeof_float * X_Size);
    Matrix_Init(&RLS->Mat.W, X_Size, 1, (float *)RLS->Data.W);
    
    // 为 X 矩阵分配内存并初始化
    RLS->Data.X = (float *)malloc(RLS->sizeof_float * X_Size);
    memset(RLS->Data.X, 0, RLS->sizeof_float * X_Size);
    Matrix_Init(&RLS->Mat.X, X_Size, 1, (float *)RLS->Data.X);
    
    // 为 XT（X 的转置）矩阵分配内存并初始化
    RLS->Data.XT = (float *)malloc(RLS->sizeof_float * X_Size);
    memset(RLS->Data.XT, 0, RLS->sizeof_float * X_Size);
    Matrix_Init(&RLS->Mat.XT, 1, X_Size, (float *)RLS->Data.XT);
    
    // 为 Lamda（忘记因子）分配内存并初始化
    RLS->Data.Lamda = (float *)malloc(RLS->sizeof_float);
    memset(RLS->Data.Lamda, 0, RLS->sizeof_float);
    Matrix_Init(&RLS->Mat.Lamda, 1, 1, (float *)RLS->Data.Lamda);
    RLS->Data.Lamda[0] = Lamda;  // 设置 Lamda 的初始值
    
    // 为 P 矩阵（协方差矩阵）分配内存并初始化
    RLS->Data.P = (float *)malloc(RLS->sizeof_float * RLS->P_Size);
    memset(RLS->Data.P, 0, RLS->sizeof_float * RLS->P_Size);
    Matrix_Init(&RLS->Mat.P, X_Size, X_Size, (float *)RLS->Data.P);
    
    // 初始化 P 矩阵的对角线为 P_Init
    for (int i = 0; i < RLS->P_Size; i += (X_Size + 1))
        RLS->Data.P[i] = P_Init;  // P 初始化为对角线值 P_Init
    
    // 为 Y（目标输出）矩阵分配内存并初始化
    RLS->Data.Y = (float *)malloc(RLS->sizeof_float * Y_Size);
    memset(RLS->Data.Y, 0, RLS->sizeof_float * Y_Size);
    Matrix_Init(&RLS->Mat.Y, Y_Size, 1, (float *)RLS->Data.Y);
    
    // 为 U（状态矩阵）分配内存并初始化
    RLS->Data.U = (float *)malloc(RLS->sizeof_float * Y_Size);
    memset(RLS->Data.U, 0, RLS->sizeof_float * Y_Size);
    Matrix_Init(&RLS->Mat.U, Y_Size, 1, (float *)RLS->Data.U);
    
    // 为 E（误差矩阵）分配内存并初始化
    RLS->Data.E = (float *)malloc(RLS->sizeof_float * Y_Size);
    memset(RLS->Data.E, 0, RLS->sizeof_float * Y_Size);
    Matrix_Init(&RLS->Mat.E, Y_Size, 1, (float *)RLS->Data.E);
    
    // 为 K（增益矩阵）分配内存并初始化
    RLS->Data.K = (float *)malloc(RLS->sizeof_float);
    memset(RLS->Data.K, 0, RLS->sizeof_float);
    Matrix_Init(&RLS->Mat.K, X_Size, 1, (float *)RLS->Data.K);
    
    // 为 K_Numerator（增益计算的分子）分配内存并初始化
    RLS->Data.K_Numerator = (float *)malloc(RLS->sizeof_float * RLS->P_Size);
    memset(RLS->Data.K_Numerator, 0, RLS->sizeof_float * RLS->P_Size);
    Matrix_Init(&RLS->Mat.K_Numerator, X_Size, X_Size, (float *)RLS->Data.K_Numerator);
    
    // 为 K_Denominator（增益计算的分母）分配内存并初始化
    RLS->Data.K_Denominator = (float *)malloc(RLS->sizeof_float);
    memset(RLS->Data.K_Denominator, 0, RLS->sizeof_float);
    Matrix_Init(&RLS->Mat.K_Denominator, 1, 1, (float *)RLS->Data.K_Denominator);
    
    // 为 Cache_Matrix[0]缓存矩阵 分配内存并初始化
    RLS->Data.Cache_Matrix[0] = (float *)malloc(RLS->sizeof_float * RLS->P_Size);
    memset(RLS->Data.Cache_Matrix[0], 0, RLS->sizeof_float * RLS->P_Size);
    Matrix_Init(&RLS->Mat.Cache_Matrix[0], X_Size, X_Size, (float *)RLS->Data.Cache_Matrix[0]);
    
    // 为 Cache_Matrix[1]缓存矩阵 分配内存并初始化
    RLS->Data.Cache_Matrix[1] = (float *)malloc(RLS->sizeof_float * RLS->P_Size);
    memset(RLS->Data.Cache_Matrix[1], 0, RLS->sizeof_float * RLS->P_Size);
    Matrix_Init(&RLS->Mat.Cache_Matrix[1], X_Size, X_Size, (float *)RLS->Data.Cache_Matrix[1]);
    
    // 为 Cache_Vector[0]缓存向量 分配内存并初始化
    RLS->Data.Cache_Vector[0] = (float *)malloc(RLS->sizeof_float * RLS->P_Size);
    memset(RLS->Data.Cache_Vector[0], 0, RLS->sizeof_float * RLS->P_Size);
    Matrix_Init(&RLS->Mat.Cache_Vector[0], X_Size, X_Size, (float *)RLS->Data.Cache_Vector[0]);
    
    // 为 Output（最终输出）分配内存并初始化
    RLS->Data.Output = (float *)malloc(RLS->sizeof_float * X_Size);
    memset(RLS->Data.Output, 0, RLS->sizeof_float * X_Size);
    Matrix_Init(&RLS->Mat.Output, RLS->X_Size, 1, (float *)RLS->Data.Output);
}

void RLS_Update(RLS_Info_TypeDef *RLS)
{
	// (1) 计算XT(n)
	RLS->MatStatus = Matrix_Transpose(&RLS->Mat.X, &RLS->Mat.XT);
	// (2) 计算E(n) = Y(n) - U(n)//误差函数
	RLS->MatStatus = Matrix_Subtract(&RLS->Mat.Y, &RLS->Mat.U, &RLS->Mat.E);
	// (3) P(n-1)*X(n) Kn增益向量的分子
	RLS->Mat.K_Numerator.numRows = RLS->Mat.P.numRows;
	RLS->Mat.K_Numerator.numCols = RLS->Mat.X.numCols;
	RLS->MatStatus = Matrix_Multiply(&RLS->Mat.P, &RLS->Mat.X, &RLS->Mat.K_Numerator);

	// (4) P(n-1)*X(n)*XT(n) Kn增益向量的分母的一部分
	RLS->Mat.Cache_Matrix[1].numRows = RLS->Mat.K_Numerator.numRows;
	RLS->Mat.Cache_Matrix[1].numCols = RLS->Mat.XT.numCols;
	RLS->MatStatus = Matrix_Multiply(&RLS->Mat.K_Numerator, &RLS->Mat.XT, &RLS->Mat.Cache_Matrix[1]);

	// (5) P(n-1)*X(n)*XT(n)*P(n-1)
	RLS->Mat.Cache_Vector[0].numRows = RLS->Mat.Cache_Matrix[1].numRows;
	RLS->Mat.Cache_Vector[0].numCols = RLS->Mat.P.numCols;
	RLS->MatStatus = Matrix_Multiply(&RLS->Mat.Cache_Matrix[1], &RLS->Mat.P, &RLS->Mat.Cache_Vector[0]);

	// (6) XT(n)*P(n-1)
	RLS->Mat.Cache_Matrix[0].numRows = RLS->Mat.XT.numRows;
	RLS->Mat.Cache_Matrix[0].numCols = RLS->Mat.P.numCols;
	RLS->MatStatus = Matrix_Multiply(&RLS->Mat.XT, &RLS->Mat.P, &RLS->Mat.Cache_Matrix[0]);

	// (7) XT(n)*P(n-1)*X(n)
	RLS->Mat.Cache_Matrix[1].numRows = RLS->Mat.Cache_Matrix[0].numRows;
	RLS->Mat.Cache_Matrix[1].numCols = RLS->Mat.X.numCols;
	RLS->MatStatus = Matrix_Multiply(&RLS->Mat.Cache_Matrix[0], &RLS->Mat.X, &RLS->Mat.Cache_Matrix[1]);

	// (8) lamda + XT(n)*P(n-1)*X(n)  计算Kn的分母
	RLS->Mat.Cache_Matrix[0].numRows = RLS->Mat.Cache_Matrix[1].numRows;
	RLS->Mat.Cache_Matrix[0].numCols = RLS->Mat.Cache_Matrix[1].numCols;
	RLS->MatStatus = Matrix_Add(&RLS->Mat.Lamda, &RLS->Mat.Cache_Matrix[1], &RLS->Mat.Cache_Matrix[0]);
	// (9) 1/(lamda + XT(n)*P(n-1)*X(n))计算Kn的分母

	RLS->MatStatus = Matrix_Inverse(&RLS->Mat.Cache_Matrix[0], &RLS->Mat.K_Denominator);

	// (10) K(n)=P(n-1)*X(n)/(lamda + XT(n)*P(n-1)*X(n))

	RLS->Mat.K.numRows = RLS->Mat.K_Numerator.numRows;
	RLS->Mat.K.numCols = RLS->Mat.K_Denominator.numCols;
	RLS->MatStatus = Matrix_Multiply(&RLS->Mat.K_Numerator, &RLS->Mat.K_Denominator, &RLS->Mat.K);

	// (11) P(n-1)*X(n)*XT(n)*P(n-1)/(lamda + XT(n)*P(n-1)*X(n))
	RLS->Mat.Cache_Matrix[0].numRows = RLS->Mat.Cache_Vector[0].numRows;
	RLS->Mat.Cache_Matrix[0].numCols = RLS->Mat.Cache_Vector[0].numCols;

	for (uint8_t i = 0; i < RLS->P_Size * RLS->P_Size; i++)
	{
		RLS->Data.Cache_Matrix[0][i] = RLS->Data.Cache_Vector[0][i] * RLS->Data.K_Denominator[0];
	}

	// (12) P(n-1) - [P(n-1)*X(n)*XT(n)*P(n-1)]/[lamda + XT(n)*P(n-1)*X(n)] 计算Pn协方差矩阵
	RLS->Mat.Cache_Matrix[1].numRows = RLS->Mat.Cache_Matrix[0].numRows;
	RLS->Mat.Cache_Matrix[1].numCols = RLS->Mat.Cache_Matrix[0].numCols;
	RLS->MatStatus = Matrix_Subtract(&RLS->Mat.P, &RLS->Mat.Cache_Matrix[0], &RLS->Mat.Cache_Matrix[1]);

	// (13) 1/lamda Pn矩阵的系数
	RLS->Mat.Cache_Matrix[0].numRows = RLS->Mat.Lamda.numRows;
	RLS->Mat.Cache_Matrix[0].numCols = RLS->Mat.Lamda.numCols;
	RLS->Mat.Cache_Matrix[0].pData[0] = 1 / RLS->Data.Lamda[0];
    
    // (14) 更新Pn值 
	for (uint8_t i = 0; i < RLS->P_Size; i++)
	{
		RLS->Data.P[i] = RLS->Data.Cache_Matrix[0][0] * RLS->Data.Cache_Matrix[1][i];
	}
    // (15) 更新Wn值
	RLS->Mat.Cache_Matrix[0].numRows = RLS->Mat.K.numRows;
	RLS->Mat.Cache_Matrix[0].numCols = RLS->Mat.E.numCols;
	RLS->MatStatus = Matrix_Multiply(&RLS->Mat.K, &RLS->Mat.E, &RLS->Mat.Cache_Matrix[0]);

	RLS->MatStatus = Matrix_Add(&RLS->Mat.W, &RLS->Mat.Cache_Matrix[0], &RLS->Mat.Output);

	for (uint8_t i = 0; i < RLS->X_Size; i++)
	{
		RLS->Data.W[i] = RLS->Data.Output[i];
	}


}

// void RLS_Init(RLS_Info_TypeDef *RLS, uint8_t X_Size, uint8_t P_Size, uint8_t Y_Size)
// {

// 	RLS->sizeof_float = sizeof(float);

// 	RLS->X_Size = X_Size;
// 	RLS->P_Size = P_Size;
// 	RLS->Y_Size = Y_Size;
// 	//??

// 	RLS->Data.X = (float *)malloc(RLS->sizeof_float * X_Size);
// 	memset(RLS->Data.X, 0, RLS->sizeof_float * X_Size);
// 	Matrix_Init(&RLS->Mat.X, X_Size, 1, (float *)RLS->Data.X);

// 	RLS->Data.XT = (float *)malloc(RLS->sizeof_float * X_Size);
// 	memset(RLS->Data.XT, 0, RLS->sizeof_float * X_Size);
// 	Matrix_Init(&RLS->Mat.XT, 1, X_Size, (float *)RLS->Data.XT);

// 	RLS->Data.W = (float *)malloc(RLS->sizeof_float * X_Size);
// 	memset(RLS->Data.W, 0, RLS->sizeof_float * X_Size);
// 	Matrix_Init(&RLS->Mat.W, X_Size, 1, (float *)RLS->Data.W);

// 	RLS->Data.Lamda = (float *)malloc(RLS->sizeof_float);
// 	memset(RLS->Data.Lamda, 0, RLS->sizeof_float);
// 	Matrix_Init(&RLS->Mat.Lamda, 1, 1, (float *)RLS->Data.Lamda);

// 	RLS->Data.P = (float *)malloc(RLS->sizeof_float * P_Size * P_Size);
// 	memset(RLS->Data.P, 0, RLS->sizeof_float * P_Size * P_Size);
// 	Matrix_Init(&RLS->Mat.P, P_Size, P_Size, (float *)RLS->Data.P);

// 	RLS->Data.Y = (float *)malloc(RLS->sizeof_float * Y_Size);
// 	memset(RLS->Data.Y, 0, RLS->sizeof_float * Y_Size);
// 	Matrix_Init(&RLS->Mat.Y, Y_Size, 1, (float *)RLS->Data.Y);

// 	RLS->Data.U = (float *)malloc(RLS->sizeof_float * Y_Size);
// 	memset(RLS->Data.U, 0, RLS->sizeof_float * Y_Size);
// 	Matrix_Init(&RLS->Mat.U, Y_Size, 1, (float *)RLS->Data.U);

// 	RLS->Data.E = (float *)malloc(RLS->sizeof_float * Y_Size);
// 	memset(RLS->Data.E, 0, RLS->sizeof_float * Y_Size);
// 	Matrix_Init(&RLS->Mat.E, Y_Size, 1, (float *)RLS->Data.E);

// 	RLS->Data.K_Numerator = (float *)malloc(RLS->sizeof_float * P_Size * P_Size);
// 	memset(RLS->Data.K_Numerator, 0, RLS->sizeof_float * P_Size * P_Size);
// 	Matrix_Init(&RLS->Mat.K_Numerator, P_Size, P_Size, (float *)RLS->Data.K_Numerator);

// 	RLS->Data.K_Denominator = (float *)malloc(RLS->sizeof_float);
// 	memset(RLS->Data.K_Denominator, 0, RLS->sizeof_float);
// 	Matrix_Init(&RLS->Mat.K_Denominator, 1, 1, (float *)RLS->Data.K_Denominator);

// 	RLS->Data.Cache_Matrix[0] = (float *)malloc(RLS->sizeof_float * X_Size * X_Size);
// 	memset(RLS->Data.Cache_Matrix[0], 0, RLS->sizeof_float * X_Size * X_Size);
// 	Matrix_Init(&RLS->Mat.Cache_Matrix[0], X_Size, X_Size, (float *)RLS->Data.Cache_Matrix[0]);

// 	RLS->Data.Cache_Matrix[1] = (float *)malloc(RLS->sizeof_float * X_Size * X_Size);
// 	memset(RLS->Data.Cache_Matrix[1], 0, RLS->sizeof_float * X_Size * X_Size);
// 	Matrix_Init(&RLS->Mat.Cache_Matrix[1], X_Size, X_Size, (float *)RLS->Data.Cache_Matrix[1]);
	
// 	RLS->Data.Cache_Matrix[2] = (float *)malloc(RLS->sizeof_float * X_Size * Y_Size);
// 	memset(RLS->Data.Cache_Matrix[2], 0, RLS->sizeof_float * X_Size * Y_Size);
// 	Matrix_Init(&RLS->Mat.Cache_Matrix[2], X_Size, Y_Size, (float *)RLS->Data.Cache_Matrix[2]);

// 	RLS->Data.Cache_Vector[0] = (float *)malloc(RLS->sizeof_float * X_Size * X_Size);
// 	memset(RLS->Data.Cache_Vector[0], 0, RLS->sizeof_float * X_Size * X_Size);
// 	Matrix_Init(&RLS->Mat.Cache_Vector[0], X_Size, X_Size, (float *)RLS->Data.Cache_Vector[0]);

// 	RLS->Data.Cache_Vector[1] = (float *)malloc(RLS->sizeof_float * X_Size * X_Size);
// 	memset(RLS->Data.Cache_Vector[1], 0, RLS->sizeof_float * X_Size * X_Size);
// 	Matrix_Init(&RLS->Mat.Cache_Vector[1], X_Size, X_Size, (float *)RLS->Data.Cache_Vector[1]);

// 	RLS->Data.Cache_Vector[2] = (float *)malloc(RLS->sizeof_float * X_Size * X_Size);
// 	memset(RLS->Data.Cache_Vector[2], 0, RLS->sizeof_float * X_Size * X_Size);
// 	Matrix_Init(&RLS->Mat.Cache_Vector[2], X_Size, X_Size, (float *)RLS->Data.Cache_Vector[2]);

// 	RLS->Data.Output = (float *)malloc(RLS->sizeof_float * X_Size);
// 	memset(RLS->Data.Output, 0, RLS->sizeof_float * X_Size);
// 	Matrix_Init(&RLS->Mat.Output, RLS->X_Size, 1, (float *)RLS->Data.Output);
// 	//?????
// }

// void RLS_Update(RLS_Info_TypeDef *RLS)
// {
// 	// XT(n)
// 	RLS->MatStatus = Matrix_Transpose(&RLS->Mat.X, &RLS->Mat.XT);
// //	// U(n)=XT(n)*W(n)
// //	RLS->Mat.U.numRows = RLS->Mat.XT.numRows;
// //	RLS->Mat.U.numCols = RLS->Mat.W.numCols;
// //	RLS->MatStatus = Matrix_Multiply(&RLS->Mat.XT, &RLS->Mat.W, &RLS->Mat.U);

// 	// E(n) = Y(n) - U(n)
// 	RLS->MatStatus = Matrix_Subtract(&RLS->Mat.Y, &RLS->Mat.U, &RLS->Mat.E);

// 	// P(n-1)*X(n)
// 	RLS->Mat.Cache_Matrix[0].numRows = RLS->Mat.P.numRows;
// 	RLS->Mat.Cache_Matrix[0].numCols = RLS->Mat.X.numCols;
// 	RLS->MatStatus = Matrix_Multiply(&RLS->Mat.P, &RLS->Mat.X, &RLS->Mat.Cache_Matrix[0]);

// 	// XT(n)*P(n-1)
// 	RLS->Mat.Cache_Matrix[1].numRows = RLS->Mat.XT.numRows;
// 	RLS->Mat.Cache_Matrix[1].numCols = RLS->Mat.P.numCols;
// 	RLS->MatStatus = Matrix_Multiply(&RLS->Mat.XT, &RLS->Mat.P, &RLS->Mat.Cache_Matrix[1]);

// 	// XT(n)*P(n-1)*X(n)
// 	RLS->Mat.Cache_Matrix[2].numRows = RLS->Mat.Cache_Matrix[1].numRows;
// 	RLS->Mat.Cache_Matrix[2].numCols = RLS->Mat.X.numCols;
// 	RLS->MatStatus = Matrix_Multiply(&RLS->Mat.Cache_Matrix[1], &RLS->Mat.X, &RLS->Mat.Cache_Matrix[2]);

// 	// lamda + XT(n)*P(n-1)*X(n)
// 	RLS->MatStatus = Matrix_Add(&RLS->Mat.Lamda, &RLS->Mat.Cache_Matrix[2], &RLS->Mat.Cache_Matrix[1]);
// 	// 1/(lamda + XT(n)*P(n-1)*X(n))
// 	RLS->MatStatus = Matrix_Inverse(&RLS->Mat.Cache_Matrix[1], &RLS->Mat.Cache_Matrix[2]);
// 	// K(n)=[P(n-1)*X(n)]/[(lamda + XT(n)*P(n-1)*X(n))]
// 	RLS->Mat.Cache_Matrix[0].numRows = RLS->Mat.Cache_Matrix[0].numRows;
// 	RLS->Mat.Cache_Matrix[0].numCols = RLS->Mat.Cache_Matrix[2].numCols;
// 	RLS->MatStatus = Matrix_Multiply(&RLS->Mat.Cache_Matrix[0], &RLS->Mat.Cache_Matrix[2], &RLS->Mat.K_Denominator);

// 	// 1/lamda
// 	RLS->Mat.Cache_Vector[0].numRows = RLS->Mat.Lamda.numRows;
// 	RLS->Mat.Cache_Vector[0].numCols = RLS->Mat.Lamda.numCols;
// 	RLS->MatStatus = Matrix_Inverse(&RLS->Mat.Lamda, &RLS->Mat.Cache_Vector[0]);

// 	// P(n-1)*1/lamda
// 	RLS->Mat.Cache_Vector[0].numRows = RLS->Mat.P.numRows;
// 	RLS->Mat.Cache_Vector[0].numCols = RLS->Mat.Cache_Vector[0].numCols;
// 	RLS->MatStatus = Matrix_Multiply(&RLS->Mat.P, &RLS->Mat.Cache_Vector[0], &RLS->Mat.Cache_Matrix[0]);

// 	// K(n)*XT(n)
// 	RLS->Mat.Cache_Vector[1].numRows = RLS->Mat.K_Denominator.numRows;
// 	RLS->Mat.Cache_Vector[1].numCols = RLS->Mat.XT.numCols;
// 	RLS->MatStatus = Matrix_Multiply(&RLS->Mat.K_Denominator, &RLS->Mat.XT, &RLS->Mat.Cache_Vector[1]);
// 	// 1/lamda*P(n-1)
// 	RLS->Mat.Cache_Vector[2].numRows = RLS->Mat.Lamda.numRows;
// 	RLS->Mat.Cache_Vector[2].numCols = RLS->Mat.P.numCols;
// 	RLS->MatStatus = Matrix_Multiply(&RLS->Mat.Lamda, &RLS->Mat.P, &RLS->Mat.Cache_Vector[2]);
// 	// 1/lamda*K(n)*XT(n)*P(n-1)
// 	RLS->Mat.Cache_Matrix[1].numRows = RLS->Mat.Cache_Vector[1].numRows;
// 	RLS->Mat.Cache_Matrix[1].numCols = RLS->Mat.Cache_Vector[2].numCols;
// 	RLS->MatStatus = Matrix_Multiply(&RLS->Mat.Cache_Vector[1], &RLS->Mat.Cache_Vector[2], &RLS->Mat.Cache_Matrix[1]);
// 	// P(n)=P(n-1)*1/lamda - 1/lamda*K(n)*XT(n)*P(n-1)
// 	RLS->Mat.Cache_Matrix[2].numRows = RLS->Mat.Cache_Matrix[0].numRows;
// 	RLS->Mat.Cache_Matrix[2].numCols = RLS->Mat.Cache_Matrix[1].numCols;
// 	RLS->MatStatus = Matrix_Subtract(&RLS->Mat.Cache_Matrix[0], &RLS->Mat.Cache_Matrix[1], &RLS->Mat.Cache_Matrix[2]);

// 	for (uint8_t i = 0; i < RLS->P_Size * RLS->P_Size; i++)
// 		RLS->Data.P[i] = RLS->Data.Cache_Matrix[2][i];

// 	// W(n)=W(n-1)+K(n)*E(n)
// 	RLS->Mat.Cache_Vector[0].numRows = RLS->Mat.W.numRows;
// 	RLS->Mat.Cache_Vector[0].numCols = RLS->Mat.E.numCols;
//     RLS->MatStatus = Matrix_Multiply(&RLS->Mat.K_Denominator, &RLS->Mat.E, &RLS->Mat.Cache_Vector[0]);
// 	RLS->MatStatus = Matrix_Add(&RLS->Mat.W, &RLS->Mat.Cache_Vector[0], &RLS->Mat.Output);

// 	for (uint8_t i = 0; i < RLS->X_Size; i++)
// 		RLS->Data.W[i] = RLS->Data.Output[i];
// }
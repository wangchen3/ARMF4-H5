/*
 * markDetection.h
 *
 *  Created on: Jan 9, 2026
 *      Author: 11744
 */
#ifndef MARKDETECTION_H_
#define MARKDETECTION_H_
#include <string.h>
#include <math.h>
#include "KS_FB_RoundSample.h"
#include "modbus485.h"
#include "calcerr.h"
#include "KS_FB_VISU.h"
#include "StSample.h"

/* 全自动套印色标检测编译闸门(自moonboxpro 8.4同名闸门移植,按芯片分流):
 * F4:app区FLASH仅128K(0x08020000起,前128K为引导程序),编入本模块(~22K text)+置信度
 *     模块后余量过薄(实测加置信度后仅剩~2K)——默认0整体不编译:markDetection.c整个
 *     翻译单元与app.c调用点一并剔除,模块零RAM/Flash占用,要启用改1重新编译即可,
 *     代码完整保留未删除
 * H5:app区FLASH 960K余量充足,默认1保留全自动套印功能
 * 注意:引用本头文件的#include必须无条件保留——宏定义在本头文件内,若调用方把
 * include也包进#if会把宏锁死在未定义(恒0),启用失效(与moonboxpro main.c同坑同防)
 * |全自动套印封编译宏(为置信度腾F4 FLASH) 2026.12.07 */
#ifndef USE_MARK_DETECTION
#if defined(STM32H562xx)
#define USE_MARK_DETECTION	1
#else
#define USE_MARK_DETECTION	1
#endif
#endif

//#define SAMPLE_POINTS 4000
#define MAX_SIGNALS 30 //信号个数
#define MAX_CLUSTERS 30 //簇个数 注意，使用位域，6位最大到63，不可大于63
//#define MAX_CLUSTER_SIZE 12 //簇大小
#define CLUSTER_RADIUSMM 3.0 //聚类半径mm
#define MIN_NEIGHBORS 1 //最小聚类点数,因为代码逻辑不包含当前点，设置成1时核心点的最少点数是2
#define MARKTEMP_COUNT 4//模版色标个数，目前为4 原因是，三个标为引导标，另外一个为三角标
#define REPEAT_SEARCH_ROUNDS 4//重复寻找圈数
// 在文件开头添加定义
#define AMPLITUDE_TOLERANCE 0.3f  // 幅值相对容差，30%
#define USE_NEW_DBSCAN
#define DEBUG_Mode
// ================== 调试开关 ==================
//#ifdef DEBUG_PRINT
//#define PRINT_INFO(...) printf("[INFO] " __VA_ARGS__)
//#define PRINT_DEBUG(...) printf("[DEBUG] " __VA_ARGS__)
//#define PRINT_ERROR(...) printf("[ERROR] " __VA_ARGS__)
//#define PRINT_WARNING(...) printf("[WARNING] " __VA_ARGS__)
//#else
//#define PRINT_INFO(...)
//#define PRINT_DEBUG(...)
//#define PRINT_ERROR(...)
//#define PRINT_WARNING(...)
//#endif

/* ==================== 密度法挪动量(找混色报找不到 -> 主站快速对版 -> 重找一次, 20261222) ====================
 * DENSITY_SHIFT = 1 : 找前色报没找到(第 18 步)第一次进入时, 用【最近一圈的信号列表】(只有起止点) +【本色模板】算一个挪动量(点),
 *                     放 nShiftToSparse, 置 xFlag_ShiftValid. comm.c 把 xFlag_ShiftValid 放 PDU05 bit7 上传,
 *                     邮箱字 iWidth_FindMarkCenter 放 (点数 - DENSITY_MAILBOX_BIAS) —— 恒为负, 和原来放标宽(mm×100, 恒≥0)区分.
 *                     主站(总开关 wSwitchAutoFindSignal.7)读到后快速对版, 等 1 圈, bit4 置 1 让本步回 13 重找一次.
 * DENSITY_SHIFT = 0 : 这段全部编掉, 第 18 步和原来一样.
 * 改法: 改下面一行的默认值, 或在工程选项 C/C++ -> Define 里加 -DDENSITY_SHIFT=0. 编译期开关, 改后要重新编译、烧录.
 *
 * 算法 (只用信号的 nStart/nEnd, 一个 60 字节的局部数组, 没有 4000 点的数组):
 *   别的信号 = 信号列表里不压在本色槽位(半径 + DENSITY_SLOT_PAD)上的 (前色标、更早颜色的标、旧标、毛刺一视同仁)
 *   密集区 D = 本色 4 个槽位里, ±DENSITY_WIN 点内"别的信号"最多的那个槽位 (毛刺只算 1 个, 扎堆的才多; 一个都没有 = 没量)
 *   稀疏区 S = 所有信号里"某信号终点 -> 下一个信号起点"最宽一段空白的中点 (毛刺把空白切两半, 最宽的那半照样选中)
 *   挪动量 d = S - D (折到 ±2000): 把挤在密集区的本色槽位挪到稀疏区所需的位移; 料上的标相对挪 -d.
 *             |d| < DENSITY_MIN_SHIFT 当没量.
 *   12-21 数据 285 个共压圈: 挪后前色标压本色槽位 0.55 -> 0.00 个/圈 (零压叠 284/285).
 * 坐标: 检测头跟着本机组版辊编码器采样, 本色标在这个坐标里不动, 快速对版挪的是料上的标; 下发符号由主站按 SIGN_PLATE_UM 换算 (上机核对).
 * 开销: 4n + 4n + n×n 次整数运算 (n = 信号数 <= 30), 只算一次.
 */
#ifndef DENSITY_SHIFT
	#define DENSITY_SHIFT 1              /* 1 = 开(默认); 0 = 关 */
#endif
#if DENSITY_SHIFT
	#ifndef DENSITY_WIN
		#define DENSITY_WIN 400           /* 数"密集"的窗口: 本色槽位 ±多少点内的别的信号算在旁边 (12-21: 100~600 都在 277~284/285, 400 最好) */
	#endif
	#ifndef DENSITY_MIN_SHIFT
		#define DENSITY_MIN_SHIFT 50      /* 挪动量下限(点): 低于它不挪 (挪了也错不开) */
	#endif
	#ifndef DENSITY_SLOT_PAD
		#define DENSITY_SLOT_PAD 3        /* 本色槽位两端各放宽的点数 */
	#endif
#endif

#pragma pack(1)

// ================== 类型定义 ==================
// 信号检测状态枚举：定义状态机可能的状态
typedef enum
{
    STATE_IDLE = 0,// 空闲状态，等待信号开始
    STATE_IN_SIGNAL, // 处于信号内部
    STATE_SIGNAL_END, // 信号刚结束，短暂停留状态
    STATE_IN_GAP, // 在信号间隔中
} SignalStateEnum;

// 状态机结构体
typedef struct
{
    SignalStateEnum eState;// 当前状态机状态
    short nSignalStart;// 当前信号的起始位置索引
    short nSignalEnd;// 当前信号的结束位置索引
    short nSignalCenter; // 当前信号的中心位置索引
    short nSignalWidth;  // 当前信号的宽度（单位：采样点数）
    unsigned char bSignalValid; // 当前信号是否有效（宽度满足要求）
    unsigned char bySignalCount;// 已检测到的有效信号数量

    // 信号幅值统计
    unsigned char bySignalStartValue;  // 信号起始点的值
    unsigned char bySignalEndValue;    // 信号结束点的值
    unsigned char bySignalMinValue;    // 信号区间内的最小值
    short nSignalMinPos;      // 最小值位置
    unsigned char bySignalAmplitude;            // 信号有效幅值

    // 内外窗口统计
    unsigned int unInnerWindowSum;   // 内部窗口和
    unsigned int unOuterWindowSum;   // 外部窗口和
    unsigned int unInnerWindowCount; // 内部窗口计数
    unsigned int unOuterWindowCount; // 外部窗口计数


    unsigned int unBackgroundCount; // 背景点数计数
} SignalStateMachineT;

// 信号信息结构体
typedef struct
{
    short nStart; // 信号起始位置索引
    short nEnd; // 信号结束位置索引
    short nCenter; // 信号中心位置索引
    short nWidth; // 信号宽度（单位：采样点数）
    short nRadius; // 信号半径（宽度的一半）
    unsigned char bySignalMinValue;//信号极值
    short nSignalMinValueId; // 信号极值索引起始位置索引
    unsigned char byAmplitude;//信号幅值
    unsigned char bValid; // 是否有效（通过宽度过滤）
} SignalInfoT;

// 信号列表结构体
typedef struct
{
    SignalInfoT astSignals[MAX_SIGNALS];// 信号数组，最多存储MAX_SIGNALS
    unsigned char byCount; // 实际有效的信号数量
} SignalListT;

// 轻量级DBSCAN节点结构
typedef struct {
    short nPoint;               // 点的位置索引
    float fScore;              // 匹配分数
    unsigned char bCore : 1;   // 是否为核心点
    unsigned char bVisited : 1; // 是否已访问
    unsigned char byCluster : 6; // 所属簇ID (0-31, 0表示噪声点)
} LightDbscanNodeT;

// 簇统计信息结构
typedef struct {
    unsigned char bySize;      // 簇大小
	short nCenter;            // 计算得到的中心点
	unsigned char bValid;      // 簇是否有效
	float fAverageScore;       // 平均分数
} ClusterStatT;

// 轻量级DBSCAN结构体
typedef struct {
    LightDbscanNodeT astNodes[MAX_SIGNALS];  // 所有节点数组
    ClusterStatT astClusterStats[MAX_CLUSTERS];  // 簇统计信息
    short nClusterRadiusPoint;       // 聚类半径点数
    unsigned char byNodeCount;       // 节点总数
    unsigned char byClusterCount;    // 簇总数
    unsigned char byBestCluster;     // 最佳簇索引
} LightDbscanT;

// 标记模板结构体
typedef struct
{
    unsigned char byMarkType; // 标记类型（顺/逆序等）
    unsigned char byColorId;// 颜色ID
    float fSimilarityThreshold;// 相似度阈值，低于此值不考虑匹配

    unsigned char bySignalCount; // 模板中信号总数量
    short anMidPoints[MARKTEMP_COUNT]; // 信号中点位置数组MAX_SIGNALS
    short anRadii[MARKTEMP_COUNT]; // 信号半径数组MAX_SIGNALS
    unsigned char abyPercentages[MARKTEMP_COUNT];// 宽度百分比数组MAX_SIGNALS
    short nTotalWidth;// 模板总宽度

    //signed char achMarkIds[5]; // 标记点ID（对应模板中的索引，-1表示无效）
    short anRelativePos[MARKTEMP_COUNT];// 相对于第一个信号的偏移量MAX_SIGNALS

    short anLabelPos[MARKTEMP_COUNT];// 检测到的标记点位置MAX_SIGNALS
    short anLabelRadius[MARKTEMP_COUNT]; // 检测到的标记点半径MAX_SIGNALS
    unsigned char abySignalMinValue[MARKTEMP_COUNT]; //信号极值
    short anSignalMinValueId[MARKTEMP_COUNT]; //信号极值位置
    char cFound;// 是否成功找到标记（1=成功，-1=失败，0=未处理）
} MarkTemplateT;

// 信号检测器结构体
typedef struct
{
    float fGirth;  // 版周（单位：mm）
    char cMeanOffset; // 均值偏移量
    short nMinWidth; // 最小信号宽度（过滤用）
    short nMaxWidth;// 最大信号宽度（过滤用）
    short nMaxGap;// 最大信号间隔

    // 窗口大小
    short nInnerWindowSize; // 内部窗口大小
    short nOuterWindowSize; // 外部窗口大小

    SignalStateMachineT stStateMachine; // 信号检测状态机
    SignalListT stSignalList;// 检测到的信号列表
    double dBackgroundStd;   // 背景标准差
    unsigned char bNeedRecalc; // 是否需要重新计算参数
    short anCurLabelPosTemp[REPEAT_SEARCH_ROUNDS];//存储本色四圈位置
    short anPreLabelPosTemp[REPEAT_SEARCH_ROUNDS];//存储本色四圈位置
    float rOuterCoff; // 外滑窗系数
    float rInnerCoff;// 内滑窗系数
    float rSpotWidth;//光斑宽度
} SignalDetectorT;

// 输入参数结构体
typedef struct
{
    unsigned char *pabyImageData; // 图像数据指针
    int nDataLength;// 数据长度

    float fGirth; // 版周
    char cMeanOffset;// 均值偏移
    short nMinWidth;// 最小宽度
    short nMaxWidth;// 最大宽度
    short nMaxGap;// 最大间隙
    float fBaseLine; //当前通道基线

    unsigned char byCurMarkType;// 当前颜色标记类型
    unsigned char byCurColorId;// 当前颜色ID
    signed char byCurTriangleMarkId;// 当前颜色三角形标记ID
    signed char byCurSpecialMarkId;//  当前颜色特殊标记ID
    float fCurSimilarityThreshold;// 当前颜色相似度阈值
    unsigned char byCurSignalCount;// 当前颜色信号数量
    short *paiCurModeMidPoint;// 当前颜色位置中心位置点数数组
    unsigned char*pabyCurModeRadius;// 当前颜色半径数组
    unsigned char *pabyCurPercentages;// 当前颜色百分比数组
    //signed char *pachCurMarkIds; // 当前颜色标记点ID数组

    unsigned char byPreMarkType;// 前一个颜色标记类型
    unsigned char byPreColorId; // 前一个颜色ID
    signed char byPreTriangleMarkId;// 前一个颜色三角形标记ID
    signed char byPreSpecialMarkId;// 前一个颜色特殊标记ID
    float fPreSimilarityThreshold; // 前一个颜色相似度阈值
    unsigned char byPreSignalCount;// 前一个颜色信号数量
    short *paiPreModeMidPoint;// 前一颜色位置中心位置点数数组
    unsigned char*pabyPreModeRadius;// 前一颜色半径数组
    unsigned char *pabyPrePercentages;// 前一个颜色百分比数组
   // signed char *pachPreMarkIds; // 前一个颜色标记点ID数组
} MatlabInputT;

// 输出结果结构体
typedef struct
{
	WORD uiRSampleCounter;//当前使用的粗采样计数
    short anCurLabelPos;// 当前颜色标记点位置
    short anCurLabelRadius; // 当前颜色标记点半径
    char cCurFound; // 当前颜色是否找到标记

    short anPreLabelPos;// 前一个颜色标记点位置
    short anPreLabelRadius;// 前一个颜色标记点半径
    char cPreFound; // 前一个颜色是否找到标记

    unsigned char byDetectedSignalCount;// 检测到的信号数量
} MatlabOutputT;

#pragma pack()
//状态机处理单个采样点
void vProcessSample(SignalStateMachineT* pstStateMachine, unsigned char bySample, unsigned char byPreSignalData,
                   unsigned char bIsSignal, short nPosition,
                   short nMinWidth, short nMaxWidth, short nMaxGap,unsigned char xFlag_SlaveUseCmm_Pro,unsigned char xInclNegative10vSignal);
//内外滑窗二值化处理
unsigned char bDualWindowBinarization(SignalDetectorT *pstDetector,
                                      const unsigned char *pabyData,
                                      short nPosition,
									  unsigned char xFlag_SlaveUseCmm_Pro,
									  unsigned char xInclNegative10vSignal,
                                      unsigned char bUpdateWindows);
//内外滑窗处理信号帧
void vProcessDualWindowFrame(SignalDetectorT *pstDetector, const unsigned char *pabyData ,unsigned char xFlag_SlaveUseCmm_Pro,unsigned char xInclNegative10vSignal);
// 初始化内外滑窗检测器
void vInitDualWindowDetector(SignalDetectorT *pstDetector,
                             float fGirth, char cMeanOffset,
                             short nMinWidth, short nMaxWidth, short nMaxGap);
//初始化标记模板
void vInitMarkTemplate(MarkTemplateT *pstTemplate,
                       unsigned char byMarkType, unsigned char byColorId,
                       float fSimilarityThreshold);
//添加模板信号
unsigned char bAddTemplateSignal(MarkTemplateT *pstTemplate,
                                 short nStart, short nEnd,
                                 unsigned char byPercentage,
								 unsigned char byAmendmentTemp);
// 预计算相对位置
void vPrecomputeRelativePositions(MarkTemplateT *pstTemplate);

//构建标记位置
void vBuildMarkPositions(const MarkTemplateT *pstTemplate, short nBasePosition,
                         short *panPositions);
//查询模板与检测信号的重叠度
short nQueryOverlap(const SignalListT *pstSignals, short nCenter, short nRadius);
//计算模板匹配度
float fCalculateTemplateMatchNew(const MarkTemplateT *pstTemplate,
                                 short nTestCenter,
                                 const SignalListT *pstSignals);
//计算单个模板信号与检测信号的重叠度
short nCalculateSingleSignalOverlap(short nTmplCenter, short nTmplRadius,
                                    short nOffset, const SignalListT* pstSignals);
//计算模板整体重叠度
float fCalculateTemplateOverallOverlap(const MarkTemplateT* pstTemplate,
                                      short nOffset,
                                      const SignalListT* pstSignals);
//检测标记
void vDetectMarksWithNewMatching(const SignalDetectorT* pstDetector,
                                const unsigned char* pabyData,
                                MarkTemplateT* pstTemplate,
                                MarkTemplateT* pstResult);
// 从MATLAB输入创建模板
void vCreateTemplateFromMatlabInputFixed(const MatlabInputT *pstInput,
                                         unsigned char bIsCurrent,
                                         float fGirth,
                                         MarkTemplateT *pstTemplate,
										 unsigned char byAmendmentTemp);
//主MATLAB接口函数
int nMainMatlabInterfaceFixed(const MatlabInputT *pstInput, MatlabOutputT *pstOutput ,StGlobalParam* i_pstStGlobalParam,uint8_t xDealRsData);

/**
 * @brief 独立运行主函数
 * @param argc 参数个数
 * @param argv 参数数组
 * @return 返回码
 */
int KsAutoFindSignal(uint8_t* pbyRoundData1,				//粗采样T1_R起始地址
		uint8_t* pbyRoundData2,				//粗采样T2_R起始地址
		uint8_t* pbyRoundData3,				//粗采样T1_G起始地址
		uint8_t* pbyRoundData4,				//粗采样T2_G起始地址
		uint8_t* pbyRoundData5,				//粗采样T1_B起始地址
		uint8_t* pbyRoundData6,				//粗采样T2_B起始地址
		unsigned char i_xEn,
			StGlobalParam* i_pstStGlobalParam,
			uint8_t xDealRsData
			);
#endif /* MARKDETECTION_H_ */

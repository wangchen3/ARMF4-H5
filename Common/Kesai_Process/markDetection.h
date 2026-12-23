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

/* ==================== 新算法 / 老算法 总开关(20261215, 找标算法) ====================
 * MARK_FIND_NEW_ALGO = 1 : 新算法 —— markDetection.c 里“新增信号法”整段(NEW_SIGNAL_* 子宏、记录本色圈信号、找前色跳过旧信号簇、投票放行)全部编入
 * MARK_FIND_NEW_ALGO = 0 : 老算法 —— 实机在用版本(原固件 + 三角标门控宽度 1/2); markDetection.c 里 #if MARK_FIND_NEW_ALGO 的各段全部编掉,
 *                         预处理后的源码与 apsim\fw_sim\variants\gate12\markDetection.c 相同
 * 改法: 改下面一行的默认值, 或在工程选项 C/C++ -> Define 里加 MARK_FIND_NEW_ALGO=0。编译期开关, 改后要重新编译、烧录。
 * 宽度门 1/2 那一行(vGateClusterByTriangle 里的 nTriWidthMin)不在开关范围内: 老算法也是 1/2。
 */
#ifndef MARK_FIND_NEW_ALGO
	#define MARK_FIND_NEW_ALGO 1             /* 1 = 新算法(默认); 0 = 老算法 */
#endif

/* 新增信号法(找混色)的 7 个子宏: 只有 markDetection.c 里 #if MARK_FIND_NEW_ALGO 的各段用到, 所以也包在总开关里面;
   写法和默认值没变, 工程选项里用 -D 覆盖仍然有效。算法说明见 markDetection.c 里该段开头的注释 */
#if MARK_FIND_NEW_ALGO
	#ifndef NEW_SIGNAL_TOL
		#define NEW_SIGNAL_TOL 3             /* 起止容差(点): 实测信号起止都在某已记信号 ±NEW_SIGNAL_TOL 内视为未变(旧信号) */
	#endif
	#ifndef NEW_SIGNAL_CHANGED_AS_NEW
		#define NEW_SIGNAL_CHANGED_AS_NEW 1  /* 1 = 变了(有重叠但超容差)算新增(不跳过); 0 = 变了不算新增(按旧信号跳过) */
	#endif
	#ifndef NEW_SIGNAL_NONE_FOUND
		#define NEW_SIGNAL_NONE_FOUND 1      /* 找前色且所有簇都不通过时: 1 = 报没找到(cFound=0); 0 = 退回现行门控(保持得分最高簇) */
	#endif
	/* ---- 第二轮新增 4 个宏(默认全关, 全关时目标代码与上一轮逐位一致) ---- */
	#ifndef NEW_SIGNAL_OLD_TRI_MIN_NEW
		#define NEW_SIGNAL_OLD_TRI_MIN_NEW 2 /* 0=关(三角标对到旧信号直接跳过该簇); 2或3=三角标对到旧信号时,看另外三标(引导/圆/旗)
											预测位置3×半径内最近实测信号, 至少N个是"新增或变了"才放行该簇, 否则照旧跳过(仅找前色)
											20261215 改法默认值: 2(推荐口径, 找混色_新增信号法_验证报告2 的 T2 档) */
	#endif
	#ifndef NEW_SIGNAL_USE_MIN
		#define NEW_SIGNAL_USE_MIN 0         /* 1="变了"判定加极值: 极值差≥NEW_SIGNAL_MINVAL_D 或 极值位置差≥NEW_SIGNAL_MINPOS_D 也算"变了" */
	#endif
	#ifndef NEW_SIGNAL_MINVAL_D
		#define NEW_SIGNAL_MINVAL_D 60       /* 极值差判定阈(0~255): |实测极值-记录极值|≥此值算"变了"(第1路推荐值) */
	#endif
	#ifndef NEW_SIGNAL_MINPOS_D
		#define NEW_SIGNAL_MINPOS_D 2        /* 极值位置差判定阈(点): 极值位置差≥此值算"变了"(第1路推荐值) */
	#endif

/* ==================== 密度法挪动量(找混色报找不到 -> 主站快速对版 -> 重找一次, 20261222) ====================
 * DENSITY_SHIFT = 1 : 找本色成功时 (第 7 步, 只记第一次成功) 用【那一圈的信号列表】(只有起止点, 那一圈只有本色) 算一个挪动量(点),
 *                     放 nShiftToSparse 记住; 找前色报没找到(第 18 步)时置 xFlag_ShiftValid 报给主站.
 *                     comm.c 把 xFlag_ShiftValid 放 PDU05 bit7 上传,
 *                     邮箱字 iWidth_FindMarkCenter 放 (点数 - DENSITY_MAILBOX_BIAS) —— 恒为负, 和原来放标宽(mm×100, 恒≥0)区分.
 *                     主站(总开关 wSwitchAutoFindSignal.7)读到后快速对版, 等 1 圈, bit4 置 1 让本步回 13 重找一次.
 * DENSITY_SHIFT = 0 : 这段全部编掉, 第 18 步和原来一样.
 * 改法: 改下面一行的默认值, 或在工程选项 C/C++ -> Define 里加 -DDENSITY_SHIFT=0. 编译期开关, 改后要重新编译、烧录.
 *
 * 算法 (只用信号的 nStart/nEnd 和本色三角标位置, 没有数组):
 *   稠密区 D = 本色三角标的位置 (本色标组的锚)
 *   稀疏区 S = 那一圈里"某信号终点 -> 下一个信号起点"最宽一段空白的中点
 *   挪动量 d = S - D (折到 ±2000); |d| < DENSITY_MIN_SHIFT 当没量.
 *   为什么在找本色时算: 那一圈只有本色, 稀疏区好找; 两色叠着的那一圈很难找. 挪完以后本色稠密区让开, 至少不再挡着找前色.
 *   12-21 数据: 按主站下发方向 (混色标往点号增大方向挪 d) 评估, 285 个共压圈挪后前色标压本色槽位 0.55 -> 0.00 个/圈.
 * 坐标: 检测头跟着本机组版辊编码器采样, 本色标在这个坐标里不动, 快速对版挪的是料上的标 (主站 SIGN_PLATE_UM: +1 = 混色标往点号增大方向挪).
 * 开销: n×n 次整数运算 (n = 信号数 <= 30), 只算一次.
 */
#ifndef DENSITY_SHIFT
	#define DENSITY_SHIFT 1              /* 1 = 开(默认); 0 = 关 */
#endif
	#ifndef DENSITY_MIN_SHIFT
		#define DENSITY_MIN_SHIFT 50      /* 挪动量下限(点): |d| 不超过它就不用算出来的量, 改报下面的兜底量 */
	#endif
	#ifndef DENSITY_HALF_TURN_SHIFT
		#define DENSITY_HALF_TURN_SHIFT (-2000)   /* 兜底量 (点) = 半个版周: 12-23 用户定 —— 既然混色已经找不到, 就挪半个版周再重找一次, 不再报"没量"转人工.
		                                            取负号的原因: 主站取量的门槛是邮箱值 < -80.0 (区分标宽 >= 0). +2000 放进邮箱是 2000-10000 = -8000 -> -80.0,
		                                            正好过不了; -2000 是 -12000 -> -120.0, 能过. 环上 +2000 和 -2000 是同一个位置 (折到 ±2000 那一侧都一样) */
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

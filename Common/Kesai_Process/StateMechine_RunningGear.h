#ifndef STATE_MACHINE_RUNNING_GEAR_H
#define STATE_MACHINE_RUNNING_GEAR_H

#include <stdint.h>
#include <stdbool.h>

// ============== 前置类型声明 ==============
// 说明：StGlobalParam, INT, BYTE 已在其他头文件中定义
// 这里仅作前置声明，以便在函数参数中使用
// typedef struct StGlobalParam StGlobalParam;
// 超时时间定义
#define MOVE_TIMEOUT_MS 3000  // 移动超时时间3秒
#define FIND_SIGNAL_TIMEOUT_MS 5000  // 找标超时时间5秒
// ============== [新增] 0. 中断保护宏定义 ==============
// 进入临界区：关闭中断
#define ENTER_CRITICAL()   __disable_irq()
// 退出临界区：开启中断
#define EXIT_CRITICAL()    __enable_irq()

// ============== 公开枚举定义 ==============
/**
 * @brief 状态机状态枚举
 */
typedef enum {
    SM_STATE_IDLE = 0,
    SM_STATE_WAIT_FOR_START,
    SM_STATE_SAMPLING_1,
    SM_STATE_MOVING_1_CHECK,
    SM_STATE_SAMPLING_2,
    SM_STATE_MOVING_2_CHECK,
    SM_STATE_SAMPLING_3,
    SM_STATE_FINAL_MOVING_CHECK,
    SM_STATE_COMPLETE,
    SM_STATE_ERROR
} StateMachineState;

/**
 * @brief 状态机事件枚举
 */
typedef enum {
    SM_EVENT_NONE = 0,
    SM_EVENT_START_SIGNAL,
    SM_EVENT_SAMPLE_COMPLETE,
    SM_EVENT_MOVE_COMPLETE,
    SM_EVENT_TIMEOUT,
    SM_EVENT_ERROR
} StateMachineEvent;

// ============== 公开结构体定义 ==============
/**
 * @brief 最佳点信息结构体
 */
typedef struct {
    float best_width;
    float best_position;
    int   best_index;
    float deviation;
    float target_position;
} BestPointInfo;

// ============== 外部接口函数声明 ==============

/**
 * @brief 初始化状态机
 * @param p_global_param 指向全局参数结构体的指针
 */

void StateMachine_Init(StGlobalParam* p_global_param);

/**
 * @brief 启动自动对中流程
 */
void StateMachine_Start(void);

/**
 * @brief 停止状态机
 */
void StateMachine_Stop(void);

/**
 * @brief 状态机事件处理核心函数
 * @param event 输入事件
 */
void StateMachine_ProcessEvent(StateMachineEvent event);

/**
 * @brief 超时检查函数（需要在主循环或定时器中定期调用）
 */
void StateMachine_CheckTimeout(void);

/**
 * @brief 重置状态机
 */
void ResetStateMachine(void);

/**
 * @brief 启动采样任务（等同于 StateMachine_Start）
 */
void StartSamplingTask(void);

/**
 * @brief 获取状态机当前激活状态
 * @return true-激活中, false-未激活
 */
bool IsStateMachineActive(void);

/**
 * @brief 获取当前状态机状态
 * @return 当前状态枚举
 */
StateMachineState GetCurrentState(void);

/**
 * @brief 获取采样的原始数据
 * @param positions 输出：信号位置数组指针 (int[3])
 * @param widths 输出：宽度数据数组指针 (float[3])
 * @param count 输出：数据点数量
 */
void GetSamplingResults(int** positions, float** widths, int* count);

/**
 * @brief 获取计算出的最佳点信息
 * @return 指向最佳点信息结构体的指针
 */
BestPointInfo* GetBestPointInfo(void);

/**
 * @brief 获取状态机错误代码
 * @return 错误代码 (0表示无错误)
 */
uint8_t GetStateMachineError(void);

// ============== ProSample 包装函数声明 ==============
// 注意：StParam_PDU_Up 也需要在包含此头文件之前定义


// 原始函数声明
extern void KS_FB_ProSample(
    StParam_PDU_Up* i_pstStParam_PDU_Up,
    uint16_t* i_puiFineData1,
    uint16_t* i_puiFineData2,
    int16_t i_iFineSampleFlag,
    StGlobalParam* i_pstStGlobalParam,
    float i_alrBase[2],
    int16_t o_aiError_V[40],
    int16_t o_aiError_H[40],
    int16_t aiFineSample_Data[9],
    uint8_t* i_pxOK_PosConfirmed,
    uint8_t i_xOK_FromMaster,
    float o_alrThreshold[2],
    float o_alrBase_Fs[2],
    uint8_t i_xFlag_SingleMode,
    uint8_t i_byType_Device
);

void KS_FB_ProSample_Wrapper(
    StParam_PDU_Up* i_pstStParam_PDU_Up,
    uint16_t* i_puiFineData1,
    uint16_t* i_puiFineData2,
    int16_t i_iFineSampleFlag,
    StGlobalParam* i_pstStGlobalParam,
    float i_alrBase[2],
    int16_t o_aiError_V[40],
    int16_t o_aiError_H[40],
    int16_t aiFineSample_Data[9],
    uint8_t* i_pxOK_PosConfirmed,
    uint8_t i_xOK_FromMaster,
    float o_alrThreshold[2],
    float o_alrBase_Fs[2],
    uint8_t i_xFlag_SingleMode,
    uint8_t i_byType_Device
);

#endif // STATE_MACHINE_RUNNING_GEAR_H

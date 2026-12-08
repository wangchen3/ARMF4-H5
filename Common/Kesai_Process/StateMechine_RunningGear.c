//#include <stdint.h>
//#include <stdbool.h>
//#include <string.h>
//#include <math.h>
//#include <stdio.h>
//#include <base.h>
//#include <KS_FB_ProSample.h>
//#include <StateMechine_RunningGear.h>
//#include "stm32f4xx_hal.h"
//#include <modbus485.h>
//
//
//// ============== 1. 状态机模块 ==============
//
//// 全局状态机控制结构
//typedef struct {
//    StateMachineState state;
//    bool is_active;
//
//    // 数据存储
//    int signal_position_data[3];     // 信号相对位置（1-4000或-1），仅用于检查有效性
//    float mech_position_data[3];     // 采样点的光纤绝对位置（毫米），用于计算
//    float width_data[3];             // 波形宽度
//
//    // 控制标志
//    bool need_width_sample;
//    uint8_t pending_sample_idx;
//
//    // 位置记录
//    float target_position;           // 本次移动的目标位置
//    uint32_t move_start_time;        // 移动开始时间（用于超时）
//
//    // 最佳点信息
//    BestPointInfo best_info;
//
//    // 错误代码
//    uint8_t error_code;
//
//    // 指向全局参数的指针
//    StGlobalParam* p_global_param;
//} StateMachineCtrl;
//
//static StateMachineCtrl g_sm_ctrl = {0};
//
//
//// ============== 2. 辅助函数 ==============
//// 检查浮点数是否有效
//static bool IsValidFloat(float value) {
//    return !isnan(value) && !isinf(value) && (fabsf(value) < 1e6f);
//}
//
//// 安全设置宽度数据
//static void SetWidthData(uint8_t idx, float width) {
//	ENTER_CRITICAL();
//    if (idx < 3 && IsValidFloat(width)) {
//        g_sm_ctrl.width_data[idx] = width;
//    } else {
//        g_sm_ctrl.error_code = 1;
//        g_sm_ctrl.width_data[idx] = 0.0f;
//    }
//    EXIT_CRITICAL();
//}
//
//// 安全设置位置数据
//static void SetPositionData(uint8_t idx, int signal_position, float mech_position) {
//	ENTER_CRITICAL();
//    if (idx < 3) {
//        g_sm_ctrl.signal_position_data[idx] = signal_position;
//        g_sm_ctrl.mech_position_data[idx] = mech_position;
//    } else {
//        g_sm_ctrl.error_code = 2;
//        g_sm_ctrl.signal_position_data[idx] = -1;
//        g_sm_ctrl.mech_position_data[idx] = 0.0f;
//    }
//    EXIT_CRITICAL();
//}
//
//// 从StGlobalParam获取当前位置
//static float GetCurrentPosition(void) {
//	float pos = 0.0f;
//	ENTER_CRITICAL();
//    if (g_sm_ctrl.p_global_param) {
//        pos = g_sm_ctrl.p_global_param->rPosCur_FiberMove;
//    }
//    EXIT_CRITICAL();
//    return pos;
//}
//
//// 发送移动指令
//static void SendMoveCommand(float distance_mm) {
//	ENTER_CRITICAL();
//    if (g_sm_ctrl.p_global_param) {
//        g_sm_ctrl.p_global_param->rDistanceIn_FiberMove = distance_mm;
//        KSSetDataBit(&g_sm_ctrl.p_global_param->wState_FiberMove,4,1);   // 发送移动确认信号
//    }
//    EXIT_CRITICAL();
//}
//
//// 获取系统时间（用于超时检测）
//static uint32_t GetSystemTick(void) {
//	return HAL_GetTick();  // 需要替换为实际的系统时间函数
//}
//
//// 等待找标完成的函数
//static int WaitForFindSignal(uint32_t timeout_ms) {
//    //uint32_t start_time = GetSystemTick();
//
//    // 先在临界区取一下指针，避免后面判空时指针变了
//    //StGlobalParam* p_param = NULL;
//    //ENTER_CRITICAL();
//    //p_param = g_sm_ctrl.p_global_param;
//    //EXIT_CRITICAL();
//
//    if (!g_sm_ctrl.p_global_param) {
//        return -1;  // 参数指针无效
//    }
//
//// 暂时不需要汪旭阳传参数xFlag_GateMoveFinish，先写成 固定时延后等待完成就行 Yang.zj
////    while (GetSystemTick() - start_time < timeout_ms) {
////    	if (p_param->xFlag_GateMoveFinish) {
////    	    ENTER_CRITICAL();
////    	    // 再次确认指针有效并写入数据
////    	    if (g_sm_ctrl.p_global_param) {
////    	    	g_sm_ctrl.p_global_param->dwGateFinishFSampleCnt = g_sm_ctrl.p_global_param->uiFSampleCounter;
////    	    	g_sm_ctrl.p_global_param->xFlag_WaitNextFSampleRecord = 1;
////    	    }
////    	    EXIT_CRITICAL();
////    	    return 1;
////        }
////    }
////    uint32_t simulate_wait_time = 1000;
////    while (GetSystemTick() - start_time < simulate_wait_time) {
////        // 空转等待，模拟硬件找标过程
////    }
//    ENTER_CRITICAL();
//	if (g_sm_ctrl.p_global_param) {
//		g_sm_ctrl.p_global_param->dwGateFinishFSampleCnt = g_sm_ctrl.p_global_param->uiFSampleCounter;
//		g_sm_ctrl.p_global_param->xFlag_WaitNextFSampleRecord = 1;
//	}
//	EXIT_CRITICAL();
//
//    //return 0;  // 超时
//	return 1; //调试用 Yang.zj
//}
//
//// 找标函数
//static int FindSignal(void) {
//    if (!g_sm_ctrl.p_global_param) {
//        return -1;
//    }
//
//    // 等待找标完成
//    int result = WaitForFindSignal(FIND_SIGNAL_TIMEOUT_MS);
//
//    ENTER_CRITICAL();
//    if (result == 1) {
//        // 找标完成，返回找到的位置
//    	//int pos = g_sm_ctrl.p_global_param ? g_sm_ctrl.p_global_param->iCurLabelPos : -1;
//    	int pos = 127;
//    	EXIT_CRITICAL();
//    	return pos;
//    } else if (result == 0) {
//        // 找标超时
//        g_sm_ctrl.error_code = 10;  // 找标超时错误
//        EXIT_CRITICAL();
//        return -1;
//    } else {
//        // 参数指针无效
//        g_sm_ctrl.error_code = 11;
//        EXIT_CRITICAL();
//        return -1;
//    }
//}
//
//// 获取三角标宽度
//static float GetMarkWidth(void) {
//	float w = 0.0f;
//	ENTER_CRITICAL();
//    if (g_sm_ctrl.p_global_param) {
//    	//w = g_sm_ctrl.p_global_param->mark_trangle_width;
//    	w = 3.0;
//    }
//    EXIT_CRITICAL();
//    return w;
//}
//
//// 获取三角标高度
//static float GetMarkHeight(void) {
//	float h = 0.0f;
//	ENTER_CRITICAL();
//    if (g_sm_ctrl.p_global_param) {
//        //h = g_sm_ctrl.p_global_param->mark_trangle_height;
//    	h = 3.0;
//    }
//    EXIT_CRITICAL();
//    return h;
//}
//
///**
// * @brief 计算偏差量
// * @param best_width 最佳宽度
// * @param standard_value 标准值
// * @param mark_width 色标宽度
// * @param mark_height 色标高度
// * @return 偏差量
// */
//float CalculateDeviation(float best_width, float standard_value, float mark_width, float mark_height) {
//    if (mark_height < 0.001f) {  // 避免除零
//        return 0.0f;
//    }
//
//    float width_ratio = mark_width / mark_height;
//    float diff = fabsf(best_width - standard_value);
//    return diff * width_ratio;
//}
//
///**
// * @brief 计算目标位置
// * @param best_position 最佳位置
// * @param best_width 最佳宽度
// * @param deviation 输出偏差量
// * @return 目标位置
// */
//float CalculateTargetPosition(float best_position, float best_width, float* deviation) {
//    // 获取标准值：三角形高度的一半
//    float standard_value = GetMarkHeight() / 2.0f;
//
//    // 从StGlobalParam获取三角标的宽度和高度
//    float mark_width = GetMarkWidth();
//    float mark_height = GetMarkHeight();
//
//    if (mark_height < 0.001f) {  // 避免除零
//        if (deviation) *deviation = 0.0f;
//        return best_position;
//    }
//
//    // 计算偏差量
//    float dev = CalculateDeviation(best_width, standard_value, mark_width, mark_height);
//    if (deviation) {
//        *deviation = dev;
//    }
//
//    // 根据最佳宽度与标准值的关系确定移动方向
//    if (best_width > standard_value) {
//        // 大于标准值，向左移动（负方向）
//        return best_position - dev;
//    } else if (best_width < standard_value) {
//        // 小于标准值，向右移动（正方向）
//        return best_position + dev;
//    } else {
//        // 等于标准值，不移动
//        return best_position;
//    }
//}
//
//// ============== 4. 状态机实现 ==============
//void StateMachine_Init(StGlobalParam* p_global_param) {
//	ENTER_CRITICAL();
//    g_sm_ctrl.state = SM_STATE_IDLE;
//    g_sm_ctrl.is_active = false;
//    g_sm_ctrl.need_width_sample = false;
//    g_sm_ctrl.pending_sample_idx = 0;
//    g_sm_ctrl.error_code = 0;
//    g_sm_ctrl.p_global_param = p_global_param;
//
//    // 初始化校准参数
//    g_sm_ctrl.target_position = 0.0f;  // 新增初始化
//
//    // 初始化最佳点信息
//    memset(&g_sm_ctrl.best_info, 0, sizeof(g_sm_ctrl.best_info));
//    g_sm_ctrl.best_info.best_index = -1;
//
//    // 初始化数据数组
//    for (int i = 0; i < 3; i++) {
//    g_sm_ctrl.signal_position_data[i] = -1;  // 初始化为无效值
//    g_sm_ctrl.mech_position_data[i] = 0.0f;
//    g_sm_ctrl.width_data[i] = 0.0f;
//}
//    EXIT_CRITICAL();
//    // 增加空指针检查
//    if (p_global_param != NULL) {
//        p_global_param->dwGateFinishFSampleCnt = 0;
//        p_global_param->xFlag_WaitNextFSampleRecord = 0;
//    }
//}
//
//void StateMachine_Start(void) {
//	ENTER_CRITICAL();
//    if (!g_sm_ctrl.p_global_param) {
//        g_sm_ctrl.error_code = 12;  // 全局参数指针未设置
//        EXIT_CRITICAL();
//        return;
//    }
//
//    if (g_sm_ctrl.is_active) {
//    	EXIT_CRITICAL();
//        ResetStateMachine();
//        return;
//
//    }
//
//    // 初始化状态
//    if (g_sm_ctrl.p_global_param) {
//        g_sm_ctrl.p_global_param->xFlag_AutoMidFinish = 0;
//    }
//    g_sm_ctrl.state = SM_STATE_WAIT_FOR_START;
//    g_sm_ctrl.is_active = true;
//    g_sm_ctrl.need_width_sample = false;
//    g_sm_ctrl.error_code = 0;
//    g_sm_ctrl.target_position = 0.0f;
//
//    EXIT_CRITICAL();
//
//    StateMachine_ProcessEvent(SM_EVENT_START_SIGNAL);
//}
//
//void StateMachine_Stop(void) {
//	ENTER_CRITICAL();
//    g_sm_ctrl.is_active = false;
//    // 如果状态是完成，则设置完成信号
//    if (g_sm_ctrl.state == SM_STATE_COMPLETE) {
//       if (g_sm_ctrl.p_global_param) {
//           g_sm_ctrl.p_global_param->xFlag_AutoMidFinish = 1;
//            }
//    }
//    else {
//         // 如果不是完成状态，确保完成信号为0
//         if (g_sm_ctrl.p_global_param) {
//            g_sm_ctrl.p_global_param->xFlag_AutoMidFinish = 0;
//         }
//    }
//
//    // 核心：状态机停止时，统一解锁触发标志
//        if (g_sm_ctrl.p_global_param) {
//            g_sm_ctrl.p_global_param->xFlag_CoarseMove_Triggered = 0;
//        }
//
//    g_sm_ctrl.state = SM_STATE_IDLE;
//    EXIT_CRITICAL();
//}
//
//// 状态机状态切换
//static void SwitchState(StateMachineState new_state) {
//    ENTER_CRITICAL();
//    g_sm_ctrl.state = new_state;
//    EXIT_CRITICAL();
//}
//
//static uint8_t SafeCheckFiberMoving(void) {
//    uint8_t moving = 0;
//    ENTER_CRITICAL();
//    if (g_sm_ctrl.p_global_param) {
//        // Bit0 = 1 表示运动，= 0 表示静止
//        moving = KSGetDataBit(&g_sm_ctrl.p_global_param->wState_FiberMove, 0);
//    }
//    EXIT_CRITICAL();
//    return moving;
//}
//
//static void CalculateBestAndProceed(void) {
//    // 1. 安全拷贝数据
//    int local_pos[3];
//    float local_width[3];
//    float local_mech_pos[3];
//
//    ENTER_CRITICAL();
//    for(int i=0; i<3; i++) {
//        local_pos[i] = g_sm_ctrl.signal_position_data[i];
//        local_width[i] = g_sm_ctrl.width_data[i];
//        local_mech_pos[i] = g_sm_ctrl.mech_position_data[i];
//    }
//    EXIT_CRITICAL();
//
//    // 2. 在栈上计算最佳点
//    int best_index = -1;
//    float min_diff = 1e6f;
//    float standard_value = GetMarkHeight() / 2.0f;
//
//    for (int i = 0; i < 3; i++) {
//        if (local_pos[i] != -1 && IsValidFloat(local_width[i])) {
//            float diff = fabsf(local_width[i] - standard_value);
//            if (diff < min_diff) {
//                min_diff = diff;
//                best_index = i;
//            }
//        }
//    }
//
//    if (best_index < 0) {
//        ENTER_CRITICAL();
//        g_sm_ctrl.error_code = 3; // 三个点全废了
//        g_sm_ctrl.state = SM_STATE_ERROR; // 直接切到错误状态
//        EXIT_CRITICAL();
//        return;
//    }
//
//    // 3. 拿到了最佳点，计算并移动
//    float best_mech_pos = local_mech_pos[best_index];
//    float best_w = local_width[best_index];
//
//    float deviation = 0.0f;
//    float target_pos = CalculateTargetPosition(best_mech_pos, best_w, &deviation);
//    float current_pos = GetCurrentPosition();
//    float move_dist = target_pos - current_pos;
//
//    ENTER_CRITICAL();
//    g_sm_ctrl.best_info.best_width = best_w;
//    g_sm_ctrl.best_info.best_position = best_mech_pos;
//    g_sm_ctrl.best_info.best_index = best_index;
//    g_sm_ctrl.best_info.deviation = deviation;
//    g_sm_ctrl.best_info.target_position = target_pos;
//    g_sm_ctrl.target_position = target_pos;
//    g_sm_ctrl.move_start_time = GetSystemTick();
//    g_sm_ctrl.state = SM_STATE_FINAL_MOVING_CHECK; // 直接切到下一步
//    EXIT_CRITICAL();
//
//    SendMoveCommand(move_dist);
//}
//
//void StateMachine_ProcessEvent(StateMachineEvent event) {
//	// 1. 安全快照当前状态
//	bool is_active;
//	StateMachineState current_state;
//	StGlobalParam* p_param;
//
//	ENTER_CRITICAL();
//	is_active = g_sm_ctrl.is_active;
//	current_state = g_sm_ctrl.state;
//	p_param = g_sm_ctrl.p_global_param;
//	EXIT_CRITICAL();
//
//    if (!is_active && event != SM_EVENT_START_SIGNAL) {
//        return;
//    }
//
//    // 修复：在访问全局参数前先检查
//    if (current_state != SM_STATE_IDLE && current_state != SM_STATE_ERROR && p_param == NULL) {
//    	ENTER_CRITICAL();
//        g_sm_ctrl.error_code = 12;
//        g_sm_ctrl.state = SM_STATE_ERROR;
//        EXIT_CRITICAL();
//        return;
//    }
//
//    switch (current_state) {
//        case SM_STATE_IDLE:
//            if (event == SM_EVENT_START_SIGNAL) {
//            	SwitchState(SM_STATE_WAIT_FOR_START);
//            }
//            break;
//
//        case SM_STATE_WAIT_FOR_START:
//            if (event == SM_EVENT_START_SIGNAL) {
//                // 1. 获取当前光纤位置
//                float current_pos = GetCurrentPosition();
//
//                // 2. 调用FindSignal获取信号位置
//                int signal_pos = FindSignal();
//
//                // 3. 记录数据
//                SetPositionData(0, signal_pos, current_pos);
//
//                // 4. 设置需要采样宽度的标志
//                ENTER_CRITICAL();
//                g_sm_ctrl.need_width_sample = true;
//                g_sm_ctrl.pending_sample_idx = 0;
//
//                // 5. 等待宽度采样完成
//                g_sm_ctrl.state = SM_STATE_SAMPLING_1;
//                EXIT_CRITICAL();
//            }
//            break;
//
//        case SM_STATE_SAMPLING_1:
//            if (event == SM_EVENT_SAMPLE_COMPLETE) {
//            	ENTER_CRITICAL();
//                g_sm_ctrl.need_width_sample = false;
//                EXIT_CRITICAL();
//
//                // 获取三角标宽度
//                float mark_width = GetMarkWidth();
//                if (mark_width < 0.001f) {
//                	ENTER_CRITICAL();
//                    g_sm_ctrl.error_code = 13;  // 三角标宽度无效
//                    EXIT_CRITICAL();
//                    StateMachine_ProcessEvent(SM_EVENT_ERROR);
//                    return;
//                }
//
//                // 获取当前光纤位置
//                float current_pos = GetCurrentPosition();
//                // 计算移动距离：向左移动半个色标宽度
//                float move_dist = -mark_width / 2.0f;  // 向左移动为负
//                ENTER_CRITICAL();
//                g_sm_ctrl.target_position = current_pos + move_dist;
//                // 记录移动开始时间
//                g_sm_ctrl.move_start_time = GetSystemTick();
//                // 进入移动检查状态
//                g_sm_ctrl.state = SM_STATE_MOVING_1_CHECK;
//                EXIT_CRITICAL();
//                // 发送移动指令
//                SendMoveCommand(move_dist);
//            } else if (event == SM_EVENT_ERROR) {
//            	SwitchState(SM_STATE_ERROR);
//            }
//            break;
//
//        case SM_STATE_MOVING_1_CHECK:
//            if (event == SM_EVENT_TIMEOUT) {
//                // 检查是否移动完成
//                if (SafeCheckFiberMoving() == 0) {
//                    float current_pos = GetCurrentPosition();
//                    float target_pos = 0.0f;
//
//                    ENTER_CRITICAL();
//                    target_pos = g_sm_ctrl.target_position;
//                    EXIT_CRITICAL();
//
//                    // 检查是否到达目标位置（允许0.1mm误差）
//                    if (fabsf(current_pos - target_pos) < 0.1f) {
//                        // 获取新位置的信号
//                        int signal_pos = FindSignal();
//                        SetPositionData(1, signal_pos, current_pos);
//
//                        // 设置需要采样宽度的标志
//                        ENTER_CRITICAL();
//                        g_sm_ctrl.need_width_sample = true;
//                        g_sm_ctrl.pending_sample_idx = 1;
//
//                        g_sm_ctrl.state = SM_STATE_SAMPLING_2;
//                        EXIT_CRITICAL();
//                    } else {
//                        // 移动完成但未到达目标位置
//                    	ENTER_CRITICAL();
//                        g_sm_ctrl.error_code = 8;  // 移动未到位错误
//                        g_sm_ctrl.state = SM_STATE_ERROR;
//                        EXIT_CRITICAL();
//                    }
//                } else {
//                	uint32_t start_time = 0;
//                	ENTER_CRITICAL();
//                	start_time = g_sm_ctrl.move_start_time;
//                	EXIT_CRITICAL();
//                	if (GetSystemTick() - start_time > MOVE_TIMEOUT_MS) {
//						ENTER_CRITICAL();
//						g_sm_ctrl.error_code = 4;
//						g_sm_ctrl.state = SM_STATE_ERROR;
//						EXIT_CRITICAL();
//                    }
////                    // 未超时，继续等待下次检查
//                }
//            } else if (event == SM_EVENT_ERROR) {
//                g_sm_ctrl.state = SM_STATE_ERROR;
//            }
//            break;
//
//        case SM_STATE_SAMPLING_2:
//            if (event == SM_EVENT_SAMPLE_COMPLETE) {
//            	ENTER_CRITICAL();
//                g_sm_ctrl.need_width_sample = false;
//                EXIT_CRITICAL();
//
//                // 获取三角标宽度
//                float mark_width = GetMarkWidth();
//                if (mark_width < 0.001f) {
//                	ENTER_CRITICAL();
//                    g_sm_ctrl.error_code = 13;  // 三角标宽度无效
//                    EXIT_CRITICAL();
//                    StateMachine_ProcessEvent(SM_EVENT_ERROR);
//                    return;
//                }
//
//                // 获取当前光纤位置
//                float current_pos = GetCurrentPosition();
//
//                // 计算移动距离：向右移动一个色标宽度
//                float move_dist = mark_width;  // 向右移动为正
//
//                ENTER_CRITICAL();
//                g_sm_ctrl.target_position = current_pos + move_dist;
//                // 记录移动开始时间
//                g_sm_ctrl.move_start_time = GetSystemTick();
//                g_sm_ctrl.state = SM_STATE_MOVING_2_CHECK;
//                EXIT_CRITICAL();
//                // 发送移动指令
//                SendMoveCommand(move_dist);
//
//            } else if (event == SM_EVENT_ERROR) {
//                g_sm_ctrl.state = SM_STATE_ERROR;
//            }
//            break;
//
//        case SM_STATE_MOVING_2_CHECK:
//			if (event == SM_EVENT_TIMEOUT) {
//				// 同样使用硬件判断
//				if (SafeCheckFiberMoving() == 0) {
//					float current_pos = GetCurrentPosition();
//					float target_pos = 0.0f;
//
//					ENTER_CRITICAL();
//					target_pos = g_sm_ctrl.target_position;
//					EXIT_CRITICAL();
//
//					if (fabsf(current_pos - target_pos) < 0.1f) {
//						int signal_pos = FindSignal(); // 不报错
//						SetPositionData(2, signal_pos, current_pos);
//
//						ENTER_CRITICAL();
//						g_sm_ctrl.need_width_sample = true;
//						g_sm_ctrl.pending_sample_idx = 2;
//						g_sm_ctrl.state = SM_STATE_SAMPLING_3;
//						EXIT_CRITICAL();
//					} else {
//						ENTER_CRITICAL();
//						g_sm_ctrl.error_code = 9;
//						g_sm_ctrl.state = SM_STATE_ERROR;
//						EXIT_CRITICAL();
//					}
//				} else {
//					uint32_t start_time = 0;
//					ENTER_CRITICAL();
//					start_time = g_sm_ctrl.move_start_time;
//					EXIT_CRITICAL();
//
//					if (GetSystemTick() - start_time > MOVE_TIMEOUT_MS) {
//						ENTER_CRITICAL();
//						g_sm_ctrl.error_code = 5;
//						g_sm_ctrl.state = SM_STATE_ERROR;
//						EXIT_CRITICAL();
//					}
//				}
//			} else if (event == SM_EVENT_ERROR) {
//				SwitchState(SM_STATE_ERROR);
//			}
//		break;
//
//        case SM_STATE_SAMPLING_3:
//            if (event == SM_EVENT_SAMPLE_COMPLETE) {
//            	ENTER_CRITICAL();
//                g_sm_ctrl.need_width_sample = false;
//                EXIT_CRITICAL();
//
//                // 立即开始计算
//                CalculateBestAndProceed();
//            } else if (event == SM_EVENT_ERROR) {
//                g_sm_ctrl.state = SM_STATE_ERROR;
//            }
//            break;
//
//        case SM_STATE_FINAL_MOVING_CHECK:
//            if (event == SM_EVENT_TIMEOUT) {
//                if (SafeCheckFiberMoving() == 0) {
//                    float current_pos = GetCurrentPosition();
//                    float target_pos = 0.0f;
//
//                    ENTER_CRITICAL();
//                    target_pos = g_sm_ctrl.target_position;
//                    EXIT_CRITICAL();
//
//                    if (fabsf(current_pos - target_pos) < 0.3f) {
//                        ENTER_CRITICAL();
//                        g_sm_ctrl.state = SM_STATE_COMPLETE;
//                        EXIT_CRITICAL();
//                        StateMachine_Stop();
//                    } else {
//                        ENTER_CRITICAL();
//                        g_sm_ctrl.error_code = 10;
//                        g_sm_ctrl.state = SM_STATE_ERROR;
//                        EXIT_CRITICAL();
//                    }
//                } else {
//                    uint32_t start_time = 0;
//                    ENTER_CRITICAL();
//                    start_time = g_sm_ctrl.move_start_time;
//                    EXIT_CRITICAL();
//
//                    if (GetSystemTick() - start_time > MOVE_TIMEOUT_MS) {
//                        ENTER_CRITICAL();
//                        g_sm_ctrl.error_code = 6;
//                        g_sm_ctrl.state = SM_STATE_ERROR;
//                        EXIT_CRITICAL();
//                    }
//                }
//            } else if (event == SM_EVENT_ERROR) {
//                SwitchState(SM_STATE_ERROR);
//            }
//            break;
//
//        case SM_STATE_COMPLETE:
//            // 已完成
//        	//StateMachine_Stop();
//            break;
//
//        case SM_STATE_ERROR:
//        	StateMachine_Stop();
//            break;
//    }
//}
//
//// ============== 5. 修改的ProSample包装函数 ==============
//void KS_FB_ProSample_Wrapper(
//    StParam_PDU_Up* i_pstStParam_PDU_Up,
//    uint16_t* i_puiFineData1,
//    uint16_t* i_puiFineData2,
//    int16_t i_iFineSampleFlag,
//    StGlobalParam* i_pstStGlobalParam,
//    float i_alrBase[2],
//    int16_t o_aiError_V[40],
//    int16_t o_aiError_H[40],
//    int16_t aiFineSample_Data[9],
//    uint8_t* i_pxOK_PosConfirmed,
//    uint8_t i_xOK_FromMaster,
//    float o_alrThreshold[2],
//    float o_alrBase_Fs[2],
//    uint8_t i_xFlag_SingleMode,
//    uint8_t i_byType_Device) {
//
//
//    // 1. 调用原始函数
//    KS_FB_ProSample(i_pstStParam_PDU_Up,
//                   i_puiFineData1,
//                   i_puiFineData2,
//                   i_iFineSampleFlag,
//                   i_pstStGlobalParam,
//                   i_alrBase,
//                   o_aiError_V,
//                   o_aiError_H,
//                   aiFineSample_Data,
//                   i_pxOK_PosConfirmed,
//                   i_xOK_FromMaster,
//                   o_alrThreshold,
//                   o_alrBase_Fs,
//                   i_xFlag_SingleMode,
//                   i_byType_Device);
//
//    // 2. 如果状态机激活且需要采样宽度，则记录宽度
//    if (g_sm_ctrl.is_active &&
//        g_sm_ctrl.need_width_sample) {
//
//        uint8_t idx = g_sm_ctrl.pending_sample_idx;
//        if (idx < 3) {
//            // 从i_pstStGlobalParam获取宽度
//            float width = 0.0f;
////            if (i_pstStGlobalParam->xFlag_WaitNextFSampleRecord == 1 && i_pstStGlobalParam->uiFSampleCounter >= i_pstStGlobalParam->dwGateFinishFSampleCnt) {
////                width = i_pstStGlobalParam->wave_width_T1;
////                SetWidthData(idx, width);
////            // 触发采样完成事件
////                StateMachine_ProcessEvent(SM_EVENT_SAMPLE_COMPLETE);
////                i_pstStGlobalParam->xFlag_WaitNextFSampleRecord = 0;
////                i_pstStGlobalParam->dwGateFinishFSampleCnt = 0;
//			width = i_pstStGlobalParam->wave_width_T1;
//			SetWidthData(idx, width);
//		// 触发采样完成事件
//			StateMachine_ProcessEvent(SM_EVENT_SAMPLE_COMPLETE);
//			i_pstStGlobalParam->xFlag_WaitNextFSampleRecord = 0;
//			i_pstStGlobalParam->dwGateFinishFSampleCnt = 0;
//    }
//}
//}
//
//// ============== 6. 外部接口 ==============
//void StartSamplingTask(void) {
//    StateMachine_Start();
//}
//
//// 超时检查函数（需要定期调用）
//void StateMachine_CheckTimeout(void) {
//    if (!g_sm_ctrl.is_active) {
//        return;
//    }
//
//    // 检查当前是否处于移动检查状态
//    if (g_sm_ctrl.state == SM_STATE_MOVING_1_CHECK ||
//        g_sm_ctrl.state == SM_STATE_MOVING_2_CHECK ||
//        g_sm_ctrl.state == SM_STATE_FINAL_MOVING_CHECK) {
//
//        bool is_time_to_check = false;
//
//        if (GetSystemTick() - g_sm_ctrl.move_start_time > MOVE_TIMEOUT_MS) {
//            is_time_to_check = true;
//        }
//
//        // 只要满足其中一个条件，就通知状态机去处理
//        if (is_time_to_check) {
//            StateMachine_ProcessEvent(SM_EVENT_TIMEOUT);
//        }
//    }
//}
//
//bool IsStateMachineActive(void) {
//    return g_sm_ctrl.is_active;
//}
//
//StateMachineState GetCurrentState(void) {
//    return g_sm_ctrl.state;
//}
//
////
////void GetSamplingResults(int** positions, float** widths, int* count) {
////    if (positions) *positions = g_sm_ctrl.signal_position_data;
////    if (widths) *widths = g_sm_ctrl.width_data;
////    if (count) *count = 3;
////}
//
//void ResetStateMachine(void) {
//    StateMachine_Stop();
//    StateMachine_Init(g_sm_ctrl.p_global_param);
//}
//
//
////BestPointInfo* GetBestPointInfo(void) {
////    return &g_sm_ctrl.best_info;
////}
//
//
//uint8_t GetStateMachineError(void) {
//    return g_sm_ctrl.error_code;
//}

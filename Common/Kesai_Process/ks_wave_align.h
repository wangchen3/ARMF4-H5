/*
 * ks_wave_align.h
 *
 *  在线整波形对齐模块(严格因果, 静态内存, 无动态分配, 不依赖HAL; 单精度浮点为主, 只有 Gauss-Newton 细化解 3 元方程那一步用双精度)
 *  面向 STM32F412ZETx (Cortex-M4F @ 100MHz, 硬件 FPU) / STM32H562 精采样误差链 KS_CalcError_ARC:
 *    1. 挂接位置: calcerr.c 内阈值交点与 alrMidlinePos 算完之后、误差合成之前;
 *       对齐结果写入独立副本, 经独立合成与独立截尾/算术平均后由独立变量并行输出
 *       (纵向: o_iVResult_WA / o_aiVerror_Gate_WA / g_iVResult_WaveAlign;
 *        横向: o_iHResult_WA / o_aiHerror_Gate_WA / g_iHResult_WaveAlign),
 *       完全不覆盖原纵向误差(o_iVResult / aiVerror_Gate)、原横向误差(o_iHResult / aiHerror_Gate)、
 *       原 alrMidlinePos 与横向宽度(alrWidthOfThresholdLevel);
 *    2. 只输出两样东西: 各档阈值的测位位置(纵向) 与 补全后的 50% 切割宽度(横向)。理想形状/补全波形画面不归本模块。
 *  算法标准 = 工程根的 template_fit.py(离线版, 参数字典 PAR)。离线版拿整个文件建一次模板、全文件裁决;
 *  在线版一圈一圈因果地做同样的事(见 ks_wave_align.c 文件头的流程说明), 两者的对应关系:
 *    相同: 双模板(前沿登记取前半 / 后沿登记取后半)、建模板精修(refine_rounds; 在线默认 0 轮)、半模板 IRLS 拟合与亚点细化、
 *          有效性判据、放宽容差重试、跨圈宽度裁决(自由/借宽度)、"不添乱";
 *    在线特有: 续学(首建 min_revs 圈后若学习缓冲还没满则继续收满 KS_WA_KROWS 圈, 满时带 refine_rounds 轮精修升级重建一次并清空状态机历史,
 *          之后锁定模板 —— 对应离线版的"多圈中位数"; 默认 KS_WA_KROWS = 8 = min_revs, 首建时缓冲已满、模板首建即锁定)、"不添乱"做成逐圈滑窗迟滞状态机并锁存零阶偏置(切换无台阶)、失效自愈重学、
 *          刀刃标记(学习时另一沿那批圈的交点互相矛盾 → 该槽另一沿一律借宽度; Python 镜像 ArmWaveAligner.oth_bad 同步);
 *    未移植(离线专有或只管画面): 稳定峰、稳定权、范围裁决、稳定性融合、弱通道慢估计、理想形状与补全线
 *          (兜底式联合全模板对齐 J 两颗芯片默认都不编译, 见 KS_WA_USE_JOINT)。
 *  2026.12.10 提速改法: 搜索参数 other_range 60 → 20、fine_step 0.25 → 0.5(half_range 保持 30), ks_wave_align.c 按 -O2 编译并整理了
 *    评估的内层循环 —— 295 份现场文件上结果不变, 每圈平均耗时约为改前的 48%(见下方"耗时").
 *  移植到别的工程: 按工程根的"波形补全移植文档.md"逐个挂接点做(5 个文件 15 处, 源码里搜"波形补全"可以搜全).
 *  |Yang.zj+用于波形补全对齐 2026.12.08.105047
 *  |Yang.zj+用于波形补全对齐 2026.12.09.132842
 *  |Yang.zj+用于波形补全对齐 2026.12.10.101914
 *  |Yang.zj+用于波形补全对齐 2026.12.10.141133
 *  |Yang.zj+用于波形补全对齐 2026.12.10.193000
 *  |Yang.zj+用于波形补全对齐 2026.12.03.140421
 */

#ifndef KS_WAVE_ALIGN_H_
#define KS_WAVE_ALIGN_H_

#include <stdint.h>
/* 按工程规范(Common/README.md)统一用 BSP_CPU_F4 / BSP_CPU_H5 做芯片条件分流;
 * PC 宿主单测未定义芯片宏时不引入 bsp_compat.h(该文件无芯片宏会 #error), 默认按非 H5 处理 */
#if defined(STM32F412Zx) || defined(STM32H562xx)
#include "bsp_compat.h"
#endif
#ifndef BSP_CPU_H5
#define BSP_CPU_H5				0
#endif
#ifndef BSP_CPU_F4
#define BSP_CPU_F4				0
#endif

/* 总开关(编译期闸门,按芯片分流):
 * 1 = 启用在线整波形对齐并行输出(结果只写o_*_WA / g_*_WaveAlign独立变量,不覆盖原误差链)
 * 0 = 关闭本模块(零开销回退:宏=0时挂接本模块的calcerr.c/KS_FB_ProSample.c/app.c生成的机器码与挂接前逐字节相同);
 *     可由编译选项 -DKS_USE_WAVE_ALIGN=0/1 覆盖
 * 现行分工(2026.12.10 定): F4 上本模块直接关闭, H5 上开启; 两颗芯片的算法配置已经统一(都是 8 行学习 + 不做兜底 J, 见下),
 *     所以 Python 工具里的"在线-F4"只是同一套算法在 2 槽上限下的仿真, F4 固件本身不编译本模块
 * 占用(ARM GCC 13.3.rel1按CubeIDE工程参数全量编译实测,KB=1024;"→"后为现在(2026.12.10, 提速改法之后; 本模块自身按 -O2, 所以比 -Os 时大 5~6K)):
 *   F4(STM32F412,app区FLASH仅128K,0x08020000起,前128K为引导程序;RAM 256K):默认0
 *     模块关闭: Debug FLASH 116.9K / RAM 182.8K,Release FLASH 61.7K / RAM 182.7K
 *     强制开启 Debug(工程-O0,本模块-O2): FLASH 仍溢出约 16.0K,链接失败——装不下(本模块按 -O0 时溢出 25.6K)
 *     强制开启 Release(工程-Os,本模块-O2): FLASH 61.7K → 86.1K (+24.4K,app区128K余41.9K), RAM 182.7K → 227.8K (+45.1K, 余28.2K给栈/堆, 上机前请确认)
 *     需要时改1或加编译选项-DKS_USE_WAVE_ALIGN=1重新编译(仅Release可链接)
 *   H5(STM32H562,app区FLASH 960K;RAM 640K):默认1
 *     Release(工程-Os,本模块-O2): FLASH 107.9K / RAM 260.7K; Debug(工程-O0,本模块-O2): FLASH 185.4K / RAM 260.8K
 *     (本模块单独占用: H5 Release text 22.6K + data 0.2K + bss 78.6K; F4 强开 Release text 22.6K + data 0.2K + bss 44.6K; 余量充足)
 * 注意:引用本头文件的#include必须无条件保留——宏定义在本头文件内,若调用方把include也包进#if会把宏
 * 锁死在未定义(恒0),启用失效(与markDetection.h同坑同防)|波形补全移植 2026.12.03 */
#ifndef KS_USE_WAVE_ALIGN
#if BSP_CPU_H5
#define KS_USE_WAVE_ALIGN		1
#else
#define KS_USE_WAVE_ALIGN		0
#endif
#endif

/* 通道槽数(按芯片分流, 决定 RAM)与每槽学习行数(两颗芯片统一):
 *   每槽 ≈ 学习行数×1.2KB + 两个半模板 6.2KB + 状态 1.3KB
 *   槽数: H5 4 槽(双波门 4 槽 / 单波门 2 槽); F4 2 槽(单波门)
 *   学习行数 KS_WA_KROWS = 8, 两颗芯片同一个值(2026.12.10 起统一用 F4 的做法): 默认 min_revs = 8, 首建时学习环形缓冲已经收满,
 *     模板首建即锁定 —— 不再有 H5 原来的"首建 8 行 → 续学 → 攒满 16 行升级重建一次"(学习期少 8 圈, 少一次建模板, 模板只用 8 行学习行)
 *     要恢复原来的做法用编译选项 -DKS_WA_KROWS=16 (min_revs 的上限跟着 KS_WA_KROWS 走)
 * 可由编译选项 -DKS_WA_MAX_SLOTS=n -DKS_WA_KROWS=m 覆盖 |Yang.zj+用于波形补全对齐 2026.12.10.141133 */
#ifndef KS_WA_MAX_SLOTS
#if BSP_CPU_H5
#define KS_WA_MAX_SLOTS			4
#else
#define KS_WA_MAX_SLOTS			2
#endif
#endif
#ifndef KS_WA_KROWS
#define KS_WA_KROWS				8
#endif
/* 兜底式联合全模板对齐 J(登记沿半模板本圈拟合失败时用整模板救场): 两颗芯片统一关闭(2026.12.10 起统一用 F4 的做法) ——
 * 登记沿拟合失败的那一圈直接退回原始交点. 默认 0 不编译全模板缓冲与代码; 需要时用编译选项 -DKS_WA_USE_JOINT=1 打开
 * (代码保留; Python 镜像对应 PAR["arm_use_joint"]=True) |Yang.zj+用于波形补全对齐 2026.12.10.141133 */
#ifndef KS_WA_USE_JOINT
#define KS_WA_USE_JOINT			0
#endif

/* 测位特征类型(对应 calcerr.h 标型映射, 不依赖 calcerr.h) */
#define KS_WA_FEAT_MID			0	/* 条形标: 纵向取中线 */
#define KS_WA_FEAT_FRONT		1	/* 梯形/三角标(VFLP/VFLN): 纵向取前沿 */
#define KS_WA_FEAT_BACK			2	/* 梯形/三角标(VBLP/VBLN): 纵向取后沿 */

/* 登记沿(直角边在哪一侧, 由色标类型决定; 模板按这条沿对齐学习, 在线也以它为锚):
 * 标记类型 1(线标/矩形)/2/3 → 前沿;  4/5 → 后沿 (calcerr.c 挂接点按 i_iMarkTypId 填) */
#define KS_WA_REG_FRONT			0
#define KS_WA_REG_BACK			1

/* 逐圈状态码(供上位观测/调试) */
#define KS_WA_RES_BYPASS		0	/* 学习期/无效帧/该槽未启用: 保持原始位置 */
#define KS_WA_RES_RAW			1	/* 已就绪但"不添乱"状态机保持原始 */
#define KS_WA_RES_ALIGNED		2	/* 已采用对齐位置 / 借宽度位置 / 对齐中线 / 对齐50%宽度 */

/* 耗时(2026.12.10 提速改法之后: 本文件 -O2 + 评估内层循环整理 + other_range 20 / fine_step 0.5; 单槽一圈 KS_WaveAlign_Process 的指令条数.
 * ARM GCC 13.3.rel1 编出的 Cortex-M4 机器码在指令级仿真器里逐圈数出来的(37 份现场文件, 模板长度中位: 前半 110 点 / 后半 124 点), 不是估算:
 *   学习圈(模板未就绪)             约 2.2~4.8万条; 运行中改了[模板]参数后的那一圈另加约 28 万条(H5: 把 4 个槽整表清零, 一次性; F4 约 14 万条; 上电后第一次调用不多花时间)
 *   普通圈(模板就绪后的每圈)       平均约 91万 条/圈, 单圈最高约 293万 —— 两条沿拟合一遍就过的圈便宜, 要走"放宽容差重试"的圈贵一倍多, 模板越长越贵
 *   建模板那一圈, 精修 0 轮(默认)  首建(8 行即满, 之后不再重建)约 100万条 ~ 237万条
 *   建模板那一圈, 精修 2 轮        首建约 2500~6600 万(同一批现场数据的中位 ~ 95% 分位)  ← 约为默认的 20~45 倍, 所以默认 0 轮
 *   兜底全模板 J 救场的圈          只有 KS_WA_USE_JOINT=1 时才有这种圈, 两颗芯片默认都关
 * 指令条数不是周期数. 按逐指令周期模型(Cortex-M4 @ 100MHz, 不含 Flash 等待)折算成毫秒, 单波门每圈(T1 + T2 两个槽):
 *   平均 23.2 ms, 中位 21.8 ms, 90% 的圈 ≤ 43.8 ms, 99% ≤ 54.3 ms, 最大 63.8 ms
 *   (提速改法之前: 48.5 / 41.4 / 101.1 / 129.5 / 152.5 ms); 模板就绪后单次调用中位 11.7 ms.
 *   两颗芯片主频都是 100MHz, 数值相同; 准数要上板用 DWT->CYCCNT 量.
 * 多个槽同时启用时每圈是各槽相加; 圈内 ARM 还要做精采样 / 原误差链等别的事, 排周期时要把这些一起算(机器每圈最短 100ms).
 *   |Yang.zj+用于波形补全对齐 2026.12.09.132842 |Yang.zj+用于波形补全对齐 2026.12.10.193000 */
/* ================= 运行参数表 =================
 * 算法参数不写死在 #define 里, 全部放在 g_stWaveAlignPar (定义在 ks_wave_align.c)。字段名/含义/默认值与
 * template_fit.py 的参数字典 PAR 同名键一致(默认值大多也相同, 有意不同的几项见下)——Python 侧调好的值可以原样填进来。全为 float, 便于按序号映射到
 * 人机寄存器。改动从下一圈处理起生效。
 * ①怎么填(三选一, 改动都从下一圈处理起生效):
 *   a) 调试器: 直接改全局变量 g_stWaveAlignPar 的成员(上电即为默认表, 任何时刻改都算数; 只在RAM, 掉电不保存);
 *   b) 代码里整表: KS_WaveAlign_ParDefault(&stPar); stPar.xxx = ...; KS_WaveAlign_SetPar(&stPar);
 *   c) 代码里单项: KS_WaveAlign_SetParField(序号, 值) —— 序号 = 成员顺序(从 0 起), 序号/默认/范围见本段末尾的
 *      参数序号表; 将来接人机寄存器时按"寄存器 i ↔ 序号 i"映射即可。
 * ②防误填: 每圈处理前逐项自检——越界夹到边界, NaN 回默认值, 三对关联约束(a_lo≤a_hi、min_pad≤pad_max、keep_hys≤keep_rho)
 *   把前者拉到后者; 两个写入接口同样纠正并返回被纠正的项数。所以调试器里直接写全局也不会把算法写崩。
 *   注意: 被夹/被拉之后值就停在那里, 不会自己回默认(要回默认用 KS_WaveAlign_ResetPar())。
 * ③标 [模板] 的参数参与学习/建模板, 改动后模块自动清模板重新学习(复位序号+1, 再攒 min_revs 圈后恢复);
 *   其余参数立即生效, 不用重学。
 * ④参数表上电/复位后即为默认表(初值与登记表同源), 只在RAM不保存到FLASH; KS_WaveAlign_ResetPar() 恢复默认。
 * ⑤调参时看 KS_WaveAlign_GetDiag(槽号, &stDiag): 模板是否就绪 / 本圈各沿拟合是否有效 / 代价对比度 / 覆盖率 /
 *   残差比 / 对齐位置 / 各"不添乱"状态机的 ρ —— 用来判断某个参数该往哪边调。
 * 字段注释里的记号:
 *   PAR["名"]  = template_fit.py PAR 的同名键, 默认值相同;
 *   在线专有    = Python 离线流程里没有的量(括号里给近义的 PAR 键);
 *   在线仿真 PAR["arm_xxx"] = Python 里 ARM 在线仿真(template_fit.py 的 ArmWaveAligner, Demo 的"在线-F4/H5")用的专属键, 与本模块默认值相同.
 * 与 Python 离线 PAR 默认值有意不同的: iters(在线默认 2, Python 5)、refine_rounds(在线默认 0, Python 2), 以及 2026.12.10 提速改法的
 *   other_range(在线 20, 离线 60)、fine_step(在线 0.5, 离线 0.25) —— 后两项与 Python 在线仿真的 PAR["arm_other_range"] / ["arm_fine_step"] 相同; 见各字段注释。
 * Python PAR 里本模块没有的键: search_mm steep_wg reg_win med_pad_frac(粗定位/模板窗口由主链峰值与固定学习窗完成)、
 *   norm_revs(在线按原始 LSB 叠加, 与 Python 默认相同)、scale_mult(内部量)、stable_ref cov_gain(稳定峰, 选项)、
 *   stab_floor stab_k(稳定权, 选项)、prior_a prior_b(软先验, 选项)、slow_rise(慢坡, 选项)、band_*(范围裁决/稳定性融合)、
 *   weak_*(弱通道慢估计)、clean_* base_local hug* ideal_* amp_fix(理想形状与补全线, 只管画面)。
 * 参数序号表(序号 = 成员顺序 = KS_WaveAlign_SetParField 的 byIdx; 超出取值范围的值写入时夹到边界, NaN 回默认):
 *   序号  参数              默认     取值范围
 *     0   min_revs          8         3 ~ 8   [模板]
 *     1   learn_rej_pt      40        4 ~ 400   [模板]
 *     2   refine_rounds     0         0 ~ 4   [模板]
 *     3   foot_frac         0.02      0 ~ 0.3   [模板]
 *     4   pad_frac          0.15      0 ~ 1   [模板]
 *     5   min_pad           8         0 ~ 64   [模板]
 *     6   pad_max           36        8 ~ 128   [模板]
 *     7   half_hold         0.25      0 ~ 1   [模板]
 *     8   edge_frac         0.3       0.01 ~ 1   [模板]
 *     9   edge_w_eps        0.15      0 ~ 0.99   [模板]
 *    10   max_inc           0.3       0.02 ~ 5   [模板]
 *    11   half_range        30        4 ~ 64
 *    12   other_range       20        4 ~ 64   (2026.12.10 提速改法, 原 60)
 *    13   iters             2         1 ~ 10
 *    14   fine_step         0.5       0.05 ~ 1  (2026.12.10 提速改法, 原 0.25)
 *    15   tukey_c           4.685     1 ~ 20
 *    16   noise_mult        1.5       0.1 ~ 10
 *    17   noise_floor       0.25      0 ~ 10000
 *    18   min_snr           6         0 ~ 1000
 *    19   amp_frac          0.012     0.0001 ~ 0.2
 *    20   scale_floor       1         0.01 ~ 10000
 *    21   a_lo              0.4       0 ~ 10
 *    22   a_hi              2.5       1 ~ 10
 *    23   b_tol             0.4       0 ~ 2
 *    24   use_cover         0.3       0 ~ 1
 *    25   use_contrast      2         1 ~ 100
 *    26   use_contrast_tol  1.2       1 ~ 100
 *    27   use_fit_ratio     2         0.1 ~ 100
 *    28   tol_mult          3         1 ~ 100
 *    29   tol_mult_other    8         1 ~ 100
 *    30   keep_rho          0.36      -1 ~ 1
 *    31   keep_hys          0.1       0 ~ 0.5
 *    32   keep_min_n        12        4 ~ 32
 *    33   width_min         5         0.5 ~ 1000
 *    34   width_jump        0.2       0 ~ 10
 *    35   width_jump_frac   0.2       0 ~ 1
 *    36   min_scope         20        0 ~ 65535
 *    37   selfheal_min_ok   11        1 ~ 32
 *    38   joint_range       40        8 ~ 64
 *    39   joint_contrast    1.25      1 ~ 100
 *   |Yang.zj+用于波形补全对齐 2026.12.08.105047 */
typedef struct {
	/* ---- B. 模板 / 学习期 ---- */
	float	min_revs;			/* 学习圈数: 攒够这么多圈逐点取中位数建模板. [模板] 默认 8 = PAR["min_revs"]; 上限为每槽学习行数(KS_WA_KROWS) */
	float	learn_rej_pt;		/* 学习期离群圈剔除半径(点): 登记位置离各圈中位数超过它的圈不进模板. [模板] 默认 40 在线专有 */
	float	refine_rounds;		/* 建模板精修轮数: 用当前模板把每个学习圈对一遍, 按对齐出来的亚点位置重新登记再取中位数(把模板磨锐).
								* 0 = 不精修. [模板] 默认 0, 有意不同于 PAR["refine_rounds"]=2: 每多一轮精修, 建模板那一圈(首建 / 续学升级重建)都要把
								* 全部学习行各拟合一遍, 那一圈的指令数成倍上涨(见本文件"耗时"一段; 机器每圈最短 100ms, 圈内 ARM 还有别的活);
								* 14 个合成用例上精修 0 / 2 轮的测位精度只差约 1%(测位沿 σ 平均 1.014 / 1.004 点, 50%宽 σ 相同). 要同 Python 就填 2 */
	float	foot_frac;			/* 模板占地 = 中位数波形回落到 foot_frac×幅度 以内的范围(从主峰向两侧走). [模板] 默认 0.02 = PAR["foot_frac"] */
	float	pad_frac;			/* 占地两侧各再留 pad_frac×占地 的基线. [模板] 默认 0.15 = PAR["pad_frac"] */
	float	min_pad;			/* 基线宽度下限(点). [模板] 默认 8 = PAR["min_pad"] */
	float	pad_max;			/* 基线宽度上限(点): 限制模板长度以适配静态模板缓冲. [模板] 默认 36 在线专有(Python 无上限) */
	float	half_hold;			/* 半模板 = 该沿 + 沿顶之后 half_hold×(前后沿区之间的距离) 的一小段顶. [模板] 默认 0.25 = PAR["half_hold"] */
	float	edge_frac;			/* "沿区" = 该半内 |斜率| ≥ edge_frac×该半最大|斜率| 的点. [模板] 默认 0.30 = PAR["edge_frac"] */
	float	edge_w_eps;			/* 最小二乘里平坦点保留的相对权重(沿上的点占主导, 平坦点只钉住基线/顶). [模板] 默认 0.15 = PAR["edge_w_eps"] */
	float	max_inc;			/* 通道级"无色标": 按沿登记后模板逐点不一致度(MAD÷幅度)的中位数高于它 → 建不出模板, 本槽不报对齐位置.
								* 另一沿自己登记的那堆学习行也用它把关: 超过 → 那堆不认(改用登记沿坐标系的叠加结果切), 模板宽只取地标推的,
								* 并进入刀刃模式(该槽另一沿一律借宽度, 保持到复位) |Yang.zj+用于波形补全对齐 2026.12.10.101914
								* [模板] 默认 0.30 = PAR["max_inc"] */
	/* ---- C. 对齐 / 拟合 ---- */
	float	half_range;			/* 登记沿(直角边)搜索半径(点): 围绕锚位的 ±范围. 默认 30 = PAR["half_range"] = 在线仿真 PAR["arm_half_range"]
						* (2026.12.10 提速改法试过 10: 单独改这一项只省约 6% 时间, 原始交点偏差大的机台对齐的圈却明显减少, 保持 30) */
	float	other_range;		/* 另一沿搜索半径(点): 围绕本圈原始 50% 交点. 默认 20 = 在线仿真 PAR["arm_other_range"]
						* (2026.12.10 提速改法 60 → 20: 295 份现场文件上结果不变, 单独改这一项省约 18% 时间; Python 离线 PAR["other_range"] 仍是 60) */
	float	iters;				/* 精搜 IRLS 迭代轮数. 默认 2 (PAR["iters"]=5; 在线为省算力粗搜固定A/b、亚点每格也是 iters 轮; 要同 Python 就填 5) */
	float	fine_step;			/* 亚点细化步长(点): ±1 点内按它扫, 再做冻结权重 Gauss-Newton(连续细化, 所以步长加粗不减精度). 默认 0.5 = 在线仿真 PAR["arm_fine_step"]
						* (2026.12.10 提速改法 0.25 → 0.5: 295 份现场文件上结果不变, 单独改这一项省约 11% 时间; Python 离线 PAR["fine_step"] 仍是 0.25) */
	float	tukey_c;			/* Tukey 双权截断常数. 默认 4.685 = PAR["tukey_c"] */
	float	noise_mult;			/* 残差尺度 = max(noise_mult×噪声σ, amp_frac×粗高度, scale_floor). 默认 1.5 = PAR["noise_mult"] */
	float	noise_floor;		/* 噪声σ估计的下限(LSB). 默认 0.25 = Python noise_sigma() 的下限 */
	float	min_snr;			/* 单圈有色标的最低要求: 有效幅度 ≥ min_snr×高频噪声σ, 否则本圈按无色标旁路(不进统计). 默认 6.0 = PAR["min_snr"] */
	float	amp_frac;			/* 残差尺度的幅度下限比例(Demo"容差‰幅度" = amp_frac×1000). 默认 0.012 = PAR["amp_frac"] */
	float	scale_floor;		/* 残差尺度下限(LSB). 默认 1.0 = PAR["scale_floor"] */
	float	a_lo;				/* 拟合幅度下限 = a_lo×粗高度. 默认 0.40 = PAR["a_lo"] */
	float	a_hi;				/* 拟合幅度上限 = a_hi×粗高度. 默认 2.5 = PAR["a_hi"] */
	float	b_tol;				/* 拟合基线允许偏离门基线 b_tol×粗高度. 默认 0.40 = PAR["b_tol"] */
	float	use_cover;			/* 判"该沿可用": 沿区内点覆盖率下限. 默认 0.30 = PAR["use_cover"] */
	float	use_contrast;		/* 判"该沿可用": 代价对比度下限. 默认 2.0 = PAR["use_contrast"] */
	float	use_contrast_tol;	/* 另一沿放宽容差后仍不够"可用"时: 覆盖率 ≥ use_cover 且 对比度 ≥ 它 → 只算"宽松候选"
								* (位置取本圈原始50%交点, 交给宽度裁决). 默认 1.2 = PAR["use_contrast_tol"] */
	float	use_fit_ratio;		/* 判"该沿可用": 沿区内点残差RMS / 拟合残差尺度 上限. 默认 2.0 = PAR["use_fit_ratio"] */
	float	tol_mult;			/* 登记沿按正常容差不可用时, 把容差放大 tol_mult 倍再试一次. 默认 3.0 = PAR["tol_mult"] */
	float	tol_mult_other;		/* 另一侧沿的放宽倍数(它往往更脏, 还要应付宽度平移). 默认 8.0 = PAR["tol_mult_other"] */
	/* ---- 跨圈裁决 / "不添乱" ---- */
	float	keep_rho;			/* "不添乱": 对齐要把原始50%交点的噪声方差去掉至少这么多才采用 (ρ ≥ keep_rho+keep_hys 切入,
								* ρ < keep_rho−keep_hys 切回). 默认 0.36 = PAR["keep_rho"] */
	float	keep_hys;			/* "不添乱"切入/切回的迟滞(在线逐圈滑窗要防来回跳). 默认 0.10 在线专有 */
	float	keep_min_n;			/* "不添乱"至少要这么多圈可比(样本太少不比). 默认 12 = PAR["keep_min_n"]; 上限为滑窗长度(32) */
	float	width_min;			/* 宽度裁决: 逐圈(自由候选−借宽度)的范围 P90−P10 ≥ width_min 点才算"宽度真变了". 默认 5.0 = PAR["width_min"] */
	float	width_jump;			/* 宽度裁决: 相邻圈之差 > width_jump×范围 记为一次"大跳". 默认 0.20 = PAR["width_jump"] */
	float	width_jump_frac;	/* 宽度裁决: 大跳占比 ≤ width_jump_frac 才算慢变(线性漂移没有大跳). 默认 0.20 = PAR["width_jump_frac"] */
	/* ---- 在线门限(在线专有) ---- */
	float	min_scope;			/* 信号有效幅度低于它(LSB)不参与对齐, 保持原始位置. 默认 20 */
	float	selfheal_min_ok;	/* 近 32 圈里登记沿拟合有效的圈数少于它 → 自动清模板重学(兜底: 门内没有色标时不再报对齐位置). 默认 11 */
	/* ---- 兜底联合全模板对齐 J (仅 KS_WA_USE_JOINT=1 时生效, 两颗芯片默认都关; 字段保留占位以保持参数序号统一) ---- */
	float	joint_range;		/* 兜底全模板 J 在登记锚位基础上的搜索半径(点). 默认 40 = PAR["joint_range"] */
	float	joint_contrast;		/* 兜底全模板 J 有效所需的最小代价对比度. 默认 1.25 = PAR["joint_contrast"] */
} KsWaveAlignPar;

/* 逐圈诊断量(只读观测, 调参时看拟合质量用; 每槽一套, 记该槽最近一圈) |Yang.zj+用于波形补全对齐 2026.12.08.105047 */
typedef struct {
	uint8_t		byReady;		/* 1=模板已建好 */
	uint8_t		byRows;			/* 学习缓冲里的行数(上限 KS_WA_KROWS) */
	uint8_t		byRegEdge;		/* 登记沿: KS_WA_REG_FRONT / KS_WA_REG_BACK */
	uint8_t		byFitOk[2];		/* 本圈各沿拟合 [0]=前沿 [1]=后沿: 0=不可用 1=正常容差可用 2=放宽容差后可用 */
	uint8_t		byJointUsed;	/* 1=本圈登记沿半模板拟合失败, 由兜底全模板 J 救回(仅 KS_WA_USE_JOINT=1 时才可能置 1) */
	uint8_t		byLoose;		/* 另一沿为"宽松候选"(位置取原始50%交点, 交给宽度裁决) */
	uint8_t		byWidthFree;	/* 本圈另一沿: 1=自由(自己的拟合/原始交点) 0=借宽度 */
	uint8_t		byOthBad;		/* 刀刃模式: 1=学习时另一沿那堆学习行的不一致度 > max_inc(各圈另一沿的交点互相矛盾), 本槽另一沿一律借宽度; 保持到复位 */
	uint8_t		byGateF;		/* "不添乱"状态机: 1=采用对齐前沿 */
	uint8_t		byGateB;		/*                      1=采用对齐后沿(自由/借宽度) */
	uint8_t		byGateM;		/*                      1=采用对齐中线 */
	uint8_t		byGateW50;		/*                      1=采用对齐50%宽度 */
	float		fXc;			/* 登记沿锚位(近 16 圈有效拟合的中位数, 门内坐标, 点) */
	float		fRhoF;			/* 各"不添乱"状态机最近一圈的 ρ(样本不足时为上一圈的值) */
	float		fRhoB;
	float		fRhoM;
	float		fRhoW50;
	float		fContrast[2];	/* 本圈各沿拟合代价对比度(中位代价/最优代价) */
	float		fCover[2];		/* 本圈各沿拟合沿区内点覆盖率 */
	float		fFitRatio[2];	/* 本圈各沿拟合沿区残差比 */
	float		fA[2];			/* 本圈各沿拟合幅度 */
	float		fB[2];			/* 本圈各沿拟合基线 */
	float		fX50Fit[2];		/* 本圈对齐得到的各沿 50% 位置(门内坐标, 点) */
	float		fW50Fit;		/* 本圈候选 50% 宽度(点) */
	float		fW50T;			/* 模板 50% 宽(建模板时各圈的中位宽, 点) */
	float		fInc;			/* 最近一次建模板: 模板逐点不一致度(MAD÷幅度)的中位数 */
} KsWaveAlignDiag;

/* 单槽单圈输入(直接取自 calcerr.c 的 StSignalParsingGroupDetail 与 StCalcParam_In) */
typedef struct {
	const uint16_t	*puiFiltered;	/* 3点滑均后的门内波形 auiFSampData_Filtered[iSig] */
	int16_t			iGatePts;		/* 门内点数 i_iEachGatePointsNr (典型 800~1200, ≤3000) */
	float			fBase;			/* 通道基线 alrBase[iSig] */
	uint8_t			xNegPol;		/* 1=反极性(下凹峰), 0=正极性(上凸峰) */
	int16_t			iPeakPos;		/* 门内峰位置 aiPeakValuePos[iSig] */
	float			fScope;			/* 有效峰幅 alrSignalEffectiveScope[iSig] */
	uint8_t			byThresNum;		/* 阈值档数 i_iThresNum (≤3) */
	float			afRatio[3];		/* 各档阈值比例 alrScopeLevelRatio[0..2] */
	uint8_t			axValid[3];		/* 各档原始是否有效 axThresholdLevelValidFlag[iSig][0..2] */
	float			afRawFront[3];	/* 各档原始前沿交点 alrEdgeCrossPointPosLR[iSig][l][0] */
	float			afRawBack[3];	/* 各档原始后沿交点 alrEdgeCrossPointPosLR[iSig][l][1] */
	uint8_t			byFeatType;		/* 纵向测位特征: KS_WA_FEAT_FRONT / BACK / MID */
	uint8_t			xNeedWidth;		/* 1=输出补全50%切割宽度(梯形/三角标横向); 0=跳过另一沿拟合(条形标省算力, 中线按模板宽度借) */
	uint8_t			byRegEdge;		/* 登记沿(直角边在哪侧): KS_WA_REG_FRONT / KS_WA_REG_BACK, 按色标类型填; 改动后该槽自动重学 */
} KsWaveAlignIn;

/* 运行参数表(定义在 ks_wave_align.c; 全槽共用; 上电/复位后为默认表, 不保存到FLASH)。
 * 调试器/人机直接改它的成员即可(上电/复位后为默认表, 不保存到FLASH), 每圈处理前会自检纠正(越界夹边界 / NaN回默认 / 上下限矛盾拉回) */
extern KsWaveAlignPar g_stWaveAlignPar;

/* ---- 运行参数表接口 ---- */
void	KS_WaveAlign_GetPar(KsWaveAlignPar *pstPar);			/* 读当前参数(已校验)的拷贝到 pstPar */
void	KS_WaveAlign_ParDefault(KsWaveAlignPar *pstPar);		/* 只取默认表(不改变当前参数)填进 pstPar */
void	KS_WaveAlign_ResetPar(void);						/* 当前参数恢复默认 */
int16_t	KS_WaveAlign_SetPar(const KsWaveAlignPar *pstPar);	/* 整表覆盖写入(逐项纠正后生效): 返回被纠正(越界/NaN/参数间矛盾)的项数, -1=空指针 */
int16_t	KS_WaveAlign_SetParField(uint8_t byIdx, float fVal);	/* 按序号写一项: 0=原样采纳, 1=已纠正(越界夹边界/NaN回默认/与另一项矛盾被拉回), -1=序号非法 */
uint8_t	KS_WaveAlign_GetParNum(void);						/* 参数项数(= KsWaveAlignPar 成员数) */
void	KS_WaveAlign_GetDiag(int iSlot, KsWaveAlignDiag *pstDiag);	/* 取某槽最近一圈的诊断量 */

/* 复位接口: 全部槽复位(工况/模式/RGB通道/标型/波门跳变时调用) 或 单槽复位 */
void		KS_WaveAlign_ResetAll(void);
void		KS_WaveAlign_ResetSlot(int iSlot);
uint32_t	KS_WaveAlign_GetResetSeq(void);	/* 复位序号(供调用侧同步清独立平均缓冲) */

/* 每圈处理一槽: 将纵向定位结果写入 io_afMidline[0..2](由调用侧传独立副本, 不覆盖原 alrMidlinePos);
 * 若 o_pfFront / o_pfBack 非空, 同时带出 level0 最终前沿/后沿(供测试与诊断);
 * 若 o_pfWidth50 非空且 xNeedWidth=1, 带出补全后的 50% 切割宽度(后沿50% − 前沿50%, 单位: 点; 无效写 -1.0f),
 * 并通过 o_pbyW50State 返回横向宽度状态(KS_WA_RES_BYPASS / RAW / ALIGNED)。
 * 返回值: 纵向状态码 KS_WA_RES_BYPASS / KS_WA_RES_RAW / KS_WA_RES_ALIGNED */
uint8_t		KS_WaveAlign_Process(int iSlot, const KsWaveAlignIn *pstIn,
									 float io_afMidline[3],
									 float *o_pfFront, float *o_pfBack,
									 float *o_pfWidth50, uint8_t *o_pbyW50State);

/* 辅助诊断: 查询当前槽是否已完成学习并就绪(1=就绪, 0=学习中) */
uint8_t		KS_WaveAlign_IsReady(int iSlot);

#endif /* KS_WAVE_ALIGN_H_ */

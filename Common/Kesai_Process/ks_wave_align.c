/*
 * ks_wave_align.c
 *
 *  在线整波形对齐模块(严格因果, 静态内存, 无动态分配; 单精度浮点为主, 只有 Gauss-Newton 细化解 3 元方程那一步用双精度)
 *  算法标准 = 工程根的 template_fit.py(离线版, 参数字典 PAR)。离线版拿整个文件(全部圈)建一次模板、全文件裁决;
 *  在线版一圈一圈因果地做同一套流程(接口/占用见 ks_wave_align.h), 对应关系如下:
 *    学习期(每槽一个学习环形缓冲, 每行存一圈的归一化波形):
 *      各圈按登记沿(直角边)的 50% 交点登记 → 剔除登记位置离中位数超过 learn_rej_pt 的圈
 *      → 在登记坐标系里逐点取中位数(原始 LSB 叠加) → 裁到色标占地(foot_frac)两侧留基线(pad_frac / min_pad / pad_max)
 *      → 归一化、找各档阈值刻度 → 切半模板:
 *        前半模板(含前沿)按前沿登记的那批圈建、后半模板(含后沿)按后沿登记的那批圈建 —— 两半都是锐的(= Python 的 tp / ts);
 *        按另一条沿登记的圈不够、或那批圈互相矛盾(那堆学习行的不一致度 > max_inc)时, 那一半退回用登记沿那批圈建(较糊);
 *        互相矛盾 = 刀刃色标(另一沿贴着 50% 电平有一段平台, 各圈的交点落在平台上不同的位置): 这时模板 50% 宽不取"各圈宽的中位数"
 *        (两种答案的中间值), 只取两张模板的地标推出来的宽, 并给该槽打上刀刃标记(保持到复位);
 *      → 精修 refine_rounds 轮: 用当前半模板把每个学习圈对一遍, 按对齐出来的亚点位置重新登记再取中位数(磨锐); 默认 0 轮 = 不精修, 见头文件 refine_rounds 注释
 *        (= Python fit_channel 的精修循环);
 *      → 不一致度 median(MAD÷幅度) > max_inc 判"无色标", 建不出模板。
 *    在线对齐(每圈):
 *      登记沿: 围绕锚位 xc(近 16 圈有效拟合的中位数) ± half_range 用本沿半模板做 IRLS + Tukey 双权拟合
 *        (粗搜: 步长 2 固定 A/b → Top-3 ±2 精搜 iters 轮 → 亚点 ±1 点按 fine_step 扫、再冻结权重 Gauss-Newton 2 步)
 *        → 有效性(沿区覆盖率 ≥ use_cover, 代价对比度 ≥ use_contrast, 残差比 ≤ use_fit_ratio); 不可用则放宽容差 tol_mult 倍重试;
 *      另一沿(仅横向需要宽度时): 围绕本圈原始 50% 交点 ± other_range 用另一半模板拟合, 放宽 max(tol_mult, tol_mult_other);
 *        放宽后仍不够"可用"但覆盖率够、对比度 ≥ use_contrast_tol → 只算"宽松候选"(位置取本圈原始 50% 交点);
 *      跨圈宽度裁决(另一沿自由 / 借宽度 = 登记沿位置 + 模板宽): 近 32 个候选的"自由宽度"范围 ≥ width_min 且
 *        大跳占比 ≤ width_jump_frac 才判自由, 且只采纳与滑动中位数(窗 5)一致的圈(= Python _width_check 的逐圈因果版);
 *        带刀刃标记的槽例外: 另一沿的原始交点逐圈不可信, 裁决历史照记但一律判借宽度;
 *      "不添乱": 前 / 后 / 中线 / 50%宽 各自比较"对齐位置"与"原始交点"的逐圈差分方差(= Python _keep_stable 的 ρ),
 *        在线做成逐圈滑窗 + 迟滞(keep_rho ± keep_hys)的状态机, 切入瞬间锁存零阶偏置(切换无台阶);
 *      续学: 对齐有效的圈继续进学习缓冲, 攒够半缓冲重建一次模板(= 离线版"全部圈取中位数"的在线近似);
 *      自愈: 近 32 圈登记沿拟合有效的圈数少于 selfheal_min_ok → 自动清模板重学。
 *      两颗芯片统一(2026.12.10 起): KS_WA_KROWS = 8 = 默认 min_revs, 首建时学习缓冲已满 → 模板首建即锁定,
 *        续学升级重建只在 KS_WA_KROWS > min_revs 时才会走到; 兜底式联合全模板对齐 J 两颗芯片默认都不编译(KS_WA_USE_JOINT=0).
 *    未移植(离线专有 / 只管画面): 联合对齐(由"登记沿半模板 + 模板宽度"等价替代)、稳定峰、稳定权、软先验、慢坡取原始交点、
 *      范围裁决、稳定性融合、弱通道慢估计、理想形状与补全线。
 *  仅主循环单线程调用, 不进中断, 非重入。
 *
 *  【参数表】算法参数全部取自运行参数表 g_stWaveAlignPar(类型与字段含义见 ks_wave_align.h 的 KsWaveAlignPar):
 *    默认值 = template_fit.py 参数字典 PAR 同名键的默认值; 留在本文件里的 #define 只剩决定静态内存尺寸的量
 *    (学习行数 / 学习窗 / 半模板最大长度 / 搜索半径上限 / 滑窗长度)和纯算法常数。
 *    每圈处理入口 wa_par_sanitize() 逐项纠正越界/NaN(调试器直接改全局也能自愈);
 *    [模板]参数有改动由 wa_par_sync_tmpl() 发现后自动清模板重学, 其余参数下一圈直接生效。
 *    搜索半径 / 亚点步长(2026.12.10 提速改法, 两颗芯片同时生效): other_range 60 → 20, fine_step 0.25 → 0.5, half_range 保持 30 ——
 *    295 份现场文件上结果不变; 对应 Python 在线仿真的 PAR["arm_half_range"] / ["arm_other_range"] / ["arm_fine_step"]
 *    (Python 离线算法的同名键仍是 30 / 60 / 0.25, 两边有意不同).
 *  【耗时】本文件按 -O2 编译(见下方 #pragma), 配合评估内层循环的两个提速写法(见"在线对齐"一段的说明), 现场数据上每圈平均耗时约为改前的 48%(中位 53%, 90% 分位 43%);
 *    指令条数 / 毫秒数见 ks_wave_align.h 的"耗时"一段. 移植到别的工程: 按工程根的"波形补全移植文档.md"逐个挂接点做.
 *  |Yang.zj+用于波形补全对齐 2026.12.08.105047
 *  |Yang.zj+用于波形补全对齐 2026.12.09.132842
 *  |Yang.zj+用于波形补全对齐 2026.12.10.101914
 *  |Yang.zj+用于波形补全对齐 2026.12.10.141133
 *  |Yang.zj+用于波形补全对齐 2026.12.10.193000
 *  |Yang.zj+用于波形补全对齐 2026.12.03.140421
 */

#include "ks_wave_align.h"
#include <stddef.h>
#include <string.h>
#include <math.h>

/* 宏=0时本翻译单元整体不编译(含静态缓冲,零RAM/Flash占用,不依赖链接器gc-sections,完全回退原行为;与ks_conf_err.c/markDetection.c同做法)|波形补全移植 2026.12.03 */
#if KS_USE_WAVE_ALIGN

/* 本文件按 -O2 编译(工程里别的文件仍按工程设置的优化级别): 拟合的内层循环是浮点累加, -O2 比 -Os 少约 20% 指令, 输出逐位相同.
 * 写成 #pragma 是为了让它跟着本文件走(换工程 / 移植不用再改工程设置). 要在本文件里单步调试时把它注掉即可(只是慢, 结果不变).
 * #pragma 只切换本文件的优化级别, 工程整体级别不是 -O2 时(Release 是 -Os、Debug 是 -O0)与"工程里把本文件单独设成 -O2"相比:
 *   输出同样逐位相同, 指令数多约 4%(现场数据每圈平均 23.2 ms 对 22.3 ms). 想要这 4%, 或者规范不允许在源文件里指定优化级别时:
 *   删掉下面这一行, 在工程里把本文件(或它所在目录)单独设成 -O2(Release / Debug 两个配置都要设).
 * |Yang.zj+用于波形补全对齐 2026.12.10.193000 */
#pragma GCC optimize("O2")

#if KS_WA_KROWS < 3 || KS_WA_KROWS > 32
#error "KS_WA_KROWS must be 3..32"
#endif
#if KS_WA_MAX_SLOTS < 1
#error "KS_WA_MAX_SLOTS must be >= 1"
#endif

/* ---------------- 静态尺寸与算法常数(决定内存布局, 不进参数表) ---------------- */
#define KS_WA_INIT_LEN			600		/* 学习行长(点): 按前沿登记 = 交点前 120 点 + 交点后 480 点; 按后沿登记 = 交点前 480 点 + 交点后 120 点 */
#define KS_WA_UE_FRONT			120		/* 按前沿登记时, 前沿 50% 交点所在的学习行下标 */
#define KS_WA_UE_BACK			480		/* 按后沿登记时, 后沿 50% 交点所在的学习行下标 */
#define KS_WA_MAX_HALF			256		/* 半模板最大长度(超长时: 前半裁左留边保住整条前沿, 后半围绕 50% 刻度保住整条后沿) */
#if KS_WA_USE_JOINT
#define KS_WA_MAX_FULL			384		/* 兜底全模板最大长度(仅 KS_WA_USE_JOINT=1 时编译, 两颗芯片默认都关) */
#define KS_WA_MAX_TMPL			KS_WA_MAX_FULL
#else
#define KS_WA_MAX_TMPL			KS_WA_MAX_HALF
#endif
#define KS_WA_RANGE_MAX			64		/* 搜索半径上限(点): 参数 half_range / other_range / joint_range 的最大值 */
#define KS_WA_SEG_MAX			(KS_WA_MAX_TMPL + 2 * KS_WA_RANGE_MAX + 1)
#define KS_WA_XC_WIN			16		/* 锚位中位数窗口 */
#define KS_WA_HIST_W			32		/* "不添乱"差分方差比 / 宽度裁决历史窗口(= 参数 keep_min_n 的上限) */
#define KS_WA_SORT_MAX			KS_WA_INIT_LEN	/* 共享排序缓冲长度 */
#define KS_WA_SORT_SMALL		32		/* 中位数/排序: 数组个数不超过它用插入排序, 更多用快速选择(取中位)/堆排序(整段排序), 见 wa_median_inplace 上方说明 */
#define KS_WA_SEL_GUARD			32		/* 快速选择切分轮数上限(到了改堆排序收尾, 耗时有确定上界) */

#define KS_WA_Q12_SCALE			4096.0f
#define KS_WA_Q12_INV			(1.0f / 4096.0f)
#define KS_WA_SENTINEL			((int16_t)-32768)

#define KS_WA_ST_INIT			0
#define KS_WA_ST_READY			1

/* ---------------- 运行参数登记表 ---------------- */
/* 参数清单(每个参数一项): 成员名 / 默认值 / 下限 / 上限 / 是否[模板]参数。
 * 分两段: [模板]参数(KS_WA_PAR_T) 参与学习期登记/建模板, 改动后自动清模板重学; 非模板参数(KS_WA_PAR_P) 下一圈直接生效。
 * 顺序必须与头文件 KsWaveAlignPar 的成员顺序一致(= 参数序号), 由下方 KsWaParOrderCheck 编译期核对。
 * 默认值 = template_fit.py 参数字典 PAR 同名键的默认值; 有意不同的几项(在线专有项、iters / refine_rounds, 以及 2026.12.10 提速改法的
 * other_range / fine_step —— 这两项与 Python 在线仿真的 PAR["arm_other_range"] / ["arm_fine_step"] 相同)见头文件字段注释
 * |Yang.zj+用于波形补全对齐 2026.12.08.105047 */
#define KS_WA_PAR_T(X)  																		\
	/* 成员             默认值    下限      上限                        [模板] */						\
	X(min_revs,          8.0f,     3.0f,     (float)KS_WA_KROWS,        1)	/* 学习圈数 */					\
	X(learn_rej_pt,      40.0f,    4.0f,     400.0f,                    1)	/* 学习期离群圈剔除半径(点) */		\
	X(refine_rounds,     0.0f,     0.0f,     4.0f,                      1)	/* 建模板精修轮数(默认 0, 有意不同于 Python 的 2, 原因见头文件该字段注释) */				\
	X(foot_frac,         0.02f,    0.0f,     0.30f,                     1)	/* 模板占地门限(幅度倍) */			\
	X(pad_frac,          0.15f,    0.0f,     1.0f,                      1)	/* 占地两侧基线宽 / 占地 */			\
	X(min_pad,           8.0f,     0.0f,     64.0f,                     1)	/* 基线宽下限(点) */				\
	X(pad_max,           36.0f,    8.0f,     128.0f,                    1)	/* 基线宽上限(点) */				\
	X(half_hold,         0.25f,    0.0f,     1.0f,                      1)	/* 半模板多留的顶 / 沿区间距 */		\
	X(edge_frac,         0.30f,    0.01f,    1.0f,                      1)	/* 沿区: 斜率 / 该半最大斜率 */		\
	X(edge_w_eps,        0.15f,    0.0f,     0.99f,                     1)	/* 平坦点保留的最小相对权 */		\
	X(max_inc,           0.30f,    0.02f,    5.0f,                      1)	/* 无色标: 模板不一致度上限 */

/* 非模板参数: 改动后下一圈直接生效, 不清模板 */
#define KS_WA_PAR_P(X)  																		\
	/* 成员             默认值    下限      上限                        [模板] */						\
	X(half_range,        30.0f,    4.0f,     (float)KS_WA_RANGE_MAX,    0)	/* 登记沿搜索半径(点). 单独改成 10 只省约 6% 时间, 部分机台对齐的圈却明显变差, 保持 30 */			\
	X(other_range,       20.0f,    4.0f,     (float)KS_WA_RANGE_MAX,    0)	/* 另一沿搜索半径(点). 2026.12.10 提速改法 60 → 20: 结果不变, 单独改这一项省约 18% 时间 */			\
	X(iters,             2.0f,     1.0f,     10.0f,                     0)	/* 精搜 IRLS 迭代轮数 */			\
	X(fine_step,         0.5f,     0.05f,    1.0f,                      0)	/* 亚点细化步长(点). 提速改法 0.25 → 0.5: 结果不变, 单独改这一项省约 11% 时间 */				\
	X(tukey_c,           4.685f,   1.0f,     20.0f,                     0)	/* Tukey 双权截断常数 */			\
	X(noise_mult,        1.5f,     0.1f,     10.0f,                     0)	/* 残差尺度的噪声倍数 */			\
	X(noise_floor,       0.25f,    0.0f,     10000.0f,                  0)	/* 噪声σ估计下限(LSB) */			\
	X(min_snr,           6.0f,     0.0f,     1000.0f,                   0)	/* 单圈有色标: 幅度 / 高频噪声σ 下限(0=不判) */	\
	X(amp_frac,          0.012f,   0.0001f,  0.2f,                      0)	/* 残差尺度的幅度下限比例 */		\
	X(scale_floor,       1.0f,     0.01f,    10000.0f,                  0)	/* 残差尺度下限(LSB) */			\
	X(a_lo,              0.40f,    0.0f,     10.0f,                     0)	/* 拟合幅度下限 / 粗高度 */			\
	X(a_hi,              2.50f,    1.0f,     10.0f,                     0)	/* 拟合幅度上限 / 粗高度 */			\
	X(b_tol,             0.40f,    0.0f,     2.0f,                      0)	/* 拟合基线容差 / 粗高度 */			\
	X(use_cover,         0.30f,    0.0f,     1.0f,                      0)	/* 沿区覆盖率下限 */				\
	X(use_contrast,      2.0f,     1.0f,     100.0f,                    0)	/* 代价对比度下限 */				\
	X(use_contrast_tol,  1.2f,     1.0f,     100.0f,                    0)	/* 另一沿"宽松候选"的对比度下限 */	\
	X(use_fit_ratio,     2.0f,     0.1f,     100.0f,                    0)	/* 沿区残差比上限 */				\
	X(tol_mult,          3.0f,     1.0f,     100.0f,                    0)	/* 登记沿放宽容差倍数 */			\
	X(tol_mult_other,    8.0f,     1.0f,     100.0f,                    0)	/* 另一侧沿放宽容差倍数 */			\
	X(keep_rho,          0.36f,    -1.0f,    1.0f,                      0)	/* 不添乱: 噪声方差去除比例门限 */	\
	X(keep_hys,          0.10f,    0.0f,     0.5f,                      0)	/* 不添乱: 切入 / 切回迟滞 */		\
	X(keep_min_n,        12.0f,    4.0f,     (float)KS_WA_HIST_W,       0)	/* 不添乱: 最少可比圈数 */			\
	X(width_min,         5.0f,     0.5f,     1000.0f,                   0)	/* 宽度裁决: (自由−借宽度)范围下限(点) */	\
	X(width_jump,        0.20f,    0.0f,     10.0f,                     0)	/* 宽度裁决: 大跳门限 / 范围 */		\
	X(width_jump_frac,   0.20f,    0.0f,     1.0f,                      0)	/* 宽度裁决: 大跳占比上限 */		\
	X(min_scope,         20.0f,    0.0f,     65535.0f,                  0)	/* 参与对齐的最小有效幅度(LSB) */	\
	X(selfheal_min_ok,   11.0f,    1.0f,     32.0f,                     0)	/* 近 32 圈最少有效圈数(自愈重学门限) */	\
	X(joint_range,       40.0f,    8.0f,     (float)KS_WA_RANGE_MAX,    0)	/* 兜底全模板 J 搜索半径(点; 仅 KS_WA_USE_JOINT=1 时生效) */		\
	X(joint_contrast,    1.25f,    1.0f,     100.0f,                    0)	/* 兜底全模板 J 最小对比度(同上) */
/* 完整清单 = [模板]参数 + 非模板参数(顺序 = 参数序号 = 头文件成员顺序) */
#define KS_WA_PAR_LIST(X)	KS_WA_PAR_T(X) KS_WA_PAR_P(X)

typedef struct {
	uint16_t	uwOff;		/* 成员在 KsWaveAlignPar 里的偏移 */
	float		fDef;		/* 默认值 */
	float		fMin;		/* 取值下限 */
	float		fMax;		/* 取值上限 */
	uint8_t		byTmpl;		/* 1=[模板]参数: 改动后自动清模板重学 */
} KsWaParItem;

#define KS_WA_PAR_ROW(name, def, lo, hi, tmpl)	{ (uint16_t)offsetof(KsWaveAlignPar, name), (def), (lo), (hi), (tmpl) },
static const KsWaParItem s_astWaParItem[] = {
	KS_WA_PAR_LIST(KS_WA_PAR_ROW)
};
#define KS_WA_PAR_NUM		((int)(sizeof(s_astWaParItem) / sizeof(s_astWaParItem[0])))

/* 编译期核对①(成员数): 登记表行数 × float == KsWaveAlignPar 的大小 —— 漏登记 / 重复登记 / 成员不是 float 都会在这里报错 */
typedef char KsWaParNumCheck[(KS_WA_PAR_NUM * (int)sizeof(float) == (int)sizeof(KsWaveAlignPar)) ? 1 : -1];
/* 编译期核对②(顺序): 按清单顺序生成影子结构体, 每个成员的偏移都要与 KsWaveAlignPar 里同名成员相同
 * —— 清单顺序与头文件成员顺序不一致(= 参数序号错位)会在这里报错。影子结构体只用于核对, 不占内存 */
#define KS_WA_PAR_MEMB(name, def, lo, hi, tmpl)	float name;
typedef struct { KS_WA_PAR_LIST(KS_WA_PAR_MEMB) } KsWaParShadow;
#define KS_WA_PAR_ORD(name, def, lo, hi, tmpl)	+ (offsetof(KsWaParShadow, name) == offsetof(KsWaveAlignPar, name))
typedef char KsWaParOrderCheck[((0 KS_WA_PAR_LIST(KS_WA_PAR_ORD)) == KS_WA_PAR_NUM) ? 1 : -1];
/* [模板]参数个数(快照数组长度) */
#define KS_WA_PAR_CNT_T(name, def, lo, hi, tmpl)	+ (tmpl)
#define KS_WA_PAR_TMPL_NUM	(0 KS_WA_PAR_LIST(KS_WA_PAR_CNT_T))
/* 编译期核对③: 标了[模板]的项必须全部登记在 KS_WA_PAR_T 段(模板参数快照数组的长度由 KS_WA_PAR_T 生成) */
typedef char KsWaParTmplCheck[((0 KS_WA_PAR_T(KS_WA_PAR_CNT_T)) == KS_WA_PAR_TMPL_NUM) ? 1 : -1];

/* ---------------- 内部数据结构 ---------------- */
typedef struct {
	float		afRaw[KS_WA_HIST_W];
	float		afAlg[KS_WA_HIST_W];
	float		fBias;			/* 切入瞬间锁存的零阶偏置 median(raw-alg), 保证切换零台阶 */
	float		fRho;			/* 最近一次算出的 ρ(诊断用) */
	uint8_t		byCnt;
	uint8_t		byWr;
	uint8_t		xOn;			/* 1=采纳对齐/借宽, 0=保持原始 */
} KsWaGate;

/* 半模板: 按某一条沿登记对齐后裁出的半段(含该沿), 地标相对 afT[0] */
typedef struct {
	float		afT[KS_WA_MAX_HALF];	/* 归一化模板(峰≈1, 基线≈0) */
	float		afG[KS_WA_MAX_HALF];	/* 斜率平方代价权 (sum = 1) */
	float		afM[KS_WA_MAX_HALF];	/* IRLS 沿主导权 m = eps + (1-eps)×|dT|/max|dT|; ≥ eps+(1-eps)×edge_frac 为沿区 */
	float		fK50;					/* 本沿 50% 刻度 */
	float		afK[3];					/* 本沿各档阈值刻度 */
	uint16_t	uwLen;					/* 实际长度; 0 = 这一半没建出来 */
} KsWaHalfT;

#if KS_WA_USE_JOINT
/* 兜底全模板(仅 KS_WA_USE_JOINT=1 时编译): 按登记沿对齐后的整标形状(含前/后双沿), 仅在登记沿半模板失败时救场 */
typedef struct {
	float		afT[KS_WA_MAX_FULL];
	float		afG[KS_WA_MAX_FULL];
	float		afM[KS_WA_MAX_FULL];
	float		afK50[2];				/* [0]=前沿50% [1]=后沿50% */
	float		afK[2][3];				/* [沿][阈值档] 刻度 */
	uint16_t	uwLen;
} KsWaFullT;
#endif

/* 统一模板只读视图: 半模板与兜底全模板共用同一套拟合函数, 零代码重复 */
typedef struct {
	const float	*pfT;
	const float	*pfG;
	const float	*pfM;
	float		fK50;
	int			iM;
} KsWaTmplView;

static inline KsWaTmplView wa_view_half(const KsWaHalfT *pH)
{
	KsWaTmplView v;
	v.pfT = pH->afT; v.pfG = pH->afG; v.pfM = pH->afM; v.fK50 = pH->fK50; v.iM = (int)pH->uwLen;
	return v;
}
#if KS_WA_USE_JOINT
static inline KsWaTmplView wa_view_full(const KsWaFullT *pF, int iEdge)
{
	KsWaTmplView v;
	v.pfT = pF->afT; v.pfG = pF->afG; v.pfM = pF->afM; v.fK50 = pF->afK50[iEdge]; v.iM = (int)pF->uwLen;
	return v;
}
#endif

/* 学习行: 一圈波形, 按登记沿的 50% 交点对齐到学习行下标 KS_WA_UE_*(整数格) */
typedef struct {
	int16_t		aiData[KS_WA_INIT_LEN];	/* (采样−基线)÷本圈幅度 ×4096; 越出门外 = KS_WA_SENTINEL */
	float		fX0;					/* aiData[0] 的门内位置(整数) */
	float		fScope;					/* 本圈有效峰幅(LSB): 行值×4096⁻¹×fScope = 原始幅度(LSB) */
	float		afRaw[2];				/* 本圈原始 50% 交点(门内坐标) [0]=前沿 [1]=后沿, <0 = 无 */
	float		afFit[2];				/* 本圈拟合 50% 位置(门内坐标), <0 = 无(未拟合或不可用) */
	uint8_t		byFitted;				/* 1 = 已用模板拟合过(afFit 有效) */
} KsWaRow;

typedef struct {
	uint8_t		byState;				/* KS_WA_ST_INIT / KS_WA_ST_READY */
	uint8_t		byRegEdge;				/* 登记沿: 0 = 前沿 / 1 = 后沿(按色标类型, 取自输入 byRegEdge) */
	uint8_t		byRows;					/* 学习环形缓冲里的行数 (≤KS_WA_KROWS) */
	uint8_t		byWr;					/* 环形缓冲写指针 */
	uint8_t		byRebuild;				/* 就绪后又攒了多少行(攒够半缓冲重建一次模板 = 续学) */
	float		afRatioSaved[3];		/* 建模板时的阈值比例(变更时自动重学) */
	KsWaHalfT	stH[2];					/* [0]=前半模板(含前沿) [1]=后半模板(含后沿) */
#if KS_WA_USE_JOINT
	KsWaFullT	stFull;					/* 兜底全模板(按登记沿建, 仅登记沿半模板失败时启用; 仅 KS_WA_USE_JOINT=1 时编译) */
#endif
	float		fInc;					/* 最近一次建模板: 模板不一致度(MAD÷幅度)的中位数(诊断用) */
	float		fW50T;					/* 模板 50% 宽(建模板时各圈的中位宽, 点) */
	float		fXc;					/* 登记沿锚位(近 16 圈有效拟合的中位数, 门内坐标) */
	float		afXcHist[KS_WA_XC_WIN];
	uint8_t		byXcCnt;
	uint8_t		byXcWr;
	uint32_t	uiOkMask;				/* 自愈监控: 近 32 圈登记沿拟合有效位图 */
	uint8_t		byOkSeen;
	KsWaGate	stGateR;				/* "不添乱"状态机: 登记沿 / 另一沿 / 中线 / 50%宽 */
	KsWaGate	stGateO;
	KsWaGate	stGateM;
	KsWaGate	stGateW50;
	uint8_t		byGateLvl;				/* 不添乱状态机上一次用的阈值档(首档变了的那一圈不喂) */
	uint8_t		byGateSrc;				/* 另一沿候选上一次的来源: 1 = 借宽度 / 2 = 自由(来源变了, 相关状态机的历史重攒) */
	uint8_t		byGateOn;				/* 登记 / 另一沿两个状态机上一圈的开关(变了, 中线状态机的历史重攒) */
	uint8_t		xOthBad;				/* 刀刃标记(= Python 镜像 oth_bad): 学习时另一沿那堆学习行的不一致度 > max_inc(各圈另一沿的交点互相矛盾) → 1, 保持到复位; 置位的槽另一沿一律借宽度(占原有的对齐填充字节, 槽大小不变) |Yang.zj+用于波形补全对齐 2026.12.10.101914 */
	float		afD[KS_WA_HIST_W];		/* 宽度裁决历史: 近 32 个候选的"自由宽度"(另一沿自己的位置 − 登记沿位置) */
	uint8_t		byDCnt;
	uint8_t		byDWr;
	KsWaRow		astRow[KS_WA_KROWS];	/* 学习环形缓冲(每槽独占, 各槽可同时学习) */
} KsWaSlot;

/* 单次半模板拟合结果 */
typedef struct {
	float	fSegA;			/* 局部段起点(门内坐标) */
	float	fOff;			/* 模板起点在局部段中的位置(含亚点) */
	float	fA;				/* 拟合幅度 */
	float	fB;				/* 拟合基线 */
	float	fCost;			/* 归一化代价 */
	float	fContrast;		/* 代价对比度(中位代价/最优代价) */
	float	fCover;			/* 沿区内点覆盖率 */
	float	fFitRatio;		/* 沿区内点残差RMS / 严格残差尺度 */
	uint8_t	bySol;			/* 1 = 找到了有效解(幅度/基线在允许范围内) */
	uint8_t	byUsable;		/* 1 = 可用(覆盖率/对比度/残差比都过) */
	uint8_t	byTol;			/* 1 = 放宽容差后的解 */
} KsWaFitRes;

/* 拟合数据源: 在线一圈(滤波后的原始采样) 或 学习行(归一化存储), 统一按"原始幅度(LSB, 已扣除基线)"取值 */
typedef struct {
	const uint16_t	*puiData;	/* 在线: 3 点滑均后的门内波形 */
	const KsWaRow	*pstRow;	/* 学习行 */
	float	fBase;				/* 通道基线(在线) */
	float	fScope;				/* 本圈有效峰幅(LSB) */
	int		iN;					/* 门内点数(在线) */
	float	afBaseBlank[2];		/* 空白窗中位基线(借鉴 Qn 25%外扩 0.5×W25): [0]=左空白 [1]=右空白 */
	uint8_t	axBaseBlank[2];		/* 1 = 对应侧空白窗基线有效 */
	uint8_t	xNegPol;
	uint8_t	xRow;				/* 1 = 取学习行 */
} KsWaSrc;

/* ---------------- 静态 BSS 存储(零堆、零大栈) ---------------- */
static KsWaSlot	s_astSlot[KS_WA_MAX_SLOTS];
static uint32_t	s_uiResetSeq = 0u;

/* 共享暂存区(单线程主循环调用, 非重入): 建模板期与在线对齐期互斥使用, 两段内存共用一块
 * 在线段数组在每次在线调用开头整体重填, 无跨调用存活数据; 建模板段里的中位数波形只在本函数族内存活
 * |Yang.zj+用于波形补全对齐 2026.12.03.140421 */
typedef union {
	struct { float afMed[KS_WA_INIT_LEN]; float afMad[KS_WA_INIT_LEN]; float afTmp[KS_WA_INIT_LEN]; } stBuild;
	struct {
		float	afSeg[KS_WA_SEG_MAX];		/* 局部段(原始幅度) */
		uint8_t	au8Msk[KS_WA_SEG_MAX];		/* 局部段有效掩码(模板伸出门外的部分不参与拟合) */
		float	afShiftT[KS_WA_MAX_TMPL];	/* 亚点平移后的模板 */
		float	afW[KS_WA_MAX_TMPL];		/* IRLS 权 / Gauss-Newton 的模板导数 */
		float	afWb[KS_WA_MAX_TMPL];		/* Gauss-Newton 冻结权 */
		float	afGt[KS_WA_MAX_TMPL];		/* 平移模板的逐点权 m / 模板导数 */
	} stOnline;
} KsWaScratch;
static KsWaScratch	s_uWaScratch;
static float		s_afSort[KS_WA_SORT_MAX];
static KsWaRow		s_stRowTmp;			/* 本圈学习行的暂存(通过自检后才拷进槽的环形缓冲) */

#define s_afMed		(s_uWaScratch.stBuild.afMed)
#define s_afMad		(s_uWaScratch.stBuild.afMad)
#define s_afTmp		(s_uWaScratch.stBuild.afTmp)
#define s_afSeg		(s_uWaScratch.stOnline.afSeg)
#define s_au8Msk	(s_uWaScratch.stOnline.au8Msk)
#define s_afShiftT	(s_uWaScratch.stOnline.afShiftT)
#define s_afW		(s_uWaScratch.stOnline.afW)
#define s_afWb		(s_uWaScratch.stOnline.afWb)
#define s_afGt		(s_uWaScratch.stOnline.afGt)

static int	s_iMedN;			/* s_afMed 里压紧后的中位数波形长度 */
static int	s_iMedX0;			/* 中位数波形有效段起点在登记坐标系(学习行下标)里的位置 */

/* ---------------- 运行参数表 ---------------- */
#define KS_WA_PAR_VAL(name, def, lo, hi, tmpl)	(def),
/* 运行参数表(全槽共用): 上电即为默认表(初值与登记表同源, 不需要额外初始化), 调试器/人机直接改成员即可
 * |Yang.zj+用于波形补全对齐 2026.12.08.105047 */
KsWaveAlignPar g_stWaveAlignPar = { KS_WA_PAR_LIST(KS_WA_PAR_VAL) };
static float		s_afWaParTmpl[KS_WA_PAR_TMPL_NUM] = { KS_WA_PAR_T(KS_WA_PAR_VAL) };	/* 上次建模板时用的[模板]参数快照 */
static KsWaveAlignDiag	s_astWaDiag[KS_WA_MAX_SLOTS];	/* 逐槽诊断量 */

/* 四舍五入成整数(参数全为 float, 圈数/点数类参数取用) */
static inline int wa_ri(float fVal)
{
	return (int)(fVal + 0.5f);
}

static inline float wa_fmax(float a, float b)
{
	return (a > b) ? a : b;
}

static inline float wa_fmin(float a, float b)
{
	return (a < b) ? a : b;
}

/* 取登记表第 i 项对应的参数表成员地址 */
static inline float *wa_par_ptr(const KsWaParItem *pstIt)
{
	return (float *)((uint8_t *)&g_stWaveAlignPar + pstIt->uwOff);
}

/* 单项纠正: NaN→默认值; 越界→夹到边界。返回 1=改动了 |Yang.zj+用于波形补全对齐 2026.12.08.105047 */
static uint8_t wa_par_fix(const KsWaParItem *pstIt, float *pfVal)
{
	if (*pfVal != *pfVal)
	{
		*pfVal = pstIt->fDef;
		return 1;
	}
	if (*pfVal < pstIt->fMin)
	{
		*pfVal = pstIt->fMin;
		return 1;
	}
	if (*pfVal > pstIt->fMax)
	{
		*pfVal = pstIt->fMax;
		return 1;
	}
	return 0;
}

/* 参数间约束: 拟合幅度下限不能高于上限; 基线宽下限不能高于上限; "不添乱"迟滞不能大于门限(否则切入门限 > 1 永远切不进)。
 * 一律把前者拉到后者。返回被改动的项数 |Yang.zj+用于波形补全对齐 2026.12.08.105047 */
static uint8_t wa_par_crossfix(KsWaveAlignPar *pstPar)
{
	uint8_t byFix = 0;
	if (pstPar->a_lo > pstPar->a_hi)
	{
		pstPar->a_lo = pstPar->a_hi;
		byFix++;
	}
	if (pstPar->min_pad > pstPar->pad_max)
	{
		pstPar->min_pad = pstPar->pad_max;
		byFix++;
	}
	if (pstPar->keep_hys > pstPar->keep_rho)
	{
		pstPar->keep_hys = (pstPar->keep_rho > 0.0f) ? pstPar->keep_rho : 0.0f;
		byFix++;
	}
	return byFix;
}

/* 把默认表装进一份参数结构 */
static void wa_par_default_to(KsWaveAlignPar *pstPar)
{
	int i;
	for (i = 0; i < KS_WA_PAR_NUM; i++)
		*(float *)((uint8_t *)pstPar + s_astWaParItem[i].uwOff) = s_astWaParItem[i].fDef;
	(void)wa_par_crossfix(pstPar);
}

/* 参数表自检(每圈处理入口): 逐项纠正越界/NaN——调试器直接改全局也不会把算法写崩 */
static void wa_par_sanitize(void)
{
	int i;
	for (i = 0; i < KS_WA_PAR_NUM; i++)
		wa_par_fix(&s_astWaParItem[i], wa_par_ptr(&s_astWaParItem[i]));
	wa_par_crossfix(&g_stWaveAlignPar);
}

/* [模板]参数与上次建模板时的快照比较, 有改动就清全部槽的模板重新学习(学习期改参数会丢掉已攒的圈, 从头学) */
static void wa_par_sync_tmpl(void)
{
	int i, k = 0;
	uint8_t xChanged = 0;
	float f;

	for (i = 0; i < KS_WA_PAR_NUM; i++)
	{
		if (!s_astWaParItem[i].byTmpl)
			continue;
		f = *wa_par_ptr(&s_astWaParItem[i]);
		if (s_afWaParTmpl[k] != f)
			xChanged = 1;
		s_afWaParTmpl[k] = f;
		k++;
	}
	if (xChanged)
	{
		KS_WaveAlign_ResetAll();
	}
}
/* ---------------- 基础工具函数 ---------------- */

static inline float wa_sample(const uint16_t *puiData, float fBase, uint8_t xNeg, int iIdx)
{
	float v = (float)puiData[iIdx];
	return xNeg ? (fBase - v) : (v - fBase);
}

/* ================= 中位数 / 排序 =================
 * 原实现一律"插入排序后取中间", 代价 O(n²). 采样点多的几处 —— 每次拟合开头估噪声σ要排的两个 n≈130~180 的数组、
 * 粗搜代价的中位数、模板不一致度的中位数 —— 因此占掉普通圈指令数的一成到两成(Cortex-M33 -Os 机器码在指令级仿真器里数出来的:
 * 拟合一遍就过的圈约 24%, 放宽容差重试一遍的圈约 11%), 换掉之后这一项降到 6% 以下.
 * 现在按"调用方事后要不要有序数组"分两条路, 中位数的定义不变
 * (奇数个取升序正中间一个, 偶数个取中间两个的平均), 两个函数都只是打乱数组里元素的先后、元素不多不少,
 * 所以算出来的结果与原来逐位相同:
 *   wa_median_inplace  只要中位值. 本文件取中位数的地方, 事后要么不再碰数组, 要么只是拿数组里的元素逐个算 |x − 中位| 再取一次
 *                      中位数(MAD, 与元素的先后无关):
 *     个数 ≤ KS_WA_SORT_SMALL : 仍是插入排序(十几个元素的数组插入排序最快; 实测门限从 32 降到 16 只再省 0.2%, 降到 12 以下
 *                                反而更慢; 学习期逐点取中位数全是这一档, 没有改动);
 *     个数更多                : 快速选择 wa_select, 只把中位元素"定位"到位(左边都 ≤ 它, 右边都 ≥ 它), 两侧不排, 平均 O(n);
 *   wa_sort_inplace    事后还要按下标取别的名次(目前只有宽度裁决取 P10 / P90 一处): 整段升序排好,
 *                      ≤ KS_WA_SORT_SMALL 个插入排序, 更多用堆排序(原地、不递归, 最坏也 O(n·log n)).
 * 快速选择的三点说明:
 *   1) 轴值取首/中/尾三个元素的中位(一定是数组里已有的值): 数组本来有序、逆序都不会退化;
 *   2) 三路切分(小于/等于/大于轴值的各归一段): 量化数据里重复值很多(差分一大堆 0), 两路切分遇上一堆相等元素会退化成 O(n²),
 *      三路切分把"等于轴值"的整段一次定位完, 整段全是同一个值也是一轮了事;
 *   3) 切分轮数有上限 KS_WA_SEL_GUARD: 万一碰上让切分一直不均匀的数据, 到上限就换堆排序把剩下那一段排完,
 *      单次调用的耗时因此有确定上界, 结果不受影响.
 * 以上对不含 NaN 的任意数据成立(原实现对 NaN 没有定义, 现在同样要求不含 NaN)。 |Yang.zj+用于波形补全对齐 2026.12.09.132842 */

/* 插入排序(升序): 原 wa_median_inplace 里的排序部分, 原样搬出来(小数组用它最划算) */
static void wa_isort(float *pfBuf, int iCnt)
{
	int i, j;
	float fKey;

	for (i = 1; i < iCnt; i++)
	{
		fKey = pfBuf[i];
		for (j = i - 1; j >= 0 && pfBuf[j] > fKey; j--)
			pfBuf[j + 1] = pfBuf[j];
		pfBuf[j + 1] = fKey;
	}
}

static inline void wa_swapf(float *pfBuf, int i, int j)
{
	float fT = pfBuf[i];

	pfBuf[i] = pfBuf[j];
	pfBuf[j] = fT;
}

/* 堆排序用: 大顶堆 pfBuf[0..iN-1] 里把下标 iRoot 的元素沿两个子里较大的那一个往下沉
 * (挖坑法: 先把要沉的值拎出来, 一路只往上挪子结点, 最后才落回坑里) */
static inline void wa_sift(float *pfBuf, int iRoot, int iN)
{
	int iChild;
	float fT = pfBuf[iRoot];

	while ((iChild = 2 * iRoot + 1) < iN)
	{
		if (iChild + 1 < iN && pfBuf[iChild] < pfBuf[iChild + 1])
			iChild++;
		if (!(fT < pfBuf[iChild]))
			break;
		pfBuf[iRoot] = pfBuf[iChild];
		iRoot = iChild;
	}
	pfBuf[iRoot] = fT;
}

/* 堆排序(升序, 原地, 不递归; 比较次数最坏也是 O(n·log n)): 先建大顶堆, 再逐个把堆顶(当前最大)换到末尾 */
static void wa_hsort(float *pfBuf, int iCnt)
{
	int i, iEnd;

	if (iCnt < 2)
		return;
	for (i = iCnt / 2 - 1; i >= 0; i--)
		wa_sift(pfBuf, i, iCnt);
	for (iEnd = iCnt - 1; iEnd > 0; iEnd--)
	{
		wa_swapf(pfBuf, 0, iEnd);
		wa_sift(pfBuf, 0, iEnd);
	}
}

/* 快速选择: 把"升序排好后下标为 iK 的那个元素"放到 pfBuf[iK](它左边都 ≤ 它, 右边都 ≥ 它; 两边内部不排) */
static void wa_select(float *pfBuf, int iCnt, int iK)
{
	int iLo = 0, iHi = iCnt - 1, iGuard = KS_WA_SEL_GUARD;

	while (iHi - iLo >= KS_WA_SORT_SMALL && iGuard > 0)
	{
		int iMid = (iLo + iHi) / 2, i, iLt, iGt;
		float fP;

		/* 轴值 = 首 / 中 / 尾三个元素的中位, 换到中间那个下标上 */
		if (pfBuf[iLo] > pfBuf[iMid])
			wa_swapf(pfBuf, iLo, iMid);
		if (pfBuf[iMid] > pfBuf[iHi])
			wa_swapf(pfBuf, iMid, iHi);
		if (pfBuf[iLo] > pfBuf[iMid])
			wa_swapf(pfBuf, iLo, iMid);
		fP = pfBuf[iMid];
		/* 三路切分: 走完后 [iLo, iLt) < 轴值, [iLt, iGt] == 轴值, (iGt, iHi] > 轴值; i = 正在看的元素 */
		iLt = iLo;
		iGt = iHi;
		i = iLo;
		while (i <= iGt)
		{
			if (pfBuf[i] < fP)
			{
				wa_swapf(pfBuf, iLt, i);
				iLt++;
				i++;
			}
			else if (pfBuf[i] > fP)
			{
				wa_swapf(pfBuf, i, iGt);
				iGt--;
			}
			else
			{
				i++;
			}
		}
		/* 名次 iK 落在哪一段就只留哪一段, 另外两段不用再管 */
		if (iK < iLt)
			iHi = iLt - 1;
		else if (iK > iGt)
			iLo = iGt + 1;
		else
			return;
		iGuard--;
	}
	/* 剩下的一段已经很短(或切分轮数到了上限): 直接堆排序排完 */
	wa_hsort(pfBuf + iLo, iHi - iLo + 1);
}

/* 整段升序排好(事后还要按下标取别的名次 —— 如宽度裁决取 P10 / P90 —— 用这个; 只要中位值用 wa_median_inplace) */
static void wa_sort_inplace(float *pfBuf, int iCnt)
{
	if (iCnt <= KS_WA_SORT_SMALL)
		wa_isort(pfBuf, iCnt);
	else
		wa_hsort(pfBuf, iCnt);
}

/* 中位数: 奇数个取升序正中间一个, 偶数个取中间两个的平均. 会打乱数组里元素的先后(元素不多不少). 见上面"中位数 / 排序"的说明 */
static float wa_median_inplace(float *pfBuf, int iCnt)
{
	int iH = iCnt / 2;

	if (iCnt <= 0)
		return 0.0f;
	if (iCnt <= KS_WA_SORT_SMALL)
	{
		wa_isort(pfBuf, iCnt);
	}
	else
	{
		/* 先把下标 iH 名次(正中间那个; 偶数个时是中间两个里靠后的一个)的元素定位到位, 此时 [0, iH-1] 正好是比较小的 iH 个 */
		wa_select(pfBuf, iCnt, iH);
		if (iCnt & 1)
			return pfBuf[iH];
		/* 偶数个: 下标 iH-1 名次的元素 = 这 iH 个里的最大值. 只读出来, 不动数组(调用方事后还要用整个数组) */
		{
			int j;
			float fLo = pfBuf[0];

			for (j = 1; j < iH; j++)
			{
				if (pfBuf[j] > fLo)
					fLo = pfBuf[j];
			}
			return 0.5f * (fLo + pfBuf[iH]);
		}
	}
	if (iCnt & 1)
		return pfBuf[iH];
	return 0.5f * (pfBuf[iH - 1] + pfBuf[iH]);
}

static void wa_smooth3e(const float *pfIn, float *pfOut, int iN)
{
	int i;
	float fPrev, fCur;
	if (iN <= 0)
		return;
	if (iN == 1)
	{
		pfOut[0] = pfIn[0];
		return;
	}
	fPrev = pfIn[0];
	fCur = pfIn[1];
	pfOut[0] = (2.0f * fPrev + fCur) * (1.0f / 3.0f);
	for (i = 1; i < iN - 1; i++)
	{
		float fNext = pfIn[i + 1];
		pfOut[i] = (fPrev + fCur + fNext) * (1.0f / 3.0f);
		fPrev = fCur;
		fCur = fNext;
	}
	pfOut[iN - 1] = (fPrev + 2.0f * fCur) * (1.0f / 3.0f);
}

static void wa_gradient(const float *pfIn, float *pfOut, int iN)
{
	int i;
	if (iN <= 1)
	{
		if (iN == 1)
			pfOut[0] = 0.0f;
		return;
	}
	pfOut[0] = pfIn[1] - pfIn[0];
	for (i = 1; i < iN - 1; i++)
		pfOut[i] = 0.5f * (pfIn[i + 1] - pfIn[i - 1]);
	pfOut[iN - 1] = pfIn[iN - 1] - pfIn[iN - 2];
}

/* 稳健峰: 取第 3 大值(= 最高 5 个点的中位数, 与 Python robust_peak 同口径), 防止单点尖刺拉高模板归一 */
static float wa_robust_peak(const float *pfIn, int iN)
{
	float a = -1e30f, b = -1e30f, c = -1e30f;
	int i;
	if (iN <= 0)
		return 0.0f;
	if (iN < 3)
	{
		for (i = 0; i < iN; i++)
			if (pfIn[i] > a) a = pfIn[i];
		return a;
	}
	for (i = 0; i < iN; i++)
	{
		float v = pfIn[i];
		if (v >= a)      { c = b; b = a; a = v; }
		else if (v >= b) { c = b; b = v; }
		else if (v > c)  { c = v; }
	}
	return c;
}

/* 从峰 pk 向左/右找首次下穿 thr 的线性插值位置 */
static float wa_find_cross(const float *pfTs, int iN, int iPk, float fThr, int iStep)
{
	int i = iPk;
	while (i > 0 && i < iN - 1)
	{
		int j = i + iStep;
		if (pfTs[i] >= fThr && pfTs[j] < fThr)
		{
			float fDen = pfTs[i] - pfTs[j];
			if (fDen > 1e-6f)
				return (float)i + (float)iStep * (pfTs[i] - fThr) / fDen;
			return (float)i;
		}
		i = j;
	}
	return (float)iPk;
}

/* 在门内已滤波数据上找严格 50% 前沿交点(从峰向左搜索) */
static int wa_find_raw50_front_strict(const KsWaveAlignIn *pstIn, float *o_pfX50)
{
	int i;
	float fThr = 0.5f * pstIn->fScope;
	int iStart = (int)pstIn->iPeakPos - 1;
	if (iStart >= pstIn->iGatePts)
		iStart = pstIn->iGatePts - 1;
	for (i = iStart; i > 0; i--)
	{
		float v1 = wa_sample(pstIn->puiFiltered, pstIn->fBase, pstIn->xNegPol, i);
		float v0 = wa_sample(pstIn->puiFiltered, pstIn->fBase, pstIn->xNegPol, i - 1);
		if (v1 >= fThr && v0 < fThr)
		{
			float fDen = v1 - v0;
			*o_pfX50 = (float)(i - 1) + ((fDen > 1e-6f) ? ((fThr - v0) / fDen) : 0.0f);
			return 1;
		}
	}
	return 0;
}

/* 在门内已滤波数据上找严格 50% 后沿交点(从峰向右搜索) */
static int wa_find_raw50_back_strict(const KsWaveAlignIn *pstIn, float *o_pfX50)
{
	int i;
	float fThr = 0.5f * pstIn->fScope;
	int iStart = (int)pstIn->iPeakPos;
	if (iStart < 0)
		iStart = 0;
	for (i = iStart; i < pstIn->iGatePts - 1; i++)
	{
		float v0 = wa_sample(pstIn->puiFiltered, pstIn->fBase, pstIn->xNegPol, i);
		float v1 = wa_sample(pstIn->puiFiltered, pstIn->fBase, pstIn->xNegPol, i + 1);
		if (v0 >= fThr && v1 < fThr)
		{
			float fDen = v0 - v1;
			*o_pfX50 = (float)i + ((fDen > 1e-6f) ? ((v0 - fThr) / fDen) : 0.0f);
			return 1;
		}
	}
	return 0;
}

/* 在门内已滤波数据上找某沿的 50% 交点: 严格 50% 找不到时回落到第 0 档原始交点(学习登记 / 另一沿搜索中心用, 与主链无关) */
static int wa_find_raw50(const KsWaveAlignIn *pstIn, int xBack, float *o_pfX50)
{
	float fX;

	if (xBack)
	{
		if (wa_find_raw50_back_strict(pstIn, &fX))
		{
			*o_pfX50 = fX;
			return 1;
		}
		if (pstIn->axValid[0])
		{
			*o_pfX50 = pstIn->afRawBack[0];
			return 1;
		}
	}
	else
	{
		if (wa_find_raw50_front_strict(pstIn, &fX))
		{
			*o_pfX50 = fX;
			return 1;
		}
		if (pstIn->axValid[0])
		{
			*o_pfX50 = pstIn->afRawFront[0];
			return 1;
		}
	}
	return 0;
}

/* 模板逐点权 m = eps + (1-eps)×|dT|/max|dT| (与 Python _irls 同式): 沿上的点占主导, 平坦点只留 eps 的权钉住基线/顶 */
static void wa_fill_m(const float *pfT, int iM, float *pfM)
{
	int j;
	float fMax = 0.0f, fEps = g_stWaveAlignPar.edge_w_eps;

	wa_gradient(pfT, pfM, iM);
	for (j = 0; j < iM; j++)
	{
		float ag = fabsf(pfM[j]);
		pfM[j] = ag;
		if (ag > fMax) fMax = ag;
	}
	if (fMax <= 1e-12f)
	{
		for (j = 0; j < iM; j++)
			pfM[j] = 1.0f;
		return;
	}
	for (j = 0; j < iM; j++)
		pfM[j] = fEps + (1.0f - fEps) * (pfM[j] / fMax);
}

/* 模板入库(半模板与兜底全模板共用): 拷贝 pfSrc[0..iLen-1] → pfT, 并算斜率平方归一代价权 pfG 与沿主导权 pfM */
static int wa_fill_tmpl_weights(const float *pfSrc, int iLen, float *pfT, float *pfG, float *pfM)
{
	int j;
	float fSumG = 0.0f;

	for (j = 0; j < iLen; j++)
		pfT[j] = pfSrc[j];

	wa_smooth3e(pfT, s_afTmp, iLen);		/* 建模板暂存区此时已用完, 借来做平滑的临时缓冲 */
	wa_gradient(s_afTmp, pfG, iLen);
	for (j = 0; j < iLen; j++)
	{
		float g2 = pfG[j] * pfG[j];
		pfG[j] = g2;
		fSumG += g2;
	}
	if (fSumG <= 1e-12f)
		return 0;
	for (j = 0; j < iLen; j++)
		pfG[j] /= fSumG;
	wa_fill_m(pfT, iLen, pfM);
	return 1;
}

/* 借鉴 ks_conf_err.c (Qn) 的空白窗几何估计左右空白区基线(零耦合、0 额外 RAM):
 *   从输入各档中找 25% 档交点 f25/b25 → 左空白 [0, f25 - 0.5×W25), 右空白 [b25 + 0.5×W25, iGatePts);
 *   25% 档无效或空白区不足 16 点时退回门两端 1/8(与 Python _levels 同口径)。每侧等距抽样至多 48 点取中位数 */
static void wa_est_blank_bases(const KsWaveAlignIn *pstIn, KsWaSrc *ps)
{
	int iN = (int)pstIn->iGatePts, iNLev = (int)pstIn->byThresNum, l;
	int iLwE, iRwS, iEnd = iN / 8;
	int iA, iB, iLen, iStep, iCnt, j;

	ps->axBaseBlank[0] = 0u;
	ps->axBaseBlank[1] = 0u;
	if (iN < 32)
		return;
	if (iEnd < 8)
		iEnd = 8;
	if (iNLev > 3)
		iNLev = 3;
	iLwE = iEnd;
	iRwS = iN - iEnd;
	for (l = 0; l < iNLev; l++)
	{
		if (pstIn->axValid[l] && pstIn->afRatio[l] >= 0.15f && pstIn->afRatio[l] <= 0.35f)
		{
			float fF25 = pstIn->afRawFront[l], fB25 = pstIn->afRawBack[l];
			if (fB25 > fF25 + 4.0f)
			{
				float fHalfW = 0.5f * (fB25 - fF25);
				int iL = (int)(fF25 - fHalfW);
				int iR = (int)(fB25 + fHalfW);
				if (iL >= 16 && iL < iN)
					iLwE = iL;
				if (iR > 0 && (iN - iR) >= 16)
					iRwS = iR;
				break;
			}
		}
	}
	/* 左空白 [0, iLwE) */
	iA = 0; iB = iLwE; iLen = iB - iA;
	if (iLen >= 8)
	{
		iStep = (iLen > 48) ? (iLen / 48) : 1;
		iCnt = 0;
		for (j = iA; j < iB && iCnt < 64; j += iStep)
			s_afSort[iCnt++] = wa_sample(pstIn->puiFiltered, pstIn->fBase, pstIn->xNegPol, j);
		if (iCnt >= 4)
		{
			ps->afBaseBlank[0] = wa_median_inplace(s_afSort, iCnt);
			ps->axBaseBlank[0] = 1u;
		}
	}
	/* 右空白 [iRwS, iN) */
	iA = iRwS; iB = iN; iLen = iB - iA;
	if (iLen >= 8)
	{
		iStep = (iLen > 48) ? (iLen / 48) : 1;
		iCnt = 0;
		for (j = iA; j < iB && iCnt < 64; j += iStep)
			s_afSort[iCnt++] = wa_sample(pstIn->puiFiltered, pstIn->fBase, pstIn->xNegPol, j);
		if (iCnt >= 4)
		{
			ps->afBaseBlank[1] = wa_median_inplace(s_afSort, iCnt);
			ps->axBaseBlank[1] = 1u;
		}
	}
}

/* 取数据源在门内位置 iIdx 处的原始幅度(LSB, 已扣基线); *o_xValid = 0 表示该点越出门外 */
static inline float wa_src_get(const KsWaSrc *ps, int iIdx, uint8_t *o_xValid)
{
	if (ps->xRow)
	{
		int j = iIdx - (int)ps->pstRow->fX0;
		int16_t v;
		if (j >= 0 && j < KS_WA_INIT_LEN)
		{
			v = ps->pstRow->aiData[j];
			if (v != KS_WA_SENTINEL)
			{
				*o_xValid = 1u;
				return (float)v * KS_WA_Q12_INV * ps->fScope;
			}
		}
		*o_xValid = 0u;
		return 0.0f;
	}
	if (iIdx < 0 || iIdx >= ps->iN)
	{
		*o_xValid = 0u;
		return 0.0f;
	}
	*o_xValid = 1u;
	return wa_sample(ps->puiData, ps->fBase, ps->xNegPol, iIdx);
}

/* ---------------- 学习行 ---------------- */

/* 把本圈波形按登记沿的 50% 交点(取整)登记到学习行暂存 s_stRowTmp. 返回 0 = 找不到登记沿的 50% 交点 */
static int wa_row_capture(const KsWaveAlignIn *pstIn, int xReg)
{
	float fX50 = 0.0f, fX, fInv;
	int iRef, j;
	int iUE = xReg ? KS_WA_UE_BACK : KS_WA_UE_FRONT;

	if (!wa_find_raw50(pstIn, xReg, &fX50))
		return 0;
	iRef = (int)floorf(fX50 + 0.5f);
	s_stRowTmp.fX0 = (float)(iRef - iUE);
	s_stRowTmp.fScope = pstIn->fScope;
	s_stRowTmp.afRaw[0] = wa_find_raw50(pstIn, 0, &fX) ? fX : -1.0f;
	s_stRowTmp.afRaw[1] = wa_find_raw50(pstIn, 1, &fX) ? fX : -1.0f;
	s_stRowTmp.afFit[0] = -1.0f;
	s_stRowTmp.afFit[1] = -1.0f;
	s_stRowTmp.byFitted = 0u;
	fInv = KS_WA_Q12_SCALE / pstIn->fScope;
	for (j = 0; j < KS_WA_INIT_LEN; j++)
	{
		int iIdx = iRef - iUE + j;
		if (iIdx >= 0 && iIdx < (int)pstIn->iGatePts)
		{
			float fV = wa_sample(pstIn->puiFiltered, pstIn->fBase, pstIn->xNegPol, iIdx) * fInv;
			if (fV >  32700.0f) fV =  32700.0f;
			if (fV < -32700.0f) fV = -32700.0f;
			s_stRowTmp.aiData[j] = (int16_t)fV;
		}
		else
		{
			s_stRowTmp.aiData[j] = KS_WA_SENTINEL;
		}
	}
	return 1;
}

/* 给某条沿选学习行并定登记位置: 拟合过的亚点位置优先, 没有再用原始 50% 交点;
 * 登记位置离各选中行中位数超过 learn_rej_pt 的行剔除(剩不足 3 行就不剔)。
 * pbyUse[k] = 是否选用, pfReg[k] = 登记位置(门内坐标). 返回选中行数 */
static int wa_pick_rows(KsWaSlot *pst, int xEdge, uint8_t *pbyUse, float *pfReg)
{
	int k, n = 0, nKeep = 0;
	float afT[KS_WA_KROWS];
	float fMed, fRej;

	for (k = 0; k < pst->byRows; k++)
	{
		const KsWaRow *pr = &pst->astRow[k];
		float r = -1.0f;
		if (pr->byFitted && pr->afFit[xEdge] >= 0.0f)
			r = pr->afFit[xEdge];
		else if (pr->afRaw[xEdge] >= 0.0f)
			r = pr->afRaw[xEdge];
		pbyUse[k] = (r >= 0.0f) ? 1u : 0u;
		pfReg[k] = r;
		if (r >= 0.0f)
			afT[n++] = r;
	}
	if (n < 3)
		return n;
	fMed = wa_median_inplace(afT, n);
	fRej = g_stWaveAlignPar.learn_rej_pt;
	for (k = 0; k < pst->byRows; k++)
	{
		if (pbyUse[k] && fabsf(pfReg[k] - fMed) > fRej)
		{
			pbyUse[k] = 0u;
			nKeep++;
		}
	}
	if (n - nKeep < 3)
	{
		for (k = 0; k < pst->byRows; k++)
			pbyUse[k] = (pfReg[k] >= 0.0f) ? 1u : 0u;
		return n;
	}
	return n - nKeep;
}

/* 把选中的学习行按登记位置叠到登记坐标系(模板下标 u ↔ 门内位置 登记位置 + (u − KS_WA_UE_*(按哪条沿登记))),
 * 行内线性插值(登记位置是亚点), 逐点取中位数 → s_afMed, 逐点圈间不一致度 1.4826×MAD → s_afMad(原始 LSB)。
 * 至少 (行数+1)/2 行且 ≥3 行覆盖到的下标才算有(= Python build_median_template);
 * 有效段内部零星缺口用前一个有效值补上, 再压紧到 s_afMed[0..](长度记入 s_iMedN)。
 * 返回压紧后的长度, -1 = 可用位置不足 16 个; *o_pfReg = 各行登记位置的中位数 */
static int wa_stack_median(KsWaSlot *pst, const uint8_t *pbyUse, const float *pfReg, int xBack, float *o_pfReg)
{
	int u, k, n = 0, iV0 = -1, iV1 = -1, iUE = xBack ? KS_WA_UE_BACK : KS_WA_UE_FRONT, iNeed;
	float afT[KS_WA_KROWS];

	for (k = 0; k < pst->byRows; k++)
	{
		if (pbyUse[k])
			afT[n++] = pfReg[k];
	}
	if (n < 3)
		return -1;
	*o_pfReg = wa_median_inplace(afT, n);
	iNeed = (n + 1) / 2;
	if (iNeed < 3)
		iNeed = 3;
	for (u = 0; u < KS_WA_INIT_LEN; u++)
	{
		int cnt = 0;
		for (k = 0; k < pst->byRows; k++)
		{
			const KsWaRow *pr;
			float g, v0, v1;
			int j0;
			if (!pbyUse[k])
				continue;
			pr = &pst->astRow[k];
			g = pfReg[k] + (float)(u - iUE);
			j0 = (int)floorf(g) - (int)pr->fX0;
			if (j0 < 0 || j0 + 1 >= KS_WA_INIT_LEN)
				continue;
			v0 = (float)pr->aiData[j0] * KS_WA_Q12_INV;
			v1 = (float)pr->aiData[j0 + 1] * KS_WA_Q12_INV;
			if (v0 <= -7.9f || v1 <= -7.9f)
				continue;
			s_afSort[cnt++] = pr->fScope * (v0 + (g - floorf(g)) * (v1 - v0));
		}
		if (cnt >= iNeed)
		{
			s_afMed[u] = wa_median_inplace(s_afSort, cnt);
			for (k = 0; k < cnt; k++)
				s_afSort[k] = fabsf(s_afSort[k] - s_afMed[u]);
			s_afMad[u] = 1.4826f * wa_median_inplace(s_afSort, cnt);
			if (iV0 < 0)
				iV0 = u;
			iV1 = u;
		}
		else
		{
			s_afMed[u] = -1e30f;
			s_afMad[u] = 0.0f;
		}
	}
	if (iV0 < 0 || (iV1 - iV0 + 1) < 16)
		return -1;
	s_iMedX0 = iV0;
	{
		float fLast = s_afMed[iV0];
		for (u = 0; u <= iV1 - iV0; u++)
		{
			float v = s_afMed[iV0 + u];
			if (v < -1e20f)
				v = fLast;
			s_afMed[u] = v;
			s_afMad[u] = s_afMad[iV0 + u];
			fLast = v;
		}
	}
	return iV1 - iV0 + 1;
}

/* 选行 + 叠加取中位数 + 压紧(见 wa_pick_rows / wa_stack_median), 并给出中位数波形的幅度(LSB, 稳健峰 − 端区基线).
 * 返回压紧后的长度, -1 = 失败 */
static int wa_stack_prepare(KsWaSlot *pst, int xEdge, const uint8_t *pbyUse, const float *pfReg,
							float *o_pfReg, float *o_pfAmp)
{
	int iN, j, iNb, iCnt = 0;
	float fB0, fPk;

	iN = wa_stack_median(pst, pbyUse, pfReg, xEdge, o_pfReg);
	if (iN < 0)
		return -1;
	iNb = iN / 10;
	if (iNb < 4)
		iNb = 4;
	if (iNb > 60)
		iNb = 60;
	for (j = 0; j < iNb && iCnt < KS_WA_SORT_MAX; j++)
		s_afSort[iCnt++] = s_afMed[j];
	for (j = iN - iNb; j < iN && iCnt < KS_WA_SORT_MAX; j++)
		s_afSort[iCnt++] = s_afMed[j];
	fB0 = wa_median_inplace(s_afSort, iCnt);
	fPk = wa_robust_peak(s_afMed, iN);
	*o_pfAmp = fPk - fB0;
	s_iMedN = iN;
	return iN;
}

/* 由登记后的中位数波形 s_afMed[0..s_iMedN-1](原始 LSB) / 逐点不一致度 s_afMad 做半模板(与 Python Template.__init__ 同规则):
 *   归一化(端区中位基线, 稳健峰) → 裁到本色标自身占地(从主峰向两侧走至连续回落到 ≤ foot_frac 的真脚), 两侧各留 pad_frac×占地
 *   的基线(夹在 [min_pad, pad_max]) → 两遍 3 点平滑找峰、50% 与各档阈值刻度 → 以 50% 刻度中线切分, 沿区 = |斜率| ≥ edge_frac×
 *   该半最大|斜率|, 半模板 = 该沿 + 沿顶之后 half_hold×(两沿区之间距离) 的一小段顶。
 * xHalf: 0 前半(含前沿) / 1 后半(含后沿); xStack: 中位数波形是按哪条沿登记的(决定主峰搜索窗);
 * fAmp: 中位数波形幅度(LSB); xCheckInc: 1 = 模板不一致度 > max_inc 判"无色标"返回 0。
 * *o_pfInc = 模板范围内逐点不一致度(MAD÷幅度)的中位数; *o_piStart = 半模板在中位数波形里的起点(两半同一张波形时用来算模板宽)。
 * 所有量先算在暂存区, 最后一步才写进 pH —— 中途失败时 pH 原样不动。返回 0 = 失败 */
static int wa_make_half(const float afRatio[3], int xHalf, int xStack, float fAmp, uint8_t xCheckInc,
						KsWaHalfT *pH,
#if KS_WA_USE_JOINT
						KsWaFullT *pFull,
#endif
						float *o_pfInc, int *o_piStart)
{
	int i, j;
	int iN = s_iMedN, iNb, iCnt, iSpan, iPad, iK0, iK1, iCropN, iPkIdx = 0;
	float fB0, fPkVal = -1e30f;
	int iAbove0, iAbove1, iStart, iEnd, iM, iIncN = 0;
	float fKf50, fKb50, fMaxL, fMaxR;
	int iKsplit, iFe, iBs, iHold, iPadLo, iPadHi;
	float fFoot, fPadFrac, fHold, fZone;

	*o_pfInc = 0.0f;
	*o_piStart = 0;
	if (iN < 20 || fAmp <= 0.0f)
		return 0;
	fFoot = g_stWaveAlignPar.foot_frac;
	fPadFrac = g_stWaveAlignPar.pad_frac;
	iPadLo = wa_ri(g_stWaveAlignPar.min_pad);
	if (iPadLo < 0)
		iPadLo = 0;
	iPadHi = wa_ri(g_stWaveAlignPar.pad_max);
	if (iPadHi < iPadLo)
		iPadHi = iPadLo;
	fHold = g_stWaveAlignPar.half_hold;
	fZone = g_stWaveAlignPar.edge_frac;

	/* 3. 归一化到 [0, 1]: 端区 10% 中位基线, 稳健峰 */
	iNb = iN / 10;
	if (iNb < 4) iNb = 4;
	if (iNb > 60) iNb = 60;
	iCnt = 0;
	for (j = 0; j < iNb && iCnt < KS_WA_SORT_MAX; j++)
		s_afSort[iCnt++] = s_afMed[j];
	for (j = iN - iNb; j < iN && iCnt < KS_WA_SORT_MAX; j++)
		s_afSort[iCnt++] = s_afMed[j];
	fB0 = wa_median_inplace(s_afSort, iCnt);
	fPkVal = wa_robust_peak(s_afMed, iN);
	if (fPkVal - fB0 < 0.15f * fAmp)
		return 0;
	for (j = 0; j < iN; j++)
	{
		s_afMad[j] /= fAmp;
		s_afMed[j] = (s_afMed[j] - fB0) / (fPkVal - fB0);
	}

	/* 4. 裁剪到本色标自身占地: 从主峰向左右走至连续回落到 ≤ fFoot 的真脚(避免远处杂峰把模板拉长) */
	wa_smooth3e(s_afMed, s_afTmp, iN);
	wa_smooth3e(s_afTmp, s_afTmp, iN);
	{
		int iMainPk = (xStack ? KS_WA_UE_BACK : KS_WA_UE_FRONT) - s_iMedX0;
		float fBestV = -1e30f;
		int iLo, iHi, iLowRun;
		if (xStack)
		{
			iLo = iMainPk - 450;
			iHi = iMainPk + 40;
		}
		else
		{
			iLo = iMainPk - 60;
			iHi = iMainPk + 180;
		}
		if (iMainPk < 0) iMainPk = 0;
		if (iMainPk > iN - 1) iMainPk = iN - 1;
		if (iLo < 0) iLo = 0;
		if (iHi >= iN) iHi = iN - 1;
		for (j = iLo; j <= iHi; j++)
		{
			if (s_afTmp[j] > fBestV) { fBestV = s_afTmp[j]; iMainPk = j; }
		}
		iAbove0 = iMainPk;
		iLowRun = 0;
		for (j = iMainPk; j >= 0; j--)
		{
			if (s_afTmp[j] <= fFoot)
			{
				iLowRun++;
				if (iLowRun >= 4) { iAbove0 = j + iLowRun; break; }
			}
			else
			{
				iLowRun = 0;
				iAbove0 = j;
			}
		}
		iAbove1 = iMainPk;
		iLowRun = 0;
		for (j = iMainPk; j < iN; j++)
		{
			if (s_afTmp[j] <= fFoot)
			{
				iLowRun++;
				if (iLowRun >= 4) { iAbove1 = j - iLowRun; break; }
			}
			else
			{
				iLowRun = 0;
				iAbove1 = j;
			}
		}
	}
	if (iAbove0 < 0 || (iAbove1 - iAbove0) < 4)
		return 0;
	iSpan = iAbove1 - iAbove0 + 1;
	/* 占地两侧各留 fPadFrac×占地 的基线, 夹在 [iPadLo, iPadHi] 点 */
	iPad = (int)(fPadFrac * (float)iSpan + 0.5f);
	if (iPad < iPadLo) iPad = iPadLo;
	if (iPad > iPadHi) iPad = iPadHi;
	iK0 = iAbove0 - iPad;
	if (iK0 < 0) iK0 = 0;
	iK1 = iAbove1 + iPad;
	if (iK1 >= iN) iK1 = iN - 1;
	iCropN = iK1 - iK0 + 1;
	if (iCropN < 12)
		return 0;
	for (j = 0; j < iCropN; j++)
	{
		s_afMed[j] = s_afMed[iK0 + j];
		s_afMad[j] = s_afMad[iK0 + j];
	}

	/* 5. 两遍 3 点平滑找峰与 50% 刻度(s_afTmp = Ts) */
	wa_smooth3e(s_afMed, s_afTmp, iCropN);
	wa_smooth3e(s_afTmp, s_afTmp, iCropN);
	{
		float fPk = -1e30f;
		for (j = 0; j < iCropN; j++)
		{
			if (s_afTmp[j] > fPk)
			{
				fPk = s_afTmp[j];
				iPkIdx = j;
			}
		}
	}
	fKf50 = wa_find_cross(s_afTmp, iCropN, iPkIdx, 0.5f, -1);
	fKb50 = wa_find_cross(s_afTmp, iCropN, iPkIdx, 0.5f, +1);
	if (fKb50 <= fKf50 + 2.0f)
		return 0;

	/* 6. 以 50% 刻度中线切分, 找两沿的沿区与沿顶 */
	iKsplit = (int)(0.5f * (fKf50 + fKb50) + 0.5f);
	if (iKsplit < 4) iKsplit = 4;
	if (iKsplit >= iCropN) iKsplit = iCropN - 1;
	wa_gradient(s_afMed, s_afTmp, iCropN);
	for (j = 0; j < iCropN; j++)
		s_afTmp[j] = fabsf(s_afTmp[j]);
	fMaxL = 0.0f;
	for (j = 0; j <= iKsplit; j++)
		if (s_afTmp[j] > fMaxL) fMaxL = s_afTmp[j];
	fMaxR = 0.0f;
	for (j = iKsplit; j < iCropN; j++)
		if (s_afTmp[j] > fMaxR) fMaxR = s_afTmp[j];
	if (fMaxL <= 1e-6f || fMaxR <= 1e-6f)
		return 0;
	iFe = iKsplit;
	for (j = iKsplit; j >= 0; j--)
	{
		if (s_afTmp[j] >= fZone * fMaxL) { iFe = j; break; }
	}
	iBs = iKsplit;
	for (j = iKsplit; j < iCropN; j++)
	{
		if (s_afTmp[j] >= fZone * fMaxR) { iBs = j; break; }
	}
	iHold = (int)(fHold * (float)(iBs > iFe ? (iBs - iFe) : 0) + 0.5f);
	if (iHold < 6) iHold = 6;
	if (!xHalf)
	{
		/* 前半 = T[0 : i_f_end + 1]; 超 KS_WA_MAX_HALF 时裁左留边保住整条前沿 */
		iStart = 0;
		iEnd = iFe + iHold;
		if (iEnd > iKsplit) iEnd = iKsplit;
		iM = iEnd + 1;
		if (iM > KS_WA_MAX_HALF)
		{
			iStart = iM - KS_WA_MAX_HALF;
			iM = KS_WA_MAX_HALF;
		}
		iEnd = iStart + iM - 1;
	}
	else
	{
		/* 后半 = T[i_b_start : n]; 超长时围绕 fKb50 居中保留整条后沿斜坡 */
		iStart = iBs - iHold;
		if (iStart < iKsplit) iStart = iKsplit;
		iM = iCropN - iStart;
		if (iM > KS_WA_MAX_HALF)
		{
			int iCenter = (int)(fKb50 + 0.5f) - (KS_WA_MAX_HALF / 2);
			if (iCenter > iStart) iStart = iCenter;
			if (iStart + KS_WA_MAX_HALF > iCropN) iStart = iCropN - KS_WA_MAX_HALF;
			if (iStart < 0) iStart = 0;
			iM = KS_WA_MAX_HALF;
		}
		iEnd = iStart + iM - 1;
	}
	if (iM < 10)
		return 0;

	/* 模板范围内的不一致度(MAD÷幅度)中位数: 高于 max_inc = 各圈波形对不上 = 门内没有色标 */
	for (j = iStart; j <= iEnd; j++)
		s_afSort[iIncN++] = s_afMad[j];
	*o_pfInc = wa_median_inplace(s_afSort, iIncN);
	if (xCheckInc && *o_pfInc > g_stWaveAlignPar.max_inc)
		return 0;

	/* 地标: 重新取一遍 Ts, 找本沿 50% 与各档阈值刻度(扣除半模板起点偏移) */
	wa_smooth3e(s_afMed, s_afTmp, iCropN);
	wa_smooth3e(s_afTmp, s_afTmp, iCropN);
	pH->fK50 = (xHalf ? fKb50 : fKf50) - (float)iStart;
	for (i = 0; i < 3; i++)
	{
		float r = afRatio[i];
		if (r < 0.05f || r > 0.95f) r = 0.5f;
		pH->afK[i] = wa_find_cross(s_afTmp, iCropN, iPkIdx, r, xHalf ? +1 : -1) - (float)iStart;
	}

#if KS_WA_USE_JOINT
	/* 兜底全模板(仅 KS_WA_USE_JOINT=1 时编译): 先从 s_afTmp(Ts) 记好双沿各档刻度, 再算全模板权重(s_afTmp 随后会被复用) */
	if (pFull != NULL)
	{
		int iFStart = 0, iFM = iCropN;
		if (iFM > KS_WA_MAX_FULL)
		{
			iFStart = (int)(0.5f * (fKf50 + fKb50) + 0.5f) - (KS_WA_MAX_FULL / 2);
			if (iFStart < 0) iFStart = 0;
			if (iFStart + KS_WA_MAX_FULL > iCropN) iFStart = iCropN - KS_WA_MAX_FULL;
			iFM = KS_WA_MAX_FULL;
		}
		pFull->afK50[0] = fKf50 - (float)iFStart;
		pFull->afK50[1] = fKb50 - (float)iFStart;
		for (i = 0; i < 3; i++)
		{
			float r = afRatio[i];
			if (r < 0.05f || r > 0.95f) r = 0.5f;
			pFull->afK[0][i] = wa_find_cross(s_afTmp, iCropN, iPkIdx, r, -1) - (float)iFStart;
			pFull->afK[1][i] = wa_find_cross(s_afTmp, iCropN, iPkIdx, r, +1) - (float)iFStart;
		}
		if (iFM >= 12 && wa_fill_tmpl_weights(&s_afMed[iFStart], iFM, pFull->afT, pFull->afG, pFull->afM))
			pFull->uwLen = (uint16_t)iFM;
		else
			pFull->uwLen = 0;
	}
#endif
	/* 7. 存入半模板(过长的半模板裁剪后仍是整条沿) */
	if (!wa_fill_tmpl_weights(&s_afMed[iStart], iM, pH->afT, pH->afG, pH->afM))
		return 0;
	pH->uwLen = (uint16_t)iM;
	*o_piStart = iStart;
	return 1;
}
/* ---------------- 在线对齐: 单平移代价 / Tukey IRLS 拟合 ---------------- */

/* ---- 评估内层循环的两个提速写法(2026.12.10; 每个采样点的浮点算式与累加次序都没动, 输出与改前逐位相同) ----
 * ① 局部段的有效掩码 s_au8Msk 多数圈是连续的一段: wa_fit_half() 开头用 wa_mask_span() 记下有效点范围, 之后每次评估只在
 *    "模板与有效范围相交"的那一段 [jLo, jHi) 里循环, 省掉逐点判掩码; 掩码不连续(模板伸出门外 / 学习行里剔过坏点)时 s_xSpan = 0,
 *    各次评估照旧逐点判掩码.
 * ② wa_eval_irls() 把"加权最小二乘轮"与"末轮(算代价 / 记权)"拆成两个循环, 省掉逐点判断是不是末轮.
 * 每个采样点的算式抽成宏 WA_FIX_POINT / WA_LS_POINT / WA_FIN_POINT, 两条路径共用同一份算式.
 * 只做这两项 + 本文件开头的 #pragma(-O2)、搜索参数还是改前的 30 / 60 / 0.25 时: 37 份现场文件 × 3060 个槽·圈上状态 / 标志 / 位置与改前 0 差异,
 *   每圈平均耗时约为改前(-Os)的 2/3; 换成提速改法的搜索参数(30 / 20 / 0.5)后同样与改前逐位相同, 每圈平均耗时约为改前的 48%.
 * |Yang.zj+用于波形补全对齐 2026.12.10.193000 */
static int	s_xSpan;			/* 局部段有效掩码是连续的一段(1 = 是: 各次评估只在有效点范围里循环) */
static int	s_iSpanLo, s_iSpanHi;	/* 连续段的范围 [lo, hi)(局部段下标) */

static void wa_mask_span(int iSegLen)
{
	int p, lo, hi;

	for (lo = 0; lo < iSegLen && !s_au8Msk[lo]; lo++) {}
	for (hi = iSegLen; hi > lo && !s_au8Msk[hi - 1]; hi--) {}
	s_xSpan = 1;
	for (p = lo; p < hi; p++)
	{
		if (!s_au8Msk[p])
		{
			s_xSpan = 0;
			break;
		}
	}
	s_iSpanLo = lo;
	s_iSpanHi = hi;
}

/* 模板放在 iOff 时, 模板下标 j 的有效范围 [jLo, jHi) = 有效范围平移到模板下标, 再夹到 [0, iM] */
#define WA_SPAN(iOff, iM, jLo, jHi)																	\
	{ (jLo) = s_iSpanLo - (iOff); if ((jLo) < 0) (jLo) = 0; (jHi) = s_iSpanHi - (iOff); if ((jHi) > (iM)) (jHi) = (iM); }

/* 固定 A/b 的归一化 Tukey 代价(粗搜用): 落在门内的点才算(权 = 斜率平方权 afG), 模板伸出门外的部分不计代价 */
static float wa_eval_fixed(const KsWaTmplView *pH, int iOff, float fA, float fB, float fInvCS)
{
	int j, iM = pH->iM;
	int iValid = 0, iInl = 0;
	float fGw = 0.0f, fCost = 0.0f;
	int jLo = 0, jHi = iM;

#define WA_FIX_POINT(j)																				\
	{ float fG = pH->pfG[(j)]; float fU = (s_afSeg[iOff + (j)] - fB - fA * pH->pfT[(j)]) * fInvCS;	\
	  float fU2 = fU * fU;																			\
	  fGw += fG;																						\
	  if (fU2 < 1.0f) { float fOneM = 1.0f - fU2; fCost += fG * (1.0f - fOneM * fOneM * fOneM); iInl++; }	\
	  else fCost += fG; }
	if (s_xSpan)
	{
		WA_SPAN(iOff, iM, jLo, jHi)
		iValid = jHi - jLo;
		for (j = jLo; j < jHi; j++)
		{
			WA_FIX_POINT(j)
		}
	}
	else
	{
		for (j = 0; j < iM; j++)
		{
			if (!s_au8Msk[iOff + j])
				continue;
			iValid++;
			WA_FIX_POINT(j)
		}
	}
#undef WA_FIX_POINT
	if (iValid * 2 < iM || fGw <= 0.25f || iInl < 6)
		return 1e30f;
	return fCost / fGw;
}

/* Tukey IRLS: 模板 pfT 放在局部段 iOff 处, 幅度/基线从 (fAInit, fBInit) 起做 iIters 轮加权最小二乘
 * (权 = Tukey 权 × 沿主导权 pfM, 与 Python _irls 同式), 返回归一化代价(门外的点不计)。
 * 幅度不在粗高度的 [a_lo, a_hi] 倍下 / 基线偏离门基线超过 b_tol×粗高度 / 门内点不足一半 / 内点不足 6 个 → 返回 1e30。
 * iIters = 0 只按给定的 A/b 评一次(终评)。o_pfW: 末轮的权(= Python refine_shift 里 Gauss-Newton 冻结的 w) */
static float wa_eval_irls(const KsWaTmplView *pH, int iOff, const float *pfT, const float *pfM,
						  float fAInit, float fBInit, float fHc, float fBeta,
						  float fScale, int iIters,
						  float *o_pfA, float *o_pfB,
						  float *o_pfCover, float *o_pfFitRatio, float *o_pfW)
{
	int it, j, iM = pH->iM;
	float fA = fAInit, fB = fBInit;
	float fInvCS = 1.0f / (g_stWaveAlignPar.tukey_c * fScale);
	int iValid = 0, iInl = 0;
	float fGw = 0.0f, fCost = 0.0f;
	float fEps, fZoneThr;	/* 沿区判据: m ≥ eps + (1-eps)×edge_frac(即 |斜率| ≥ edge_frac×该半最大斜率) */
	int jLo = 0, jHi = iM;

#define WA_LS_POINT(j)																				\
	{ float fY = s_afSeg[iOff + (j)]; float fT = pfT[(j)]; float fR = fY - fB - fA * fT;			\
	  float fU = fR * fInvCS; float fU2 = fU * fU;													\
	  if (fU2 < 1.0f) { float fOneM = 1.0f - fU2; float fW = (fOneM * fOneM) * pfM[(j)];			\
		float fWT = fW * fT; fS0 += fW; fS1 += fWT; fS2 += fWT * fT; fY0 += fW * fY; fY1 += fWT * fY; } }
#define WA_FIN_POINT(j)																				\
	{ float fG = pH->pfG[(j)];																			\
	  fGw += fG;																						\
	  float fY = s_afSeg[iOff + (j)]; float fT = pfT[(j)]; float fR = fY - fB - fA * fT;				\
	  float fU = fR * fInvCS; float fU2 = fU * fU;														\
	  if (fU2 < 1.0f) { float fOneM = 1.0f - fU2; fCost += fG * (1.0f - fOneM * fOneM * fOneM); iInl++;	\
		if (o_pfW != NULL) o_pfW[(j)] = pfM[(j)] * fOneM * fOneM; }									\
	  else { fCost += fG; if (o_pfW != NULL) o_pfW[(j)] = 0.0f; } }
	if (s_xSpan)
	{
		WA_SPAN(iOff, iM, jLo, jHi)
		iValid = jHi - jLo;
		if (o_pfW != NULL)
			memset(o_pfW, 0, (size_t)iM * sizeof(float));
	}

	/* 非末轮: 加权最小二乘 */
	for (it = 0; it < iIters; it++)
	{
		float fS0 = 0.0f, fS1 = 0.0f, fS2 = 0.0f;
		float fY0 = 0.0f, fY1 = 0.0f;
		float fDet;

		if (s_xSpan)
		{
			for (j = jLo; j < jHi; j++)
			{
				WA_LS_POINT(j)
			}
		}
		else
		{
			iValid = 0;
			for (j = 0; j < iM; j++)
			{
				if (!s_au8Msk[iOff + j])
				{
					if (o_pfW != NULL)
						o_pfW[j] = 0.0f;
					continue;
				}
				iValid++;
				WA_LS_POINT(j)
			}
		}
		fDet = fS0 * fS2 - fS1 * fS1;
		if (fabsf(fDet) > 1e-9f && fS0 > 0.0f)
		{
			float fInvDet = 1.0f / fDet;
			fA = (fS0 * fY1 - fS1 * fY0) * fInvDet;
			fB = (fS2 * fY0 - fS1 * fY1) * fInvDet;
		}
	}

	/* 末轮: 代价 / 内点数 / 权 */
	iInl = 0;
	fGw = 0.0f;
	fCost = 0.0f;
	if (s_xSpan)
	{
		for (j = jLo; j < jHi; j++)
		{
			WA_FIN_POINT(j)
		}
	}
	else
	{
		iValid = 0;
		for (j = 0; j < iM; j++)
		{
			if (!s_au8Msk[iOff + j])
			{
				if (o_pfW != NULL)
					o_pfW[j] = 0.0f;
				continue;
			}
			iValid++;
			WA_FIN_POINT(j)
		}
	}
#undef WA_LS_POINT
#undef WA_FIN_POINT

	if (iValid * 2 < iM || fGw <= 0.25f || iInl < 6)
		return 1e30f;
	if (!(fA > 0.0f) || fA < g_stWaveAlignPar.a_lo * fHc || fA > g_stWaveAlignPar.a_hi * fHc ||
		fabsf(fB - fBeta) > g_stWaveAlignPar.b_tol * fHc)
		return 1e30f;

	if (o_pfA) *o_pfA = fA;
	if (o_pfB) *o_pfB = fB;

	if (o_pfCover || o_pfFitRatio)
	{
		float fZoneSum = 0.0f, fInlZone = 0.0f, fR2Sum = 0.0f;
		fEps = g_stWaveAlignPar.edge_w_eps;
		fZoneThr = fEps + (1.0f - fEps) * g_stWaveAlignPar.edge_frac;
		for (j = 0; j < iM; j++)
		{
			float fR;
			if (!s_au8Msk[iOff + j] || pH->pfM[j] < fZoneThr)
				continue;
			fZoneSum += 1.0f;
			fR = s_afSeg[iOff + j] - fB - fA * pfT[j];
			if (fabsf(fR * fInvCS) < 1.0f)
			{
				fInlZone += 1.0f;
				fR2Sum += fR * fR;
			}
		}
		if (o_pfCover)
			*o_pfCover = (fZoneSum > 1e-6f) ? (fInlZone / fZoneSum) : 0.0f;
		if (o_pfFitRatio)
			*o_pfFitRatio = (fInlZone > 0.5f) ? (sqrtf(fR2Sum / fInlZone) / fScale) : 1e30f;
	}
	return fCost / fGw;
}

/* 模板整体平移 fDelta(可为小数), 线性插值, 越界取端值 */
static void wa_shift_template(const float *pfT, int iM, float fDelta, float *pfOut)
{
	int j;
	for (j = 0; j < iM; j++)
	{
		float fU = (float)j - fDelta;
		if (fU <= 0.0f)
			pfOut[j] = pfT[0];
		else if (fU >= (float)(iM - 1))
			pfOut[j] = pfT[iM - 1];
		else
		{
			int i0 = (int)fU;
			float fFrac = fU - (float)i0;
			pfOut[j] = pfT[i0] + fFrac * (pfT[i0 + 1] - pfT[i0]);
		}
	}
}

/* 冻结权重 Gauss-Newton(2 步, = Python refine_shift): 模型 y ≈ b + A·T(n − δ), 未知量 (A·δ, b, A) —— 把 δ 乘上幅度使三个
 * 未知量同量级; 权用亚点搜索最优处的 IRLS 权 s_afWb(各步不变)。δ 每步限幅 ±1 点; 幅度 ≤0 或方程奇异则停(结果由调用方判有效性)。 */
static void wa_gn_refine(const KsWaTmplView *pH, int iOff, float *pfDelta, float *pfA, float *pfB)
{
	int st, j, col, r, c, iP, iM = pH->iM;
	float fDelta = *pfDelta, fA = *pfA, fB = *pfB;

	wa_gradient(pH->pfT, s_afGt, iM);			/* 模板对下标的导数 */
	for (st = 0; st < 2; st++)
	{
		const float *pfTd, *pfDv;
		float s11 = 0.0f, s12 = 0.0f, s13 = 0.0f, s22 = 0.0f, s23 = 0.0f, s33 = 0.0f;
		float r1 = 0.0f, r2 = 0.0f, r3 = 0.0f;
		double am[3][4], x0, x1, x2;

		if (fDelta == 0.0f)
		{
			pfTd = pH->pfT;
			pfDv = s_afGt;
		}
		else
		{
			wa_shift_template(pH->pfT, iM, fDelta, s_afShiftT);
			wa_shift_template(s_afGt, iM, fDelta, s_afW);
			pfTd = s_afShiftT;
			pfDv = s_afW;
		}
		for (j = 0; j < iM; j++)
		{
			float w, v, dv, r;
			if (!s_au8Msk[iOff + j])
				continue;
			w = s_afWb[j];
			if (w <= 0.0f)
				continue;
			v = pfTd[j];
			dv = -pfDv[j];						/* ∂(A·Td)/∂(A·δ) = −T'(n − δ) */
			r = s_afSeg[iOff + j] - (fB + fA * v);
			s11 += w * dv * dv;
			s12 += w * dv;
			s13 += w * dv * v;
			s22 += w;
			s23 += w * v;
			s33 += w * v * v;
			r1 += w * dv * r;
			r2 += w * r;
			r3 += w * v * r;
		}
		/* 正规方程 [s11 s12 s13; s12 s22 s23; s13 s23 s33]·[A·δ, b, A]ᵀ = [r1 r2 r3]ᵀ, 列主元 Gauss 消元(双精度防病态) */
		am[0][0] = s11; am[0][1] = s12; am[0][2] = s13; am[0][3] = r1;
		am[1][0] = s12; am[1][1] = s22; am[1][2] = s23; am[1][3] = r2;
		am[2][0] = s13; am[2][1] = s23; am[2][2] = s33; am[2][3] = r3;
		for (col = 0; col < 3; col++)
		{
			iP = col;
			for (r = col + 1; r < 3; r++)
				if (fabs(am[r][col]) > fabs(am[iP][col]))
					iP = r;
			if (!(fabs(am[iP][col]) > 1e-12))
				break;
			if (iP != col)
			{
				for (c = 0; c < 4; c++)
				{
					double t = am[iP][c];
					am[iP][c] = am[col][c];
					am[col][c] = t;
				}
			}
			for (r = col + 1; r < 3; r++)
			{
				double f = am[r][col] / am[col][col];
				for (c = col; c < 4; c++)
					am[r][c] -= f * am[col][c];
			}
		}
		if (col < 3)
			break;
		x2 = am[2][3] / am[2][2];
		x1 = (am[1][3] - am[1][2] * x2) / am[1][1];
		x0 = (am[0][3] - am[0][1] * x1 - am[0][2] * x2) / am[0][0];
		fB += (float)x1;
		fA += (float)x2;
		if (!(fA > 0.0f))
			break;
		{
			float fD = (float)(x0 / (double)fA);
			if (fD > 1.0f) fD = 1.0f;
			if (fD < -1.0f) fD = -1.0f;
			fDelta += fD;
		}
	}
	*pfDelta = fDelta;
	*pfA = fA;
	*pfB = fB;
}
/* 半模板在局部段(已提取到 s_afSeg / s_au8Msk, 长 iSegLen)里的整数平移搜索 + 亚点细化(= Python shift_fit + refine_shift 的省算力版):
 *   粗搜: 正常容差下步长 2、固定 A/b(极快); 放宽容差重试时每个整数平移各 1 轮 IRLS(防坏峰/基线偏漏谷) → 中位代价(对比度用)与 Top-3
 *   精搜: Top-3 ±2 的整数平移, iters 轮 IRLS → 幅度/基线有效性约束下代价最小者
 *   亚点: ±1 点按 fine_step 扫(各 iters 轮 IRLS, 从精搜的 A/b 起) → 冻结权重的 Gauss-Newton 2 步(同时微调 δ / b / A);
 *         结果不可行(幅度/基线越界、内点太少)时退回整数平移解
 * fSm: 残差尺度倍率(1 = 正常容差)。
 * o->byUsable = 沿区覆盖率 ≥ use_cover 且 代价对比度 ≥ use_contrast 且 残差比×fSm ≤ use_fit_ratio(= Python _half_usable)。
 * 返回 0 = 连有效解都没有(o 清零), 1 = 有解 */
static uint8_t wa_fit_half(const KsWaTmplView *pH, int iSegLen, float fHc, float fBeta, float fSig,
						   float fSm, uint8_t xJointMode, KsWaFitRes *o)
{
	int iM = pH->iM;
	int iMaxOff = iSegLen - iM;
	float fScale, fInvCS, fMedCost, fC;
	int iFin = 0, iOff, i, k, d, nSub;
	int aiTopOff[3] = { -1, -1, -1 };
	float afTopC[3] = { 1e30f, 1e30f, 1e30f };
	int aiCand[15], iCandCnt = 0;
	float fBestCost = 1e30f, fBestA = fHc, fBestB = fBeta;
	int iBestOff = -1;
	int iIters = wa_ri(g_stWaveAlignPar.iters);
	float fA, fB, fDelta, fCost, fCover = 0.0f, fFitRatio = 1e30f, fContrast;
	float fBestSubC = 1e30f, fSubA = 0.0f, fSubB = 0.0f, fSubD = 0.0f;
	int xSub = 0;
	const float *pfT, *pfM;

	memset(o, 0, sizeof(*o));
	o->fA = fHc;
	o->fB = fBeta;
	if (iMaxOff < 0 || iM < 8)
		return 0;
	wa_mask_span(iSegLen);						/* 有效点范围: 下面的评估只在它里面循环(见 wa_mask_span 上方说明) */
	if (iIters < 1)
		iIters = 1;
	if (iIters > 10)
		iIters = 10;

	/* 残差尺度(固定, 不随候选变) = max(倍率×noise_mult×噪声σ, 倍率×amp_frac×粗高度, scale_floor) */
	fScale = fSm * g_stWaveAlignPar.noise_mult * fSig;
	if (fSm * g_stWaveAlignPar.amp_frac * fHc > fScale)
		fScale = fSm * g_stWaveAlignPar.amp_frac * fHc;
	if (fScale < g_stWaveAlignPar.scale_floor)
		fScale = g_stWaveAlignPar.scale_floor;
	fInvCS = 1.0f / (g_stWaveAlignPar.tukey_c * fScale);

	/* 粗搜 */
	for (iOff = 0; iOff <= iMaxOff; iOff += (fSm <= 1.01f) ? 2 : 1)
	{
		if (fSm <= 1.01f)
			fC = wa_eval_fixed(pH, iOff, fHc, fBeta, fInvCS);
		else
			fC = wa_eval_irls(pH, iOff, pH->pfT, pH->pfM, fHc, fBeta, fHc, fBeta, fScale, 1,
							  NULL, NULL, NULL, NULL, NULL);
		if (fC < 1e20f)
		{
			if (iFin < KS_WA_SORT_MAX)
				s_afSort[iFin++] = fC;
			if (fC < afTopC[0])
			{
				afTopC[2] = afTopC[1]; aiTopOff[2] = aiTopOff[1];
				afTopC[1] = afTopC[0]; aiTopOff[1] = aiTopOff[0];
				afTopC[0] = fC;        aiTopOff[0] = iOff;
			}
			else if (fC < afTopC[1])
			{
				afTopC[2] = afTopC[1]; aiTopOff[2] = aiTopOff[1];
				afTopC[1] = fC;        aiTopOff[1] = iOff;
			}
			else if (fC < afTopC[2])
			{
				afTopC[2] = fC;        aiTopOff[2] = iOff;
			}
		}
	}
	if (iFin == 0)
		return 0;
	fMedCost = (iFin > 3) ? wa_median_inplace(s_afSort, iFin) : 1e30f;

	/* Top-3 ±2 精搜(参数 iters 轮 IRLS) */
	for (i = 0; i < 3; i++)
	{
		if (aiTopOff[i] < 0)
			continue;
		for (d = -2; d <= 2; d++)
		{
			int iO = aiTopOff[i] + d;
			int xDup = 0;
			if (iO < 0 || iO > iMaxOff)
				continue;
			for (k = 0; k < iCandCnt; k++)
			{
				if (aiCand[k] == iO) { xDup = 1; break; }
			}
			if (!xDup && iCandCnt < 15)
				aiCand[iCandCnt++] = iO;
		}
	}
	for (i = 0; i < iCandCnt; i++)
	{
		fA = fHc;
		fB = fBeta;
		fC = wa_eval_irls(pH, aiCand[i], pH->pfT, pH->pfM, fA, fB, fHc, fBeta, fScale, iIters, &fA, &fB,
						  NULL, NULL, NULL);
		if (fC < fBestCost)
		{
			fBestCost = fC;
			iBestOff = aiCand[i];
			fBestA = fA;
			fBestB = fB;
		}
	}
	if (iBestOff < 0 || fBestCost >= 1e20f)
		return 0;

	/* 亚点细化: ±1 点按 fine_step 扫, 各做 iters 轮 IRLS(从精搜的 A/b 起), 取代价最小者并记下它的 IRLS 权 */
	nSub = wa_ri(1.0f / g_stWaveAlignPar.fine_step);
	if (nSub < 1)
		nSub = 1;
	if (nSub > 20)
		nSub = 20;
	for (i = 0; i <= 2 * nSub; i++)
	{
		float fDs = ((float)i - (float)nSub) * g_stWaveAlignPar.fine_step;
		if (i == nSub)
		{
			pfT = pH->pfT;
			pfM = pH->pfM;
		}
		else
		{
			wa_shift_template(pH->pfT, iM, fDs, s_afShiftT);
			wa_fill_m(s_afShiftT, iM, s_afGt);		/* 平移后的模板按它自己的斜率重算沿主导权 */
			pfT = s_afShiftT;
			pfM = s_afGt;
		}
		fA = fBestA;
		fB = fBestB;
		fC = wa_eval_irls(pH, iBestOff, pfT, pfM, fA, fB, fHc, fBeta, fScale, iIters, &fA, &fB,
						  NULL, NULL, s_afW);
		if (fC < fBestSubC)
		{
			fBestSubC = fC;
			fSubA = fA;
			fSubB = fB;
			fSubD = fDs;
			xSub = 1;
			memcpy(s_afWb, s_afW, (size_t)iM * sizeof(float));
		}
	}
	if (!xSub)
		return 0;

	/* 冻结权重 Gauss-Newton 2 步, 终评; 不可行则退回整数平移解 */
	fDelta = fSubD;
	fA = fSubA;
	fB = fSubB;
	wa_gn_refine(pH, iBestOff, &fDelta, &fA, &fB);
	if (fDelta == 0.0f)
	{
		pfT = pH->pfT;
		pfM = pH->pfM;
	}
	else
	{
		wa_shift_template(pH->pfT, iM, fDelta, s_afShiftT);
		wa_fill_m(s_afShiftT, iM, s_afGt);
		pfT = s_afShiftT;
		pfM = s_afGt;
	}
	fCost = wa_eval_irls(pH, iBestOff, pfT, pfM, fA, fB, fHc, fBeta, fScale, 0, NULL, NULL,
						 &fCover, &fFitRatio, NULL);
	if (fCost >= 1e20f)
	{
		fDelta = 0.0f;
		fA = fBestA;
		fB = fBestB;
		fCost = wa_eval_irls(pH, iBestOff, pH->pfT, pH->pfM, fA, fB, fHc, fBeta, fScale, 0, NULL, NULL,
							 &fCover, &fFitRatio, NULL);
		if (fCost >= 1e20f)
			return 0;
	}
	fContrast = (fMedCost < 1e20f) ? (fMedCost / (fBestCost > 1e-9f ? fBestCost : 1e-9f)) : 1.0f;

	o->fOff = (float)iBestOff + fDelta;
	o->fA = fA;
	o->fB = fB;
	o->fCost = fCost;
	o->fContrast = fContrast;
	o->fCover = fCover;
	o->fFitRatio = fFitRatio;
	o->bySol = 1u;
	if (xJointMode)
		o->byUsable = (fCover >= 0.5f * g_stWaveAlignPar.use_cover && fContrast >= g_stWaveAlignPar.joint_contrast) ? 1u : 0u;
	else
		o->byUsable = (fCover >= g_stWaveAlignPar.use_cover && fContrast >= g_stWaveAlignPar.use_contrast &&
					   (fFitRatio * fSm) <= g_stWaveAlignPar.use_fit_ratio) ? 1u : 0u;
	return 1;
}

/* 用半模板 pH 拟合数据源里的一条沿(= Python align_mark 的 half_try):
 *   以 fCenter(预计的本沿 50% 位置, 门内坐标)为中心取局部段 —— 起点 = floor(fCenter − 模板50%刻度) − 搜索半径,
 *   长 = 模板长 + 2×搜索半径 + 1(模板可以伸出门外, 门外点不参与拟合、不计代价);
 *   估高频噪声 σ 与局部基线(模板外侧那一端的 16 点中位数) → 正常容差拟合, 不可用再放宽容差 fTolMult 倍重试。
 * xRightBase: 局部基线取段的右端(后半模板) / 左端(前半模板); fGateScope: 本圈有效峰幅(幅度有效性约束的参考)。
 * 返回 0 = 不可用(但 o->bySol 可能 = 1: 放宽容差后有解, 另一沿据此判"宽松候选"), 1 = 正常容差可用, 2 = 放宽容差后可用 */
static uint8_t wa_fit_edge(const KsWaSrc *ps, const KsWaTmplView *pH, float fCenter, float fRange, float fTolMult,
						   uint8_t byBaseMode, uint8_t xJointMode, float fGateScope, KsWaFitRes *o, float *o_pfSig)
{
	int iM, iR, iSegA, iSegLen, j, iStride, iDCnt = 0, iBCnt = 0;
	float fSig = 1.0f, fBaseLoc = 0.0f, fHcLoc;
	int xGotBase = 0;
	KsWaFitRes stTol;

	memset(o, 0, sizeof(*o));
	iM = pH->iM;
	if (iM < 10 || !(fGateScope > 0.0f))
		return 0;
	iR = wa_ri(fRange);
	if (iR < 4)
		iR = 4;
	if (iR > KS_WA_RANGE_MAX)
		iR = KS_WA_RANGE_MAX;
	iSegA = (int)floorf(fCenter - pH->fK50) - iR;
	iSegLen = iM + 2 * iR + 1;
	for (j = 0; j < iSegLen; j++)
	{
		uint8_t xV;
		s_afSeg[j] = wa_src_get(ps, iSegA + j, &xV);
		s_au8Msk[j] = xV;
	}

	/* 高频噪声 σ(与 Python noise_sigma 同口径: 输入是 3 点滑均后的数据, σ = √1.5×1.4826×MAD(一阶差分)) */
	iStride = (iSegLen > 128) ? (iSegLen / 128) : 1;
	for (j = 1; j < iSegLen && iDCnt < KS_WA_SORT_MAX; j += iStride)
	{
		if (s_au8Msk[j] && s_au8Msk[j - 1])
			s_afSort[iDCnt++] = s_afSeg[j] - s_afSeg[j - 1];
	}
	if (iDCnt >= 4)
	{
		float fMedD = wa_median_inplace(s_afSort, iDCnt);
		for (j = 0; j < iDCnt; j++)
			s_afSort[j] = fabsf(s_afSort[j] - fMedD);
		fSig = 1.815807f * wa_median_inplace(s_afSort, iDCnt);
	}
	if (fSig < g_stWaveAlignPar.noise_floor)
		fSig = g_stWaveAlignPar.noise_floor;

	/* 基线与粗高度: 在线优先采用空白窗中位基线(借鉴 Qn 25%外扩 0.5×W25, 避开沿旁紧贴鼓包), 学习行/缺窗回落局部段端 16 点 */
	if (!ps->xRow)
	{
		if (byBaseMode == 0u && ps->axBaseBlank[0])
		{
			fBaseLoc = ps->afBaseBlank[0];
			xGotBase = 1;
		}
		else if (byBaseMode == 1u && ps->axBaseBlank[1])
		{
			fBaseLoc = ps->afBaseBlank[1];
			xGotBase = 1;
		}
		else if (byBaseMode == 2u)
		{
			if (ps->axBaseBlank[0] && ps->axBaseBlank[1])
			{
				fBaseLoc = wa_fmin(ps->afBaseBlank[0], ps->afBaseBlank[1]);
				xGotBase = 1;
			}
			else if (ps->axBaseBlank[0] || ps->axBaseBlank[1])
			{
				fBaseLoc = ps->axBaseBlank[0] ? ps->afBaseBlank[0] : ps->afBaseBlank[1];
				xGotBase = 1;
			}
		}
	}
	if (!xGotBase)
	{
		if (byBaseMode != 1u)
		{
			for (j = 0; j < iSegLen && iBCnt < 16; j++)
			{
				if (s_au8Msk[j])
					s_afSort[iBCnt++] = s_afSeg[j];
			}
		}
		else
		{
			for (j = iSegLen - 1; j >= 0 && iBCnt < 16; j--)
			{
				if (s_au8Msk[j])
					s_afSort[iBCnt++] = s_afSeg[j];
			}
		}
		fBaseLoc = (iBCnt >= 4) ? wa_median_inplace(s_afSort, iBCnt) : 0.0f;
	}
	if (fabsf(fBaseLoc) > 0.25f * fGateScope)
		fBaseLoc = 0.0f;
	fHcLoc = fGateScope - fBaseLoc;
	if (fHcLoc < 0.25f * fGateScope)
		fHcLoc = fGateScope;
	if (o_pfSig)
		*o_pfSig = fSig;

	if (wa_fit_half(pH, iSegLen, fHcLoc, fBaseLoc, fSig, 1.0f, xJointMode, o) && o->byUsable)
	{
		o->fSegA = (float)iSegA;
		return 1;
	}
	if (fTolMult > 1.01f)
	{
		if (wa_fit_half(pH, iSegLen, fHcLoc, fBaseLoc, fSig, fTolMult, xJointMode, &stTol) && stTol.bySol)
		{
			*o = stTol;
			o->fSegA = (float)iSegA;
			o->byTol = 1u;
			return o->byUsable ? 2u : 0u;
		}
	}
	return 0;
}
/* ---------------- 学习期: 建模板 ---------------- */

/* 各学习圈 50% 宽(拟合位置优先, 没有再用原始交点; 前后沿都有才计)的中位数. 不足 3 圈返回 -1 */
static float wa_rows_width(KsWaSlot *pst)
{
	float afT[KS_WA_KROWS];
	int k, n = 0;

	for (k = 0; k < pst->byRows; k++)
	{
		const KsWaRow *pr = &pst->astRow[k];
		float fb = (pr->byFitted && pr->afFit[1] >= 0.0f) ? pr->afFit[1] : pr->afRaw[1];
		float ff = (pr->byFitted && pr->afFit[0] >= 0.0f) ? pr->afFit[0] : pr->afRaw[0];
		if (fb >= 0.0f && ff >= 0.0f)
			afT[n++] = fb - ff;
	}
	if (n < 3)
		return -1.0f;
	return wa_median_inplace(afT, n);
}

/* 用学习行建两半模板并让槽就绪(= Python fit_channel 的 B 步 + 精修循环)。
 * iRefine = 精修轮数(首次学习用参数 refine_rounds; 就绪后的续学重建传 0, 直接用各行在线拟合出的亚点位置登记)。
 * 登记沿那一半建不出来(圈数不够 / 幅度太小 / 不一致度 > max_inc) → 返回 0, 此时槽里什么都没改;
 * 另一半建不出来时保留原有的一半(首次学习则退回用登记沿那批圈的叠加结果建, 较糊)。
 * 另一半按另一条沿自己登记的那堆学习行同样要过不一致度这一关(超过 max_inc = 刀刃色标, 各圈另一沿的交点互相矛盾):
 * 那堆不认, 改用登记沿那批圈的叠加结果切, 模板宽只取地标推的, 并给槽打上刀刃标记(保持到复位)。 */
static uint8_t wa_build(KsWaSlot *pst, const float afRatio[3], int iRefine)
{
	uint8_t au8Use[KS_WA_KROWS];
	float afReg[KS_WA_KROWS];
	float afT[KS_WA_KROWS];
	int iR = (int)pst->byRegEdge, iO = 1 - iR;
	int iMinRevs, nMin, n, k, r, i, iN, iStartR = 0, iStartO = 0, iOth, xOthBad;
	int xFirst = (pst->stH[iR].uwLen < 10) ? 1 : 0;
	float fScopeRef, fRegR = 0.0f, fRegO = 0.0f, fAmp, fAmpO, fInc, fWd, fWr, fXcCur = pst->fXc;

	iMinRevs = wa_ri(g_stWaveAlignPar.min_revs);
	if (iMinRevs < 3)
		iMinRevs = 3;
	if (iMinRevs > KS_WA_KROWS)
		iMinRevs = KS_WA_KROWS;
	nMin = iMinRevs / 2;
	if (nMin < 3)
		nMin = 3;

	/* 参考幅度 = 各学习圈有效峰幅的中位数 */
	for (k = 0; k < pst->byRows; k++)
		afT[k] = pst->astRow[k].fScope;
	fScopeRef = wa_median_inplace(afT, pst->byRows);
	if (!(fScopeRef > 0.0f))
		return 0;

	for (r = 0; ; r++)
	{
		/* 1) 登记沿那一半: 选行(拟合过的亚点位置优先) → 叠加取中位数 → 建半模板 */
		n = wa_pick_rows(pst, iR, au8Use, afReg);
		if (n < nMin)
			return 0;
		iN = wa_stack_prepare(pst, iR, au8Use, afReg, &fRegR, &fAmp);
		if (iN < 0 || fAmp < 0.15f * fScopeRef)
			return 0;
		if (!wa_make_half(afRatio, iR, iR, fAmp, 1u, &pst->stH[iR],
#if KS_WA_USE_JOINT
						  &pst->stFull,
#endif
						  &fInc, &iStartR))
			return 0;
		pst->fInc = fInc;
		fXcCur = fRegR;

		/* 2) 另一沿那一半: 按另一条沿自己的原始/拟合位置登记(两半都是锐的)。
		 * 这堆学习行同样要过不一致度这一关(超过 max_inc = 刀刃色标: 另一沿贴着 50% 电平有一段平台, 各圈交点落在平台上不同的位置,
		 * 学习行互相矛盾): 这堆不认, 改用登记沿坐标系的叠加结果切, 并给槽打上刀刃标记 |Yang.zj+用于波形补全对齐 2026.12.10.101914 */
		iOth = 0;
		xOthBad = 0;
		fWd = -1.0f;
		n = wa_pick_rows(pst, iO, au8Use, afReg);
		if (n >= nMin && (iN = wa_stack_prepare(pst, iO, au8Use, afReg, &fRegO, &fAmpO)) >= 0 &&
			fAmpO >= 0.15f * fScopeRef)
		{
			if (wa_make_half(afRatio, iO, iO, fAmpO, 1u, &pst->stH[iO],
#if KS_WA_USE_JOINT
							 NULL,
#endif
							 &fInc, &iStartO))
			{
				iOth = 1;
				fWd = (iO == KS_WA_REG_BACK) ? (fRegO - fRegR) : (fRegR - fRegO);
			}
			else if (fInc > g_stWaveAlignPar.max_inc)
			{
				xOthBad = 1;				/* 只有被不一致度拦下的才会带着 fInc 回来(其余失败 fInc 恒为 0) */
			}
		}
		if (xOthBad)
			pst->xOthBad = 1u;			/* 置位后保持到复位(以后重建即使行对上了, 逐圈的原始交点照样不可信) */
		if (!iOth && (pst->stH[iO].uwLen < 10 || xOthBad != 0))
		{
			/* 另一半还没有(按另一条沿登记的圈不够 / 对不上), 或那批圈互相矛盾: 退回用登记沿那批圈的叠加结果建 */
			(void)wa_pick_rows(pst, iR, au8Use, afReg);
			if (wa_stack_prepare(pst, iR, au8Use, afReg, &fRegR, &fAmp) >= 0 &&
				wa_make_half(afRatio, iO, iR, fAmp, 0u, &pst->stH[iO],
#if KS_WA_USE_JOINT
							 NULL,
#endif
							 &fInc, &iStartO))
			{
				fWd = (pst->stH[iO].fK50 + (float)iStartO) - (pst->stH[iR].fK50 + (float)iStartR);
			}
		}

		/* 模板 50% 宽 = 各圈的中位宽; 前后沿交点都不全的圈太多时用两张模板的地标推;
		 * 另一沿那批圈互相矛盾时各圈宽落在两种答案的中间, 不取, 只用地标推的宽 */
		fWr = wa_rows_width(pst);
		if (fWr > 2.0f && !xOthBad)
			pst->fW50T = fWr;
		else if (fWd > 2.0f)
			pst->fW50T = fWd;

		if (r >= iRefine)
			break;

		/* 3) 精修: 用当前半模板把每个学习圈对一遍, 按对齐出来的亚点位置重新登记(下一轮) */
		{
			int nUseR = 0;
			float fRangeO = wa_fmax(g_stWaveAlignPar.half_range, g_stWaveAlignPar.other_range);
			float fTolO = wa_fmax(g_stWaveAlignPar.tol_mult, g_stWaveAlignPar.tol_mult_other);
			for (k = 0; k < pst->byRows; k++)
			{
				KsWaRow *pr = &pst->astRow[k];
				KsWaSrc stSrc;
				KsWaFitRes stRes;
				float fPos = -1.0f;

				memset(&stSrc, 0, sizeof(stSrc));
				stSrc.pstRow = pr;
				stSrc.fScope = pr->fScope;
				stSrc.xRow = 1u;
				/* 登记沿: 围绕各圈登记位置的中位数 */
				{
					KsWaTmplView stVR = wa_view_half(&pst->stH[iR]);
					if (wa_fit_edge(&stSrc, &stVR, fXcCur, g_stWaveAlignPar.half_range,
									g_stWaveAlignPar.tol_mult, (uint8_t)((iR != 0) ? 1 : 0), 0u, pr->fScope, &stRes, NULL))
						fPos = stRes.fSegA + stRes.fOff + pst->stH[iR].fK50;
				}
				pr->afFit[iR] = fPos;
				if (fPos >= 0.0f)
					afT[nUseR++] = fPos;
				/* 另一沿: 围绕本圈原始 50% 交点(没有则 登记沿位置 ± 模板宽); 只有可用的拟合才拿去重新登记 */
				fPos = -1.0f;
				if (pst->stH[iO].uwLen >= 10)
				{
					float fC = pr->afRaw[iO];
					if (fC < 0.0f)
					{
						float fReg = (pr->afFit[iR] >= 0.0f) ? pr->afFit[iR] : ((pr->afRaw[iR] >= 0.0f) ? pr->afRaw[iR] : fXcCur);
						fC = fReg + ((iR == KS_WA_REG_BACK) ? -pst->fW50T : pst->fW50T);
					}
					KsWaTmplView stVO = wa_view_half(&pst->stH[iO]);
					if (wa_fit_edge(&stSrc, &stVO, fC, fRangeO, fTolO,
									(uint8_t)((iO != 0) ? 1 : 0), 0u, pr->fScope, &stRes, NULL))
					{
						fPos = stRes.fSegA + stRes.fOff + pst->stH[iO].fK50;
					}
				}
				pr->afFit[iO] = fPos;
				pr->byFitted = 1u;
			}
			if (nUseR < nMin)
				break;
			fXcCur = wa_median_inplace(afT, nUseR);
		}
	}

	if (xFirst)
	{
		pst->fXc = fXcCur;
		memset(pst->afXcHist, 0, sizeof(pst->afXcHist));
		pst->afXcHist[0] = fXcCur;
		pst->byXcCnt = 1;
		pst->byXcWr = 1;
		pst->uiOkMask = 0xFFFFFFFFu;
		pst->byOkSeen = 0;
		pst->byState = KS_WA_ST_READY;
	}
	for (i = 0; i < 3; i++)
	{
		float rr = afRatio[i];
		if (rr < 0.05f || rr > 0.95f)
			rr = 0.5f;
		pst->afRatioSaved[i] = rr;
	}
	pst->byRebuild = (pst->byRows >= KS_WA_KROWS) ? 1u : 0u;
	return 1;
}

/* ---------------- "不添乱"迟滞状态机与跨圈宽度裁决 ---------------- */

/* 通道级 "不添乱"(= Python _keep_stable 的 ρ, 做成逐圈滑窗): 比较"对齐位置"与"原始交点"两列逐圈差分的方差,
 * 只比估计噪声(两种估计含同一份真实逐套移动, 一阶差分后相减抵消):
 *   dF = Δ对齐 = Δ真实 + Δe_f,  dR = Δ原始 = Δ真实 + Δe_r → g = Var(dR) − Var(dF) = Var(Δe_r) − Var(Δe_f)
 *   ρ = 2g / (Var(dF − dR) + g) = 原始噪声方差里被对齐去掉的比例
 * ρ ≥ keep_rho+keep_hys 切入并锁存零阶偏置(最近 byCnt 圈 raw−alg 的中位数, 切换无台阶),
 * ρ < keep_rho−keep_hys 退回原始。至少 keep_min_n 圈可比; xAllowOn = 0 时只攒样本不切入。返回 1 = 本圈采用对齐位置 */
static uint8_t wa_gate_update(KsWaGate *pstG, float fRaw, float fAlg, uint8_t xAllowOn)
{
	int i, n, iStart, iDiff, iMinN;
	float fMeanR = 0.0f, fMeanF = 0.0f;
	float fVarR = 0.0f, fVarF = 0.0f, fVarD = 0.0f;
	float fGain, fRho;
	float fRhoOn, fRhoOff;	/* 切入 / 切回门限 = keep_rho ± keep_hys */

	pstG->afRaw[pstG->byWr] = fRaw;
	pstG->afAlg[pstG->byWr] = fAlg;
	pstG->byWr = (uint8_t)((pstG->byWr + 1) % KS_WA_HIST_W);
	if (pstG->byCnt < KS_WA_HIST_W)
		pstG->byCnt++;

	/* 至少 keep_min_n 圈可比(样本太少不比); 超过滑窗长度按滑窗长度 */
	iMinN = wa_ri(g_stWaveAlignPar.keep_min_n);
	if (iMinN < 1)
		iMinN = 1;
	if (iMinN > KS_WA_HIST_W)
		iMinN = KS_WA_HIST_W;
	n = (int)pstG->byCnt;
	if (n < iMinN)
		return pstG->xOn;

	iStart = (n < KS_WA_HIST_W) ? 0 : (int)pstG->byWr;
	iDiff = n - 1;
	for (i = 0; i < iDiff; i++)
	{
		int i0 = (iStart + i) % KS_WA_HIST_W;
		int i1 = (iStart + i + 1) % KS_WA_HIST_W;
		fMeanR += (pstG->afRaw[i1] - pstG->afRaw[i0]);
		fMeanF += (pstG->afAlg[i1] - pstG->afAlg[i0]);
	}
	fMeanR /= (float)iDiff;
	fMeanF /= (float)iDiff;

	for (i = 0; i < iDiff; i++)
	{
		int i0 = (iStart + i) % KS_WA_HIST_W;
		int i1 = (iStart + i + 1) % KS_WA_HIST_W;
		float dR = (pstG->afRaw[i1] - pstG->afRaw[i0]) - fMeanR;
		float dF = (pstG->afAlg[i1] - pstG->afAlg[i0]) - fMeanF;
		float dD = dF - dR;
		fVarR += dR * dR;
		fVarF += dF * dF;
		fVarD += dD * dD;
	}
	fGain = fVarR - fVarF;
	if (fGain <= 0.0f)
		fRho = -1.0f;
	else
		fRho = (fVarD + fGain > 1e-12f) ? (2.0f * fGain / (fVarD + fGain)) : 0.0f;
	pstG->fRho = fRho;

	fRhoOn = g_stWaveAlignPar.keep_rho + g_stWaveAlignPar.keep_hys;
	fRhoOff = g_stWaveAlignPar.keep_rho - g_stWaveAlignPar.keep_hys;
	if (!pstG->xOn && xAllowOn && fRho >= fRhoOn)
	{
		for (i = 0; i < n; i++)
			s_afSort[i] = pstG->afRaw[i] - pstG->afAlg[i];
		pstG->fBias = wa_median_inplace(s_afSort, n);
		pstG->xOn = 1;
	}
	else if (pstG->xOn && fRho < fRhoOff)
	{
		pstG->xOn = 0;
	}
	return pstG->xOn;
}

/* 清一个"不添乱"状态机的历史(含开关与锁存的偏置): 它比较的估计量换了来源时用 */
static void wa_gate_reset(KsWaGate *pstG)
{
	memset(pstG, 0, sizeof(*pstG));
}

/* 已排序数组的分位数(numpy 线性插值口径) */
static float wa_percentile(const float *pfSorted, int n, float fQ)
{
	float fPos = fQ * (float)(n - 1);
	int i0 = (int)floorf(fPos), i1 = (int)ceilf(fPos);
	float fV0 = pfSorted[i0], fV1 = pfSorted[i1];
	return fV0 + (fPos - (float)i0) * (fV1 - fV0);
}

/* 跨圈宽度裁决(另一沿自由 / 借宽度), = Python _width_check 的逐圈因果版:
 *   候选 = 本圈另一沿有自己的位置(可用拟合 / 宽松候选) 且 登记沿本圈有拟合位置。
 *   把近 32 个候选的"自由宽度" d = 另一沿自己的位置 − 登记沿位置(= Python 的 自由候选 − 借宽度 去掉固定的模板宽;
 *   下面的判据都对 d 的整体平移不敏感, 续学重建改了模板宽也不会搅乱裁决)按先后排成一列:
 *     显著: d 的 P90 − P10 ≥ width_min(宽度确实逐圈不一样);
 *     慢变: 相邻候选之差 > max(width_jump×范围, width_min) 的"大跳"占比 ≤ width_jump_frac(线性漂移没有大跳, 随机跳动大半是大跳);
 *   两者都满足 → 宽度真的变了(如三角标 Δx) → 用自由, 且只采纳与滑动中位数(窗 5, 边上窗口缩短)一致的圈; 否则一律借宽度。
 *   在线补充: 离线版拿全文件算, "范围"里已含整个漂移量, "大跳"门限自然宽; 在线刚起步时窗口短、范围小, 噪声大的脏沿(逐圈跳
 *   十几点)叠上慢漂移就会被判成"不慢变"。所以范围显著、且窗口前后两半的平均值相差超过 3 倍噪声(有明确的趋势)时也判自由。
 *   两种判错的代价不对称: 误判"自由"只是退回另一沿自己的测量(宽松候选本来就是原始交点), 误判"借宽度"会把模板宽(常数)当成宽度。
 *   候选不足 max(3, min_revs/2) 个时借宽度。返回 1 = 本圈自由 */
static uint8_t wa_width_decide(KsWaSlot *pst, float fFree)
{
	float afD[KS_WA_HIST_W], afR[KS_WA_HIST_W];
	float fP10, fP90, fRng, fJump, fTol;
	int n, i, k, iMin, iNJ = 0, iHalf, xFree;

	pst->afD[pst->byDWr] = fFree;
	pst->byDWr = (uint8_t)((pst->byDWr + 1) % KS_WA_HIST_W);
	if (pst->byDCnt < KS_WA_HIST_W)
		pst->byDCnt++;
	n = (int)pst->byDCnt;
	iMin = wa_ri(g_stWaveAlignPar.min_revs) / 2;
	if (iMin < 3)
		iMin = 3;
	if (n < iMin)
		return 0;
	for (i = 0; i < n; i++)
	{
		int idx = (pst->byDWr + KS_WA_HIST_W - n + i) % KS_WA_HIST_W;
		afD[i] = pst->afD[idx];
		s_afSort[i] = afD[i];
	}
	wa_sort_inplace(s_afSort, n);				/* 升序排好, 取 P10 / P90 用 */
	fP10 = wa_percentile(s_afSort, n, 0.10f);
	fP90 = wa_percentile(s_afSort, n, 0.90f);
	fRng = fP90 - fP10;
	fJump = wa_fmax(g_stWaveAlignPar.width_jump * fRng, g_stWaveAlignPar.width_min);
	for (i = 1; i < n; i++)
	{
		if (fabsf(afD[i] - afD[i - 1]) > fJump)
			iNJ++;
	}
	xFree = 0;
	if (fRng >= g_stWaveAlignPar.width_min)
	{
		if ((float)iNJ / (float)(n - 1) <= g_stWaveAlignPar.width_jump_frac)
		{
			xFree = 1;
		}
		else
		{
			/* 大跳多: 看是纯噪声还是"噪声 + 慢漂移"(前后两半的平均值之差 / 噪声σ)
			 * 噪声σ = 1.4826×MAD(一阶差分)÷√2 */
			iHalf = n / 2;
			if (iHalf >= 6)
			{
				int iD = 0;
				float fMed, fSig, fMA = 0.0f, fMB = 0.0f;
				for (i = 1; i < n; i++)
					s_afSort[iD++] = afD[i] - afD[i - 1];
				fMed = wa_median_inplace(s_afSort, iD);
				for (i = 0; i < iD; i++)
					s_afSort[i] = fabsf(s_afSort[i] - fMed);
				fSig = 1.4826f * wa_median_inplace(s_afSort, iD) / 1.4142136f;
				if (fSig < 1e-3f)
					fSig = 1e-3f;
				for (i = 0; i < iHalf; i++)
					fMA += afD[i];
				for (i = n - iHalf; i < n; i++)
					fMB += afD[i];
				if (fabsf(fMB - fMA) / (float)iHalf > 3.5f * fSig * sqrtf(2.0f / (float)iHalf))
					xFree = 1;
			}
		}
	}
	if (!xFree)
		return 0;
	for (i = 0; i < n; i++)
	{
		float af5[5];
		for (k = -2; k <= 2; k++)
		{
			int j = i + k;
			if (j < 0) j = 0;
			if (j > n - 1) j = n - 1;
			af5[k + 2] = afD[j];
		}
		afR[i] = wa_median_inplace(af5, 5);		/* 滑动中位数 */
		s_afSort[i] = fabsf(afD[i] - afR[i]);	/* 残差 */
	}
	fTol = 3.0f * 1.4826f * wa_median_inplace(s_afSort, n) + 3.0f;
	if (fTol < 6.0f)
		fTol = 6.0f;
	return (fabsf(afD[n - 1] - afR[n - 1]) <= fTol) ? 1u : 0u;
}

/* 模板在阈值档 i 下的宽(前沿刻度到后沿刻度, 点): 两半模板都有 → 各自的刻度; 缺一半 → 模板 50% 宽 */
static float wa_level_width(KsWaSlot *pst, int i)
{
	float fW = pst->fW50T;

	if (pst->stH[0].uwLen >= 10 && pst->stH[1].uwLen >= 10)
	{
		fW += (pst->stH[1].afK[i] - pst->stH[1].fK50) - (pst->stH[0].afK[i] - pst->stH[0].fK50);
		if (fW < 0.5f * pst->fW50T || fW > 2.0f * pst->fW50T + 10.0f)
			fW = pst->fW50T;
	}
	return fW;
}

static uint8_t wa_popcount32(uint32_t v)
{
	uint8_t c = 0;
	while (v)
	{
		v &= (v - 1u);
		c++;
	}
	return c;
}
/* ---------------- 对外接口 ---------------- */

void KS_WaveAlign_ResetSlot(int iSlot)
{
	if (iSlot < 0 || iSlot >= KS_WA_MAX_SLOTS)
		return;
	memset(&s_astSlot[iSlot], 0, sizeof(KsWaSlot));
	memset(&s_astWaDiag[iSlot], 0, sizeof(KsWaveAlignDiag));
}

void KS_WaveAlign_ResetAll(void)
{
	memset(s_astSlot, 0, sizeof(s_astSlot));
	memset(s_astWaDiag, 0, sizeof(s_astWaDiag));
	s_uiResetSeq++;
}

uint32_t KS_WaveAlign_GetResetSeq(void)
{
	return s_uiResetSeq;
}

uint8_t KS_WaveAlign_IsReady(int iSlot)
{
	if (iSlot < 0 || iSlot >= KS_WA_MAX_SLOTS)
		return 0;
	return (s_astSlot[iSlot].byState == KS_WA_ST_READY) ? 1u : 0u;
}

/* ---- 运行参数表接口 ---- */

uint8_t KS_WaveAlign_GetParNum(void)
{
	return (uint8_t)KS_WA_PAR_NUM;
}

void KS_WaveAlign_GetPar(KsWaveAlignPar *pstPar)
{
	if (pstPar == NULL)
		return;
	memcpy(pstPar, &g_stWaveAlignPar, sizeof(KsWaveAlignPar));
}

void KS_WaveAlign_ParDefault(KsWaveAlignPar *pstPar)
{
	if (pstPar == NULL)
		return;
	wa_par_default_to(pstPar);
}

void KS_WaveAlign_ResetPar(void)
{
	wa_par_default_to(&g_stWaveAlignPar);
}

int16_t KS_WaveAlign_SetPar(const KsWaveAlignPar *pstPar)
{
	int i, nFix = 0;
	float f;
	if (pstPar == NULL)
		return -1;
	for (i = 0; i < KS_WA_PAR_NUM; i++)
	{
		f = *(const float *)((const uint8_t *)pstPar + s_astWaParItem[i].uwOff);
		nFix += wa_par_fix(&s_astWaParItem[i], &f);
		*wa_par_ptr(&s_astWaParItem[i]) = f;
	}
	nFix += wa_par_crossfix(&g_stWaveAlignPar);
	return (int16_t)nFix;
}

int16_t KS_WaveAlign_SetParField(uint8_t byIdx, float fVal)
{
	uint8_t byFix;
	if (byIdx >= KS_WA_PAR_NUM)
		return -1;
	byFix = wa_par_fix(&s_astWaParItem[byIdx], &fVal);
	*wa_par_ptr(&s_astWaParItem[byIdx]) = fVal;
	byFix = (uint8_t)(byFix + wa_par_crossfix(&g_stWaveAlignPar));
	return (int16_t)byFix;
}

/* 取某槽最近一圈的诊断量 */
void KS_WaveAlign_GetDiag(int iSlot, KsWaveAlignDiag *pstDiag)
{
	if (pstDiag == NULL)
		return;
	memset(pstDiag, 0, sizeof(KsWaveAlignDiag));
	if (iSlot < 0 || iSlot >= KS_WA_MAX_SLOTS)
		return;
	*pstDiag = s_astWaDiag[iSlot];
}

/* 每圈处理一槽的实体: 先出逐圈诊断量, 状态部分由外层在最后刷新(中途自愈重学 / 登记沿变更会清槽) */
static uint8_t wa_process_rev(int iSlot, const KsWaveAlignIn *pstIn,
							  float io_afMidline[3], float *o_pfFront, float *o_pfBack,
							  float *o_pfWidth50, uint8_t *o_pbyW50State)
{
	KsWaSlot *pst;
	KsWaveAlignDiag *pstD = &s_astWaDiag[iSlot];
	KsWaSrc stSrc;
	KsWaFitRes stResR, stResO;
#if KS_WA_USE_JOINT
	KsWaFitRes stResJ;
	uint8_t byJointUsed = 0u;
#endif
	float afRaw50[2], afStrict50[2];
	float fX, fSign, fSig = 1.0f, fPosR50 = -1.0f, fPosO50 = -1.0f;
	float fW50Raw = -1.0f, fW50Out = -1.0f;
	int i, iGatePts, iR, iO, iLvl0 = -1, iNLev, iMinRevs, iMinOk, iMinCand, iMinN;
	int xRowOk, xRawW50 = 0, xFreeO = 0, xLockOk, xLockOn, xFeed0 = 0;
	uint8_t byRes = KS_WA_RES_BYPASS, byW50St = KS_WA_RES_BYPASS;
	uint8_t byUseR = 0u, byTolR = 0u, byUseO = 0u, byTolO = 0u, byLooseO = 0u, byReg;

	if (o_pfWidth50)
		*o_pfWidth50 = -1.0f;
	if (o_pbyW50State)
		*o_pbyW50State = KS_WA_RES_BYPASS;
	memset(pstD, 0, sizeof(*pstD));
	memset(&stResR, 0, sizeof(stResR));
	memset(&stResO, 0, sizeof(stResO));
#if KS_WA_USE_JOINT
	memset(&stResJ, 0, sizeof(stResJ));
#endif

	iGatePts = (int)pstIn->iGatePts;
	iNLev = (int)pstIn->byThresNum;
	if (iNLev > 3)
		iNLev = 3;
	for (i = 0; i < iNLev; i++)
	{
		if (pstIn->axValid[i])
		{
			iLvl0 = i;
			break;
		}
	}
	{
		float fF = (iLvl0 >= 0) ? pstIn->afRawFront[iLvl0] : 0.0f;
		float fB = (iLvl0 >= 0) ? pstIn->afRawBack[iLvl0] : 0.0f;
		if (o_pfFront)
			*o_pfFront = fF;
		if (o_pfBack)
			*o_pfBack = fB;
	}
	if (iGatePts < 32 || !(pstIn->fScope >= g_stWaveAlignPar.min_scope))
		return KS_WA_RES_BYPASS;

	/* 本圈原始 50% 交点: 严格 50% 找不到时回落到第 0 档原始交点(afRaw50, 只做搜索中心 / 兜底位置);
	 * 严格 50%(afStrict50)才是 50% 宽的原始基准与"宽松候选"的位置 */
	for (i = 0; i < 2; i++)
	{
		afRaw50[i] = wa_find_raw50(pstIn, i, &fX) ? fX : -1.0f;
		afStrict50[i] = -1.0f;
	}
	if (wa_find_raw50_front_strict(pstIn, &fX))
		afStrict50[0] = fX;
	if (wa_find_raw50_back_strict(pstIn, &fX))
		afStrict50[1] = fX;
	if (afStrict50[0] >= 0.0f && afStrict50[1] > afStrict50[0] + 2.0f)
	{
		fW50Raw = afStrict50[1] - afStrict50[0];
		xRawW50 = 1;
		if (pstIn->xNeedWidth && o_pfWidth50 != NULL)
			*o_pfWidth50 = fW50Raw;
	}

	pst = &s_astSlot[iSlot];

	/* 登记沿(色标类型)变了: 清模板重学; 阈值配置变了同理 */
	byReg = pstIn->byRegEdge ? (uint8_t)KS_WA_REG_BACK : (uint8_t)KS_WA_REG_FRONT;
	if (pst->byState == KS_WA_ST_INIT && pst->byRows == 0)
		pst->byRegEdge = byReg;				/* 空槽: 采用本圈输入的登记沿 */
	if (pst->byRegEdge != byReg)
	{
		KS_WaveAlign_ResetSlot(iSlot);
		pst->byRegEdge = byReg;
	}
	else if (pst->byState == KS_WA_ST_READY)
	{
		for (i = 0; i < iNLev; i++)
		{
			if (fabsf(pst->afRatioSaved[i] - pstIn->afRatio[i]) > 0.01f)
			{
				KS_WaveAlign_ResetSlot(iSlot);
				pst->byRegEdge = byReg;
				break;
			}
		}
	}
	iR = (int)pst->byRegEdge;
	iO = 1 - iR;
	fSign = (iR == KS_WA_REG_FRONT) ? 1.0f : -1.0f;
	xRowOk = wa_row_capture(pstIn, iR);

	/* ---- 学习期: 攒够 min_revs 圈后建模板 ---- */
	if (pst->byState == KS_WA_ST_INIT)
	{
		iMinRevs = wa_ri(g_stWaveAlignPar.min_revs);
		if (iMinRevs < 3)
			iMinRevs = 3;
		if (iMinRevs > KS_WA_KROWS)
			iMinRevs = KS_WA_KROWS;
		if (xRowOk)
		{
			memcpy(&pst->astRow[pst->byWr], &s_stRowTmp, sizeof(KsWaRow));
			pst->byWr = (uint8_t)((pst->byWr + 1) % KS_WA_KROWS);
			if (pst->byRows < KS_WA_KROWS)
				pst->byRows++;
			if (pst->byRows >= iMinRevs)
			{
				i = wa_ri(g_stWaveAlignPar.refine_rounds);
				if (i < 0)
					i = 0;
				if (i > 4)
					i = 4;
				if (!wa_build(pst, pstIn->afRatio, i))
				{
					/* 建不出来(圈里没有色标 / 幅度太小 / 不一致度太高): 丢掉这批, 用接下来的圈重学 */
					pst->byRows = 0;
					pst->byWr = 0;
					pst->byRebuild = 0;
				}
			}
		}
		return KS_WA_RES_BYPASS;
	}

	/* ---- 就绪: 登记沿对齐(围绕锚位 ± half_range) ---- */
	memset(&stSrc, 0, sizeof(stSrc));
	stSrc.puiData = pstIn->puiFiltered;
	stSrc.fBase = pstIn->fBase;
	stSrc.fScope = pstIn->fScope;
	stSrc.iN = iGatePts;
	stSrc.xNegPol = pstIn->xNegPol;
	wa_est_blank_bases(pstIn, &stSrc);
	{
		KsWaTmplView stVR = wa_view_half(&pst->stH[iR]);
		(void)wa_fit_edge(&stSrc, &stVR, pst->fXc, g_stWaveAlignPar.half_range, g_stWaveAlignPar.tol_mult,
						  (uint8_t)((iR != 0) ? 1 : 0), 0u, pstIn->fScope, &stResR, &fSig);
	}
	byUseR = stResR.byUsable;
	byTolR = stResR.byTol;
	if (byUseR)
		fPosR50 = stResR.fSegA + stResR.fOff + pst->stH[iR].fK50;
	pstD->byFitOk[iR] = (uint8_t)(byUseR ? (byTolR ? 2 : 1) : 0);
	pstD->fContrast[iR] = stResR.fContrast;
	pstD->fCover[iR] = stResR.fCover;
	pstD->fFitRatio[iR] = stResR.fFitRatio;
	pstD->fA[iR] = stResR.fA;
	pstD->fB[iR] = stResR.fB;
	pstD->fX50Fit[iR] = fPosR50;
#if KS_WA_USE_JOINT
	/* 兜底式联合全模板对齐 J(仅 KS_WA_USE_JOINT=1 时编译, 两颗芯片默认都关): 仅在登记沿半模板本圈失败(如直角边突发遮挡/大墨点)时救场 */
	if (!byUseR && pst->stFull.uwLen >= 12)
	{
		KsWaTmplView stVF = wa_view_full(&pst->stFull, iR);
		if (wa_fit_edge(&stSrc, &stVF, pst->fXc, g_stWaveAlignPar.joint_range, g_stWaveAlignPar.tol_mult,
						2u, 1u, pstIn->fScope, &stResJ, NULL))
		{
			byUseR = 1u;
			byJointUsed = 1u;
			fPosR50 = stResJ.fSegA + stResJ.fOff + pst->stFull.afK50[iR];
			pstD->byFitOk[iR] = (uint8_t)(stResJ.byTol ? 2 : 1);
			pstD->byJointUsed = 1u;
			pstD->fContrast[iR] = stResJ.fContrast;
			pstD->fCover[iR] = stResJ.fCover;
			pstD->fFitRatio[iR] = stResJ.fFitRatio;
			pstD->fA[iR] = stResJ.fA;
			pstD->fB[iR] = stResJ.fB;
			pstD->fX50Fit[iR] = fPosR50;
		}
	}
#endif

	/* 单圈有色标检查(= Python prescan 的 粗高度 ≥ min_snr×噪声σ): 不过 → 本圈当无色标, 什么都不动 */
	if (g_stWaveAlignPar.min_snr > 0.0f && pstIn->fScope < g_stWaveAlignPar.min_snr * fSig)
		return KS_WA_RES_BYPASS;

	/* 自愈监控: 近 32 圈登记沿拟合有效的圈数太少 → 清模板重学(兜底: 门内没有色标时不再报对齐位置) */
	pst->uiOkMask = (pst->uiOkMask << 1) | (byUseR ? 1u : 0u);
	if (pst->byOkSeen < 32)
		pst->byOkSeen++;
	iMinOk = wa_ri(g_stWaveAlignPar.selfheal_min_ok);
	if (iMinOk < 1)
		iMinOk = 1;
	if (iMinOk > 32)
		iMinOk = 32;
	if (pst->byOkSeen >= 32 && wa_popcount32(pst->uiOkMask) < iMinOk)
	{
		KS_WaveAlign_ResetSlot(iSlot);
		return KS_WA_RES_BYPASS;
	}

	/* 锚位: 近 16 圈有效拟合的中位数 */
	if (byUseR)
	{
		pst->afXcHist[pst->byXcWr] = fPosR50;
		pst->byXcWr = (uint8_t)((pst->byXcWr + 1) % KS_WA_XC_WIN);
		if (pst->byXcCnt < KS_WA_XC_WIN)
			pst->byXcCnt++;
		for (i = 0; i < (int)pst->byXcCnt; i++)
			s_afSort[i] = pst->afXcHist[i];
		pst->fXc = wa_median_inplace(s_afSort, (int)pst->byXcCnt);
	}

	/* ---- 另一沿(仅横向需要补全 50% 宽度时才拟合): 围绕本圈原始 50% 交点; 放宽后仍不够"可用"只算宽松候选 ---- */
	if (pstIn->xNeedWidth && o_pfWidth50 != NULL && pst->stH[iO].uwLen >= 10)
	{
		float fC;

		fC = (afRaw50[iO] >= 0.0f) ? afRaw50[iO] : ((byUseR ? fPosR50 : pst->fXc) + fSign * pst->fW50T);
		{
			KsWaTmplView stVO = wa_view_half(&pst->stH[iO]);
			(void)wa_fit_edge(&stSrc, &stVO, fC,
							  wa_fmax(g_stWaveAlignPar.half_range, g_stWaveAlignPar.other_range),
							  wa_fmax(g_stWaveAlignPar.tol_mult, g_stWaveAlignPar.tol_mult_other),
							  (uint8_t)((iO != 0) ? 1 : 0), 0u, pstIn->fScope, &stResO, NULL);
		}
		byUseO = stResO.byUsable;
		byTolO = stResO.byTol;
		if (byUseO)
		{
			fPosO50 = stResO.fSegA + stResO.fOff + pst->stH[iO].fK50;
			if (byTolO && afStrict50[iO] >= 0.0f)
				byLooseO = 1u;				/* 结构化脏沿: 放宽容差才对上的, 候选位置改取原始 50% 交点(质量指标仍用宽容拟合的) */
		}
		else if (stResO.bySol && byTolO && afStrict50[iO] >= 0.0f &&
				 stResO.fCover >= g_stWaveAlignPar.use_cover && stResO.fContrast >= g_stWaveAlignPar.use_contrast_tol)
		{
			byLooseO = 1u;					/* 宽松候选: 不直接当位置用, 只交给跨圈宽度裁决 */
		}
		if (byLooseO)
			fPosO50 = afStrict50[iO];
		pstD->byFitOk[iO] = (uint8_t)(byUseO ? (byTolO ? 2 : 1) : 0);
		pstD->fContrast[iO] = stResO.fContrast;
		pstD->fCover[iO] = stResO.fCover;
		pstD->fFitRatio[iO] = stResO.fFitRatio;
		pstD->fA[iO] = stResO.fA;
		pstD->fB[iO] = stResO.fB;
		pstD->fX50Fit[iO] = fPosO50;

		/* 跨圈宽度裁决: 自由候选 − 借宽度候选。
		 * 刀刃标记的槽: 另一沿的原始交点逐圈不可信, 裁决历史照记、只改判 —— 一律借宽度(位置 = 登记沿位置 ± 模板宽, 照常过"不添乱"门控) */
		if ((byUseO || byLooseO) && byUseR)
		{
			xFreeO = wa_width_decide(pst, fPosO50 - fPosR50);
			if (pst->xOthBad)
				xFreeO = 0;
		}
	}
	pstD->byLoose = byLooseO;
	pstD->byWidthFree = (uint8_t)xFreeO;

	/* ---- 位置合成与"不添乱"裁决 ----
	 * "不添乱"状态机每圈只喂首档(首个有效档)的一对样本, 其余各档沿用同一状态。样本列里不能混不同的估计量:
	 *   首档换了的那一圈不喂; 另一沿的候选来源(借宽度 ↔ 自由)变了, 另一沿 / 中线 / 50%宽 三个状态机的历史重攒;
	 *   借宽度候选只在宽度裁决攒够候选之后才喂(之前的那几圈只是"还没裁决", 不是"裁决为借宽度");
	 *   登记 / 另一沿两个状态机的开关变了, 中线的候选跟着变, 中线状态机的历史重攒。 */
	iMinCand = wa_ri(g_stWaveAlignPar.min_revs) / 2;
	if (iMinCand < 3)
		iMinCand = 3;
	xLockOk = (byUseR && (int)pst->byDCnt >= iMinCand) ? 1 : 0;
	/* 借宽度候选要等宽度裁决攒够 keep_min_n 个候选才允许切入: 之前那几圈"借宽度"只是"还没看出宽度在变" */
	iMinN = wa_ri(g_stWaveAlignPar.keep_min_n);
	if (iMinN < 1)
		iMinN = 1;
	if (iMinN > KS_WA_HIST_W)
		iMinN = KS_WA_HIST_W;
	xLockOn = ((int)pst->byDCnt >= iMinN) ? 1 : 0;
	byRes = KS_WA_RES_RAW;
	for (i = 0; i < iNLev; i++)
	{
		float fRawF, fRawB, fRawR, fRawO, fRawM, fCandR, fCandO, fOutR, fOutO, fOutF, fOutB, fOutM;
		float fWO = wa_level_width(pst, i);
		uint8_t xAlgR = 0u, xAlgO = 0u, xAlgM = 0u, xAlg, xFeed = 0u;

		if (!pstIn->axValid[i])
			continue;
		fRawF = pstIn->afRawFront[i];
		fRawB = pstIn->afRawBack[i];
		fRawR = (iR == KS_WA_REG_FRONT) ? fRawF : fRawB;
		fRawO = (iR == KS_WA_REG_FRONT) ? fRawB : fRawF;
		fRawM = 0.5f * (fRawF + fRawB);
		fCandR = fRawR;
		fOutR = fRawR;
		fOutO = fRawO;
		fOutM = fRawM;

		if (i == iLvl0)
		{
			if (pst->byGateLvl != (uint8_t)iLvl0)
			{
				pst->byGateLvl = (uint8_t)iLvl0;	/* 本圈首档换了: 这一圈不喂 */
			}
			else
			{
				uint8_t bySrc = (xFreeO || xLockOk) ? (uint8_t)(xFreeO ? 2 : 1) : 0u;
				xFeed = 1u;
				xFeed0 = 1;
				if (bySrc != 0u)
				{
					if (pst->byGateSrc != 0u && bySrc != pst->byGateSrc)
					{
						wa_gate_reset(&pst->stGateO);
						wa_gate_reset(&pst->stGateW50);
						wa_gate_reset(&pst->stGateM);
					}
					pst->byGateSrc = bySrc;
				}
			}
		}

		/* 登记沿: 对齐位置 = 模板各档刻度经平移量映射回数据 */
		if (byUseR)
		{
#if KS_WA_USE_JOINT
			fCandR = byJointUsed ? (stResJ.fSegA + stResJ.fOff + pst->stFull.afK[iR][i])
								 : (stResR.fSegA + stResR.fOff + pst->stH[iR].afK[i]);
#else
			fCandR = stResR.fSegA + stResR.fOff + pst->stH[iR].afK[i];
#endif
			if (xFeed)
				wa_gate_update(&pst->stGateR, fRawR, fCandR, 1u);
			if (pst->stGateR.xOn)
			{
				fOutR = fCandR + pst->stGateR.fBias;
				xAlgR = 1u;
			}
		}
		/* 另一沿: 自由(它自己的拟合; 宽松候选就是原始交点) / 借宽度(登记沿位置 ± 模板宽) */
		if (xFreeO)
		{
			fCandO = byLooseO ? fRawO : (stResO.fSegA + stResO.fOff + pst->stH[iO].afK[i]);
			if (xFeed)
				wa_gate_update(&pst->stGateO, fRawO, fCandO, 1u);
			if (pst->stGateO.xOn)
			{
				fOutO = fCandO + pst->stGateO.fBias;
				xAlgO = (uint8_t)(byLooseO ? 0 : 1);
			}
		}
		else if (xLockOk)
		{
			fCandO = fCandR + fSign * fWO;
			if (xFeed)
				wa_gate_update(&pst->stGateO, fRawO, fCandO, (uint8_t)xLockOn);
			if (pst->stGateO.xOn)
			{
				/* 登记沿那一侧保持原始时, 借宽度的这一沿跟着登记沿走 */
				fOutO = ((xAlgR ? fCandR : fRawR) + fSign * fWO) + pst->stGateO.fBias;
				xAlgO = 1u;
			}
		}
		fOutF = (iR == KS_WA_REG_FRONT) ? fOutR : fOutO;
		fOutB = (iR == KS_WA_REG_FRONT) ? fOutO : fOutR;

		/* 中线 = 几何中线(两侧最终位置的平均), 单独裁决一次 */
		if (xFeed && (byUseR || xFreeO || xLockOk))
		{
			float fCandM = 0.5f * (fOutF + fOutB);
			uint8_t byOn = (uint8_t)(pst->stGateR.xOn | (uint8_t)(pst->stGateO.xOn << 1));
			if (byOn != pst->byGateOn)
			{
				wa_gate_reset(&pst->stGateM);
				pst->byGateOn = byOn;
			}
			wa_gate_update(&pst->stGateM, fRawM, fCandM, (uint8_t)(xFreeO ? 1 : xLockOn));
			if (pst->stGateM.xOn)
			{
				fOutM = fCandM + pst->stGateM.fBias;
				xAlgM = 1u;
			}
		}

		if (i == iLvl0)
		{
			if (o_pfFront)
				*o_pfFront = fOutF;
			if (o_pfBack)
				*o_pfBack = fOutB;
		}
		if (io_afMidline != NULL)
			io_afMidline[i] = (pstIn->byFeatType == KS_WA_FEAT_FRONT) ? fOutF :
							  ((pstIn->byFeatType == KS_WA_FEAT_BACK) ? fOutB : fOutM);
		xAlg = (pstIn->byFeatType == KS_WA_FEAT_FRONT) ? ((iR == KS_WA_REG_FRONT) ? xAlgR : xAlgO) :
			   ((pstIn->byFeatType == KS_WA_FEAT_BACK) ? ((iR == KS_WA_REG_BACK) ? xAlgR : xAlgO) : xAlgM);
		if (xAlg)
			byRes = KS_WA_RES_ALIGNED;
	}
	if (iLvl0 < 0)
		byRes = KS_WA_RES_BYPASS;

	/* ---- 横向: 补全后的 50% 切割宽度 = 对齐出的后沿50% − 前沿50%(另一沿自由) 或 登记沿50% + 模板宽(借宽度) ---- */
	if (pstIn->xNeedWidth && o_pfWidth50 != NULL)
	{
		float fR50 = byUseR ? fPosR50 : ((afRaw50[iR] >= 0.0f) ? afRaw50[iR] : pst->fXc);
		float fO50 = xFreeO ? fPosO50 : (fR50 + fSign * pst->fW50T);
		float fCandW = ((iR == KS_WA_REG_FRONT) ? fO50 : fR50) - ((iR == KS_WA_REG_FRONT) ? fR50 : fO50);
		int xCand = ((xFreeO && !byLooseO) || (!xFreeO && xLockOk)) ? 1 : 0;

		if (xCand && fCandW > 2.0f && fCandW < (float)iGatePts)
		{
			pstD->fW50Fit = fCandW;
			if (xRawW50)
			{
				if (xFeed0)
					wa_gate_update(&pst->stGateW50, fW50Raw, fCandW, (uint8_t)(xFreeO ? 1 : xLockOn));
				if (pst->stGateW50.xOn)
				{
					fW50Out = fCandW + pst->stGateW50.fBias;
					byW50St = KS_WA_RES_ALIGNED;
				}
				else
				{
					fW50Out = fW50Raw;
					byW50St = KS_WA_RES_RAW;
				}
			}
			else
			{
				/* 原始 50% 交点因脏污失效时, 直接用补全出的 50% 宽度 */
				fW50Out = fCandW + (pst->stGateW50.xOn ? pst->stGateW50.fBias : 0.0f);
				byW50St = pst->stGateW50.xOn ? KS_WA_RES_ALIGNED : KS_WA_RES_RAW;
			}
		}
		else if (xRawW50)
		{
			fW50Out = fW50Raw;
			byW50St = KS_WA_RES_RAW;
		}
		else if (pst->stGateW50.xOn && pst->fW50T > 2.0f)
		{
			/* 本圈两沿都没对上、原始 50% 交点也没有: "不添乱"已认可对齐宽度 → 用模板宽补全 */
			fW50Out = pst->fW50T + pst->stGateW50.fBias;
			byW50St = KS_WA_RES_ALIGNED;
		}
		if (fW50Out > 0.0f && fW50Out < (float)iGatePts)
		{
			*o_pfWidth50 = fW50Out;
			if (o_pbyW50State)
				*o_pbyW50State = byW50St;
		}
		else if (o_pbyW50State)
		{
			*o_pbyW50State = KS_WA_RES_BYPASS;
		}
	}

	/* ---- 续学: 首建(min_revs 圈)后继续收满整个学习缓冲(KROWS 圈), 满时带 refine_rounds 升级重建一次 ----
	 * 重建后清空 4 个"不添乱"状态机历史, 避免新旧模板刻度微差在差分方差里造出假台阶; 满缓冲升级完成后锁定模板(大变靠自愈).
	 * 默认 KS_WA_KROWS = 8 = min_revs(两颗芯片统一): 首建时缓冲已满, 模板首建即锁定, 这一段只有 KS_WA_KROWS 与 min_revs 错开时才走到. */
#if KS_WA_USE_JOINT
	if (xRowOk && byUseR && !byJointUsed && !pst->byRebuild)
#else
	if (xRowOk && byUseR && !pst->byRebuild)
#endif
	{
		s_stRowTmp.afFit[iR] = fPosR50;
		s_stRowTmp.afFit[iO] = (byUseO && !byLooseO) ? fPosO50 : -1.0f;
		s_stRowTmp.byFitted = 1u;
		memcpy(&pst->astRow[pst->byWr], &s_stRowTmp, sizeof(KsWaRow));
		pst->byWr = (uint8_t)((pst->byWr + 1) % KS_WA_KROWS);
		if (pst->byRows < KS_WA_KROWS)
			pst->byRows++;
		if (pst->byRows >= KS_WA_KROWS)
		{
			if (wa_build(pst, pstIn->afRatio, wa_ri(g_stWaveAlignPar.refine_rounds)))
			{
				wa_gate_reset(&pst->stGateR);
				wa_gate_reset(&pst->stGateO);
				wa_gate_reset(&pst->stGateM);
				wa_gate_reset(&pst->stGateW50);
				pst->byGateSrc = 0u;
				pst->byGateOn = 0u;
			}
			else
			{
				pst->byRebuild = 1u;
			}
		}
	}
	return byRes;
}

static uint8_t wa_process(int iSlot, const KsWaveAlignIn *pstIn,
						  float io_afMidline[3], float *o_pfFront, float *o_pfBack,
						  float *o_pfWidth50, uint8_t *o_pbyW50State)
{
	uint8_t byRes;
	KsWaSlot *pst;
	KsWaveAlignDiag *pstD;
	int iR;

	byRes = wa_process_rev(iSlot, pstIn, io_afMidline, o_pfFront, o_pfBack, o_pfWidth50, o_pbyW50State);

	/* 状态部分(逐圈量之后刷新) */
	pst = &s_astSlot[iSlot];
	pstD = &s_astWaDiag[iSlot];
	iR = (int)pst->byRegEdge;
	pstD->byReady = (pst->byState == KS_WA_ST_READY) ? 1u : 0u;
	pstD->byRows = pst->byRows;
	pstD->byRegEdge = pst->byRegEdge;
	pstD->byGateF = (iR == KS_WA_REG_FRONT) ? pst->stGateR.xOn : pst->stGateO.xOn;
	pstD->byGateB = (iR == KS_WA_REG_FRONT) ? pst->stGateO.xOn : pst->stGateR.xOn;
	pstD->byGateM = pst->stGateM.xOn;
	pstD->byGateW50 = pst->stGateW50.xOn;
	pstD->byOthBad = pst->xOthBad;
	pstD->fXc = pst->fXc;
	pstD->fRhoF = (iR == KS_WA_REG_FRONT) ? pst->stGateR.fRho : pst->stGateO.fRho;
	pstD->fRhoB = (iR == KS_WA_REG_FRONT) ? pst->stGateO.fRho : pst->stGateR.fRho;
	pstD->fRhoM = pst->stGateM.fRho;
	pstD->fRhoW50 = pst->stGateW50.fRho;
	pstD->fW50T = pst->fW50T;
	pstD->fInc = pst->fInc;
	return byRes;
}

uint8_t KS_WaveAlign_Process(int iSlot, const KsWaveAlignIn *pstIn,
							 float io_afMidline[3],
							 float *o_pfFront, float *o_pfBack,
							 float *o_pfWidth50, uint8_t *o_pbyW50State)
{
	/* 参数表自检 + [模板]参数改动检测(有改动先清模板, 再用新参数学习) |Yang.zj+用于波形补全对齐 2026.12.08.105047 */
	wa_par_sanitize();
	wa_par_sync_tmpl();

	if (iSlot < 0 || iSlot >= KS_WA_MAX_SLOTS || pstIn == NULL || pstIn->puiFiltered == NULL)
		return KS_WA_RES_BYPASS;
	return wa_process(iSlot, pstIn, io_afMidline, o_pfFront, o_pfBack, o_pfWidth50, o_pbyW50State);
}

#endif /* KS_USE_WAVE_ALIGN */

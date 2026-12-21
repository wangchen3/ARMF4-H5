# CubeIDE Debugger Console
# 1. 上电首次建模前，在 ks_phase_template.c 的 shape->Count 赋值行设断点。
#    命中后，在 app.c 的 KS_TIME_TEST_STOP() 设一次性断点并运行到这里。
#    仅看当前圈时，也可以直接停在 KS_TIME_TEST_STOP()，文件不会标为建模圈。
# 2. GDB 用 cd 切到一个已建立的空快照目录。运行 source <此脚本的完整路径>。
#    例如 source C:/Users/17280/Desktop/OUNUO_New/dump_data/dump_arm_phase.gdb
#    脚本保留暂停状态。完成后在调试台按需恢复运行。
# 3. MATLAB 运行 read_arm_phase_dump("快照目录")。
#    template.bin、fs_t?.bin 和 filtered_g?_t?.bin 是小端 uint16。
#    fs_t?.bin 为精采样滤波前数据，双极性模式已经执行 ARM 的 +32768 转换。
#    round_t?.bin 为动态选择的 RGB 通道最近一次 4000 点粗采样，原始 uint8。
#    粗采样独立刷新，RoundTurn 与 FineTurn 分别计数。

# 在写文件前确认当前 ELF 包含 ARM 最优拟合参数。调试 ELF 须与板上固件一致。
set $phase_fit_size = sizeof(g_stKsPhaseShadow.First.FitBaselineADC)
set $phase_gate_points = stStCalcParam_In.i_iEachGatePointsNr
set $phase_gates = 1 + (stStCalcParam_In.i_xFlag_Gate_double != 0)
set $phase_fine_points = stStGlobalParam.iGateWidthFinePt_Act
set $phase_template_points = g_stKsPhaseTemplate.Count
if iFineSampleFlag != 1 || (stStCalcParam_In.Flag_Ctl.dwFlag & 0x10000) == 0 || byFlag_SingleMode != 0
  echo Stop in App_Run at KS_TIME_TEST_STOP() after a phase-enabled fine sample.\n
else
  if $phase_template_points < 2 || $phase_template_points > 2049 || $phase_gate_points < 1 || $phase_gate_points > 3000 || $phase_fine_points != $phase_gate_points * $phase_gates
    echo Invalid template or gate length. No snapshot was written.\n
  else
    set $phase_data = &g_stKsPhaseTemplate.Samples[0]
    dump binary memory template.bin $phase_data ($phase_data + $phase_template_points)
    set $phase_data = &stStGlobalParam.auiFSDataT1[0]
    dump binary memory fs_t1.bin $phase_data ($phase_data + $phase_fine_points)
    set $phase_data = &stStGlobalParam.auiFSDataT2[0]
    dump binary memory fs_t2.bin $phase_data ($phase_data + $phase_fine_points)
    set $phase_data = &stStCalcParam_Out.astStSignalParsingGroupDetail[0].auiFSampData_Filtered[0][0]
    dump binary memory filtered_g1_t1.bin $phase_data ($phase_data + $phase_gate_points)
    set $phase_data = &stStCalcParam_Out.astStSignalParsingGroupDetail[0].auiFSampData_Filtered[1][0]
    dump binary memory filtered_g1_t2.bin $phase_data ($phase_data + $phase_gate_points)
    if $phase_gates == 2
      set $phase_data = &stStCalcParam_Out.astStSignalParsingGroupDetail[1].auiFSampData_Filtered[0][0]
      dump binary memory filtered_g2_t1.bin $phase_data ($phase_data + $phase_gate_points)
      set $phase_data = &stStCalcParam_Out.astStSignalParsingGroupDetail[1].auiFSampData_Filtered[1][0]
      dump binary memory filtered_g2_t2.bin $phase_data ($phase_data + $phase_gate_points)
    end
    set $phase_coarse_points = 0
    set $phase_rgb1 = (stStGlobalParam.bySignalSelect >> 4) & 0xf
    set $phase_rgb2 = stStGlobalParam.bySignalSelect & 0xf
    if $phase_rgb1 > 2
      set $phase_rgb1 = 0
    end
    if $phase_rgb2 > 2
      set $phase_rgb2 = 0
    end
    if stStGlobalParam.uiRSampleCounter != 0
      set $phase_round1 = $phase_rgb1 == 1 ? pbyRoundData3 : ($phase_rgb1 == 2 ? pbyRoundData5 : pbyRoundData1)
      set $phase_round2 = $phase_rgb2 == 1 ? pbyRoundData4 : ($phase_rgb2 == 2 ? pbyRoundData6 : pbyRoundData2)
      if $phase_round1 != 0 && $phase_round2 != 0
        set $phase_coarse_points = 4000
        dump binary memory round_t1.bin $phase_round1 ($phase_round1 + $phase_coarse_points)
        dump binary memory round_t2.bin $phase_round2 ($phase_round2 + $phase_coarse_points)
      end
    end
    set logging file keyvars.txt
    set logging overwrite on
    set logging enabled on
    printf "PhaseDumpVersion=1\n"
    printf "FineTurn=%u\n", stStGlobalParam.uiFSampleCounter
    printf "RoundTurn=%u\n", stStGlobalParam.uiRSampleCounter
    printf "CoarsePoints=%u\nRoundRGB1=%u\nRoundRGB2=%u\n", $phase_coarse_points, $phase_rgb1, $phase_rgb2
    printf "Bipolar=%u\n", (stStCalcParam_In.Flag_Ctl.dwFlag >> 9) & 1
    printf "Gates=%u\nGatePoints=%u\nFineStepMm=%.9g\n", $phase_gates, $phase_gate_points, stStCalcParam_In.i_rSysPrecision
    printf "TemplatePoints=%u\nTemplateStepMm=%.9g\nTemplateOriginMm=%.9g\n", $phase_template_points, g_stKsPhaseTemplate.StepMm, g_stKsPhaseTemplate.OriginMm
    printf "TemplateDirection=%u\nMarkB=%d\nMarkC=%d\n", g_stKsPhaseTemplate.Direction, g_stKsPhaseTemplate.HeightMm, g_stKsPhaseTemplate.WidthMm
    printf "Arrange=%u\nFollowOther=%u\nMatchValid=%u\n", stStCalcParam_In.i_iMarkArrangeId, g_stKsPhaseShadow.FollowOther, g_stKsPhaseShadow.Valid
    printf "Valid1=%u\nLeading1=%.9g\nTrailing1=%.9g\nDelta1=%.9g\n", g_stKsPhaseShadow.First.Valid, g_stKsPhaseShadow.First.Leading50, g_stKsPhaseShadow.First.Trailing50, g_stKsPhaseShadow.First.Delta
    printf "Valid2=%u\nLeading2=%.9g\nTrailing2=%.9g\nDelta2=%.9g\n", g_stKsPhaseShadow.Second.Valid, g_stKsPhaseShadow.Second.Leading50, g_stKsPhaseShadow.Second.Trailing50, g_stKsPhaseShadow.Second.Delta
    printf "FitOrigin1=%.9g\nFitBase1=%.9g\nFitAmp1=%.9g\n", g_stKsPhaseShadow.First.FitOriginPoint, g_stKsPhaseShadow.First.FitBaselineADC, g_stKsPhaseShadow.First.FitAmplitudeADC
    printf "FitOrigin2=%.9g\nFitBase2=%.9g\nFitAmp2=%.9g\n", g_stKsPhaseShadow.Second.FitOriginPoint, g_stKsPhaseShadow.Second.FitBaselineADC, g_stKsPhaseShadow.Second.FitAmplitudeADC
    printf "ArmFitExport=1\n"
    set logging enabled off
    echo ARM waveform snapshot complete.\n
  end
end

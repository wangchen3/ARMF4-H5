@echo off
rem ============================================================
rem 生成版本号命名的升级固件文件(<版本号>.armbin)
rem liu.yt.AI/2026.10.6/新建:按 base.h 版本号命名生成 armbin 升级固件
rem liu.yt.AI/2026.10.6/改进:源文件改为 Debug 下任意 *.bin,多个 bin 时列表选择
rem 用法:编译完成后双击运行(本批处理须放在 moonboxpro_H5 / moonboxpro_F4 工程根目录)
rem 逻辑:1)先删除批处理所在目录下所有旧的 *.armbin
rem      2)定位 Debug 下的 *.bin 作源文件(单个直接使用;多个列表选择,默认最新)
rem      3)从 ..\Common\Inc\base.h 解析当前生效(未注释)的 #define DWVERSION 版本号
rem      4)复制所选 bin 到所在目录,命名为 <版本号>.armbin
rem 兼容:自动按批处理所在目录名识别工程名,moonboxpro_H5 / moonboxpro_F4 通用同一份
rem ============================================================
setlocal enabledelayedexpansion

rem %~dp0 = 批处理所在目录(结尾带反斜杠),保证从任意当前目录调用都基于自身位置工作
set "PROJ_DIR=%~dp0"
rem 去掉结尾反斜杠后取目录名 = 工程名(如 moonboxpro_H5),仅用于提示信息
for %%I in ("%PROJ_DIR:~0,-1%") do set "PROJ_NAME=%%~nxI"

set "DEBUG_DIR=%PROJ_DIR%Debug"
set "BASE_H=%PROJ_DIR%..\Common\Inc\base.h"

rem ---- 第1步:删除所在目录下旧的 *.armbin ----
if exist "%PROJ_DIR%*.armbin" (
    del /f /q "%PROJ_DIR%*.armbin"
    echo [1/4] 已删除所在目录下旧的 *.armbin
) else (
    echo [1/4] 无旧 *.armbin,跳过删除
)

rem ---- 第2步:枚举 Debug 下的 *.bin(dir /o-d 按修改时间倒序,最新在前) ----
set /a BIN_COUNT=0
for /f "delims=" %%F in ('dir /b /o-d "%DEBUG_DIR%\*.bin" 2^>nul') do (
    set /a BIN_COUNT+=1
    set "BIN_!BIN_COUNT!=%%F"
)
if %BIN_COUNT%==0 (
    echo [错误] %DEBUG_DIR% 下未找到任何 *.bin,请先编译工程
    goto :FAIL
)

if %BIN_COUNT%==1 (
    rem 只有一个 bin:直接使用(顺带显示修改时间,便于发现"忘记重新编译"的情况)
    for %%Z in ("%DEBUG_DIR%\%BIN_1%") do echo [2/4] 只找到一个 bin: %%~nxZ    %%~tZ
    set "SRC_NAME=%BIN_1%"
    goto :GOT_SRC
)

rem ---- 多个 bin:列表选择(可反复重选,直到输入合法编号) ----
:CHOOSE
echo [2/4] Debug 下发现 %BIN_COUNT% 个 bin(按修改时间排序,最新在前):
for /l %%i in (1,1,%BIN_COUNT%) do (
    for %%Z in ("%DEBUG_DIR%\!BIN_%%i!") do echo     [%%i] !BIN_%%i!    %%~tZ    %%~zZ 字节
)
set "CHOICE="
set /p "CHOICE=请输入编号(1-%BIN_COUNT%)后回车,直接回车=1(最新): "
if not defined CHOICE set "CHOICE=1"
rem 输入校验:纯数字(用延迟扩展引用,防特殊字符注入命令行)
rem 坑:findstr 正则不支持 ? 量词(它是字面问号), 只能用 [0-9][0-9]* 表示一位以上数字
echo !CHOICE!| findstr /r "^[0-9][0-9]*$" >nul
if errorlevel 1 (
    echo [提示] 输入无效,请输入数字编号
    goto :CHOOSE
)
if %CHOICE% LSS 1 (
    echo [提示] 编号超出范围,请重新输入
    goto :CHOOSE
)
if %CHOICE% GTR %BIN_COUNT% (
    echo [提示] 编号超出范围 共 %BIN_COUNT% 个,请重新输入
    goto :CHOOSE
)
set "SRC_NAME=!BIN_%CHOICE%!"

:GOT_SRC
set "SRC_BIN=%DEBUG_DIR%\%SRC_NAME%"
if not exist "%SRC_BIN%" (
    echo [错误] 所选源文件不存在: %SRC_BIN%
    goto :FAIL
)

rem ---- 第3步:解析 base.h 中当前生效的版本号 ----
rem findstr 抓出所有含 "#define DWVERSION" 的行;历史注释行的第一个 token
rem 是 "//#define"(不等于 "#define"),自然被排除,只取当前生效的定义
set "VER="
for /f "tokens=1-3" %%A in ('findstr /i /c:"#define DWVERSION" "%BASE_H%"') do (
    if /i "%%A"=="#define" if /i "%%B"=="DWVERSION" set "VER=%%C"
)
if not defined VER (
    echo [错误] 未在 %BASE_H% 中找到生效的 #define DWVERSION 版本号
    goto :FAIL
)
echo [3/4] base.h 当前版本号: %VER%

rem ---- 第4步:复制所选 bin 生成为 <版本号>.armbin ----
copy /y "%SRC_BIN%" "%PROJ_DIR%%VER%.armbin" >nul
if errorlevel 1 (
    echo [错误] 复制生成 armbin 失败
    goto :FAIL
)
echo [4/4] 源: Debug\%SRC_NAME%
echo [4/4] 已生成: %PROJ_DIR%%VER%.armbin
echo.
echo 完成!
pause
exit /b 0

:FAIL
echo.
pause
exit /b 1

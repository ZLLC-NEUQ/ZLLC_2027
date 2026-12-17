#requires -Version 5.0
<#
.SYNOPSIS
    编译（Keil AC6）并烧录（OpenOCD + CMSIS-DAP）ZLLC_2027 固件。

.DESCRIPTION
    1) 用 UV4 命令行构建 MDK-ARM/ZLLC_2027.uvprojx，产物 output/ZLLC_2027.axf / .hex
    2) 用 OpenOCD 通过 CMSIS-DAP 烧录 output/ZLLC_2027.hex，并校验
    注意：UV4 -b 直接调用会立即返回、实际未编译，脚本内必须用 Start-Process -Wait 并检查退出码。

.PARAMETER BuildOnly
    只编译，不烧录。

.PARAMETER FlashOnly
    只烧录，不编译（使用已有 hex）。

.PARAMETER Uv4
    UV4.exe 路径，默认 E:\Keil5\UV4\UV4.exe。

.PARAMETER OpenOcd
    openocd 可执行文件，默认取 PATH 中的 openocd。

.EXAMPLE
    .\Tools\build_flash.ps1
    编译并烧录。

.EXAMPLE
    .\Tools\build_flash.ps1 -BuildOnly
    只编译，查看编译日志。
#>
[CmdletBinding()]
param(
    [switch]$BuildOnly,
    [switch]$FlashOnly,
    [string]$Uv4 = "E:\Keil5\UV4\UV4.exe",
    [string]$OpenOcd = "openocd",
    [string]$InterfaceCfg = "interface/cmsis-dap.cfg",
    [string]$TargetCfg = "target/stm32h7x.cfg",
    [int]$Speed = 1000
)

$ErrorActionPreference = "Stop"

$RepoRoot = Split-Path -Parent $PSScriptRoot
$MdkDir   = Join-Path $RepoRoot "MDK-ARM"
$Project  = Join-Path $MdkDir   "ZLLC_2027.uvprojx"
$LogFile  = Join-Path $MdkDir   "build_flash.log"
$Axf      = Join-Path $MdkDir   "output\ZLLC_2027.axf"
$Hex      = Join-Path $MdkDir   "output\ZLLC_2027.hex"

# ---------------------------------------------------------------- 编译
if (-not $FlashOnly)
{
    if (-not (Test-Path $Uv4))      { throw "找不到 UV4：$Uv4" }
    if (-not (Test-Path $Project))  { throw "找不到工程文件：$Project" }

    $hexBefore = if (Test-Path $Hex) { (Get-Item $Hex).LastWriteTimeUtc } else { [datetime]::MinValue }

    Write-Host "[1/2] 编译 $Project ..."
    # UV4 返回码：0=无警告无错误 1=有警告 >=2=错误 11+ = 工程/器件/读写/授权错误
    $proc = Start-Process -FilePath $Uv4 `
                          -ArgumentList @("-b", "ZLLC_2027.uvprojx", "-j0", "-o", "build_flash.log") `
                          -WorkingDirectory $MdkDir -Wait -PassThru

    if (Test-Path $LogFile) { Get-Content $LogFile -Tail 15 }

    if ($proc.ExitCode -ge 2) { throw "编译失败，UV4 退出码 $($proc.ExitCode)，详见 $LogFile" }
    if (-not (Test-Path $Hex)) { throw "编译结束但未生成 $Hex" }
    if (-not (Test-Path $Axf)) { throw "编译结束但未生成 $Axf" }

    $hexAfter = (Get-Item $Hex).LastWriteTimeUtc
    if ($hexAfter -le $hexBefore) {
        Write-Host "[!] 产物未更新（源码无改动，Keil 跳过链接），将烧录既有 hex"
    } else {
        Write-Host "[1/2] 编译通过，产物 $(Split-Path -Leaf $Hex) $((Get-Item $Hex).LastWriteTime)"
    }
}

# ---------------------------------------------------------------- 烧录
if (-not $BuildOnly)
{
    if (-not (Test-Path $Hex)) { throw "找不到待烧录文件：$Hex（先编译或去掉 -FlashOnly）" }

    Write-Host "[2/2] OpenOCD 烧录 & 校验 $Hex ..."

    $ocdExe = (Get-Command $OpenOcd -ErrorAction SilentlyContinue).Source
    if (-not $ocdExe) { $ocdExe = $OpenOcd }

    # 用 Start-Process 重定向 stdout/stderr：直接 & 调用时 openocd 打到 stderr 的 banner
    # 会在 $ErrorActionPreference=Stop 下被当作 NativeCommandError 中断脚本
    $hexArg  = $Hex.Replace('\', '/')
    $stdOut  = Join-Path $env:TEMP "zllc_openocd_stdout.log"
    $stdErr  = Join-Path $env:TEMP "zllc_openocd_stderr.log"
    $progCmd = "program $hexArg verify reset exit"

    $flash = Start-Process -FilePath $ocdExe `
                           -ArgumentList "-f $InterfaceCfg -f $TargetCfg -c `"adapter speed $Speed`" -c `"$progCmd`"" `
                           -NoNewWindow -Wait -PassThru `
                           -RedirectStandardOutput $stdOut -RedirectStandardError $stdErr

    $text = ""
    if (Test-Path $stdOut) { $text += (Get-Content $stdOut -Raw -ErrorAction SilentlyContinue) }
    if (Test-Path $stdErr) { $text += (Get-Content $stdErr -Raw -ErrorAction SilentlyContinue) }
    if ($null -eq $text) { $text = "" }
    ($text -split "`r?`n") | Where-Object { $_ -match '\S' } | Select-Object -Last 12

    if ($flash.ExitCode -ne 0 -or $text -notmatch "Verified OK") {
        throw "烧录失败（openocd 退出码 $($flash.ExitCode)），检查调试器连接与供电"
    }
    Write-Host "[2/2] 烧录成功：Verified OK，目标已复位运行"
}

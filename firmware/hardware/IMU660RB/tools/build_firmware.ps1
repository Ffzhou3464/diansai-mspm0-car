$ErrorActionPreference = 'Stop'
$project = (Resolve-Path (Join-Path $PSScriptRoot '..\..\..')).Path

function Resolve-RequiredPath([string]$Name, [string]$Value) {
    if ([string]::IsNullOrWhiteSpace($Value)) {
        throw "Set environment variable $Name to the local tool installation path."
    }
    if (-not (Test-Path -LiteralPath $Value)) {
        throw "Path from $Name does not exist: $Value"
    }
    return (Resolve-Path -LiteralPath $Value).Path
}

$sdkRoot = Resolve-RequiredPath 'MSPM0_SDK_ROOT' $env:MSPM0_SDK_ROOT
$compilerRoot = Resolve-RequiredPath 'TI_ARMCLANG_ROOT' $env:TI_ARMCLANG_ROOT
$sysconfigCli = Resolve-RequiredPath 'SYSCONFIG_CLI' $env:SYSCONFIG_CLI
$sdk = Join-Path $sdkRoot 'source'
$sdkProduct = Join-Path $sdkRoot '.metadata\product.json'
$compiler = Join-Path $compilerRoot 'bin\tiarmclang.exe'
$compilerLib = Join-Path $compilerRoot 'lib'
$build = Join-Path $project 'Debug'

foreach ($required in @($sdk, $sdkProduct, $compiler, $compilerLib)) {
    if (-not (Test-Path -LiteralPath $required)) { throw "Required toolchain file or directory not found: $required" }
}
New-Item -ItemType Directory -Path $build -Force | Out-Null
Push-Location $build
try {
    & $sysconfigCli -s $sdkProduct --script (Join-Path $project 'empty.syscfg') -o $build --compiler ticlang
    if ($LASTEXITCODE -ne 0) { throw 'SysConfig generation failed' }
    $common = @('@device.opt','-march=thumbv6m','-mcpu=cortex-m0plus','-mfloat-abi=soft','-mlittle-endian','-mthumb','-O2','-g','-Wall','-Wextra','-Werror',"-I$project","-I$build","-I$sdk", "-I$(Join-Path $sdk 'third_party\CMSIS\Core\Include')")
    $inputs = @('empty.c','motor_test_protocol.c','hardware/motor.c','hardware/motion.c','hardware/line_track.c','hardware/motor_store.c','hardware/encoder.c','hardware/grayscale/grayscale.c','hardware/IMU660RB/imu660rb.c','hardware/IMU660RB/imu660rb_calibration_protocol.c','hardware/IMU660RB/imu660rb_uart_tx_queue.c','Debug/ti_msp_dl_config.c')
    $objects = @()
    foreach ($source in $inputs) {
        $obj = 'imu_build_' + [IO.Path]::GetFileNameWithoutExtension($source) + '.o'
        & $compiler @common -c (Join-Path $project $source) -o $obj
        if ($LASTEXITCODE -ne 0) { throw "Compile failed: $source" }
        $objects += $obj
    }
    $startup = Join-Path $sdk 'ti\devices\msp\m0p\startup_system_files\ticlang\startup_mspm0g350x_ticlang.c'
    & $compiler @common -c $startup -o 'imu_build_startup.o'
    if ($LASTEXITCODE -ne 0) { throw 'Startup compile failed' }
    $objects += 'imu_build_startup.o'
    $compilerLibForLinker = $compilerLib.Replace('\','/')
    & $compiler @common @objects '-Wl,-ldevice_linker.cmd' '-Wl,--stack_size=2048' "-Wl,-i$sdk" "-Wl,-i$compilerLibForLinker" '-Wl,-ldevice.cmd.genlibs' '-Wl,-llibc.a' '-Wl,--rom_model' '-Wl,-mtest.map' '-o' 'test.out'
    if ($LASTEXITCODE -ne 0) { throw 'Link failed' }
    Write-Output "Built: $(Join-Path $build 'test.out')"
} finally { Pop-Location }

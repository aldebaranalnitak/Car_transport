param(
    [string] $TiRoot = 'D:/TI/CCS',
    [ValidateSet(0,21,22,23,24,25,26,27)] [int] $Mode = 0
)
$ErrorActionPreference = 'Stop'
$sdk = Join-Path $TiRoot 'mspm0_sdk_2_11_00_07'
$syscfg = Join-Path $TiRoot 'ccs/utils/sysconfig_1.28.0/sysconfig_cli.bat'
$compiler = Join-Path $TiRoot 'ccs/tools/compiler/ti-cgt-armllvm_5.1.1.LTS/bin/tiarmclang.exe'
$build = Join-Path $PSScriptRoot "build/mode-$Mode"
New-Item -ItemType Directory -Force $build | Out-Null
& $syscfg --compiler ticlang --product "$sdk/.metadata/product.json" --output $build "$PSScriptRoot/Car_Transport.syscfg"
if ($LASTEXITCODE -ne 0) { throw "SysConfig failed ($LASTEXITCODE)" }
$architecture = @('-mcpu=cortex-m0plus','-march=thumbv6m','-mfloat-abi=soft','-mthumb')
$include = @("-I$PSScriptRoot", "-I$build", "-I$sdk/source", "-I$sdk/source/third_party/CMSIS/Core/Include")
$sources = Get-ChildItem -Path ('Core','Motor','Tracker','Comm','Button','Nav','Tests' | ForEach-Object { Join-Path $PSScriptRoot $_ }) -Filter '*.c'
$objects = @()
Push-Location $build
try {
    foreach ($source in ($sources.FullName + @("$build/ti_msp_dl_config.c", "$sdk/source/ti/devices/msp/m0p/startup_system_files/ticlang/startup_mspm0g350x_ticlang.c"))) {
        $object = ([IO.Path]::GetFileNameWithoutExtension($source)) + '.obj'
        & $compiler @architecture @include '@device.opt' "-DBOARD_IO_TEST_MODE=$Mode" -std=c11 -g -O2 -Wall -Wextra -c $source -o $object
        if ($LASTEXITCODE -ne 0) { throw "Compile failed ($LASTEXITCODE) $source" }
        $objects += $object
    }
    & $compiler @architecture @objects '-Wl,-u,_c_int00' '-Wl,--rom_model' '-Wl,--warn_sections' '-Wl,-m,Car_Transport.map' "-L$sdk/source" '-L.' '-ldevice.cmd.genlibs' device_linker.cmd '-llibc.a' -o Car_Transport.out
    if ($LASTEXITCODE -ne 0) { throw "Link failed ($LASTEXITCODE)" }
    Get-Item Car_Transport.out
} finally {
    Pop-Location
}


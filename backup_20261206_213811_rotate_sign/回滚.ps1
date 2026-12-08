# 回滚 2026-12-06 21:38「旋转角度改有符号」这次改动

$ErrorActionPreference = 'Stop'

$root = 'E:\STMproject\CAR'
$bak  = 'E:\STMproject\CAR\backup_20261206_213811_rotate_sign'

Write-Host "从 $bak 恢复源文件 ..."

# 1) 校验备份完整性
$sums = @{}
Get-Content (Join-Path $bak 'SHA256SUMS.txt') | ForEach-Object {
    if ($_ -match '^([0-9A-F]{64})\s+(\S+)$') { $sums[$Matches[2]] = $Matches[1] }
}
foreach ($f in 'car.c.orig', 'pi_link.c.orig', 'pi_link.h.orig') {
    $h = (Get-FileHash (Join-Path $bak $f) -Algorithm SHA256).Hash
    if ($sums[$f] -ne $h) { throw "备份文件已损坏：$f（期望 $($sums[$f])，实际 $h）" }
}
Write-Host '备份校验通过。'

# 2) 覆盖回原文件
Copy-Item (Join-Path $bak 'car.c.orig')     (Join-Path $root 'app\src\car.c')      -Force
Copy-Item (Join-Path $bak 'pi_link.c.orig') (Join-Path $root 'bsp\src\pi_link.c')  -Force
Copy-Item (Join-Path $bak 'pi_link.h.orig') (Join-Path $root 'bsp\inc\pi_link.h')  -Force

# 3) 刷新时间戳：Copy-Item 会保留备份里的旧时间，ninja 会以为没变而不重编
Get-Item (Join-Path $root 'app\src\car.c'),
         (Join-Path $root 'bsp\src\pi_link.c'),
         (Join-Path $root 'bsp\inc\pi_link.h') |
    ForEach-Object { $_.LastWriteTime = Get-Date }

# 4) 重新编译
$env:PATH = 'E:\STM32CubeCLT\STM32CubeCLT_1.18.0\CMake\bin;' +
            'E:\STM32CubeCLT\STM32CubeCLT_1.18.0\Ninja\bin;' +
            'E:\STM32CubeCLT\STM32CubeCLT_1.18.0\GNU-tools-for-STM32\bin;' + $env:PATH
cmake --build (Join-Path $root 'build\Debug')

if ($LASTEXITCODE -eq 0) {
    Write-Host ''
    Write-Host '已回滚并重新编译成功：CAR.elf 恢复为 21:38 之前的固件（右转30°=左转330° 的老行为）。'
} else {
    Write-Host '源文件已恢复，但编译失败，请检查上面的报错。'
}

# 备份 / 回滚说明（2026-12-06 21:38 旋转角度改有符号）

这次改动之前的原始文件，全部在本目录，未做任何修改：

| 备份文件 | 原始路径 | SHA256 |
| --- | --- | --- |
| `car.c.orig` | `E:\STMproject\CAR\app\src\car.c` | `A11E50AB0A11199007D221710078B767AD953294AC740978558806D6766DD7C8` |
| `pi_link.c.orig` | `E:\STMproject\CAR\bsp\src\pi_link.c` | `446E9FD2F1B7CE4CDC521D4E75E4DC6CEED1883D2C27E1BD07AD9EB36C3D25E5` |
| `pi_link.h.orig` | `E:\STMproject\CAR\bsp\inc\pi_link.h` | `FE6BE76726F18D93A1C43831D36ADB2AD9F8D7303BF45E755C133F7491774C56` |
| `CAR.elf.orig` | 改动前最后一次编译产物，仅作对照 | — |

## 一键回滚

```powershell
powershell -ExecutionPolicy Bypass -File 'E:\STMproject\CAR\backup_20261206_213811_rotate_sign\回滚.ps1'
```

脚本会先校验上面三个哈希，全部一致才覆盖，然后自动 `cmake --build`。

## 手动回滚（不想跑脚本时）

```powershell
$root = 'E:\STMproject\CAR'; $bak = 'E:\STMproject\CAR\backup_20261206_213811_rotate_sign'
Copy-Item "$bak\car.c.orig"     "$root\app\src\car.c"     -Force
Copy-Item "$bak\pi_link.c.orig" "$root\bsp\src\pi_link.c" -Force
Copy-Item "$bak\pi_link.h.orig" "$root\bsp\inc\pi_link.h" -Force
cmake --build "$root\build\Debug"
```

## 本次改了哪三处（回滚后即恢复原状）

1. `app/src/car.c` `do_wheel_rotate()`：`angle` 由「无符号 0..255 ↔ 0..2π」改为**有符号**，
   1 格 = 360/256 = 1.40625°，`0..127` 左转、`128..255` 右转 `(256-angle)`。
2. `app/src/car.c` `start_move()` / 宏：`PI_APP_EST_EXTRA_MS` 250 → 0，删掉未使用的
   `PI_APP_EST_FACTOR`；计时零点移到第一条速度帧发出前，并补一半帧间隔；
   `PI_APP_MIN_MOVE_S` 0.02 → 0.002（小角度不再被吞）。
3. `bsp/src/pi_link.c`、`bsp/inc/pi_link.h`：新增弱钩子 `PiLink_AppPoll()`，
   在 `PiLink_Poll()` 每轮调用；`app/src/car.c` 里实现为 `app_tick()`，
   让速度模式能在毫秒级按时停车（原来最快 100ms 才判一次，300mm/s 会多走 30mm）。

## 验证

- `cmake --build build/Debug` 通过：RAM 4448 B (21.72%)、FLASH 22880 B (34.91%)。
- 从改后的 `car.c` 原样抽出 `do_wheel_rotate()`，配桩函数编译运行，
  遍历 `speed_code=1..255 × ang=0..255` 共 65280 组：`bad=0`。
  跑法见本目录 `verify\`：`python verify\gen_rotate_test.py` 生成 `_ut_rotate.c`，再
  `clang -std=c11 -Wall -Wextra -Wconversion -Wsign-conversion -o _ut_rotate.exe _ut_rotate.c`。

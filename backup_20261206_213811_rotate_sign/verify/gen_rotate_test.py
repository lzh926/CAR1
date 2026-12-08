# -*- coding: utf-8 -*-
"""从 live car.c 里原样抽出 do_wheel_rotate()，配桩函数编译，验证 256 个码。"""
import re, io, pathlib

SRC = pathlib.Path(r"E:\STMproject\CAR\app\src\car.c")
text = SRC.read_text(encoding="utf-8")

start = text.index("static pi_link_cmd_result_t do_wheel_rotate(")
# 函数体结束：从 { 开始数括号
i = text.index("{", start)
depth = 0
for j in range(i, len(text)):
    if text[j] == "{":
        depth += 1
    elif text[j] == "}":
        depth -= 1
        if depth == 0:
            end = j + 1
            break
func = text[start:end]

stub = r"""
#include <stdio.h>
#include <math.h>
#include <stdint.h>

#define PI_APP_WHEEL_NUM 4
#define PI_APP_SPEED_UNIT_MMPS 10.0f
#define PI_APP_MAX_SPEED_MMPS 1000.0f
#define PI_APP_TAU 6.28318531f
#define PI_APP_HALF_WHEELBASE_MM 100.0f
#define PI_APP_HALF_TRACK_MM 100.0f
#define PI_APP_EST_EXTRA_MS 0u
#define PI_APP_MIN_MOVE_S 0.002f
enum { PI_APP_FL = 0, PI_APP_FR = 1, PI_APP_RL = 2, PI_APP_RR = 3 };
typedef enum { PI_CMD_REJECT = 0, PI_CMD_ACCEPT = 1, PI_CMD_DONE = 2 } pi_link_cmd_result_t;
static float app_minf(float a, float b) { return a < b ? a : b; }

static float g_travel[4];
static float g_speed[4];
static int   g_calls;
static int   g_start_ret;

static pi_link_cmd_result_t start_move(const float travel_mm[PI_APP_WHEEL_NUM],
                                       const float speed_mmps[PI_APP_WHEEL_NUM])
{
    int i;
    for (i = 0; i < 4; i++) { g_travel[i] = travel_mm[i]; g_speed[i] = speed_mmps[i]; }
    g_calls++;
    return g_start_ret == 0 ? PI_CMD_REJECT : PI_CMD_ACCEPT;
}

"""

main = r"""
int main(void)
{
    const double LSB = 360.0 / 256.0;
    const double R = 200.0;
    int ang, sp, bad = 0;

    for (sp = 1; sp <= 255; sp += 7) {
        for (ang = 0; ang < 256; ang++) {
            double units = (ang < 128) ? (double)ang : -(double)(256 - ang);
            double v = (sp * 10.0 <= 1000.0) ? sp * 10.0 : 1000.0;
            double arc_expect, arc_got;
            pi_link_cmd_result_t r;

            g_calls = 0; g_start_ret = 1;
            r = do_wheel_rotate((uint8_t)sp, (uint8_t)ang);

            if (units == 0.0) {
                if (r != PI_CMD_DONE || g_calls != 0) { printf("BAD zero ang=%d sp=%d r=%d calls=%d\n", ang, sp, r, g_calls); bad++; }
                continue;
            }
            if (r != PI_CMD_ACCEPT || g_calls != 1) { printf("BAD accept ang=%d sp=%d r=%d calls=%d\n", ang, sp, r, g_calls); bad++; continue; }

            arc_expect = units * (360.0 / 256.0) * (3.14159265358979 / 180.0) * R;
            arc_got = g_travel[PI_APP_FR];
            if (fabs(arc_got - arc_expect) > 1e-3) { printf("BAD arc ang=%d sp=%d got=%.6f exp=%.6f\n", ang, sp, arc_got, arc_expect); bad++; }
            if (fabs(g_travel[PI_APP_FL] + arc_got) > 1e-6 ||
                fabs(g_travel[PI_APP_RL] + arc_got) > 1e-6 ||
                fabs(g_travel[PI_APP_RR] - arc_got) > 1e-6) { printf("BAD pattern ang=%d\n", ang); bad++; }
            if (fabs(g_speed[0] - v) > 1e-3 || fabs(g_speed[3] - v) > 1e-3) { printf("BAD speed ang=%d sp=%d\n", ang, sp); bad++; }
        }
    }
    printf("speed_code=1..255 x ang=0..255 done, bad=%d\n", bad);

    /* 用户关心的几个点：v=100mm/s (sp=10) */
    for (ang = 0; ang < 256; ang++) {
        if (ang != 21 && ang != 30 && ang != 128 && ang != 129 && ang != 200 && ang != 235) continue;
        g_calls = 0; g_start_ret = 1;
        (void)do_wheel_rotate(10u, (uint8_t)ang);
        printf("code=%3d  travel(FR)=%8.3f mm  => %+8.3f deg @R=200 (%.3f deg @R=225)\n",
               ang, g_travel[PI_APP_FR],
               g_travel[PI_APP_FR] / R * 180.0 / 3.14159265358979,
               g_travel[PI_APP_FR] / 225.0 * 180.0 / 3.14159265358979);
    }
    (void)LSB;
    return bad != 0;
}
"""

out = pathlib.Path(r"E:\大肥鱼的工作区\_ut_rotate.c")
out.write_text(stub + func + main, encoding="utf-8")
print("wrote", out, "func lines:", func.count("\n") + 1)

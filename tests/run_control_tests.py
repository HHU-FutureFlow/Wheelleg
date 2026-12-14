"""使用主机 GCC 测试真实控制代码，隔离 STM32、RTOS 和 DWT 依赖。"""
from pathlib import Path
from tempfile import TemporaryDirectory
import subprocess

ROOT = Path(__file__).resolve().parents[1]
STUBS = {
    "main.h": "#include <stdint.h>",
    "bsp_dwt.h": "float DWT_GetDeltaT(uint32_t *);",
    "cmsis_os.h": "",
    "stm32f407xx.h": "",
    "arm_math.h": "typedef struct {float *pData;} arm_matrix_instance_f32;",
    "bsp_can.h": "typedef struct {int dummy;} CAN_Init_Config_s;",
    "ins_task.h": "typedef struct {float Gyro[3], Accel[3], Pitch, Roll, Yaw;} attitude_t;",
}
with TemporaryDirectory() as tmp:
    for name, definition in STUBS.items():
        (Path(tmp) / name).write_text("#pragma once\n" + definition + "\n", encoding="utf-8")
    exe = Path(tmp) / "controls.exe"
    subprocess.run([
        "gcc", "-std=c11", "-O2", "-flto",
        "-Wl,--gc-sections", "-I" + tmp, "-Imodules", "-Imodules/algorithm",
        "-Imodules/motor", "-Iapplication/chassis", "tests/control_math_test.c",
        "modules/algorithm/controller.c", "application/chassis/balance.c",
        "application/chassis/VMC.c", "-lm", "-o", str(exe),
    ], cwd=ROOT, check=True)
    subprocess.run([str(exe)], check=True)
    print("Control tests passed")

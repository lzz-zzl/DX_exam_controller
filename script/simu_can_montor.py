#!/usr/bin/env python3
"""
简易 M3508 + C620 模拟器
- 监听 can0，解析 C620 反馈帧 (0x200 控制 / 0x201~0x204 反馈)
- 收到 0x200 的电流指令后，按 act2effort 换算成力矩
- 用简单惯量模型更新 4 个虚拟电机的角速度与角度
- 周期性发送 C620 风格的反馈帧到 can0
"""

import time
import struct
import threading
import can  # python-can

# ---------------- 参数 ----------------
ACT2EFFORT = 1.90702994e-5  # 20/16384 * 0.0156223893
INERTIA = 0.5  # kg·m^2 (轮子惯量)
DT = 0.001  # 1000 Hz 控制/积分步长
FEEDBACK_PERIOD = 0.001  # 反馈周期 1kHz（实际 C620 是 1kHz）
DAMPING = 0.02  # 简单阻尼，避免速度发散

# C620 反馈帧 ID
FEEDBACK_IDS = [0x201, 0x202, 0x203, 0x204]
CONTROL_ID = 0x200


# ---------------- 电机状态 ----------------
class Motor:
    def __init__(self, can_id):
        self.can_id = can_id
        self.angle = 0.0  # rad
        self.velocity = 0.0  # rad/s
        self.current = 0  # 原始电流值 (-16384 ~ 16384)
        self.torque = 0.0  # N·m
        self.temperature = 25  # ℃

    def update(self, current_cmd, dt):
        """根据电流指令更新状态"""
        self.current = current_cmd
        self.torque = current_cmd * ACT2EFFORT
        # 简单动力学: I * dω/dt = τ - b*ω
        alpha = (self.torque - DAMPING * self.velocity) / INERTIA
        self.velocity += alpha * dt
        self.angle += self.velocity * dt

    def feedback_frame(self):
        """构造 C620 风格反馈帧: 角度(16) 转速(16) 电流(16) 温度(8)"""
        # 角度、转速单位按 C620 惯例: 0~8191 对应 0~2π, rpm
        angle_raw = int((self.angle % (2 * 3.141592653589793)) / (2 * 3.141592653589793) * 8192) & 0x1FFF
        rpm = self.velocity * 60.0 / (2 * 3.141592653589793)
        rpm_raw = int(rpm) & 0x1FFF
        current_raw = int(self.current) & 0x1FFF
        temp_raw = int(self.temperature) & 0xFF

        # C620 反馈帧格式: [angle(2) rpm(2) current(2) temp(1)] = 7 bytes
        data = bytearray(8)
        data[0] = angle_raw & 0xFF
        data[1] = (angle_raw >> 8) & 0xFF
        data[2] = rpm_raw & 0xFF
        data[3] = (rpm_raw >> 8) & 0xFF
        data[4] = current_raw & 0xFF
        data[5] = (current_raw >> 8) & 0xFF
        data[6] = temp_raw
        data[7] = 0
        return can.Message(arbitration_id=self.can_id, data=data, is_extended_id=False)


# ---------------- 主逻辑 ----------------
motors = {mid: Motor(mid) for mid in FEEDBACK_IDS}
lock = threading.Lock()


def parse_control(msg):
    """解析 0x200 控制帧，更新 4 个电机的电流指令"""
    if len(msg.data) < 8:
        return
    currents = struct.unpack(">4h", bytes(msg.data[:8]))
    with lock:
        for mid, cur in zip(FEEDBACK_IDS, currents):
            motors[mid].current = cur  # 先存指令，积分时用


def can_rx_loop(bus, stop_event):
    while not stop_event.is_set():
        try:
            msg = bus.recv(timeout=0.001)
        except can.CanError:
            continue
        if msg is None:
            continue
        if msg.arbitration_id == CONTROL_ID and not msg.is_extended_id:
            parse_control(msg)


def can_tx_loop(bus, stop_event):
    next_t = time.perf_counter()
    while not stop_event.is_set():
        with lock:
            frames = [m.feedback_frame() for m in motors.values()]
        for f in frames:
            try:
                bus.send(f)
            except can.CanError:
                pass
        next_t += FEEDBACK_PERIOD
        sleep = next_t - time.perf_counter()
        if sleep > 0:
            time.sleep(sleep)
        else:
            next_t = time.perf_counter()


def dynamics_loop(stop_event):
    """固定步长积分电机状态"""
    next_t = time.perf_counter()
    while not stop_event.is_set():
        with lock:
            for m in motors.values():
                m.update(m.current, DT)
        next_t += DT
        sleep = next_t - time.perf_counter()
        if sleep > 0:
            time.sleep(sleep)
        else:
            next_t = time.perf_counter()


def main():
    bus = can.interface.Bus(channel="can0", bustype="socketcan")
    stop_event = threading.Event()

    threads = [
        threading.Thread(target=can_rx_loop, args=(bus, stop_event), daemon=True),
        threading.Thread(target=can_tx_loop, args=(bus, stop_event), daemon=True),
        threading.Thread(target=dynamics_loop, args=(stop_event,), daemon=True),
    ]
    for t in threads:
        t.start()

    print("M3508 模拟器运行中，Ctrl+C 退出...")
    try:
        while True:
            time.sleep(1)
            with lock:
                for m in motors.values():
                    print(f"ID 0x{m.can_id:03X}: ang={m.angle:.3f} rad  "
                          f"vel={m.velocity:.2f} rad/s  "
                          f"I={m.current}  T={m.torque:.4f} N·m")
    except KeyboardInterrupt:
        pass
    finally:
        stop_event.set()
        for t in threads:
            t.join(timeout=1)
        bus.shutdown()


if __name__ == "__main__":
    main()

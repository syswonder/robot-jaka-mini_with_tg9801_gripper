#!/usr/bin/env python3
"""持续采样 TG-9801 夹爪状态，用空格切换夹紧 / 张开。

空格：第一次发送 grip（关夹爪），再按发送 open（开夹爪），如此交替。
q / Esc / Ctrl+C：退出。
默认只读采样；只有按空格时才会向 gripper/grip 或 gripper/open 发送命令。

Robonix 未启动时自动回退为直连 JAKA 控制器（jkrc + TG-9801 RS485），
也可用 --direct 强制直连；直连模式每次采样约 2-3 秒（逐个读 RS485 寄存器）。

用部署虚拟环境在交互终端中运行：
  .venv/bin/python tools/gripper_state_probe.py
  .venv/bin/python tools/gripper_state_probe.py --direct
  .venv/bin/python tools/gripper_state_probe.py --interval 0.2 --csv /tmp/gripper.csv
"""
from __future__ import annotations

import argparse
import asyncio
import csv
from datetime import datetime, timedelta
import glob
import json
import os
from pathlib import Path
import select
import subprocess
import sys
import termios
import threading
import time
import tty

ROOT = Path(__file__).resolve().parents[1]
PROTO_DIR = (
    ROOT / "rbnx-boot/cache/skill-pick-rbnx/rbnx-build/codegen/proto_gen"
)

GRASP_LABELS = {
    0: "UNKNOWN",
    1: "NOT_HOLDING",
    2: "HOLDING(夹稳)",
    3: "SLIPPING(打滑)",
}
RAW_STATE_LABELS = {
    0: "常规状态",
    1: "运动状态",
    2: "夹稳状态",
    3: "判断滑动状态(抗滑)",
}
MOTION_LABELS = {0: "UNKNOWN", 1: "MOVING", 2: "STOPPED"}
GRIPPER_STROKE_M = 0.098


def label(table, value):
    return table.get(value, "UNKNOWN(%s)" % value)


def load_manifest_jaka_config():
    ip, force, speed = "10.5.5.100", 20, 1100
    try:
        import yaml

        manifest = yaml.safe_load(
            (ROOT / "robonix_manifest.yaml").read_text(encoding="utf-8")
        )
        for item in manifest.get("primitive", []):
            if item.get("name") == "jaka_arm":
                config = item.get("config") or {}
                ip = str(config.get("ip", ip))
                force = int(config.get("gripper_force", force))
                speed = int(config.get("gripper_speed", speed))
                break
    except Exception:  # noqa: BLE001 - 配置读取失败时用默认值
        pass
    return ip, force, speed


def locate_jaka_package():
    candidates = []
    try:
        import yaml

        calib = yaml.safe_load(
            (ROOT / "tools/calibration/config.yaml").read_text(encoding="utf-8")
        )
        configured = str(calib.get("jaka_arm_package_path") or "").strip()
        if configured:
            candidates.append(Path(configured))
    except Exception:  # noqa: BLE001
        pass
    candidates.append(
        ROOT.parent / "primitive-jaka-mini_with_tg9801_gripper-arm_gripper-rbnx"
    )
    candidates.extend(
        Path(path) for path in sorted(glob.glob(str(ROOT / "rbnx-boot/cache/*")))
    )
    for candidate in candidates:
        if (candidate / "jaka_arm" / "gripper.py").is_file():
            return candidate
    raise SystemExit(
        "找不到 jaka_arm 臂包（需要 jaka_arm/gripper.py）；"
        "请先运行 bash build.sh 或 rbnx boot 让臂包进入 rbnx-boot/cache/"
    )


def discover(provider_id):
    try:
        raw = subprocess.check_output(
            ["rbnx", "inspect"],
            text=True,
            timeout=5,
            stderr=subprocess.DEVNULL,
        )
    except Exception as exc:
        raise RuntimeError("rbnx inspect 失败（Atlas 未启动？）") from exc
    data = json.loads(raw)
    providers = data.get("providers", {})
    provider = providers.get(provider_id)
    if not provider:
        raise RuntimeError(f"没有 provider {provider_id!r}")

    grpc_endpoint = None
    grpc_method = None
    mcp_endpoints = {}
    wanted_mcp = {
        "robonix/primitive/gripper/grip": "grip",
        "robonix/primitive/gripper/open": "open",
    }
    for endpoint in provider.get("endpoints", []):
        contract = endpoint.get("contract_id", "")
        transport = endpoint.get("transport", "")
        if (
            contract == "robonix/primitive/gripper/get_state"
            and transport == "TRANSPORT_GRPC"
        ):
            params = endpoint.get("params", {})
            grpc_endpoint = endpoint["endpoint"]
            grpc_method = params.get("method")
        if contract in wanted_mcp and transport == "TRANSPORT_MCP":
            mcp_endpoints[wanted_mcp[contract]] = endpoint["endpoint"]
    if not grpc_endpoint or not grpc_method:
        raise RuntimeError("找不到 gripper/get_state 的 gRPC endpoint")
    return (grpc_endpoint, grpc_method), mcp_endpoints


def mcp_call(url, tool, arguments):
    from mcp import ClientSession
    from mcp.client.streamable_http import streamablehttp_client

    async def run():
        timeout = timedelta(seconds=75)
        async with streamablehttp_client(
            url, timeout=timeout, sse_read_timeout=timeout
        ) as (read, write, _):
            async with ClientSession(
                read, write, read_timeout_seconds=timeout
            ) as session:
                await session.initialize()
                reply = await session.call_tool(tool, arguments)
        if reply.isError:
            raise RuntimeError(f"{tool}: MCP 调用返回错误")
        response = reply.structuredContent
        if response is None:
            text = "".join(
                item.text for item in reply.content if hasattr(item, "text")
            )
            response = json.loads(text) if text else {}
        if not response.get("ok", False):
            raise RuntimeError(response.get("message") or f"{tool} 失败")
        return response

    return asyncio.run(run())


class AtlasBackend:
    def __init__(self, provider_id):
        if not (PROTO_DIR / "gripper_pb2.py").is_file():
            raise RuntimeError(
                "找不到 gripper_pb2.py；请先执行 bash build.sh，并确认 "
                "rbnx-boot/cache/skill-pick-rbnx 已构建"
            )
        sys.path.insert(0, str(PROTO_DIR))
        try:
            import grpc
            from google.protobuf.json_format import MessageToDict
            from gripper_pb2 import (
                GetGripperState_Request,
                GetGripperState_Response,
            )
        except ImportError as exc:
            raise RuntimeError(
                f"缺少依赖 {exc}；请使用部署虚拟环境运行："
                ".venv/bin/python tools/gripper_state_probe.py"
            ) from exc
        self.grpc = grpc
        self.MessageToDict = MessageToDict
        self.GetGripperState_Request = GetGripperState_Request
        (endpoint, method), self.mcp_endpoints = discover(provider_id)
        self.description = f"{provider_id} @ {endpoint}"
        self.channel = grpc.insecure_channel(endpoint)
        self.rpc = self.channel.unary_unary(
            method,
            request_serializer=GetGripperState_Request.SerializeToString,
            response_deserializer=GetGripperState_Response.FromString,
        )

    def sample(self):
        response = self.rpc(self.GetGripperState_Request(), timeout=5)
        payload = self.MessageToDict(
            response,
            preserving_proto_field_name=True,
            always_print_fields_with_no_presence=True,
        )
        if not payload.get("ok", False):
            raise RuntimeError(payload.get("message") or "get_state 返回 ok=false")
        state = payload.get("state") or {}
        stamp = state.get("stamp") or {}
        return {
            "grasp_state": int(state.get("grasp_state", 0)),
            "motion_state": int(state.get("motion_state", 0)),
            "opening_width_valid": bool(state.get("opening_width_valid", False)),
            "opening_width_m": float(state.get("opening_width_m", 0.0)),
            "stamp_sec": int(stamp.get("sec", 0)),
            "stamp_nanosec": int(stamp.get("nanosec", 0)),
            "faults": list(payload.get("faults") or []),
        }

    def action(self, action):
        url = self.mcp_endpoints.get(action)
        if not url:
            raise RuntimeError(f"找不到 {action} 的 MCP endpoint")
        arguments = {"relative_speed": 0.0}
        if action == "grip":
            arguments.update(
                relative_effort=0.0,
                expected_object_width_valid=False,
                expected_object_width_m=0.0,
            )
        return mcp_call(url, action, arguments)

    def close(self):
        self.channel.close()


def map_device_state(raw):
    """把 TG-9801 寄存器 0x0006 映射为 GraspState/MotionState 枚举。"""
    if raw is None:
        return 0, 0
    raw = int(raw)
    if raw == 0:
        return 1, 2  # NOT_HOLDING / STOPPED
    if raw == 1:
        return 1, 1  # NOT_HOLDING / MOVING
    if raw == 2:
        return 2, 2  # HOLDING / STOPPED
    if raw == 3:
        return 2, 2  # 判断滑动/抗滑监测 -> HOLDING / STOPPED
    return 0, 0


class DirectBackend:
    """Robonix 未启动时直连 JAKA 控制器，通过末端 RS485 访问 TG-9801。"""

    def __init__(self, ip, force, speed):
        package = locate_jaka_package()
        sys.path.insert(0, str(package))
        try:
            from jaka_arm import jaka_sdk  # noqa: F401
            from jaka_arm.gripper import JakaGripper
        except ImportError as exc:
            raise SystemExit(
                f"导入 JAKA SDK 失败: {exc}；请使用 Python 3.10 的部署虚拟环境 "
                ".venv/bin/python"
            ) from exc
        self.speed = int(speed)
        self.force = int(force)
        self.description = f"jaka_arm 直连 @ {ip}"
        print(
            f"[direct] 连接 JAKA 控制器 {ip}（夹持力 {self.force}，"
            f"速度 {self.speed}）...",
            flush=True,
        )
        self._gripper = JakaGripper(ip=ip)
        current = self._gripper.read_current()
        if not current:
            print(
                "[direct] 夹爪未就绪，给控制器上电并初始化 RS485 通道...",
                flush=True,
            )
            self._gripper.power_on()
        else:
            print(f"[direct] 控制器已上电，夹爪电流 {current} mA", flush=True)
        self._gripper.set_target_force(self.force)
        open_pos = self._gripper.read_open_position()
        close_pos = self._gripper.read_close_position()
        valid = (
            open_pos is not None
            and close_pos is not None
            and open_pos != close_pos
            and 0 <= open_pos <= 1000
            and 0 <= close_pos <= 1000
        )
        if valid:
            self.open_pos, self.close_pos = open_pos, close_pos
            print(
                f"[direct] 夹爪行程: open={open_pos} close={close_pos}",
                flush=True,
            )
        else:
            self.open_pos, self.close_pos = 0, 1000
            print(
                f"[direct] 行程读取无效（open={open_pos}, close={close_pos}），"
                "使用默认 open=0 close=1000",
                flush=True,
            )
        print(
            "[direct] 直连模式每个采样需逐个读 RS485 寄存器，约 2-3 秒/次",
            flush=True,
        )
        print(
            "[direct] 原始寄存器 0x0006: 0=常规 1=运动 2=夹稳 "
            "3=判断滑动(抗滑，映射为标准 HOLDING)",
            flush=True,
        )

    def _opening(self, pos):
        if pos is None:
            return False, 0.0
        span = self.open_pos - self.close_pos
        if span == 0:
            return True, 0.0
        ratio = (pos - self.close_pos) / span
        ratio = max(0.0, min(1.0, ratio))
        return True, ratio * GRIPPER_STROKE_M

    def sample(self):
        raw = self._gripper.read_state()
        pos = self._gripper.read_position()
        grasp, motion = map_device_state(raw)
        valid, width = self._opening(pos)
        now = time.time()
        faults = []
        if raw is None:
            faults.append("state 读取失败")
        if pos is None:
            faults.append("position 读取失败")
        return {
            "grasp_state": grasp,
            "motion_state": motion,
            "device_state": int(raw) if raw is not None else None,
            "opening_width_valid": valid,
            "opening_width_m": width,
            "stamp_sec": int(now),
            "stamp_nanosec": int((now - int(now)) * 1e9),
            "faults": faults,
        }

    def action(self, action):
        if action == "grip":
            result = self._gripper.grip(self.speed)
        else:
            result = self._gripper.release(self.speed)
        ok = result == 0
        return {
            "ok": ok,
            "message": "" if ok else f"send_tio_rs_command 返回 {result}",
        }

    def close(self):
        self._gripper.close()


class GripperActions:
    """按空格交替发送 grip / open，动作在后台执行以免阻塞采样。"""

    def __init__(self, backend, print_lock):
        self.backend = backend
        self.print_lock = print_lock
        self.busy = threading.Lock()
        self.next_action = "grip"

    def say(self, message):
        with self.print_lock:
            print(message, flush=True)

    def toggle(self):
        if not self.busy.acquire(blocking=False):
            self.say("[action] 上一条夹爪命令尚未完成，忽略本次空格")
            return
        action = self.next_action
        self.next_action = "open" if action == "grip" else "grip"
        self.say(
            f"[space] 发送 {action}（下一次空格={self.next_action}）"
        )
        threading.Thread(
            target=self._run,
            args=(action,),
            daemon=True,
            name=f"gripper-{action}",
        ).start()

    def _run(self, action):
        try:
            try:
                response = self.backend.action(action)
            except Exception as exc:  # noqa: BLE001
                self.say(f"[action] {action} 失败: {exc}")
                return
            stamp = datetime.now().strftime("%H:%M:%S.%f")[:-3]
            self.say(
                f"[action] {stamp} {action} 返回 ok={response.get('ok')} "
                f"message={response.get('message', '')!r}"
            )
        finally:
            self.busy.release()


def parse_args():
    parser = argparse.ArgumentParser(
        description=(
            "持续采样夹爪状态；空格交替发送关夹爪(grip)/开夹爪(open)。"
            "Robonix 未启动时自动直连 JAKA 控制器。"
        )
    )
    parser.add_argument("--provider", default="jaka_arm")
    parser.add_argument(
        "--direct",
        action="store_true",
        help="跳过 Robonix，直接通过 jkrc 连接 JAKA 控制器",
    )
    parser.add_argument(
        "--ip",
        help="直连模式的控制器 IP（默认读取 robonix_manifest.yaml）",
    )
    parser.add_argument(
        "--interval", type=float, default=0.2, help="采样间隔秒数（默认 0.2）"
    )
    parser.add_argument("--csv", type=Path, help="把新采集样本写入 CSV")
    args = parser.parse_args()
    if args.interval <= 0:
        parser.error("--interval 必须大于 0")
    return args


def main():
    args = parse_args()
    if not sys.stdin.isatty():
        raise SystemExit("请在交互终端中运行（需要键盘监听）")

    backend = None
    if not args.direct:
        try:
            backend = AtlasBackend(args.provider)
        except Exception as exc:  # noqa: BLE001
            print(
                f"Robonix/Atlas 不可用（{exc}），回退为直连 JAKA 控制器...",
                flush=True,
            )
    if backend is None:
        manifest_ip, force, speed = load_manifest_jaka_config()
        backend = DirectBackend(args.ip or manifest_ip, force, speed)

    print_lock = threading.Lock()
    actions = GripperActions(backend, print_lock)

    csv_file = None
    csv_writer = None
    if args.csv:
        args.csv.parent.mkdir(parents=True, exist_ok=True)
        csv_file = args.csv.open("w", newline="", encoding="utf-8")
        csv_writer = csv.DictWriter(
            csv_file,
            fieldnames=[
                "wall_time",
                "elapsed_s",
                "grasp_state",
                "grasp_name",
                "motion_state",
                "motion_name",
                "opening_width_m",
                "opening_width_valid",
                "sample_unix_s",
                "sample_age_s",
                "faults",
                "device_state",
                "device_state_name",
            ],
        )
        csv_writer.writeheader()

    def say(message):
        with print_lock:
            print(message, flush=True)

    start = time.monotonic()
    last_sample_key = None
    last_transition = None
    sample_count = 0
    new_sample_count = 0
    previous_time = start
    previous_state = None
    durations = {0: 0.0, 1: 0.0, 2: 0.0, 3: 0.0}
    transitions = []
    holding_runs = []
    holding_start = None

    say(f"采样 {backend.description}，间隔 {args.interval:.2f}s"
        + (f"，CSV -> {args.csv}" if args.csv else ""))
    say(
        "属性: grasp_state: 1=NOT_HOLDING 2=HOLDING(夹稳) 3=SLIPPING(打滑)；"
        "motion_state: 1=MOVING 2=STOPPED"
    )
    say("按键: 空格=关夹爪/再按=开夹爪交替，q/Esc/Ctrl+C=退出")
    if isinstance(backend, DirectBackend):
        say("注意: 直连模式会连接/配置 JAKA 控制器与夹爪，请确认机械臂空闲、周围安全")

    fd = sys.stdin.fileno()
    old_termios = termios.tcgetattr(fd)
    next_tick = start
    try:
        tty.setcbreak(fd)
        while True:
            now = time.monotonic()
            timeout = max(0.0, next_tick - now)
            if select.select([fd], [], [], timeout)[0]:
                char = os.read(fd, 1).decode(errors="ignore")
                if char == "":
                    break
                if char == " ":
                    actions.toggle()
                elif char in ("q", "Q", "\x1b", "\x03"):
                    break
                continue
            now = time.monotonic()
            if now < next_tick:
                continue
            next_tick += args.interval
            if next_tick < now:
                next_tick = now + args.interval
            sample = backend.sample()
            sample_count += 1
            elapsed = time.monotonic() - start
            grasp = sample["grasp_state"]
            motion = sample["motion_state"]

            # 统计每段时间落在哪个 grasp_state（相邻采样差值近似）。
            if previous_state is not None:
                durations[previous_state] = durations.get(
                    previous_state, 0.0
                ) + max(0.0, elapsed - previous_time)
            previous_time = elapsed
            previous_state = grasp

            pair = (grasp, motion)
            if last_transition is not None and pair != last_transition:
                transitions.append((elapsed, last_transition, pair))
            if grasp == 2 and holding_start is None:
                holding_start = elapsed
            if grasp != 2 and holding_start is not None:
                holding_runs.append((holding_start, elapsed))
                holding_start = None
            last_transition = pair

            sample_key = (
                sample["stamp_sec"],
                sample["stamp_nanosec"],
                grasp,
                motion,
                sample["opening_width_valid"],
                round(sample["opening_width_m"], 6),
            )
            if sample_key != last_sample_key:
                last_sample_key = sample_key
                new_sample_count += 1
                sample_wall = time.time()
                stamp_unix = sample["stamp_sec"] + sample["stamp_nanosec"] / 1e9
                age = sample_wall - stamp_unix
                width = (
                    f"{sample['opening_width_m'] * 1000:.1f}mm"
                    if sample["opening_width_valid"]
                    else "invalid"
                )
                faults = sample["faults"]
                line = (
                    f"t=+{elapsed:6.2f}s {datetime.now().strftime('%H:%M:%S.%f')[:-3]} "
                    f"grasp={grasp} {label(GRASP_LABELS, grasp)} "
                    f"motion={motion} {label(MOTION_LABELS, motion)} "
                    f"width={width} age={age:.1f}s"
                )
                if faults:
                    line += f" faults={faults}"
                if "device_state" in sample:
                    raw = sample["device_state"]
                    line += (
                        f" raw={raw} {label(RAW_STATE_LABELS, raw)}"
                        if raw is not None
                        else " raw=None"
                    )
                say(line)
                if csv_writer:
                    csv_writer.writerow(
                        {
                            "wall_time": datetime.fromtimestamp(
                                sample_wall
                            ).isoformat(timespec="milliseconds"),
                            "elapsed_s": f"{elapsed:.3f}",
                            "grasp_state": grasp,
                            "grasp_name": GRASP_LABELS.get(grasp, "UNKNOWN"),
                            "motion_state": motion,
                            "motion_name": MOTION_LABELS.get(motion, "UNKNOWN"),
                            "opening_width_m": f"{sample['opening_width_m']:.6f}",
                            "opening_width_valid": sample["opening_width_valid"],
                            "sample_unix_s": f"{stamp_unix:.6f}",
                            "sample_age_s": f"{age:.3f}",
                            "faults": ";".join(str(item) for item in faults),
                            "device_state": sample.get("device_state", ""),
                            "device_state_name": (
                                RAW_STATE_LABELS.get(sample["device_state"], "")
                                if sample.get("device_state") is not None
                                else ""
                            ),
                        }
                    )
                    csv_file.flush()
    except KeyboardInterrupt:
        say("\n收到 Ctrl+C，结束采样")
    except Exception as exc:  # noqa: BLE001
        say(f"采样失败: {exc}")
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, old_termios)
        if previous_state is not None:
            end_elapsed = time.monotonic() - start
            durations[previous_state] = durations.get(
                previous_state, 0.0
            ) + max(0.0, end_elapsed - previous_time)
            if holding_start is not None:
                holding_runs.append((holding_start, end_elapsed))
        backend.close()
        if csv_file:
            csv_file.close()

    total = sum(durations.values())
    print("\n=== 汇总 ===")
    print(
        f"时长约 {total:.1f}s，轮询 {sample_count} 次，新采集样本 {new_sample_count} 个"
    )
    for state in (1, 2, 3):
        seconds = durations.get(state, 0.0)
        percent = (100.0 * seconds / total) if total > 0 else 0.0
        print(
            f"  {label(GRASP_LABELS, state)}: {seconds:.1f}s ({percent:.0f}%)"
        )
    if transitions:
        print("状态变化:")
        for when, old, new in transitions:
            print(
                f"  t=+{when:.2f}s "
                f"{label(GRASP_LABELS, old[0])}/{label(MOTION_LABELS, old[1])} -> "
                f"{label(GRASP_LABELS, new[0])}/{label(MOTION_LABELS, new[1])}"
            )
    if holding_runs:
        longest = max(end - begin for begin, end in holding_runs)
        print(
            f"检测到夹稳(HOLDING) {len(holding_runs)} 段，"
            f"最长连续 {longest:.2f}s"
        )
    else:
        print("本次采样未出现夹稳(HOLDING, grasp_state=2)")


if __name__ == "__main__":
    main()

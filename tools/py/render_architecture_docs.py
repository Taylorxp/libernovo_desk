"""Render offline architecture/communication HTML and animated SVG diagrams.

Requires markdown-it-py (installed in the project Windows Python environment).
Run: python tools/py/render_architecture_docs.py [--check]
Diagrams explain ownership and value flow, not timing or a hardware simulation.
"""
from __future__ import annotations

import argparse
from html import escape
from html.parser import HTMLParser
from urllib.parse import unquote, urlsplit
from xml.etree import ElementTree
from pathlib import Path
import re

from markdown_it import MarkdownIt

ROOT = Path(__file__).resolve().parents[2]
DOCS = ROOT / "docs"
W = 1100
PALETTE = {
    "access": ("#eaf3ff", "#215c9e"),
    "control": ("#e9f7ef", "#166440"),
    "device": ("#fff3df", "#8c4b08"),
    "infra": ("#eef0f5", "#47556a"),
    "danger": ("#fcebed", "#a0293a"),
    "network": ("#f0eafd", "#6942a2"),
}


def esc(value: str) -> str:
    return escape(value, quote=True)


class Diagram:
    def __init__(self, key: str, title: str, subtitle: str, height: int):
        self.key = key
        self.height = height
        self.title = title
        self.subtitle = subtitle
        self.shapes: list[str] = []
        self.arrows: list[str] = []

    def text(self, x, y, text, size=15, color="#35465d", weight=400, anchor="start"):
        self.shapes.append(
            f'<text x="{x}" y="{y}" font-size="{size}" fill="{color}" '
            f'font-weight="{weight}" text-anchor="{anchor}">{esc(text)}</text>'
        )

    def panel(self, x, y, w, h, title, kind="infra"):
        fill, stroke = PALETTE[kind]
        self.shapes.append(
            f'<rect x="{x}" y="{y}" width="{w}" height="{h}" rx="18" '
            f'fill="{fill}" fill-opacity=".52" stroke="{stroke}" stroke-opacity=".45" stroke-dasharray="5 4"/>'
        )
        self.text(x + 16, y + 24, title, 15, stroke, 700)

    def box(self, x, y, w, h, title, lines=(), kind="infra"):
        fill, stroke = PALETTE[kind]
        self.shapes.append(
            f'<rect x="{x}" y="{y}" width="{w}" height="{h}" rx="13" '
            f'fill="{fill}" stroke="{stroke}" stroke-width="1.5"/>'
        )
        self.text(x+w/2, y+25, title, 17, stroke, 700, "middle")
        for i, line in enumerate(lines):
            self.text(x+w/2, y+48+i*19, line, 13, "#34445c", 400, "middle")

    def arrow(self, path, kind="control", label="", at=None, animated=True):
        _, stroke = PALETTE[kind]
        self.arrows.append(
            f'<path d="{esc(path)}" fill="none" stroke="{stroke}" stroke-width="2" '
            f'stroke-linejoin="round" marker-end="url(#{self.key}-{kind})"/>'
        )
        if animated:
            self.arrows.append(
                f'<path d="{esc(path)}" fill="none" stroke="{stroke}" stroke-width="4" '
                f'stroke-linecap="round" stroke-dasharray="2 21" class="od2-packet"/>'
            )
        if label and at:
            x, y = at
            self.arrows.append(
                f'<text x="{x}" y="{y}" fill="{stroke}" font-size="13" font-weight="650" '
                f'text-anchor="middle" paint-order="stroke" stroke="#fff" stroke-width="5" '
                f'stroke-linejoin="round">{esc(label)}</text>'
            )

    def finish(self):
        markers = "".join(
            f'<marker id="{self.key}-{k}" markerWidth="8" markerHeight="8" refX="7" refY="4" orient="auto">'
            f'<path d="M0 0 L8 4 L0 8 Z" fill="{v[1]}"/></marker>'
            for k, v in PALETTE.items()
        )
        # Scoped classes: each diagram has unique marker IDs; identical animation CSS is harmless inline.
        return (
            f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {W} {self.height}" '
            f'width="{W}" height="{self.height}" role="img" aria-labelledby="{self.key}-title {self.key}-desc" '
            'font-family="Microsoft YaHei, Noto Sans CJK SC, system-ui, sans-serif">'
            f'<title id="{self.key}-title">{esc(self.title)}</title>'
            f'<desc id="{self.key}-desc">{esc(self.subtitle)}。动点仅表示流向，不代表时序。</desc>'
            f'<defs>{markers}</defs>'
            '<style>.od2-packet{animation:od2-flow 2s linear infinite}'
            '@keyframes od2-flow{to{stroke-dashoffset:-46}}'
            '@media(prefers-reduced-motion:reduce){.od2-packet{animation:none}}</style>'
            f'<rect width="{W}" height="{self.height}" rx="20" fill="#fff" stroke="#d5dfec"/>'
            f'<text x="25" y="35" font-size="23" font-weight="750" fill="#142b46">{esc(self.title)}</text>'
            f'<text x="25" y="58" font-size="13" fill="#556779">{esc(self.subtitle)}</text>'
            + "".join(self.shapes)
            + "".join(self.arrows)
            + f'<text x="25" y="{self.height-15}" font-size="12" fill="#63758a">箭头/动点 = 值或调用流向 · 定性示意，非实际优先级、持续时间或物理动作仿真</text></svg>\n'
        )


def architecture():
    d = Diagram("architecture", "分层运行关系 · 唯一状态所有者", "主链路为意图流；BLE/Mesh 原生输入经 Network，静态依赖见正文。", 540)
    d.box(30, 93, 185, 85, "输入意图", ("BLE / Mesh / USB", "实体手控"), "network")
    d.box(260, 93, 190, 85, "Access", ("解码、值映射", "不写业务状态"), "access")
    d.box(495, 93, 210, 85, "Exchange", ("固定路由 / 准入", "命令、结果、观察"), "access")
    d.box(750, 93, 315, 85, "Control / Core", ("业务单写者 · 受理与仲裁", "Domain：档位 / 随动 / 保护"), "control")
    d.arrow("M215 135 H260", "network")
    d.arrow("M450 135 H495", "access")
    d.arrow("M705 135 H750", "control")
    d.box(750, 225, 315, 82, "Device", ("能力端口、设备事实、适配",), "device")
    d.box(750, 354, 315, 82, "Driver / BSP", ("器件协议 · GPIO/UART/I²C/ADC",), "device")
    d.arrow("M810 178 V225", "control", "同步端口", (858, 204))
    d.arrow("M810 307 V354", "device")
    d.arrow("M1005 354 V307", "device", "反馈", (1030, 332))
    d.arrow("M1005 225 V178", "control", "事实", (1030, 204))
    d.box(495, 225, 210, 82, "观察值 / 回执", ("单次业务投影", "Access 按值读取"), "control")
    d.arrow("M750 160 H727 V266 H705", "control")
    d.arrow("M495 266 H475 V201 H355 V178", "access")
    d.box(30, 225, 420, 82, "Network · SDK 所有者", ("NimBLE Host / Mesh / OTA port", "与 Access 协作，不反向执行业务"), "network")
    d.arrow("M260 178 V205 H240 V225", "network", animated=False)
    d.box(30, 354, 325, 82, "Tasks / Main", ("任务表、执行组；组合与启停",), "infra")
    d.box(380, 354, 325, 82, "Common / Middleware", ("值契约；OSAL / IPC / Log / Storage",), "infra")
    d.text(30, 476, "下方是组合、类型与机制支撑，不是每条命令都经过的转发层。", 15)
    return d.finish()


def tasks():
    d = Diagram("tasks", "六个应用工作者 · 快慢隔离", "静态任务表是唯一资源配置；SDK Host 另计，基准周期不等于执行时间。", 560)
    d.box(30, 90, 1040, 70, "app_task_table + Tasks manager", ("固定栈 / TCB / 入口 / 优先级 / 周期 / 生命周期",), "infra")
    for x in (150, 420, 680, 950):
        d.arrow(f"M{x} 160 V205", "infra", animated=False)
    d.box(25, 205, 250, 87, "P7  m0603_link", ("10 ms · 4096 B", "UART / 回零 / 反馈"), "device")
    d.box(290, 205, 250, 87, "P6  app_control", ("10 ms · 6144 B", "仲裁 / 保护 / 终态"), "control")
    d.box(555, 205, 250, 87, "P5  usb_console", ("100 ms · 4096 B", "CLI / D2"), "access")
    d.box(820, 205, 250, 87, "P4  tof_service", ("20 ms · 4096 B", "独立 I²C 采样"), "device")
    d.panel(25, 325, 510, 155, "P5  app_fast · 5 ms 基准 · 8192 B", "access")
    d.box(40, 365, 220, 75, "Hand", ("10 ms，优先到期扫描",), "access")
    d.box(300, 365, 220, 75, "Direct", ("按步处理 RX / TX",), "network")
    d.arrow("M260 400 H300", "access")
    d.panel(550, 325, 520, 155, "P3  app_bg · 10 ms 基准 · 8192 B", "infra")
    for i, title in enumerate(("OTA", "Mesh", "Prefs", "tray_store")):
        d.box(563+125*i, 365, 117, 70, title, ("单步",), "infra")
        if i < 3:
            d.arrow(f"M{680+125*i} 400 H{688+125*i}", "infra")
    d.text(25, 505, "两池均为单常驻 worker；成员不是额外线程。总静态栈 34,816 B；NimBLE Host 为 SDK 独立线程。", 15)
    return d.finish()


def command_flow():
    d = Diagram("command-flow", "命令受理、执行终态和回执是不同事实", "以 BLE Direct 有可靠回执的普通运动命令为例；不是所有入口都有回执或动作终态。", 550)
    xs = (25, 240, 455, 670, 885)
    names = [
        ("1 接入映射", ("Direct / Access", "app_command_t"), "access"),
        ("2 ADMISSION", ("Exchange 静态准入", "QUEUED ≠ 受理"), "access"),
        ("3 CONTROL_RESULT", ("P6 Core 门禁", "接受 / 拒绝"), "control"),
        ("4 设备执行", ("Domain / Device", "Driver 自有状态"), "device"),
        ("5 TERMINAL", ("Control 结算", "反馈 / 失败"), "control"),
    ]
    for i, (title, lines, kind) in enumerate(names):
        d.box(xs[i], 105, 190, 86, title, lines, kind)
        if i < 4:
            d.arrow(f"M{xs[i]+190} 148 H{xs[i+1]}", "control")
    d.text(657, 95, "受理才执行", 12, "#166440", 700, "middle")
    d.box(25, 245, 235, 88, "入口拒绝 / 无准入", ("满、关闭或回执不可用", "不提交业务执行"), "danger")
    d.arrow("M270 191 V221 H143 V245", "danger")
    d.box(885, 245, 190, 88, "新鲜反馈 / 判据", ("到位、取消或故障", "终态由 Control 判断"), "device")
    d.arrow("M980 245 V191", "device")
    d.box(325, 280, 470, 96, "Exchange 回执记录", ("入场先预留；受理、终态分开保存", "request_id + trace_id，且匹配命令与会话"), "access")
    d.arrow("M350 191 V280", "access", "预留", (390, 242))
    d.arrow("M550 191 V280", "control", "受理/拒绝", (604, 242))
    d.arrow("M1075 148 H1085 V355 H795", "control", "后续终态", (935, 348))
    d.box(25, 418, 235, 77, "Direct TX", ("读取并逐片发送",), "access")
    d.box(292, 418, 235, 77, "Host TX", ("代次匹配、单帧槽",), "network")
    d.box(559, 418, 235, 77, "SDK_SETTLED", ("完整 SDK 回执后结算",), "network")
    d.box(826, 418, 249, 77, "客户端接收", ("仍需独立证据",), "infra")
    d.arrow("M325 350 H290 V396 H142 V418", "access")
    d.arrow("M260 456 H292", "access")
    d.arrow("M527 456 H559", "network")
    # The receipt settlement cannot prove client receipt: omit a causal arrow.
    d.text(811, 456, "≠", 19, "#a0293a", 750, "middle")
    d.text(25, 520, "业务拒绝不会进入设备执行；设备端口受理不等于物理动作完成。", 14)
    return d.finish()




def routes():
    d = Diagram("routes", "Exchange 固定三路 · 独立停止配额", "每格代表逻辑容量，不代表字节数；CONTROL 的停止配额并不是四条独立 FIFO。", 535)
    d.box(30, 100, 205, 110, "命令生产者", ("BLE Direct / Mesh", "Hand / USB-D2"), "access")
    d.panel(265, 95, 570, 235, "CONTROL：同一有序区 (12)", "control")
    for i in range(8):
        x = 286 + i*64
        d.box(x, 138, 53, 55, str(i+1), (), "access")
    for i, (title, line) in enumerate((("Desk", "STOP"), ("Desk", "急停"), ("Tray", "STOP"), ("Tray", "急停"))):
        d.box(286 + i*132, 221, 116, 76, title, (line + "：1",), "danger")
    d.text(286, 208, "8 个普通配额", 13)
    d.box(875, 100, 195, 110, "P6 Control", ("优先领取急停", "普通配额有界",), "control")
    d.arrow("M235 155 H265", "access")
    d.arrow("M835 155 H875", "control")
    d.arrow("M835 257 H972 V210", "danger", "优先/等待例外", (945, 249))
    d.box(30, 375, 500, 100, "DIRECT · 消费者 Direct", ("12 回执事务 = 8 普通 + 4 停止类", "8 故障 FIFO + 1 合并状态提示"), "network")
    d.box(570, 375, 500, 100, "MESH · 消费者 Mesh", ("4 个档位广播意图", "不代表远端动作完成"), "network")
    d.arrow("M907 210 V337 H280 V375", "network", "受理 / 终态 / 通知", (540, 330))
    d.arrow("M1045 210 V353 H820 V375", "network", "广播意图", (963, 346))
    d.text(30, 505, "预留配额已占或端点关闭仍可能拒绝；急停接纳不因 Direct 回执资源耗尽而被阻止。", 14)
    return d.finish()


def observation():
    d = Diagram("observation", "设备事实 → Control 投影 → 只读消费者", "不同设备采样时刻不必一致；保留有效性和年龄，不把旧值当实时反馈。", 460)
    for i, (title, sub) in enumerate((("P7 M0603", "UART2 / mailbox"), ("Desk/JCB35N", "UART1 / Device"), ("P4 TOF", "I²C / 采样快照"), ("Pressure", "P6 内采样 / Guard"))):
        d.box(25, 94+82*i, 220, 68, title, (sub,), "device")
        d.arrow(f"M245 {128+82*i} H275 V{190+i*27} H330", "device")
    d.box(330, 170, 245, 125, "Control · P6", ("读取归一化事实", "推进状态机和保护", "唯一业务发布者"), "control")
    d.box(630, 170, 215, 125, "Observation", ("完整投影 / 短锁复制", "valid / age", "关闭立即无效"), "control")
    d.arrow("M575 232 H630", "control")
    for i, (title, sub) in enumerate((("Hand", "显示"), ("Direct", "状态编码"), ("USB/D2", "查询诊断"))):
        d.box(900, 104+110*i, 170, 73, title, (sub,), "access")
        d.arrow(f"M845 {192+40*i} H868 V{140+110*i} H900", "access")
    d.text(330, 335, "禁止 Access 反写业务状态。", 15, "#166440", 700)
    d.text(330, 360, "诊断 DTO 单独读：不强制跨外设同时采样。", 13)
    return d.finish()


def background():
    d = Diagram("background", "慢作业独立执行 · 完成值回到原 owner", "后台处理固定槽和 SDK，不在控制/快组等待 Flash；活跃 SDK 调用不可强制撤销。", 505)
    d.box(25, 105, 240, 95, "发起者", ("Direct → OTA", "Control → Prefs", "P7 → tray_store"), "access")
    d.panel(315, 90, 470, 140, "单槽作业（各契约独立）", "infra")
    for i, title in enumerate(("IDLE", "QUEUED", "ACTIVE", "DONE")):
        d.box(327+112*i, 132, 105, 66, title, (), "infra")
        if i < 3:
            d.arrow(f"M{432+112*i} 165 H{439+112*i}", "infra")
    d.box(835, 105, 240, 95, "P3 app_bg", ("OTA / Mesh / Prefs", "tray_store", "每成员有限一步"), "infra")
    d.arrow("M265 150 H315", "access")
    d.arrow("M785 150 H835", "infra")
    d.box(835, 280, 240, 85, "SDK / Storage", ("Flash / NVS / Mesh", "调用可能等待"), "network")
    d.arrow("M915 200 V280", "network", "执行", (935, 250))
    d.arrow("M1015 280 V200", "network", "结果", (1035, 250))
    d.box(315, 280, 470, 85, "完成值：原 owner 领取", ("连接换代校验 / 保存结果 / 配置结果", "DONE 未领取前不复用适用的槽"), "control")
    d.arrow("M835 180 H806 V320 H785", "control")
    d.arrow("M315 320 H145 V200", "control", "续接", (200, 311))
    d.box(25, 399, 1050, 65, "快慢隔离不是硬实时保证", ("Control 继续推进保护、停止和反馈；快池继续 Hand/Direct；Flash cache、SDK、锁与 CPU 争用仍需台架测量。",), "danger")
    return d.finish()


DIAGRAMS = {
    "architecture": architecture,
    "tasks": tasks,
    "command-flow": command_flow,
    "routes": routes,
    "observation": observation,
    "background": background,
}
CSS = """
:root{color-scheme:light;--ink:#162c43;--muted:#53687d;--line:#d7e1ed;--accent:#17604b;--paper:#fff}
*{box-sizing:border-box}html{scroll-behavior:smooth;scroll-padding-top:76px}
body{margin:0;background:#f2f5fa;color:var(--ink);font:16px/1.78 'Microsoft YaHei','Noto Sans CJK SC',system-ui,sans-serif}
a{color:#1c609c;text-underline-offset:.2em;overflow-wrap:anywhere}a:hover{color:#0d447a}
header{position:sticky;top:0;z-index:4;background:#142b46;color:white;padding:12px 24px;display:flex;gap:20px;align-items:center;flex-wrap:wrap;box-shadow:0 4px 18px #142b4620}
header strong{font-size:15px;letter-spacing:.06em}header a{color:#eaf3ff;font-size:14px}header a[aria-current=page]{font-weight:700;border-bottom:2px solid #80d7b4}
header .spacer{flex:1}button{background:#e9f7ef;border:1px solid #80d7b4;border-radius:8px;color:#16543c;padding:7px 11px;font:inherit;font-size:13px;cursor:pointer}
button:focus-visible,a:focus-visible{outline:3px solid #d38216;outline-offset:3px}
.layout{max-width:1510px;margin:auto;display:grid;grid-template-columns:235px minmax(0,1fr);gap:24px;padding:26px 24px 60px}
aside{align-self:start;position:sticky;top:78px;max-height:calc(100vh - 98px);overflow:auto;background:#fff;border:1px solid var(--line);border-radius:16px;padding:16px}
aside strong{font-size:13px;color:var(--muted);letter-spacing:.06em}aside ul{list-style:none;margin:10px 0 0;padding:0}
aside li{margin:8px 0;font-size:13px;line-height:1.45}aside li.sub{padding-left:12px;font-size:12px}
aside a{text-decoration:none}main{background:var(--paper);border:1px solid var(--line);border-radius:20px;padding:32px 38px;min-width:0;box-shadow:0 8px 30px #183a5d09}
.eyebrow{font-size:12px;font-weight:750;letter-spacing:.1em;color:var(--accent);margin:0 0 10px}
h1{font-size:clamp(28px,3.6vw,43px);line-height:1.25;margin:0 0 20px;letter-spacing:-.02em}
h2{font-size:26px;line-height:1.4;margin:46px 0 14px;border-top:1px solid var(--line);padding-top:22px}
h3{font-size:19px;line-height:1.45;margin:30px 0 12px;color:#24516b}
p{margin:13px 0}ul,ol{padding-left:1.4em}li{margin:6px 0}
code{font: .87em/1.5 Consolas,monospace;background:#edf2f9;border-radius:4px;padding:2px 4px;color:#214568;overflow-wrap:anywhere}
pre{overflow:auto;padding:15px;border-radius:10px;background:#edf2f9}pre code{padding:0}
.table-scroll{overflow:auto;margin:22px 0;border:1px solid var(--line);border-radius:10px}
table{width:100%;border-collapse:collapse;font-size:14px;line-height:1.65}th,td{text-align:left;vertical-align:top;padding:11px 13px;border-bottom:1px solid var(--line)}
thead{background:#eaf1fa}th{color:#234563}tbody tr:nth-child(even){background:#f8fafc}tbody tr:last-child td{border-bottom:none}
.diagram{display:block;border-radius:17px;overflow:auto;margin:20px 0;background:#fff;border:1px solid var(--line)}
.diagram svg{width:100%;height:auto;display:block;min-width:660px}
.diagram .caption{display:block;padding:9px 14px 12px;color:var(--muted);background:#f4f7fb;font-size:12px}
.paused .od2-packet{animation-play-state:paused!important}
footer{margin-top:40px;font-size:13px;color:var(--muted);border-top:1px solid var(--line);padding-top:15px}
@media(max-width:900px){.layout{grid-template-columns:1fr;padding:14px;gap:14px}aside{position:static;max-height:230px}main{padding:24px 18px}header{position:static;padding:12px}html{scroll-padding-top:10px}}
@media(prefers-reduced-motion:reduce){html{scroll-behavior:auto}.od2-packet{animation:none!important}}
@media print{header,aside,button{display:none}.layout{display:block;padding:0}main{border:none;box-shadow:none;padding:0}.diagram{break-inside:avoid;overflow:visible}.diagram svg{min-width:0}.od2-packet{animation:none!important}body{background:#fff}a{color:#222}}
"""


def render_page(markdown: str, page: str, diagrams: dict[str, str]) -> str:
    md = MarkdownIt("commonmark", {"html": False, "linkify": False}).enable("table")
    tokens = md.parse(markdown)
    nav = []
    for i, token in enumerate(tokens):
        if token.type == "heading_open" and token.tag in ("h2", "h3"):
            ident = f"section-{len(nav)+1}"
            token.attrSet("id", ident)
            nav.append((ident, tokens[i+1].content, token.tag))
    body = md.renderer.render(tokens, md.options, {})
    body = body.replace("<table>", '<div class="table-scroll"><table>').replace("</table>", "</table></div>")

    def inline_diagram(match):
        name = match.group(1)
        alt = match.group(2)
        assert name in diagrams, name
        return (f'<span class="diagram">{diagrams[name]}'
                f'<span class="caption">{alt} · <a href="diagrams/{name}.svg">单独打开 SVG</a></span></span>')

    body = re.sub(r'<img src="diagrams/([a-z-]+)\.svg" alt="([^"]*)"[^>]*>', inline_diagram, body)
    nav_html = "".join(
        f'<li{" class=sub" if tag=="h3" else ""}><a href="#{ident}">{esc(title)}</a></li>'
        for ident, title, tag in nav
    )
    title = "架构与所有权" if page == "architecture" else "通信机制与运行契约"
    a_current = ' aria-current="page"' if page == "architecture" else ""
    c_current = ' aria-current="page"' if page == "communication" else ""
    # The browser view is derived from the canonical Markdown. No network, CDN, external script or telemetry.
    return f"""<!doctype html>
<html lang="zh-CN"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>OD2 · {title}</title><style>{CSS}</style></head>
<body><header><strong>OD2 / ENGINEERING</strong><a href="architecture.html"{a_current}>架构</a>
<a href="communication.html"{c_current}>通信</a><a href="FLOW_INDEX.md">排障索引</a><a href="RESOURCES.md">资源</a>
<span class="spacer"></span><button type="button" id="motion" aria-pressed="false">暂停动图</button></header>
<div class="layout"><aside aria-label="章节导航"><strong>本页章节</strong><ul>{nav_html}</ul></aside>
<main><p class="eyebrow">OD2 TECHNICAL DOCUMENTATION / OFFLINE</p>{body}
<footer>由 Markdown 主文档生成 · SVG 箭头演示信息流向，非实时数据或时序仿真。
更新 Markdown 或图稿后运行 <code>python tools/py/render_architecture_docs.py</code>，以 <code>--check</code> 核对生成物。</footer></main></div>
<script>
const button = document.getElementById('motion');
const reduced = matchMedia('(prefers-reduced-motion: reduce)');
function setPaused(paused) {{
  document.documentElement.classList.toggle('paused', paused);
  button.setAttribute('aria-pressed', String(paused));
  button.textContent = paused ? '播放动图' : '暂停动图';
}}
setPaused(reduced.matches);
button.addEventListener('click', () => setPaused(!document.documentElement.classList.contains('paused')));
reduced.addEventListener('change', event => setPaused(event.matches));
</script></body></html>
"""


class DocumentParser(HTMLParser):
    def __init__(self):
        super().__init__()
        self.attributes = []

    def handle_starttag(self, tag, attrs):
        self.attributes.extend(attrs)


def verify_links(outputs):
    """Check local source/asset paths, internal anchors and well-formed standalone SVG."""
    count = 0
    for path, content in outputs.items():
        if path.suffix == ".svg":
            ElementTree.fromstring(content)
            continue
        parser = DocumentParser()
        parser.feed(content)
        ids = [v for k, v in parser.attributes if k == "id"]
        if len(ids) != len(set(ids)):
            raise ValueError(f"Duplicate anchor/marker IDs: {path.name}")
        for key, value in parser.attributes:
            if key not in ("href", "src") or not value:
                continue
            target = urlsplit(value)
            if target.scheme or target.netloc:
                continue
            if not target.path and target.fragment not in ids:
                raise ValueError(f"Missing anchor: {path.name}: {value}")
            if target.path:
                destination = (path.parent / unquote(target.path)).resolve()
                if destination not in outputs and not destination.exists():
                    # On clean generation, diagram directory does not exist yet.
                    if not any(output.is_relative_to(destination) for output in outputs):
                        raise ValueError(f"Missing local target: {path.name}: {value}")
            count += 1
    return count




def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--check", action="store_true", help="fail if generated files differ")
    args = parser.parse_args()
    diagrams = {key: build() for key, build in DIAGRAMS.items()}
    outputs = {DOCS / "diagrams" / f"{key}.svg": svg for key, svg in diagrams.items()}
    for name in ("architecture", "communication"):
        text = (DOCS / f"{name.upper()}.md").read_text(encoding="utf-8")
        outputs[DOCS / f"{name}.html"] = render_page(text, name, diagrams)
    links = verify_links(outputs)
    stale = []
    for path, content in outputs.items():
        if args.check:
            if not path.exists() or path.read_text(encoding="utf-8") != content:
                stale.append(str(path.relative_to(ROOT)))
        else:
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_text(content, encoding="utf-8", newline="\n")
    if stale:
        parser.error("stale output: " + ", ".join(stale))
    print(f"Architecture docs: {len(outputs)} generated files {'verified' if args.check else 'rendered'}; {links} local links valid")


if __name__ == "__main__":
    main()

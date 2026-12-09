# 手控器应用

`od2_hand_controller` 扫描 GN1650 六键，处理 35 ms 消抖、方向持续运动、方向冲突、童锁和数码管显示。

SW1/SW3 为升/降，按住时由桌面服务每 200 ms 续发方向命令，松开后停止。SW2/SW4/SW6 分别控制档位 1/2/3：短按在松开时运行档位，按住达到 350 ms 时保存档位。SW5 每按下一次触发一次随动，不修改升降联动状态。

手控器档位 1～3 保存成功后，数码管显示 `5-X`，亮 200 ms、灭 200 ms，共闪烁三次，随后恢复桌高显示；保存失败不显示反馈。

按键业务定义与参考工程 od2 对齐：SW1=升（KI1）、SW3=降（KI2）、SW2/SW4/SW6=档位 1/2/3、SW5=随动。GN1650 只能上报同 SEG 的 KI1+KI2 专用组合码，即升+降，按住 3 秒切换童锁。

童锁只屏蔽本地手控器普通按键，BLE、USB 和远程命令不受影响。上锁时停止本机动作并关闭随动和升降联动，解锁只停止动作；切换后必须全部按键释放才恢复本地输入。童锁不持久化，重启默认解锁，状态通过 BLE `keypad_child_lock` 上报。

每次稳定按下和释放都会输出 INFO 日志，键名为 `up`、`down`、`gear1`、`gear2`、`gear3`、`follow` 或组合 `up+down`；`blocked=1` 表示本次按下被童锁或切换释放门控忽略。示例：

```text
I (...) hand_ctrl: Key pressed key=up mask=0x01 blocked=0
I (...) hand_ctrl: Key released key=up mask=0x01
I (...) hand_ctrl: Key pressed key=down mask=0x04 blocked=1
I (...) hand_ctrl: Key pressed key=up+down mask=0x05 blocked=0
I (...) hand_ctrl: Child lock chord armed keys=up+down
I (...) hand_ctrl: Child lock locked
```

三数码管始终显示桌高：不足 100 cm 时显示 0.1 cm（630～999 mm 对应 `63.0`～`99.9`），达到 100 cm 后显示整数厘米并四舍五入（1000～1221 mm 对应 `100`～`122`），无法取得有效高度时显示 `---`。手控器任务为 3072 字节静态栈、10 ms 周期。

按原理图 DIO=GPIO5、CLK=GPIO6，DIG4 作为按键公共基线。原始码 `0x47` 为升、`0x4F` 为降、`0x5F` 为档位 1、`0x67` 为档位 2、`0x57` 为随动、`0x6F` 为档位 3，`0x7F` 为升+降组合。

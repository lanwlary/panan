# Unitree G1 原地踏步

## MuJoCo 仿真（推荐先运行）

仓库内的 MuJoCo 只提供底层 DDS 桥，因此仿真使用 29-DoF 关节 PD 控制器，而不是
真机的高层 `sport` RPC。一条命令会同时启动 G1 仿真窗口和原地踏步控制器：

```bash
python3 examples/run_g1_mujoco_march.py
```

可以修改踏步频率：

```bash
python3 examples/run_g1_mujoco_march.py --frequency 1.0
```

关闭 MuJoCo 窗口或在启动终端按 `Ctrl-C` 即可结束。演示默认启用仓库自带的虚拟
安全吊带，使开环关节轨迹稳定可见；吊带下双脚仍与地面接触。

## 真机脚本

`g1_march_in_place.py` 使用仓库内的 `unitree_sdk2_python` 高层运动接口：先将
`balance_mode` 设为 `1`（continuous gait），再发送 `(vx, vy, yaw) = (0, 0, 0)`。
到时或收到 `Ctrl-C` / `SIGTERM` 后，脚本会发送停止速度并恢复
`balance_mode=0`（balance stand）。

## 真机运行

1. 让 G1 在平整、防滑地面保持直立，并使用安全吊架；清空周围区域，手持遥控器，随时准备急停。
2. 用网线连接机器人，使用 `ip -br link` 查找网卡名。
3. 先执行 dry-run（不会发机器人指令）：

   ```bash
   python3 examples/g1_march_in_place.py enp3s0 --duration 10
   ```

4. 确认参数后实际执行：

   ```bash
   python3 examples/g1_march_in_place.py enp3s0 --duration 10 --execute
   ```

将 `enp3s0` 换成实际连接 G1 的网卡。如果机器人直立但尚未进入高层运动 FSM，
可谨慎增加 `--prepare`；它会先请求 FSM 500 并等待 3 秒：

```bash
python3 examples/g1_march_in_place.py enp3s0 --duration 10 --prepare --execute
```

## 注意

- 脚本限定单次运行 1–60 秒，启动前有 5 秒倒计时，运行期间按 `Ctrl-C` 可提前停止。
- RPC 返回成功只表示命令被服务接受，仍需观察真机动作和姿态。
- `unitree_mujoco` 当前只支持底层控制消息，没有实现 G1 高层 `sport` RPC，因而不能用本仓库的仿真器验证本脚本的连续步态效果。
- 如果控制进程、网络或机器人高层服务异常退出，脚本可能来不及执行收尾命令；必须把实体遥控器急停作为最终安全手段。

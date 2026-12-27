# 1. 先直接跑一遍默认（未调好）参数，观察“短视晚刹”现象
./build/mpc_task --tag short_N

# 2. 自己摸索调整参数，直到终端输出 [PASS]（具体数值请自行尝试）
./build/mpc_task --N 10 --q_pos 10 --q_vel 5 --r_acc 0.5 --tag tuned

# 3. 故意把控制权重 r_acc 调大，观察“舍不得踩重刹”
./build/mpc_task --N 10 --r_acc 0.8 --tag large_r

# 4. 故意把 q_pos 调小、q_vel 调大，观察“过早刹停、没到终点”
./build/mpc_task --N 10 --q_pos 4 --q_vel 8 --tag early_stop

# 5. 生成四组曲线对比图 output/t4_mpc_result.png
python3 scripts/plot_hw4.py
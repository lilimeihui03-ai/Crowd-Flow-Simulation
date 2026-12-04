# 按什么顺序看代码

## 1 房间几何

打开 `case/room.geo`。前 8 个 Point 定义房间外轮廓；右墙被分段，Line(3) 是下门，Line(5) 是上门。四个 Circle 构成半径 1 m 的圆孔。`Physical Surface` 给出口和边界命名。

## 2 初始位置和人数

打开 `case/system/setFieldsDict`。`box (1 2 -0.01) (4 7 1.01)` 选出初始区域。再看 `case/prepare_population.py` 中的 `rho = 15.0 / selected_volume`，这是总人数为 15 的设置。只有这个专用脚本同时维护了所选区域和 15 人设置；修改区域时要同步修改脚本的中心筛选与写出的 box，不能只改模板。

## 3 初始速度与边界

打开 `case/0.orig/U`。`internalField uniform (0 0 0)` 就是起初静止。墙和障碍物使用 slip，出口允许流出。`case/0.orig/rho` 设置密度边界。

## 4 行走模型

打开 `case/constant/crowdProperties` 看参数。再看 `solver/createFields.H` 如何读取它们、计算 exitDist 和 desiredDirection。最后看 `solver/crowdCentralFoam.C` 的 while 循环，依次更新密度、动量、速度和压力。

## 5 运行流程

打开根目录 `run.sh`，看到的顺序就是生成网格 → 初始化 → 计算 2 秒 → 核对初始人数 → 续算到 60 秒。它只适用于全新副本。每一步的具体命令分别在 case/Allmesh、case/Allinitialise 和 case/Allsolve。

## 6 改几何时的同步要求

这份算例固定对应 20×10 房间、两个门和圆孔。若改变房间尺寸、出口或计算厚度，除了 room.geo，还需同步调整 prepare_population.py 的边界面积检查、总面积检查和必要的初始区域设置；若改变 patch 名称，还需同步修改 U、rho、crowdProperties 和 changeDictionaryDict。

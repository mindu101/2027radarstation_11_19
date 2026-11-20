#这是我给你的提示词
需求：
我目前决定只写雷达的部分，运行只在/home/mindu/radar里面的容器里运行
根据参考/home/mindu/T-DT_Radar/src/lidar和/home/mindu/radar/radar_docker/dev_ws/src/radar_learning，把我新建的文件夹的骨架填充一下，要求符合/home/mindu/radar/radar_docker这个docker的依赖关系，/home/mindu/radar/radar_docker/dev_ws/src/radar_learning/src是我亲手写的，但是存在很多问题，可以修改的更加解耦合和具有健壮性，但是注释要说清楚，我希望能绝大多数需要调整的参数都能在yaml里直接调而不是说要在源代码里一个一个改。
只改雷达部分，其他部分可以先不考虑
只能在/home/mindu/ET3_CA016的文件夹里改，目前就按照我新建的文件夹那个架构来
我依次介绍一下我的每个文件夹的想法：
首先是整体的ros节点流向图：
点云数据先进入localization，完成定向，完成发送TF的初始化
但是因为我们没有条件做一个场地，这个就很尴尬，localization可以再建造一套实验室里能用的，就是采集background按照我写的文件的意图，启动前几秒在线录制，外参的话直接给外参，后续再说外参的事情
发出去后，都进入foreground_Kdtree，雷达的频率是10hz，我希望订阅点云后，先把0.1m的直接卡掉，然后在把剩下的区域划分成两部分，先全部以10hz的频率直接把点云的大小和位置搞出来，筛选地面机器人，另一部分较远的做1~5hz的累计（可配置的低频累积帧，参数设为 accumulated_hz），
10Hz 路处理全距离前景点云，低频累积路仅累积超过距离阈值 far_distance_threshold 的前景点云
然后：
防重影与双频融合策略（写在 kalman_filter 预处理中）：

    优先级仲裁（3D NMS）：10Hz 近处观测优先级高于低频累积观测。当低频累积框到达时，检查其与最近 100ms 内 10Hz 观测框的 XY 平面距离；若小于阈值（nms_distance_threshold，默认 0.7m，YAML 可配），判定为同一目标重影，直接丢弃低频框（避免历史累积拖影拉偏速度），仅在 10Hz 漏检时才采用低频框更新状态。

    轨迹确认机制（防瞬时噪点）：新目标需连续命中 min_confirm_hits 帧（默认 3 帧，YAML 可配）才发布有效状态，单帧误检或重影自动抑制。

注意，本赛季没有飞行机器人了，不需要理会T-DT的方案中筛选空中机器人的部分

然后筛选出来的机器人进入kalman_filter，用卡尔曼滤波器得到更好的实际位置和速度，采用相机与雷达各自独立 KF 的架构，本次只实现雷达端的 KF 节点
然后把出来的位置和预测速度都在map上显示，可以先在rviz上的显示
把custom_handle的的两部分发到cluster后，用Marker在rviz上用不同颜色的矩形框标注一下
关键算法步骤、坐标系变换和 YAML 参数的物理意义用中文详细注释，常规语法无需注释


